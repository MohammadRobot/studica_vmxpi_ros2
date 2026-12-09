"""Actual guarded backend test using two synthetic links in a private NM daemon."""
import json
import os
import secrets
import shutil
import tempfile
from pathlib import Path
import subprocess
import sys
import time

from studica_robot_platform.networkmanager_backend import (
    NMDBus, NetworkManagerBackend, Profile, ROOT as NM_ROOT, public_digest, reviewed_profiles,
)
from studica_robot_platform.network_transaction import NetworkTransaction, TransactionError
from studica_robot_platform.network_credentials import provision, review_fingerprints

ROOT = Path(__file__).resolve().parents[2]


def assert_isolated():
    mapping = Path('/proc/self/uid_map').read_text().split()
    if (len(mapping) != 3 or mapping[0] != '0' or mapping[1] == '0' or mapping[2] != '1'
            or {p.name for p in Path('/sys/class/net').iterdir()} != {'lo', 'fixture0', 'fixture1'}
            or os.environ.get('DBUS_SYSTEM_BUS_ADDRESS') != 'unix:path=/run/dbus/system_bus_socket'):
        raise RuntimeError('requires isolated unprivileged fixture wrapper')


class FixtureGuard:

    def require_hold(self):
        assert_isolated()


class FixtureAuthority:

    def instructor(self, session, action, transaction_id):
        if session not in ('fixture-old', 'fixture-new'):
            raise PermissionError('fixture instructor required')
        return 'fixture-owner'

    def candidate_ingress(self, session, interface, addresses):
        return session == 'fixture-new' and bool(addresses)


def main():
    assert_isolated()
    from gi.repository import Gio
    connection = Gio.DBusConnection.new_for_address_sync(
        os.environ['DBUS_SYSTEM_BUS_ADDRESS'],
        Gio.DBusConnectionFlags.AUTHENTICATION_CLIENT | Gio.DBusConnectionFlags.MESSAGE_BUS_CONNECTION,
        None, None)
    control = NMDBus(connection)
    identity = control.identity()
    output = Path(sys.argv[1])
    profiles = {}
    for mode in ('ethernet', 'wifi', 'hotspot'):
        uid = subprocess.run(['nmcli', '-g', 'connection.uuid', 'connection', 'show', 'fixture-' + mode],
                             capture_output=True, text=True, check=True, timeout=5).stdout.strip()
        path = control.method(identity, 'GetConnectionByUuid', '(s)', (uid,),
                              NM_ROOT + '/Settings', '.Settings')
        settings = control.method(identity, 'GetSettings', path=path, suffix='.Settings.Connection')
        interface = 'fixture0' if mode == 'ethernet' else 'fixture1'
        address = settings['ipv4']['address-data'][0]['address'] + '/24'
        profiles[mode] = Profile(uid, interface, 'dummy', public_digest(settings), address)
    network = json.loads((ROOT / 'contracts/network-configuration-v1/network.example.json').read_text())
    device = json.loads((ROOT / 'contracts/robot-configuration-v1/device.example.json').read_text())
    # Load the reviewed credential-bearing profiles into PRIVATE NM storage,
    # without connecting them. Compare the actual non-secret D-Bus settings
    # against the offline libnm fingerprints.
    with tempfile.TemporaryDirectory(dir='/run') as temporary:
        candidate = Path(temporary) / 'bundle'
        provision(candidate, network, device, secrets.token_hex(16), secrets.token_hex(20))
        review = review_fingerprints(candidate, network, device)
        paths = []
        for mode in ('ethernet', 'wifi', 'hotspot'):
            target = Path('/etc/NetworkManager/system-connections') / ('review-' + mode + '.nmconnection')
            shutil.copy2(candidate / (mode + '.nmconnection'), target)
            paths.append(str(target))
        success, failures = control.method(identity, 'LoadConnections', '(as)', (paths,),
                                           NM_ROOT + '/Settings', '.Settings')
        assert success and not failures
        for spec in reviewed_profiles(network, review['fingerprints']).values():
            control.settings(identity, spec)
    print('PASS offline candidate fingerprints match actual loaded non-secret NM profiles', flush=True)
    root = output / 'state'
    receipt = root / 'checkpoint.json'

    def reopen():
        backend = NetworkManagerBackend(control, profiles, receipt, FixtureAuthority(), FixtureGuard())
        return NetworkTransaction(root, network, device, backend), backend

    manager, backend = reopen()
    manager.initialize('ethernet')
    # Independently created checkpoint must not be destroyed or rolled back.
    devices = [control.device(identity, 'fixture0'), control.device(identity, 'fixture1')]
    foreign = control.method(identity, 'CheckpointCreate', '(aouu)', (devices, 15, 0))
    try:
        manager.stage('fixture-old', 'wifi', 30)
    except TransactionError:
        pass
    else:
        raise AssertionError('foreign checkpoint accepted')
    assert control.checkpoints(identity) == [foreign]
    control.method(identity, 'CheckpointDestroy', '(o)', (foreign,))
    assert manager.recover()['current_mode'] == 'ethernet'
    print('PASS unrelated checkpoint left untouched', flush=True)

    trial = manager.stage('fixture-old', 'wifi', 30)['pending']
    assert backend.matches('wifi')
    assert manager.confirm('fixture-new', trial['id'])['current_mode'] == 'wifi'
    assert backend.matches('wifi')
    print('PASS reviewed profile switch and confirmed checkpoint commit across two dummy links', flush=True)

    trial = manager.stage('fixture-old', 'hotspot', 30)['pending']
    assert backend.matches('hotspot')
    manager, backend = reopen()
    assert manager.recover()['current_mode'] == 'wifi'
    assert backend.matches('wifi')
    print('PASS restarted backend reclaims only its receipt-bound checkpoint', flush=True)

    manager.stage('fixture-old', 'ethernet', 15)
    assert backend.matches('ethernet')
    end = time.monotonic() + 20
    while time.monotonic() < end:
        if not control.checkpoints(identity) and backend.matches('wifi'):
            break
        time.sleep(.2)
    else:
        raise AssertionError('independent checkpoint timeout failed')
    assert manager.tick()['current_mode'] == 'wifi'
    print('PASS independent timeout restores confirmed dummy link', flush=True)
    # Interrupt after NM created a checkpoint but before ownership receipt.
    # A stale earlier receipt must not allow recovery to touch the new one.

    def fail_receipt(record):
        raise OSError('fixture interrupted before ownership receipt')

    backend._write_receipt = fail_receipt
    try:
        manager.stage('fixture-old', 'hotspot', 15)
    except TransactionError:
        pass
    else:
        raise AssertionError('unowned checkpoint was not blocked')
    assert manager.status()['pending']['phase'] == 'rollback_required'
    assert len(control.checkpoints(identity)) == 1
    assert backend.matches('wifi')
    manager, backend = reopen()
    end = time.monotonic() + 20
    while control.checkpoints(identity) and time.monotonic() < end:
        time.sleep(.2)
    assert not control.checkpoints(identity)
    assert manager.recover()['pending'] is None
    assert backend.matches('wifi')
    print('PASS unrecorded checkpoint blocked until daemon timeout', flush=True)
    (output / 'backend-result.json').write_text(json.dumps({
        'passed': True, 'scope': 'guarded_dbus_backend_two_dummy_links',
        'foreign_checkpoint_preserved': True, 'reviewed_profile_switch': True,
        'receipt_bound_restart_recovery': True, 'independent_timeout': True,
        'public_profile_fingerprints_match': True, 'unrecorded_checkpoint_timeout_recovery': True,
        'actual_radio_tested': False, 'physical_guard_tested': False,
    }, indent=2) + '\n')


if __name__ == '__main__':
    main()
