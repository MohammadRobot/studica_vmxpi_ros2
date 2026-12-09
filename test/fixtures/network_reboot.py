"""Disposable ARM64 fixture for the actual network backend and runtime interlock."""
import json
from pathlib import Path
import platform
import signal
import subprocess
import sys
import time

from studica_robot_platform.network_interlock import MaintenanceInterlock, STATE_ROOT, require_runtime_stopped
from studica_robot_platform.network_transaction import NetworkTransaction, TransactionError, boot_id
from studica_robot_platform.networkmanager_backend import (
    NMDBus, NetworkManagerBackend, Profile, ROOT as NM_ROOT, public_digest,
)


CONFIG = Path('/etc/studica')
NMCLI = '/opt/studica-network-fixture/usr/bin/nmcli'


class FixtureInstructor:

    def instructor(self, session, action, transaction_id):
        assert session == 'fixture-session' and action == 'stage'
        return 'fixture-instructor'


def call(*args):
    return subprocess.check_output(args, text=True, timeout=20).strip()


def isolated():
    assert platform.machine() == 'aarch64'
    assert Path('/etc/studica-disposable-network-fixture').is_file()
    assert {path.name for path in Path('/sys/class/net').iterdir()} == {'lo', 'fixture0', 'fixture1'}
    assert not Path('/dev/can0').exists()
    assert not Path('/opt/studica/current').exists()


def make_control():
    from gi.repository import Gio
    return NMDBus(Gio.bus_get_sync(Gio.BusType.SYSTEM, None))


def configure_profiles(control):
    profiles = {}
    identity = control.identity()
    for mode, interface, ip in (
            ('ethernet', 'fixture0', '192.0.2.1'),
            ('wifi', 'fixture1', '192.0.2.2'),
            ('hotspot', 'fixture1', '192.0.2.3')):
        call(NMCLI, 'connection', 'add', 'type', 'dummy', 'ifname', interface,
             'con-name', 'fixture-' + mode, 'ipv4.method', 'manual', 'ipv4.addresses',
             ip + '/24', 'ipv6.method', 'disabled', 'connection.autoconnect', 'no')
        uid = call(NMCLI, '-g', 'connection.uuid', 'connection', 'show', 'fixture-' + mode)
        path = control.method(identity, 'GetConnectionByUuid', '(s)', (uid,),
                              NM_ROOT + '/Settings', '.Settings')
        settings = control.method(identity, 'GetSettings', path=path, suffix='.Settings.Connection')
        profiles[mode] = {'uuid': uid, 'interface': interface, 'connection_type': 'dummy',
                          'settings_sha256': public_digest(settings), 'address': ip + '/24'}
    (CONFIG / 'fixture-profiles.json').write_text(json.dumps(profiles))
    call(NMCLI, '--wait', '5', 'connection', 'up', 'fixture-ethernet', 'ifname', 'fixture0')


def manager(control):
    profiles = {mode: Profile(**spec) for mode, spec in
                json.loads((CONFIG / 'fixture-profiles.json').read_text()).items()}
    guard = MaintenanceInterlock(stopped=require_runtime_stopped)
    root = STATE_ROOT / 'network'
    backend = NetworkManagerBackend(control, profiles, root / 'checkpoint.json', FixtureInstructor(), guard)
    network = json.loads((CONFIG / 'network-review/network.json').read_text())
    device = json.loads((CONFIG / 'device.json').read_text())
    return NetworkTransaction(root, network, device, backend, interlock=guard)


def stage(control):
    configure_profiles(control)
    transaction = manager(control)
    transaction.initialize('ethernet')
    guard = transaction.interlock
    with guard.runtime_admission():
        try:
            transaction.stage('fixture-session', 'wifi', 90)
        except TransactionError as error:
            assert 'runtime' in str(error)
        else:
            raise AssertionError('live runtime admitted a network change')
    state = transaction.stage('fixture-session', 'wifi', 90)
    assert transaction.backend.matches('wifi') and not transaction.backend.matches('ethernet')
    assert state['current_mode'] == 'ethernet' and state['pending']['to_mode'] == 'wifi'
    assert control.checkpoints(control.identity())
    try:
        with guard.runtime_admission():
            raise AssertionError('pending network change admitted runtime')
    except TransactionError:
        pass
    (STATE_ROOT / 'fixture-first-boot').write_text(boot_id())
    print('STUDICA_NET_STAGE=PASS confirmed=ethernet candidate=wifi hold=present', flush=True)


def runtime_stub():
    # This stands in for the admitted hardware runtime and retains its lock.
    with MaintenanceInterlock().runtime_admission():
        (Path('/run') / 'studica-fixture-runtime-started').write_text(boot_id())
        signal.pause()


def verify(control):
    transaction = manager(control)
    assert boot_id() != (STATE_ROOT / 'fixture-first-boot').read_text()
    assert call('systemctl', 'show', '-p', 'Result', '--value', 'studica-network-recovery.service') == 'success'
    for _ in range(50):
        if Path('/run/studica-fixture-runtime-started').is_file():
            break
        time.sleep(.2)
    assert Path('/run/studica-fixture-runtime-started').read_text() == boot_id()
    assert transaction.status()['current_mode'] == 'ethernet'
    assert transaction.status()['pending'] is None
    assert not transaction.interlock.pending()
    assert transaction.backend.matches('ethernet')
    assert not transaction.backend.matches('wifi')
    assert not control.checkpoints(control.identity())
    assert not Path('/opt/ros').exists()
    print('STUDICA_NET_REBOOT=PASS architecture=aarch64 confirmed=ethernet hold=cleared', flush=True)


def main():
    isolated()
    action = sys.argv[1]
    if action == 'runtime':
        runtime_stub()
        return
    control = make_control()
    if action == 'stage':
        stage(control)
    elif action == 'recover':
        transaction = manager(control)
        assert transaction.interlock.pending()
        assert not Path('/run/studica-fixture-runtime-started').exists()
        assert not control.checkpoints(control.identity())
        assert boot_id() != (STATE_ROOT / 'fixture-first-boot').read_text()
        state = transaction.recover()
        assert state['current_mode'] == 'ethernet' and state['pending'] is None
        print('STUDICA_NET_RECOVERY=PASS before-runtime', flush=True)
    elif action == 'verify':
        verify(control)
    else:
        raise ValueError('unknown fixture action')


if __name__ == '__main__':
    main()
