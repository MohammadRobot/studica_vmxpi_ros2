"""
Exercise the real NM checkpoint API only in the wrapper's private fixture.

All three mode labels refer to synthetic dummy profiles, not real wireless
connections. The session authorizer and disarmed guard are fixture stubs.
This file must not be used as a production backend.
"""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

from studica_robot_platform.network_transaction import NetworkTransaction


ROOT = Path(__file__).resolve().parents[2]
BASE = 'org.freedesktop.NetworkManager'
OBJ = '/org/freedesktop/NetworkManager'
ADDRESSES = {'ethernet': '192.0.2.1', 'wifi': '192.0.2.2', 'hotspot': '192.0.2.3'}


def run(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True,
                          timeout=8).stdout.strip()


def assert_isolated():
    # Refuse ordinary host execution even if a dummy device exists.
    mapping = Path('/proc/self/uid_map').read_text().split()
    if (len(mapping) != 3 or mapping[0] != '0' or mapping[1] == '0' or mapping[2] != '1'
            or {p.name for p in Path('/sys/class/net').iterdir()} != {'lo', 'fixture0'}
            or os.environ.get('DBUS_SYSTEM_BUS_ADDRESS') != 'unix:path=/run/dbus/system_bus_socket'):
        raise RuntimeError('requires isolated unprivileged fixture wrapper')
    if {link['ifname'] for link in json.loads(run('ip', '-j', 'link', 'show'))} != {'lo', 'fixture0'}:
        raise RuntimeError('unexpected fixture interfaces')


class DummyBackend:

    def __init__(self):
        assert_isolated()
        self.ck = None
        self.crash_on_commit = False
        self.device = run('nmcli', '-g', 'GENERAL.DBUS-PATH', 'device', 'show', 'fixture0')
        assert re.fullmatch(OBJ + r'/Devices/\d+', self.device)

    def method(self, name, *args):
        return run('gdbus', 'call', '--system', '--dest', BASE, '--object-path', OBJ,
                   '--method', BASE + '.' + name, *args)

    def active_checkpoints(self):
        result = run('gdbus', 'call', '--system', '--dest', BASE, '--object-path', OBJ,
                     '--method', 'org.freedesktop.DBus.Properties.Get', BASE, 'Checkpoints')
        return re.findall(OBJ + r'/Checkpoint/\d+', result)

    def authorize(self, session, action, mode, transaction_id):
        # Deliberately synthetic. A genuine management channel is not tested.
        if session not in ('fixture-old', 'fixture-new'):
            raise PermissionError('fake session denied')
        if action == 'confirm' and (session != 'fixture-new' or not self.matches(mode)):
            raise PermissionError('fake ingress denied')
        return 'fixture-instructor'

    def require_disarmed(self):
        # No hardware is present, not an assertion about physical robots.
        assert_isolated()

    def matches(self, mode):
        active = run('nmcli', '-g', 'GENERAL.CONNECTION', 'device', 'show', 'fixture0')
        addresses = {entry['local'] for iface in json.loads(
            run('ip', '-j', '-4', 'address', 'show', 'dev', 'fixture0'))
                     for entry in iface.get('addr_info', [])}
        return active == 'fixture-' + mode and addresses == {ADDRESSES[mode]}

    def activate(self, mode):
        run('nmcli', '--wait', '5', 'connection', 'up', 'fixture-' + mode, 'ifname', 'fixture0')
        assert self.matches(mode)

    def start_trial(self, trial):
        assert not self.active_checkpoints()
        output = self.method('CheckpointCreate', f"['{self.device}']", str(trial['timeout_seconds']), '0')
        paths = re.findall(OBJ + r'/Checkpoint/\d+', output)
        assert len(paths) == 1
        self.ck = paths[0]
        self.activate(trial['to_mode'])

    def trial_matches(self, trial):
        return self.ck in self.active_checkpoints() and self.matches(trial['to_mode'])

    def commit_trial(self, trial):
        assert self.ck and self.trial_matches(trial)
        self.method('CheckpointDestroy', self.ck)
        assert self.ck not in self.active_checkpoints()
        self.ck = None
        if self.crash_on_commit:
            # Terminate the isolated child immediately, before journal finalization.
            os._exit(77)

    def restore(self, mode, trial):
        # This disposable daemon has one client and one synthetic managed link.
        # A real backend must identify its OWN checkpoint, never enumerate and
        # manipulate another client's work as this private fixture may do.
        checkpoints = self.active_checkpoints()
        assert len(checkpoints) <= 1
        if checkpoints:
            result = self.method('CheckpointRollback', checkpoints[0])
            assert self.device in result and 'uint32 0' in result, result
        self.ck = None
        if not self.matches(mode):
            self.activate(mode)
        assert self.matches(mode)


def wait_for(predicate, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.2)
    raise AssertionError('condition not observed within fixture deadline')


def main():
    assert_isolated()
    output = Path(sys.argv[1])
    network = json.loads((ROOT / 'contracts/network-configuration-v1/network.example.json').read_text())
    device = json.loads((ROOT / 'contracts/robot-configuration-v1/device.example.json').read_text())
    backend = DummyBackend()
    manager = NetworkTransaction(output / 'transaction-state', network, device, backend)
    manager.initialize('ethernet')

    # No calls to the coordinator during the timeout: real NM must restore
    # the old address on its own, independent of the application process.
    manager.stage('fixture-old', 'wifi', 15)
    assert backend.matches('wifi')
    wait_for(lambda: backend.matches('ethernet'), 20)
    assert not backend.active_checkpoints()
    assert manager.tick()['pending'] is None
    print('PASS daemon-owned independent timeout rollback', flush=True)

    trial = manager.stage('fixture-old', 'wifi', 30)['pending']
    try:
        manager.confirm('fixture-old', trial['id'])
    except PermissionError:
        pass
    else:
        raise AssertionError('fixture ingress rejection missing')
    assert manager.confirm('fixture-new', trial['id'])['current_mode'] == 'wifi'
    assert not backend.active_checkpoints() and backend.matches('wifi')
    print('PASS explicit confirmation commits exact checkpoint', flush=True)

    trial = manager.stage('fixture-old', 'hotspot', 30)['pending']
    assert manager.cancel('fixture-old', trial['id'])['current_mode'] == 'wifi'
    assert backend.matches('wifi')
    print('PASS explicit cancellation restores previous profile', flush=True)

    trial = manager.stage('fixture-old', 'ethernet', 30)['pending']
    child = os.fork()
    if child == 0:
        backend.crash_on_commit = True
        manager.confirm('fixture-new', trial['id'])
        os._exit(1)
    _, child_status = os.waitpid(child, 0)
    assert os.WIFEXITED(child_status) and os.WEXITSTATUS(child_status) == 77
    assert manager.status()['pending']['phase'] == 'committing'
    assert not backend.active_checkpoints() and backend.matches('ethernet')
    backend = DummyBackend()
    manager = NetworkTransaction(output / 'transaction-state', network, device, backend)
    assert manager.recover()['current_mode'] == 'wifi'
    assert backend.matches('wifi')
    print('PASS independent process exit after checkpoint destruction', flush=True)

    (output / 'result.json').write_text(json.dumps({
        'passed': True, 'scope': 'private_nm_daemon_dummy_link',
        'independent_timeout_rollback': True, 'commit': True, 'cancel': True,
        'post_commit_process_exit_recovery': True, 'actual_wifi_ap_tested': False,
        'transport_authentication_tested': False, 'motion_authorized': False,
    }, indent=2) + '\n')


if __name__ == '__main__':
    main()
