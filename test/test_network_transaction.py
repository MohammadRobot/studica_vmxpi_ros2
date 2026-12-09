"""Network transaction fault/authorization fixtures; no host network calls."""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import json
from pathlib import Path

import pytest

from studica_robot_platform.network_interlock import MaintenanceInterlock, UPDATE_NAME
from studica_robot_platform.network_transaction import NetworkTransaction, TransactionError


ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'contracts/network-configuration-v1/network.example.json'
DEVICE = ROOT / 'contracts/robot-configuration-v1/device.example.json'


class PowerLoss(BaseException):
    """Simulated abrupt process loss; intentionally not caught as Exception."""


class Clock:
    now = 100_000_000_000
    boot = 'boot-a'

    def advance(self, seconds):
        self.now += seconds * 1_000_000_000


class Backend:
    """Internal fake trusted boundary; no real auth, NM or hardware."""

    def __init__(self, clock):
        self.clock = clock
        self.mode = 'ethernet'
        self.checkpoint = None
        self.disarmed = True
        self.log = []
        self.failure = None
        self.sessions = {
            'alice-old': ('alice', 'instructor', 'ethernet'),
            'alice-wifi': ('alice', 'instructor', 'wifi'),
            'alice-ap': ('alice', 'instructor', 'hotspot'),
            'bob-wifi': ('bob', 'instructor', 'wifi'),
            'student': ('student', 'student', 'wifi'),
        }

    def authorize(self, session, action, mode, transaction_id):
        principal, role, ingress = self.sessions.get(session, (None, None, None))
        if role != 'instructor' or (action == 'confirm' and ingress != mode):
            raise PermissionError('fixture authorization/ingress rejected')
        return principal

    def require_disarmed(self):
        if not self.disarmed:
            raise TransactionError('maintenance hold unavailable')

    def matches(self, mode):
        return self.mode == mode

    def start_trial(self, trial):
        assert self.disarmed
        assert self.checkpoint is None
        self.log.append(('checkpoint', trial['id'], trial['timeout_seconds']))
        self.checkpoint = trial['id']
        if self.failure == 'after_checkpoint':
            raise PowerLoss()
        self.mode = trial['to_mode']
        self.log.append(('switch', self.mode))
        if self.failure == 'after_switch':
            raise PowerLoss()
        if self.failure == 'activate_error':
            raise TransactionError('activation failed')
        if self.failure == 'slow_activate':
            self.clock.advance(trial['timeout_seconds'])

    def trial_matches(self, trial):
        if self.failure == 'observation_error':
            raise OSError('checkpoint unavailable')
        return self.mode == trial['to_mode'] and self.checkpoint == trial['id']

    def commit_trial(self, trial):
        assert self.disarmed and self.checkpoint == trial['id']
        self.checkpoint = None
        self.log.append(('commit', trial['id']))
        if self.failure == 'after_commit':
            raise PowerLoss()
        if self.failure == 'commit_error':
            raise TransactionError('checkpoint commit uncertain')
        if self.failure == 'slow_commit':
            self.clock.advance(trial['timeout_seconds'])

    def restore(self, mode, trial):
        assert self.disarmed
        self.log.append(('restore', mode))
        if self.failure == 'restore_error':
            raise OSError('known-good profile unavailable')
        if self.failure == 'restore_no_effect':
            return
        self.mode = mode
        self.checkpoint = None
        if self.failure == 'after_restore':
            raise PowerLoss()


@pytest.fixture
def setup(tmp_path):
    clock = Clock()
    backend = Backend(clock)
    network = json.loads(NETWORK.read_text())
    device = json.loads(DEVICE.read_text())
    root = tmp_path / 'network-state'

    def reopen():
        return NetworkTransaction(root, network, device, backend,
                                  clock=lambda: clock.now, boot=lambda: clock.boot)

    manager = reopen()
    manager.initialize('ethernet')
    return manager, reopen, backend, clock, root


@pytest.fixture
def guarded(tmp_path):
    clock = Clock()
    backend = Backend(clock)
    backend.guard = MaintenanceInterlock(tmp_path)
    backend.require_disarmed = backend.guard.require_hold
    network = json.loads(NETWORK.read_text())
    device = json.loads(DEVICE.read_text())

    def reopen():
        return NetworkTransaction(tmp_path / 'network', network, device, backend,
                                  clock=lambda: clock.now, boot=lambda: clock.boot,
                                  interlock=backend.guard)

    manager = reopen()
    manager.initialize('ethernet')
    return manager, reopen, backend, clock


def stage(manager, mode='wifi'):
    return manager.stage('alice-old', mode, 30)['pending']['id']


def test_select_modes_preserve_durable_identity(setup):
    manager, reopen, backend, clock, root = setup
    ident = stage(manager)
    assert manager.status()['current_mode'] == 'ethernet'
    assert backend.mode == 'wifi'
    state = manager.confirm('alice-wifi', ident)
    assert state['current_mode'] == 'wifi' and state['pending'] is None
    assert state['device_id'] == 'classroom-01' and state['domain_id'] == 78
    assert [item[0] for item in backend.log] == ['checkpoint', 'switch', 'commit']
    # Simulated reboot starts on another link. Restore only the confirmed mode.
    clock.boot = 'boot-b'
    backend.mode = 'ethernet'
    assert reopen().recover()['current_mode'] == 'wifi'
    assert backend.mode == 'wifi'
    ident = manager.stage('alice-wifi', 'hotspot', 30)['pending']['id']
    assert manager.confirm('alice-ap', ident)['current_mode'] == 'hotspot'
    assert 'alice-wifi' not in (root / 'state.json').read_text()


@pytest.mark.parametrize('session', ['unknown', 'student'])
def test_unauthorized_stage_never_changes_network(setup, session):
    manager, _, backend, _, _ = setup
    with pytest.raises(PermissionError):
        manager.stage(session, 'wifi')
    assert backend.log == [] and manager.status()['pending'] is None


def test_refuse_armed_or_unverified_baseline(setup):
    manager, _, backend, _, _ = setup
    backend.disarmed = False
    with pytest.raises(TransactionError, match='maintenance'):
        stage(manager)
    backend.disarmed = True
    backend.mode = 'hotspot'
    with pytest.raises(TransactionError, match='known-good'):
        stage(manager)
    assert backend.log == []


@pytest.mark.parametrize('timeout', [0, 14, 121, True, 30.0])
def test_timeout_bounded(setup, timeout):
    manager, _, backend, _, _ = setup
    with pytest.raises(ValueError, match='timeout'):
        manager.stage('alice-old', 'wifi', timeout)
    assert not backend.log


def test_same_instructor_new_ingress_and_exact_transaction_required(setup):
    manager, _, backend, _, _ = setup
    ident = stage(manager)
    for session in ('alice-old', 'bob-wifi', 'student', 'unknown'):
        with pytest.raises(PermissionError):
            manager.confirm(session, ident)
    with pytest.raises(TransactionError, match='matching'):
        manager.confirm('alice-wifi', 'wrong')
    with pytest.raises(TransactionError, match='pending'):
        manager.stage('alice-old', 'hotspot')
    assert backend.checkpoint == ident
    assert manager.confirm('alice-wifi', ident)['current_mode'] == 'wifi'
    with pytest.raises(TransactionError):
        manager.confirm('alice-wifi', ident)  # no replay


def test_concurrent_trials_serialized(setup):
    manager, reopen, backend, _, _ = setup

    def attempt(mode):
        try:
            return reopen().stage('alice-old', mode, 30)['pending']['id']
        except TransactionError:
            return None
    with ThreadPoolExecutor(max_workers=2) as workers:
        results = list(workers.map(attempt, ['wifi', 'hotspot']))
    assert sum(result is not None for result in results) == 1
    assert len([item for item in backend.log if item[0] == 'checkpoint']) == 1
    manager.recover()


@pytest.mark.parametrize('trigger', ['timeout', 'checkpoint_timeout', 'link_loss', 'observation_error', 'reboot'])
def test_unconfirmed_change_recovers(setup, trigger):
    manager, reopen, backend, clock, _ = setup
    stage(manager)
    if trigger == 'timeout':
        clock.advance(30)
    elif trigger == 'checkpoint_timeout':
        backend.checkpoint = None
        backend.mode = 'ethernet'
    elif trigger == 'link_loss':
        backend.mode = None
    elif trigger == 'observation_error':
        backend.failure = trigger
    else:
        clock.boot = 'boot-b'
        clock.now = 1
        manager = reopen()
    assert manager.tick()['pending'] is None
    assert backend.mode == 'ethernet'
    assert manager.status()['current_mode'] == 'ethernet'


def test_confirmation_at_deadline_rejected(setup):
    manager, _, backend, clock, _ = setup
    ident = stage(manager)
    clock.advance(30)
    with pytest.raises(TransactionError, match='expired'):
        manager.confirm('alice-wifi', ident)
    assert backend.mode == 'ethernet' and manager.status()['pending'] is None


def test_cancel_authenticated_and_restores(setup):
    manager, _, backend, _, _ = setup
    ident = stage(manager)
    with pytest.raises(PermissionError):
        manager.cancel('bob-wifi', ident)
    assert manager.cancel('alice-old', ident)['pending'] is None
    assert backend.mode == 'ethernet'


@pytest.mark.parametrize('failure', ['activate_error', 'slow_activate'])
def test_failed_activation_restores(setup, failure):
    manager, _, backend, _, _ = setup
    backend.failure = failure
    with pytest.raises(TransactionError):
        stage(manager)
    assert manager.status()['pending'] is None and backend.mode == 'ethernet'


@pytest.mark.parametrize('failure', ['commit_error', 'slow_commit'])
def test_failed_commit_restores(setup, failure):
    manager, _, backend, _, _ = setup
    ident = stage(manager)
    backend.failure = failure
    with pytest.raises(TransactionError):
        manager.confirm('alice-wifi', ident)
    assert manager.status()['pending'] is None and backend.mode == 'ethernet'


@pytest.mark.parametrize('failure', ['after_checkpoint', 'after_switch', 'after_commit', 'after_restore'])
def test_process_loss_between_backend_and_journal(setup, failure):
    manager, reopen, backend, _, _ = setup
    if failure in ('after_checkpoint', 'after_switch'):
        backend.failure = failure
        with pytest.raises(PowerLoss):
            stage(manager)
    else:
        ident = stage(manager)
        backend.failure = failure
        with pytest.raises(PowerLoss):
            if failure == 'after_commit':
                manager.confirm('alice-wifi', ident)
            else:
                manager.cancel('alice-old', ident)
    assert manager.status()['current_mode'] == 'ethernet'
    assert manager.status()['pending'] is not None
    backend.failure = None
    assert reopen().recover()['pending'] is None
    assert backend.mode == 'ethernet'


@pytest.mark.parametrize('failure', ['restore_error', 'restore_no_effect'])
def test_failed_restore_retains_pending_and_blocks_new_trial(setup, failure):
    manager, reopen, backend, _, _ = setup
    ident = stage(manager)
    backend.failure = failure
    with pytest.raises((OSError, TransactionError)):
        manager.cancel('alice-old', ident)
    assert manager.status()['pending']['phase'] == 'rollback_required'
    with pytest.raises(TransactionError, match='pending'):
        stage(manager, 'hotspot')
    backend.failure = None
    assert reopen().recover()['pending'] is None
    assert backend.mode == 'ethernet'


def test_wrong_plan_or_tampered_permissions_rejected(setup):
    manager, _, backend, clock, root = setup
    network = json.loads(NETWORK.read_text())
    network['wifi']['ssid'] = 'Other'
    device = json.loads(DEVICE.read_text())
    wrong = NetworkTransaction(root, network, device, backend,
                               clock=lambda: clock.now, boot=lambda: clock.boot)
    with pytest.raises(TransactionError, match='another'):
        wrong.recover()
    state = root / 'state.json'
    state.chmod(0o644)
    with pytest.raises(TransactionError, match='private'):
        manager.recover()
    assert backend.log == []


def test_corrupt_pending_fails_without_backend_mutation(setup):
    manager, _, backend, _, root = setup
    ident = stage(manager)
    before = deepcopy(backend.log)
    data = manager.status()
    data['pending']['from_mode'] = 'hotspot'
    (root / 'state.json').write_text(json.dumps(data))
    with pytest.raises(TransactionError, match='invalid pending'):
        manager.recover()
    assert backend.log == before and backend.checkpoint == ident


def test_durable_generation_rejects_replayed_stage(setup):
    manager, reopen, _, _, _ = setup
    state = manager.stage('alice-old', 'wifi', 30, expected_generation=0)
    manager.cancel('alice-old', state['pending']['id'])
    with pytest.raises(TransactionError, match='stale'):
        reopen().stage('alice-old', 'wifi', 30, expected_generation=0)
    assert reopen().stage('alice-old', 'wifi', 30, expected_generation=1)['generation'] == 2


def test_guarded_trial_excludes_runtime_until_terminal_outcome(guarded):
    manager, _, backend, _ = guarded
    guard = backend.guard
    with guard.runtime_admission():
        with pytest.raises(TransactionError, match='runtime'):
            stage(manager)
    assert backend.log == [] and not guard.pending()
    trial = stage(manager)
    assert guard.pending()
    with pytest.raises(TransactionError, match='recovery'):
        with guard.runtime_admission():
            pytest.fail('runtime admitted during network maintenance')
    manager.confirm('alice-wifi', trial)
    assert not guard.pending()
    assert manager.status()['current_mode'] == 'wifi'
    with guard.runtime_admission():
        pass


def test_failed_boot_recovery_retains_hold_and_journal(guarded):
    manager, reopen, backend, clock = guarded
    trial = stage(manager)
    clock.boot = 'boot-b'
    backend.checkpoint = None
    backend.mode = None
    backend.failure = 'restore_error'
    with pytest.raises(OSError, match='unavailable'):
        reopen().recover()
    assert manager.status()['pending']['id'] == trial
    assert backend.guard.pending()
    with pytest.raises(TransactionError, match='recovery'):
        with backend.guard.runtime_admission():
            pytest.fail('runtime admitted after failed recovery')
    backend.failure = None
    assert reopen().recover()['current_mode'] == 'ethernet'
    assert not backend.guard.pending()


def test_update_inhibit_blocks_network_without_touching_update_state(guarded):
    manager, _, backend, _ = guarded
    marker = backend.guard.root / UPDATE_NAME
    marker.write_text('release activation')
    with pytest.raises(TransactionError, match='release activation'):
        stage(manager)
    assert marker.read_text() == 'release activation'
    assert backend.log == [] and not backend.guard.pending()


def test_recovery_clears_hold_after_terminal_journal_write(guarded, monkeypatch):
    manager, reopen, backend, _ = guarded
    trial = stage(manager)
    clear = backend.guard.complete

    def interrupted_cleanup():
        raise PowerLoss()

    monkeypatch.setattr(backend.guard, 'complete', interrupted_cleanup)
    with pytest.raises(PowerLoss):
        manager.confirm('alice-wifi', trial)
    assert manager.status()['current_mode'] == 'wifi'
    assert manager.status()['pending'] is None and backend.guard.pending()
    monkeypatch.setattr(backend.guard, 'complete', clear)
    assert reopen().recover()['current_mode'] == 'wifi'
    assert not backend.guard.pending()
