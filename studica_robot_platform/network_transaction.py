"""Development-only network transaction coordinator.

A trusted, separately qualified backend must enforce the maintenance/disarmed
hold, transport authentication, the candidate ingress proof and scoped NM
checkpoint operations. This module provides none of those live capabilities.
No network or ROS operations are performed by this module itself.
"""
from contextlib import contextmanager, nullcontext
import fcntl
import json
import os
from pathlib import Path
import re
import stat
import tempfile
import time
import uuid

from studica_robot_platform.configuration import exact
from studica_robot_platform.network_config import MODES, render


SCHEMA = 'studica.network-state/1'
PHASES = ('preparing', 'awaiting_confirmation', 'committing', 'rollback_required')
MIN_TIMEOUT = 15
MAX_TIMEOUT = 120


class TransactionError(RuntimeError):
    """A rejected transition or an uncertain network state."""


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def private_regular(path):
    mode = path.lstat().st_mode
    if not stat.S_ISREG(mode) or stat.S_IMODE(mode) != 0o600:
        raise TransactionError('invalid private state file')


class NetworkTransaction:
    """Serialize one reviewed network-mode trial per private state directory.

    Backend contract (all calls bounded and failures raised):
      authorize(session, action, mode, transaction_id) -> instructor principal
        Authentication and authorization are transport-side, never client claims.
        Confirm additionally proves new ingress via the exact trial connection.
      require_disarmed() -> None
        Acquire/assert an exclusive maintenance hold; not just a ROS state sample.
      matches(mode) -> bool
        Observe the exact approved profile/interface and usable local address.
      start_trial(transaction) -> None
        Arm a nonzero scoped checkpoint before switching; keep boot preference
        unchanged and verify all changed devices are covered.
      trial_matches(transaction) -> bool
        Observe target connection and the still-live owned checkpoint.
      commit_trial(transaction) -> None
        Commit only that checkpoint, retaining the maintenance hold.
      restore(mode, transaction) -> None
        Idempotently restore the exact old (or durable boot-selected) profile,
        even after checkpoint disappearance or a partial commit; verify effects.

    The runtime composition supplies the D-Bus backend and persistent interlock.
    Recovery never arms motion.
    """

    def __init__(self, root, network, device, backend, *, clock=time.monotonic_ns,
                 boot=boot_id, interlock=None):
        _, receipt = render(network, device)
        self.root = Path(root).absolute()
        self.binding = {key: receipt[key] for key in
                        ('device_id', 'domain_id', 'network_sha256', 'device_sha256')}
        if hasattr(backend, 'binding') and backend.binding != self.binding:
            raise TransactionError('backend profile review does not match device/network')
        if interlock is not None and getattr(backend, 'guard', None) is not interlock:
            raise TransactionError('backend and coordinator must share one interlock')
        self.interlock = interlock
        self.backend = backend
        self.clock = clock
        self.boot = boot

    def initialize(self, mode):
        """Initialize only from separately verified known-good connectivity."""
        if mode not in MODES:
            raise ValueError('invalid known-good mode')
        if self.root.parent.resolve() != self.root.parent:
            raise ValueError('state parent must be real')
        if self.root.exists() or self.root.is_symlink():
            raise ValueError('state directory must be new')
        with (self.interlock.initialize() if self.interlock else nullcontext()):
            if self.interlock is None:
                self.backend.require_disarmed()
            if self.backend.matches(mode) is not True:
                raise TransactionError('known-good connection not observed')
            self.root.mkdir(mode=0o700)
            self._write({'schema': SCHEMA, **self.binding, 'current_mode': mode,
                         'generation': 0, 'pending': None})
            # The state directory itself must survive reboot before the first trial.
            parent_fd = os.open(self.root.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(parent_fd)
            finally:
                os.close(parent_fd)
        return self.status()

    @contextmanager
    def _locked(self):
        if (self.root.resolve() != self.root or not self.root.is_dir()
                or stat.S_IMODE(self.root.stat().st_mode) != 0o700):
            raise TransactionError('invalid private state directory')
        fd = os.open(self.root / 'lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            mode = os.fstat(fd).st_mode
            if not stat.S_ISREG(mode) or stat.S_IMODE(mode) != 0o600:
                raise TransactionError('invalid transaction lock')
            fcntl.flock(fd, fcntl.LOCK_EX)
            yield
        finally:
            os.close(fd)

    def _write(self, state):
        # Atomic replacement and fsync: no separate current/pending files or
        # window between updating a mode pointer and clearing the journal.
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=self.root, prefix='.state-',
                                             delete=False) as stream:
                temporary = Path(stream.name)
                os.fchmod(stream.fileno(), 0o600)
                stream.write((json.dumps(state, sort_keys=True) + '\n').encode())
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.root / 'state.json')
            temporary = None
            fd = os.open(self.root, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)

    def _read(self):
        path = self.root / 'state.json'
        private_regular(path)
        state = json.loads(path.read_text())
        exact(state, ['schema', *self.binding, 'current_mode', 'generation', 'pending'], 'network state')
        if (state['schema'] != SCHEMA or type(state['domain_id']) is not int
                or any(state[k] != v for k, v in self.binding.items())):
            raise TransactionError('state belongs to another reviewed device/network')
        if type(state['generation']) is not int or state['generation'] < 0:
            raise TransactionError('invalid state generation')
        if state['current_mode'] not in MODES:
            raise TransactionError('unknown durable mode')
        pending = state['pending']
        if pending is not None:
            exact(pending, ['id', 'from_mode', 'to_mode', 'principal', 'boot_id',
                            'deadline_ns', 'timeout_seconds', 'phase'], 'network trial')
            if (pending['from_mode'] != state['current_mode']
                    or pending['to_mode'] not in MODES
                    or pending['to_mode'] == pending['from_mode']
                    or pending['phase'] not in PHASES
                    or not isinstance(pending['id'], str)
                    or not re.fullmatch(r'[0-9a-f]{32}', pending['id'])
                    or not self._principal(pending['principal'])
                    or not isinstance(pending['boot_id'], str) or not pending['boot_id']
                    or type(pending['deadline_ns']) is not int or pending['deadline_ns'] <= 0
                    or type(pending['timeout_seconds']) is not int
                    or not MIN_TIMEOUT <= pending['timeout_seconds'] <= MAX_TIMEOUT):
                raise TransactionError('invalid pending transaction')
        return state

    @staticmethod
    def _principal(value):
        return isinstance(value, str) and bool(re.fullmatch(r'[A-Za-z0-9_.:@-]{1,128}', value))

    def _authorize(self, session, action, mode=None, transaction_id=None):
        principal = self.backend.authorize(session, action, mode, transaction_id)
        if not self._principal(principal):
            raise PermissionError('instructor authorization required')
        return principal

    def _expired(self, trial):
        return trial['boot_id'] != self.boot() or self.clock() >= trial['deadline_ns']

    def status(self):
        """Local-only durable metadata; does not prove current connectivity."""
        with self._locked():
            return self._read()

    def _maintenance(self, *, new=False):
        return self.interlock.maintenance(new=new) if self.interlock else nullcontext()

    def _complete_maintenance(self):
        if self.interlock is not None:
            self.interlock.complete()

    def _rollback(self, state):
        trial = state['pending']
        if trial is not None:
            trial['phase'] = 'rollback_required'
            self._write(state)
        # Never clear evidence if restore fails or cannot be observed.
        self.backend.require_disarmed()
        self.backend.restore(state['current_mode'], trial)
        if self.backend.matches(state['current_mode']) is not True:
            raise TransactionError('known-good connection not restored')
        state['pending'] = None
        self._write(state)
        self._complete_maintenance()
        return state

    def stage(self, session, mode, timeout_seconds=60, *, expected_generation=None):
        if mode not in MODES:
            raise ValueError('invalid requested mode')
        if type(timeout_seconds) is not int or not MIN_TIMEOUT <= timeout_seconds <= MAX_TIMEOUT:
            raise ValueError('trial timeout must be 15..120 seconds')
        with self._locked():
            state = self._read()
            principal = self._authorize(session, 'stage', mode)
            if (expected_generation is not None and
                    (type(expected_generation) is not int or expected_generation != state['generation'])):
                raise TransactionError('stale network state generation')
            if state['pending'] is not None:
                raise TransactionError('a pending trial must be resolved first')
            if mode == state['current_mode']:
                raise TransactionError('requested mode is already selected')
            with self._maintenance(new=True):
                self.backend.require_disarmed()
                if self.backend.matches(state['current_mode']) is not True:
                    raise TransactionError('known-good connection does not match')
                trial = {'id': uuid.uuid4().hex, 'from_mode': state['current_mode'],
                         'to_mode': mode, 'principal': principal, 'boot_id': self.boot(),
                         'deadline_ns': self.clock() + timeout_seconds * 1_000_000_000,
                         'timeout_seconds': timeout_seconds, 'phase': 'preparing'}
                state['pending'] = trial
                state['generation'] += 1
                self._write(state)  # intent precedes any backend network mutation
                try:
                    self.backend.start_trial(dict(trial))
                    if self.backend.trial_matches(dict(trial)) is not True or self._expired(trial):
                        raise TransactionError('trial connection not verified within deadline')
                    trial['phase'] = 'awaiting_confirmation'
                    self._write(state)
                except Exception:
                    self._rollback(state)
                    raise
                return state

    def confirm(self, session, trial_id):
        with self._locked():
            state = self._read()
            trial = state['pending']
            if trial is None or trial['id'] != trial_id or trial['phase'] != 'awaiting_confirmation':
                raise TransactionError('no matching confirmable transaction')
            principal = self._authorize(session, 'confirm', trial['to_mode'], trial_id)
            if principal != trial['principal']:
                raise PermissionError('confirmation must be from the initiating instructor')
            with self._maintenance():
                if self._expired(trial):
                    self._rollback(state)
                    raise TransactionError('trial expired')
                self.backend.require_disarmed()
                try:
                    valid = self.backend.trial_matches(dict(trial)) is True and not self._expired(trial)
                except Exception:
                    self._rollback(state)
                    raise
                if not valid:
                    self._rollback(state)
                    raise TransactionError('trial checkpoint or connection lost')
                trial['phase'] = 'committing'
                self._write(state)
                try:
                    self.backend.commit_trial(dict(trial))
                    if self.backend.matches(trial['to_mode']) is not True or self._expired(trial):
                        raise TransactionError('commit not verified within deadline')
                except Exception:
                    self._rollback(state)
                    raise
                # The old durable selection remains authoritative until this single
                # atomic record is published. A crash before it requires rollback,
                # including if the backend already destroyed its checkpoint.
                state['current_mode'] = trial['to_mode']
                state['pending'] = None
                self._write(state)
                self._complete_maintenance()
                return state

    def cancel(self, session, trial_id):
        with self._locked():
            state = self._read()
            trial = state['pending']
            if trial is None or trial['id'] != trial_id:
                raise TransactionError('no matching transaction')
            principal = self._authorize(session, 'cancel', trial['to_mode'], trial_id)
            if principal != trial['principal']:
                raise PermissionError('cancellation must be from the initiating instructor')
            with self._maintenance():
                return self._rollback(state)

    def tick(self):
        """Internal timer: resolve expiration or lost trial; no session required."""
        with self._locked():
            state = self._read()
            trial = state['pending']
            if trial is None:
                return state
            with self._maintenance():
                if trial['phase'] != 'awaiting_confirmation' or self._expired(trial):
                    return self._rollback(state)
                try:
                    valid = self.backend.trial_matches(dict(trial)) is True
                except Exception:
                    return self._rollback(state)
                if not valid or self._expired(trial):
                    return self._rollback(state)
                return state

    def recover(self):
        """Internal startup: abandon all unfinished trials, restore durable mode."""
        with self._locked():
            state = self._read()
            with self._maintenance():
                if (state['pending'] is not None
                        or self.backend.matches(state['current_mode']) is not True):
                    return self._rollback(state)
                # A crash can leave a hold after the terminal journal write.
                self._complete_maintenance()
                return state
