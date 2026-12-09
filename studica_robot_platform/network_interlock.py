"""Persistent network hold and process-lifetime exclusion for the minimal runtime."""
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import stat
import subprocess
import threading

from studica_robot_platform.network_transaction import TransactionError


STATE_ROOT = Path('/var/lib/studica')
HOLD_NAME = 'network-maintenance-in-progress'
UPDATE_NAME = 'activation-in-progress'


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def require_runtime_stopped(unit='studica-minimal.service', *, transient=False):
    """Reject a live, transitioning or still-populated systemd runtime."""
    fields = ('LoadState', 'ActiveState', 'MainPID', 'ControlPID', 'ControlGroup')
    result = subprocess.run(
        ['/usr/bin/systemctl', 'show', '--no-pager',
         *(f'--property={field}' for field in fields), unit],
        check=not transient, capture_output=True, text=True, timeout=3)
    values = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    absent = transient and values.get('LoadState') == 'not-found' and values.get('ActiveState') == 'inactive'
    state = values.get('ActiveState')
    stopped = ('inactive', 'failed') if transient else ('inactive',)
    if not absent and (result.returncode != 0 or state not in stopped
                       or values.get('MainPID') != '0' or values.get('ControlPID') != '0'):
        if transient:
            raise TransactionError(f'{unit} is not stopped')
        raise TransactionError('stop the minimal runtime before network maintenance')
    group = values.get('ControlGroup', '')
    if transient and not group:
        group = f'/system.slice/{unit}'
    if group:
        path = Path(group)
        if not path.is_absolute() or '..' in path.parts or path == Path('/'):
            raise TransactionError('runtime control group cannot be verified')
        try:
            contents = (Path('/sys/fs/cgroup') / group.lstrip('/') / 'cgroup.events').read_text()
        except FileNotFoundError:
            # A removed cgroup is empty. A present v1/unknown cgroup cannot be verified.
            if (Path('/sys/fs/cgroup') / group.lstrip('/')).exists():
                raise TransactionError('runtime control group cannot be verified') from None
        else:
            if 'populated 0' not in contents.splitlines():
                raise TransactionError('runtime control group is still populated')
    return state


class MaintenanceInterlock:
    """Local runtime owner and network operations share a stable lock inode."""

    def __init__(self, root=STATE_ROOT, *, stopped=None):
        self.root = Path(root).absolute()
        self.marker = self.root / HOLD_NAME
        self._thread = threading.local()
        self._stopped = stopped

    def pending(self):
        try:
            self.marker.lstat()
        except FileNotFoundError:
            return False
        return True

    @contextmanager
    def _lock(self, kind):
        status = self.root.lstat()
        if (self.root.resolve() != self.root or not stat.S_ISDIR(status.st_mode)
                or status.st_uid != os.geteuid() or status.st_mode & 0o022):
            raise TransactionError('invalid network interlock directory')
        fd = os.open(self.root / 'network-runtime.lock',
                     os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
        try:
            status = os.fstat(fd)
            if (not stat.S_ISREG(status.st_mode) or status.st_uid != os.geteuid()
                    or stat.S_IMODE(status.st_mode) != 0o600 or status.st_nlink != 1):
                raise TransactionError('invalid runtime exclusion lock')
            try:
                fcntl.flock(fd, kind | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise TransactionError('minimal runtime or network maintenance is active') from error
            yield fd
        finally:
            os.close(fd)

    @contextmanager
    def runtime_admission(self):
        """Hold across exec and for the lifetime of the minimal runtime owner."""
        with self._lock(fcntl.LOCK_SH) as fd:
            if self.pending():
                raise TransactionError('network maintenance recovery is required')
            yield fd

    def _check_stopped(self):
        if self._stopped is not None:
            self._stopped()

    @contextmanager
    def initialize(self):
        """Serialize read-only initial commissioning without creating orphan holds."""
        with self._lock(fcntl.LOCK_EX):
            self._check_stopped()
            if self.pending():
                raise TransactionError('recover the previous network hold first')
            yield

    @contextmanager
    def maintenance(self, *, new=False):
        """Persist inhibition before allowing any NetworkManager mutation."""
        with self._lock(fcntl.LOCK_EX):
            self._check_stopped()
            update = self.root / UPDATE_NAME
            if update.exists() or update.is_symlink():
                raise TransactionError('release activation is in progress')
            if self.pending():
                if new:
                    raise TransactionError('recover the previous network hold first')
                self._validate_marker()
            else:
                self.marker.mkdir(mode=0o700)
                sync_directory(self.root)
            self._thread.held = True
            try:
                yield
            finally:
                self._thread.held = False

    def _validate_marker(self):
        status = self.marker.lstat()
        if (not stat.S_ISDIR(status.st_mode) or status.st_uid != os.geteuid()
                or stat.S_IMODE(status.st_mode) != 0o700):
            raise TransactionError('invalid durable network maintenance hold')

    def require_hold(self):
        if not getattr(self._thread, 'held', False):
            raise TransactionError('exclusive network maintenance hold required')
        self._validate_marker()
        self._check_stopped()

    def complete(self):
        """Clear only after the coordinator durably verifies a terminal outcome."""
        self.require_hold()
        self.marker.rmdir()
        sync_directory(self.root)
