"""Run one supervised stationary qualification on a guarded, staged VMXPi."""

import base64
import binascii
import json
import os
from pathlib import Path
import platform
import re
import signal
import stat
import subprocess
import time
import uuid

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat, load_pem_public_key
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

from .commissioning_review import read_json, regular, review
from .commissioning_spare import CURRENT, GUARD, STAGING_RECEIPT, STATE, _locked_root, startup_policy_digest
from .minimal_runtime import load_config
from .network_interlock import UPDATE_NAME, MaintenanceInterlock, TransactionError, require_runtime_stopped
from .spare_staging import BOOT_ID, SCHEMA as STAGING_SCHEMA, _require_guarded_boot
from .updates import MAX_MANIFEST_BYTES, SHA256, UpdateError, _atomic_json, _sync_directory, canonical_json, sha256_file


SCHEMA = 'studica.native-stationary-qualification/1'
UNIT = 'studica-native-qualification.service'
HOLD = STATE / UPDATE_NAME
SESSIONS = STATE / 'native-qualification'
REVIEW_KEY = Path('etc/studica/qualification-release-review.pem')
PERMIT_KEY = Path('etc/studica/qualification-public.pem')
PRODUCTION_KEY = Path('etc/studica/update-public.pem')
RUNTIME = Path('install/lib/studica_vmxpi_ros2/studica_minimal_runtime')
MAX_SECONDS = 300
PERMIT_WINDOW = 900
STOP_SECONDS = 5
START_SECONDS = 10


def _trusted_file(path):
    status = regular(path).stat()
    if status.st_uid != 0 or status.st_mode & 0o022:
        raise UpdateError(f'expected a root-controlled file: {path}')
    return path


def _guarded(root):
    _trusted_file(root / GUARD)
    if os.path.lexists(root / CURRENT):
        raise UpdateError('qualification requires the guarded spare with no selected release')


def _host():
    if os.geteuid() != 0 or platform.machine() != 'aarch64':
        raise UpdateError('qualification requires root on native AArch64')
    model = Path('/proc/device-tree/model').read_text().rstrip('\0')
    kernel = platform.release()
    if not model.startswith('Raspberry Pi 4 Model B') or not re.search(r'-rt\d', kernel):
        raise UpdateError('qualification requires the Raspberry Pi 4 Model B RT system')
    return {'board': model, 'kernel': kernel, 'boot_id': (Path('/') / BOOT_ID).read_text().strip()}


def _console():
    if os.isatty(0):
        if re.fullmatch(r'/dev/tty[1-9][0-9]*', os.ttyname(0)):
            return
        # sudo can allocate a PTY for a user whose logind session is on a
        # physical console. Ask logind about this process, never an env var.
        session = subprocess.run(
            ['/usr/bin/loginctl', 'show-session', 'self', '-p', 'Remote', '-p', 'TTY', '-p', 'Active'],
            check=False, capture_output=True, text=True, timeout=3)
        fields = dict(line.split('=', 1) for line in session.stdout.splitlines() if '=' in line)
        if (session.returncode == 0 and fields.get('Remote') == 'no' and fields.get('Active') == 'yes'
                and re.fullmatch(r'tty[1-9][0-9]*', fields.get('TTY', ''))):
            return
    raise UpdateError('start requires an attended local Linux console')


def _public_key(path):
    key = load_pem_public_key(_trusted_file(path).read_bytes())
    if not isinstance(key, Ed25519PublicKey):
        raise UpdateError(f'expected an Ed25519 public key: {path.name}')
    return key


def _keys(root):
    review_key, permit_key = (_public_key(root / path) for path in (REVIEW_KEY, PERMIT_KEY))
    key_ids = [key.public_bytes(Encoding.Raw, PublicFormat.Raw) for key in (review_key, permit_key)]
    production = root / PRODUCTION_KEY
    if os.path.lexists(production):
        key_ids.append(_public_key(production).public_bytes(Encoding.Raw, PublicFormat.Raw))
    if len(set(key_ids)) != len(key_ids):
        raise UpdateError('qualification, release review and production trust must use distinct keys')
    return permit_key


def _uuid(value):
    if not isinstance(value, str) or str(uuid.UUID(value)) != value:
        raise UpdateError('expected a canonical permit UUID')
    return value


def _validate_permit(permit):
    if (not isinstance(permit, dict) or permit.get('scope') != SCHEMA
            or permit.get('motor_power_isolated') is not True):
        raise UpdateError('expected a stationary qualification permit for isolated motor power')
    _uuid(permit.get('permit_id'))
    operator, reviewer = permit.get('operator'), permit.get('reviewer')
    if (any(not isinstance(name, str) or not re.fullmatch(r'[a-zA-Z0-9_.@-]{1,80}', name)
            for name in (operator, reviewer)) or operator.casefold() == reviewer.casefold()):
        raise UpdateError('the permit needs distinct identified operator and reviewer')
    digest = permit.get('isolation_evidence_sha256')
    if not isinstance(digest, str) or SHA256.fullmatch(digest) is None:
        raise UpdateError('the permit needs the physical isolation review evidence digest')
    issued, expires, duration = (permit.get(name) for name in ('issued_at', 'expires_at', 'duration_seconds'))
    if (any(type(value) is not int for value in (issued, expires, duration))
            or not 1 <= duration <= MAX_SECONDS
            or not issued < expires <= issued + PERMIT_WINDOW):
        raise UpdateError('permit window or runtime limit is invalid')


def _read_permit(path, key):
    with regular(Path(path).absolute()).open('rb') as stream:
        payload = stream.read(MAX_MANIFEST_BYTES + 1)
    if len(payload) > MAX_MANIFEST_BYTES:
        raise UpdateError('qualification permit is too large')
    envelope = json.loads(payload)
    if not isinstance(envelope, dict) or set(envelope) != {'signed', 'signature'}:
        raise UpdateError('invalid qualification permit envelope')
    permit = envelope['signed']
    try:
        key.verify(base64.b64decode(envelope['signature'], validate=True), canonical_json(permit))
    except (InvalidSignature, TypeError, ValueError, binascii.Error) as error:
        raise UpdateError('qualification permit signature is invalid') from error
    _validate_permit(permit)
    return permit


def _evidence(root, host, manifest, artifact, validator):
    _require_guarded_boot(root, host['boot_id'])
    _guarded(root)
    record = read_json(_trusted_file(root / STAGING_RECEIPT))
    candidate = review(root, manifest, artifact, root / REVIEW_KEY, validator, allow_live=True)
    app = root / 'opt/studica/releases' / candidate['version']
    application_digest = sha256_file(_trusted_file(app / 'SHA256SUMS'))
    policy = startup_policy_digest(root)
    expected = {
        'schema': STAGING_SCHEMA, 'state': 'STAGED', 'activation_authorized': False,
        'device_id': candidate['device_id'], 'version': candidate['version'],
        'artifact_sha256': candidate['artifact_sha256'], 'configuration_sha256': candidate['configuration_sha256'],
        'new_application_sha256': application_digest,
        'new_maintenance_sha256': candidate['maintenance_inventory_sha256'],
        'application_files': candidate['application_files_verified'],
        'maintenance_files': candidate['maintenance_files_verified'],
        'guard_sha256': sha256_file(_trusted_file(root / GUARD)), 'startup_policy_sha256': policy,
    }
    if (record.get('activation_authorized') is not False
            or any(record.get(field) != value for field, value in expected.items())
            or candidate['unlisted_application_files'] or candidate['unlisted_maintenance_files']):
        raise UpdateError('signed candidate and guarded staging receipt do not match')
    # The verified inventory must include the exact file systemd will execute.
    inventory_suffix = f'  {RUNTIME}'
    if not any(line.endswith(inventory_suffix) for line in (app / 'SHA256SUMS').read_text().splitlines()):
        raise UpdateError('candidate qualification entry point is missing from the signed inventory')
    runtime = _trusted_file(app / RUNTIME)
    if not runtime.stat().st_mode & 0o100:
        raise UpdateError('candidate qualification entry point is not executable')
    bound = {key: candidate[key] for key in (
        'device_id', 'version', 'manifest_sha256', 'artifact_sha256', 'configuration_sha256',
        'maintenance_inventory_sha256', 'domain_id')}
    bound.update(host, application_inventory_sha256=application_digest, startup_policy_sha256=policy,
                 guard_sha256=expected['guard_sha256'])
    return bound, runtime


def prepare(manifest, artifact, validator, *, operator, reviewer, isolation_evidence_sha256, duration_seconds):
    """Return unsigned, current-boot permit inputs for review outside the robot."""
    host = _host()
    with _locked_root(Path('/'), allow_live=True) as root:
        _keys(root)
        evidence, _ = _evidence(root, host, manifest, artifact, validator)
    issued = int(time.time())
    permit = {**evidence, 'scope': SCHEMA, 'permit_id': str(uuid.uuid4()), 'motor_power_isolated': True,
              'operator': operator, 'reviewer': reviewer, 'isolation_evidence_sha256': isolation_evidence_sha256,
              'issued_at': issued, 'expires_at': issued + PERMIT_WINDOW, 'duration_seconds': duration_seconds}
    _validate_permit(permit)
    return permit


def _receipt_path(root, permit_id, *, create=False):
    directory = root / SESSIONS
    if create:
        directory.mkdir(mode=0o700, exist_ok=True)
        _sync_directory(directory.parent)
    status = directory.lstat()
    if not stat.S_ISDIR(status.st_mode) or status.st_uid != 0 or stat.S_IMODE(status.st_mode) != 0o700:
        raise UpdateError('invalid private qualification receipt directory')
    return directory / (permit_id + '.json')


def _take_hold(root, permit_id):
    hold = root / HOLD
    temporary = (root / SESSIONS) / (permit_id + '.hold')
    _atomic_json(temporary, {'owner': SCHEMA, 'permit_id': permit_id})
    try:
        os.link(temporary, hold)
        _sync_directory(hold.parent)
    finally:
        temporary.unlink(missing_ok=True)


def _run(runtime, domain_id, duration):
    options = {
        'Restart': 'no', 'RuntimeMaxSec': duration, 'TimeoutStartSec': START_SECONDS,
        'TimeoutStopSec': STOP_SECONDS, 'KillMode': 'control-group',
        'PrivateNetwork': 'yes', 'PrivateTmp': 'yes', 'NoNewPrivileges': 'yes',
        'ProtectSystem': 'strict', 'ProtectHome': 'tmpfs', 'ProtectControlGroups': 'yes',
        'ProtectKernelTunables': 'yes', 'CapabilityBoundingSet': '~CAP_SYS_ADMIN',
        'ReadWritePaths': '/var/lib/studica/network-runtime.lock',
        'RuntimeDirectory': 'studica-native-qualification', 'UMask': '0077',
    }
    return subprocess.run(
        ['/usr/bin/systemd-run', '--wait', '--unit=' + UNIT, '--slice=system.slice', '--service-type=exec',
         *(f'--property={key}={value}' for key, value in options.items()),
         f'--setenv=STUDICA_RELEASE_ROOT={runtime.parents[3]}', f'--setenv=ROS_DOMAIN_ID={domain_id}',
         '--setenv=RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
         '--setenv=ROS_LOG_DIR=/run/studica-native-qualification',
         '/usr/bin/bash', '-c',
         'test -f /etc/studica-factory-uncommissioned && '
         'test -f /var/lib/studica/activation-in-progress && '
         'test ! -e /opt/studica/current && test ! -L /opt/studica/current && exec "$1"',
         'studica-native-qualification', str(runtime)],
        check=False, timeout=duration + START_SECONDS + STOP_SECONDS + 15).returncode


def _restore(root, permit_id, *, exit_code=None):
    _guarded(root)
    path = _receipt_path(root, permit_id)
    record = read_json(_trusted_file(path))
    permit = record.get('permit', {})
    config = load_config(_trusted_file(root / 'etc/studica/minimal.json'))
    if (record.get('schema') != SCHEMA or permit.get('permit_id') != permit_id
            or permit.get('device_id') != config['device_id']
            or sha256_file(root / GUARD) != permit.get('guard_sha256')):
        raise UpdateError('qualification receipt does not match the guarded device')
    hold = root / HOLD
    if not os.path.lexists(hold):
        if record.get('state') == 'STOPPED':
            return record
        raise UpdateError('qualification hold is absent; inspect the saved receipt before another trial')
    if read_json(_trusted_file(hold)) != {'owner': SCHEMA, 'permit_id': permit_id}:
        raise UpdateError('a foreign hold requires investigation')
    try:
        state = require_runtime_stopped(UNIT, transient=True)
    except TransactionError:
        subprocess.run(['/usr/bin/systemctl', 'stop', UNIT], check=True, timeout=15)
        state = require_runtime_stopped(UNIT, transient=True)
    if state == 'failed':
        subprocess.run(['/usr/bin/systemctl', 'reset-failed', UNIT], check=True, timeout=10)
        require_runtime_stopped(UNIT, transient=True)
    require_runtime_stopped()
    _guarded(root)
    record.update(state='STOPPED', worker_exit_code=exit_code, stopped_at=int(time.time()),
                  recovery_boot_id=(root / BOOT_ID).read_text().strip())
    _atomic_json(path, record)
    hold.unlink()
    _sync_directory(hold.parent)
    return record


def _interrupted(signum, _frame):
    raise InterruptedError(f'qualification console interrupted by signal {signum}')


def start(manifest, artifact, validator, permit_path, *, motor_power_isolated):
    """Run the time-bounded transient service and keep inhibition on uncertain recovery."""
    _console()
    host = _host()
    if motor_power_isolated is not True:
        raise UpdateError('operator confirmation of physical motor-power isolation is required')
    with _locked_root(Path('/'), allow_live=True) as root:
        permit = _read_permit(permit_path, _keys(root))
        evidence, runtime = _evidence(root, host, manifest, artifact, validator)
        if any(permit.get(key) != value for key, value in evidence.items()):
            raise UpdateError('qualification permit does not match the exact candidate and live boot')
        permit_id = permit['permit_id']
        receipt = _receipt_path(root, permit_id, create=True)
        if os.path.lexists(receipt):
            raise UpdateError('qualification permit has already been consumed')
        if not permit['issued_at'] <= time.time() <= permit['expires_at'] - (
                permit['duration_seconds'] + START_SECONDS + STOP_SECONDS):
            raise UpdateError('permit is stale or lacks enough time for the requested session')
        with MaintenanceInterlock().initialize():
            _atomic_json(receipt, {'schema': SCHEMA, 'state': 'STARTING', 'permit': permit,
                                   'activation_authorized': False, 'physical_qualification': 'unverified'})
            _take_hold(root, permit_id)
        exit_code = None
        previous = {kind: signal.signal(kind, _interrupted) for kind in (signal.SIGHUP, signal.SIGTERM)}
        try:
            exit_code = _run(runtime, evidence['domain_id'], permit['duration_seconds'])
        finally:
            try:
                result = _restore(root, permit_id, exit_code=exit_code)
            finally:
                for kind, handler in previous.items():
                    signal.signal(kind, handler)
        return result


def recover(permit_id):
    """Stop only the dedicated unit and clear only its matching durable hold."""
    if os.geteuid() != 0:
        raise UpdateError('qualification recovery requires root')
    with _locked_root(Path('/'), allow_live=True) as root:
        return _restore(root, _uuid(permit_id))
