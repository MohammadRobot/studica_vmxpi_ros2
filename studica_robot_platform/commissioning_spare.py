"""Select an already qualified release in a powered-off spare-card root."""

from contextlib import contextmanager
import fcntl
import hashlib
import os
from pathlib import Path

from .commissioning_review import read_json, regular, review
from .updates import (
    UpdateError, VERSION, _atomic_json, _sync_directory,
    canonical_json, sha256_file,
)


FACTORY = 'studica-factory-status.service'
MINIMAL = 'studica-minimal.service'
BOOT_UNITS = (
    FACTORY, MINIMAL, 'studica-minimal-recovery.service',
    'studica-network-recovery.service',
)
UNITS = Path('etc/systemd/system')
WANTS = UNITS / 'multi-user.target.wants'
STATE = Path('var/lib/studica')
RECEIPT = STATE / 'offline-commissioning.json'
SSH_RECEIPT = STATE / 'ssh-commissioning.json'
STAGING_RECEIPT = Path('opt/studica/.spare-staging/receipt.json')
GUARD = Path('etc/studica-factory-uncommissioned')
SAVED_GUARD = Path('etc/studica-factory-uncommissioned.saved')
CURRENT = Path('opt/studica/current')
SCHEMA = 'studica.offline-commissioning/1'


def _directory(root, name):
    path = root / name
    if path.resolve() != path or not path.is_dir() or path.stat().st_dev != root.stat().st_dev:
        raise UpdateError(f'expected an offline directory on the root filesystem: {name}')
    return path


@contextmanager
def _locked_root(root, *, allow_live=False):
    root = Path(root).absolute()
    if (root.resolve() != root or not root.is_dir()
            or (root.samefile('/') and not (allow_live and root == Path('/')))):
        raise UpdateError('commissioning requires a separate offline root')
    for path in (UNITS, WANTS, STATE, GUARD.parent, CURRENT.parent):
        _directory(root, path)
    fd = os.open(root / STATE, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield root
    finally:
        os.close(fd)


def startup_policy_digest(root):
    """Fingerprint the installed units after checking for competing boot paths."""
    root = Path(root).absolute()
    files = {(UNITS / name).as_posix(): sha256_file(regular(root / UNITS / name))
             for name in BOOT_UNITS}
    for directory in (root / UNITS, root / 'usr/lib/systemd/system'):
        for group in directory.iterdir() if directory.is_dir() else ():
            if group.suffix == '.d' and (
                    group.name.startswith('studica-')
                    or group.name in ('service.d', 'target.d', 'multi-user.target.d',
                                      'default.target.d', 'systemd-udev-settle.service.d')):
                _directory(root, group.relative_to(root))
                for path in group.glob('*.conf'):
                    files[path.relative_to(root).as_posix()] = sha256_file(regular(path))
            if group.suffix not in ('.wants', '.requires') or not group.is_dir():
                continue
            for unit in group.glob('studica-*'):
                if unit != root / WANTS / FACTORY:
                    raise UpdateError(f'unexpected Studica boot dependency: {unit.relative_to(root)}')
    return hashlib.sha256(canonical_json(files)).hexdigest()


def _link_is(path, target, *, optional=False):
    if optional and not os.path.lexists(path):
        return
    if not path.is_symlink() or os.readlink(path) != target:
        raise UpdateError(f'unexpected commissioning link: {path.name}')


def _require_idle_state(root, *, completed_ssh_rollback=False):
    paths = (
        RECEIPT, SAVED_GUARD, STATE / 'activation-in-progress',
        STATE / 'network-maintenance-in-progress', STATE / 'updates/activation.json',
    )
    if not completed_ssh_rollback:
        paths += (SSH_RECEIPT,)
    for relative in paths:
        if os.path.lexists(root / relative):
            raise UpdateError(f'existing state must be reviewed before provisioning: {relative}')
    _link_is(root / WANTS / FACTORY, '../' + FACTORY)


def require_offline_mount(root):
    if (not root.is_mount() or root.stat().st_dev == Path('/').stat().st_dev
            or os.geteuid() != 0):
        raise UpdateError('spare-card operations require a separately mounted offline root and root permissions')


def _qualified_release(root, manifest, archive, public_key, validator, expected_device_id, *, live=False):
    policy = startup_policy_digest(root)
    evidence = review(root, manifest, archive, public_key, validator, allow_live=live)
    if evidence['state'] != 'REVIEW_COMPLETE':
        raise UpdateError('; '.join(evidence['blockers']))
    if evidence['device_id'] != expected_device_id:
        raise UpdateError('commissioning device does not match the operator selection')
    staging = root / STAGING_RECEIPT
    if os.path.lexists(staging.parent):
        record = read_json(staging)
        if (record.get('state') != 'STAGED'
                or record.get('version') != evidence['version']
                or record.get('artifact_sha256') != evidence['artifact_sha256']
                or record.get('device_id') != evidence['device_id']
                or record.get('new_maintenance_sha256') != evidence['maintenance_inventory_sha256']):
            raise UpdateError('offline staging receipt does not describe a complete installation')
    if evidence['qualified_startup_policy_sha256'] != policy:
        raise UpdateError('qualification does not cover the installed startup policy')
    return evidence, policy


def prepare(root, manifest, archive, public_key, validator, *, expected_device_id):
    """Enable the qualified boot selection; remove the factory guard last."""
    with _locked_root(root) as root:
        _require_idle_state(root)
        evidence, policy = _qualified_release(root, manifest, archive, public_key, validator, expected_device_id)
        record = {
            'schema': SCHEMA, 'state': 'PREPARING', 'device_id': expected_device_id,
            'version': evidence['version'], 'manifest_sha256': evidence['manifest_sha256'],
            'artifact_sha256': evidence['artifact_sha256'], 'startup_policy_sha256': policy,
            'guard_sha256': sha256_file(root / GUARD),
        }
        _atomic_json(root / RECEIPT, record)
        (root / CURRENT).symlink_to(f"releases/{record['version']}")
        _sync_directory(root / CURRENT.parent)
        (root / WANTS / MINIMAL).symlink_to('../' + MINIMAL)
        (root / WANTS / FACTORY).unlink()
        _sync_directory(root / WANTS)
        record['state'] = 'PENDING_FIRST_BOOT'
        _atomic_json(root / RECEIPT, record)
        os.rename(root / GUARD, root / SAVED_GUARD)
        _sync_directory(root / GUARD.parent)
        return record


def rollback(root, *, expected_device_id):
    """Reinstate factory inhibition before undoing the recorded boot selection."""
    with _locked_root(root) as root:
        record = read_json(root / RECEIPT)
        version = record.get('version', '')
        if (record.get('schema') != SCHEMA or record.get('device_id') != expected_device_id
                or record.get('state') not in ('PREPARING', 'PENDING_FIRST_BOOT', 'ROLLED_BACK')
                or not isinstance(version, str) or VERSION.fullmatch(version) is None):
            raise UpdateError('invalid offline commissioning receipt')
        guard = root / GUARD
        saved = root / SAVED_GUARD
        if os.path.lexists(guard) == os.path.lexists(saved):
            raise UpdateError('expected exactly one factory guard')
        marker = guard if os.path.lexists(guard) else saved
        if sha256_file(regular(marker)) != record.get('guard_sha256'):
            raise UpdateError('recorded factory guard changed')
        if marker == saved:
            os.rename(saved, guard)
            _sync_directory(guard.parent)
        links = (
            (root / CURRENT, f'releases/{version}'),
            (root / WANTS / MINIMAL, '../' + MINIMAL),
            (root / WANTS / FACTORY, '../' + FACTORY),
        )
        for path, target in links:
            _link_is(path, target, optional=True)
        for path, _ in links[:2]:
            path.unlink(missing_ok=True)
            _sync_directory(path.parent)
        if not os.path.lexists(root / WANTS / FACTORY):
            (root / WANTS / FACTORY).symlink_to('../' + FACTORY)
            _sync_directory(root / WANTS)
        record['state'] = 'ROLLED_BACK'
        _atomic_json(root / RECEIPT, record)
        return record
