"""Stage the signed RT successor on a guarded spare card."""

import ctypes
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
from cryptography.hazmat.primitives.serialization import load_pem_public_key

from .commissioning_review import check_inventory, read_json, regular, review
from .commissioning_spare import (
    CURRENT, FACTORY, GUARD, STAGING_RECEIPT, _directory, _locked_root, _require_idle_state,
    startup_policy_digest,
)
from .updates import (
    MAX_MANIFEST_BYTES, SHA256, UpdateError, VERSION, _atomic_json, _sync_directory,
    extract_signed_archive, sha256_file, sync_release_tree, verify_manifest,
)


SCHEMA = 'studica.offline-spare-staging/1'
STUDICA = Path('opt/studica')
MAINTENANCE = STUDICA / 'maintenance'
RELEASES = STUDICA / 'releases'
FACTORY_RECEIPTS = {
    'internal_factory_receipt_sha256': Path('etc/studica/factory-image.json'),
    'public_factory_receipt_sha256': Path('etc/studica-factory-image.json'),
}
BOOT_ID = Path('proc/sys/kernel/random/boot_id')
OBSERVATION_UNITS = {FACTORY, 'studica-ssh-host-keys.service'}


def _small_file(path, limit):
    with regular(path).open('rb') as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise UpdateError(f'{path.name} exceeds its size limit')
    return data


def _release(directory, key):
    directory = Path(directory).resolve(strict=True)
    key = Path(key).resolve(strict=True)
    receipt_path = directory / 'factory-candidate.json'
    payload = _small_file(receipt_path, MAX_MANIFEST_BYTES)
    signature = _small_file(directory / 'factory-candidate.json.sig', 64)
    verifier = load_pem_public_key(_small_file(key, 4096))
    if not isinstance(verifier, Ed25519PublicKey):
        raise UpdateError('factory review key must be Ed25519')
    try:
        verifier.verify(signature, payload)
    except InvalidSignature as error:
        raise UpdateError('factory review receipt signature is invalid') from error
    receipt = json.loads(payload)
    if (receipt.get('schema') != 'studica.rt-factory-release-review/1'
            or receipt.get('signing_scope') != 'local-review-only'
            or receipt.get('activation_authorized') is not False):
        raise UpdateError('expected a signed RT local-review candidate')
    manifest = directory / 'manifest.json'
    envelope = _small_file(manifest, MAX_MANIFEST_BYTES)
    if hashlib.sha256(envelope).hexdigest() != receipt.get('signed_update_manifest_sha256'):
        raise UpdateError('release manifest differs from the factory receipt')
    signed = verify_manifest(json.loads(envelope), key)
    build = receipt['application_archive']
    filename = build['file']
    if (signed['version'] != receipt.get('release_version')
            or build['sha256'] != signed['artifact_sha256']
            or filename != Path(filename).name or not filename.endswith('.tar.gz')):
        raise UpdateError('release manifest and factory receipt disagree')
    archive = regular(directory / 'application' / filename)
    return receipt, signed, manifest, archive, key


def _inventory(path, digest, version):
    if not path.is_dir() or path.resolve() != path:
        raise UpdateError('expected an independent release directory')
    if (sha256_file(regular(path / 'SHA256SUMS')) != digest
            or read_json(path / 'metadata/release.json').get('release_version') != version):
        raise UpdateError(f'release identity or inventory differs: {path.name}')
    entries, extras = check_inventory(path)
    if extras:
        raise UpdateError(f'unlisted installed files: {path.name}')
    return len(entries)


def _exchange(left, right):
    """Swap two directories atomically on the same Linux filesystem."""
    rename = ctypes.CDLL(None, use_errno=True).renameat2
    rename.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint]
    rename.restype = ctypes.c_int
    at_fdcwd, rename_exchange = -100, 2
    if rename(at_fdcwd, os.fsencode(left), at_fdcwd, os.fsencode(right), rename_exchange):
        error = ctypes.get_errno()
        raise OSError(error, f'cannot exchange both maintenance copies: {os.strerror(error)}')


def _rename(source, target):
    source.rename(target)
    _sync_directory(target.parent)
    if source.parent != target.parent:
        _sync_directory(source.parent)


def _require_guarded_boot(root, boot_id, *, completed_ssh_rollback=False):
    _require_idle_state(root, completed_ssh_rollback=completed_ssh_rollback)
    regular(root / GUARD)
    if os.path.lexists(root / CURRENT):
        raise UpdateError('the guarded spare has a selected release')
    if boot_id is None:
        return
    if (root / BOOT_ID).read_text().strip() != boot_id:
        raise UpdateError('the live spare-card boot ID differs from preflight')
    units = subprocess.run(
        ['/usr/bin/systemctl', 'list-units', '--all', '--plain', '--no-legend', '--no-pager',
         '--type=service,target', 'studica-*'],
        check=True, capture_output=True, text=True, timeout=10).stdout.splitlines()
    active_factory = False
    for line in units:
        name, _, active, *_ = line.split()
        active_factory |= (name == FACTORY and active == 'active')
        if name not in OBSERVATION_UNITS and active != 'inactive':
            raise UpdateError(f'live staging requires inactive robot services: {name} is {active}')
    if not active_factory:
        raise UpdateError('the live factory status unit is not active')


def _stage_inputs(root, baseline, baseline_key, candidate, candidate_key, validator, device, *, live):
    base, old, baseline_manifest, baseline_archive, baseline_key = _release(baseline, baseline_key)
    new, signed, _, archive, _ = _release(candidate, candidate_key)
    if (new.get('base_factory_image') != base.get('factory_image')
            or signed['version'] == old['version']
            or any(base[field] != new[field] for field in
                   ('vendor_rt_kernel', 'vendor_boot_partition_sha256', 'target_hal_sha256'))):
        raise UpdateError('candidate is not a successor of this RT factory release')
    for field, path in FACTORY_RECEIPTS.items():
        if sha256_file(regular(root / path)) != base[field]:
            raise UpdateError(f'installed factory receipt differs from the signed baseline: {path}')
    baseline_review = review(root, baseline_manifest, baseline_archive, baseline_key, validator, allow_live=live)
    if (baseline_review['device_id'] != device
            or baseline_review['unlisted_application_files']
            or baseline_review['unlisted_maintenance_files']
            or sha256_file(regular(root / old['release_root'] / 'SHA256SUMS'))
            != base['application_image_inventory_sha256']
            or baseline_review['maintenance_inventory_sha256'] != base['maintenance_image_inventory_sha256']
            or read_json(root / MAINTENANCE / 'metadata/release.json').get('release_version') != old['version']):
        raise UpdateError('expected device or staged baseline inventories do not match')
    record = {
        'schema': SCHEMA, 'state': 'PREPARED', 'activation_authorized': False,
        'device_id': device, 'version': signed['version'], 'previous_version': old['version'],
        'artifact_sha256': signed['artifact_sha256'],
        'new_application_sha256': new['application_image_inventory_sha256'],
        'new_maintenance_sha256': new['maintenance_image_inventory_sha256'],
        'old_maintenance_sha256': base['maintenance_image_inventory_sha256'],
        'guard_sha256': sha256_file(regular(root / GUARD)),
        'startup_policy_sha256': startup_policy_digest(root),
        'configuration_sha256': baseline_review['configuration_sha256'],
    }
    return record, signed, archive


def stage(root, baseline, baseline_key, candidate, candidate_key, validator, *,
          expected_device_id, expected_live_boot_id=None):
    live = expected_live_boot_id is not None
    with _locked_root(root, allow_live=live) as root:
        _require_guarded_boot(root, expected_live_boot_id)
        _directory(root, RELEASES)
        _directory(root, MAINTENANCE)
        record_path = root / STAGING_RECEIPT
        transaction = record_path.parent
        earlier = None
        if os.path.lexists(transaction):
            earlier = read_json(record_path)
            if (earlier.get('schema') != SCHEMA or earlier.get('state') != 'ROLLED_BACK'
                    or earlier.get('device_id') != expected_device_id):
                raise UpdateError('existing spare staging transaction requires review or rollback')
        record, signed, archive = _stage_inputs(
            root, baseline, baseline_key, candidate, candidate_key, validator, expected_device_id, live=live)
        version = record['version']
        application = root / RELEASES / version
        if os.path.lexists(application):
            raise UpdateError('candidate application already exists')
        with tempfile.TemporaryDirectory(prefix='.spare-preparing-', dir=transaction.parent) as directory:
            work = Path(directory)
            extraction = work / 'extraction'
            extraction.mkdir(mode=0o700)
            extracted = extract_signed_archive(archive, extraction, signed)
            metadata = read_json(extracted / 'metadata/release.json')
            if (metadata.get('product') != signed['product'] or metadata.get('platform') != signed['platform']
                    or metadata.get('channel') != 'development' or metadata.get('activation_authorized') is not False
                    or not regular(extracted / 'metadata/DO_NOT_ACTIVATE').stat().st_size):
                raise UpdateError('expected an inactive development archive')
            regular(extracted / 'install/setup.bash')
            record['application_files'] = _inventory(extracted, record['new_application_sha256'], version)
            pending = work / 'transaction'
            pending.mkdir(mode=0o700)
            extracted.rename(pending / 'application')
            shutil.copytree(pending / 'application', pending / 'maintenance', symlinks=True)
            record['maintenance_files'] = _inventory(
                pending / 'maintenance', record['new_maintenance_sha256'], version)
            sync_release_tree(pending)
            _atomic_json(pending / record_path.name, record)
            _require_guarded_boot(root, expected_live_boot_id)
            if earlier is not None:
                history = Path(tempfile.mkdtemp(prefix='.spare-rolled-back-', dir=transaction.parent))
                _sync_directory(history.parent)
                _rename(transaction, history / 'transaction')
            _rename(pending, transaction)
        _rename(transaction / 'application', application)
        _exchange(transaction / 'maintenance', root / MAINTENANCE)
        _sync_directory((root / MAINTENANCE).parent)
        _sync_directory(transaction)
        _require_guarded_boot(root, expected_live_boot_id)
        record['state'] = 'STAGED'
        _atomic_json(record_path, record)
        return record


def rollback(root, *, expected_device_id, expected_live_boot_id=None):
    with _locked_root(root, allow_live=expected_live_boot_id is not None) as root:
        _require_guarded_boot(root, expected_live_boot_id)
        _directory(root, RELEASES)
        maintenance = _directory(root, MAINTENANCE)
        record_path = root / STAGING_RECEIPT
        transaction = _directory(root, STAGING_RECEIPT.parent)
        alternate = _directory(root, STAGING_RECEIPT.parent / 'maintenance')
        record = read_json(record_path)
        if (record.get('schema') != SCHEMA or record.get('state') not in ('PREPARED', 'STAGED', 'ROLLED_BACK')
                or record.get('device_id') != expected_device_id or record.get('activation_authorized') is not False
                or any(not VERSION.fullmatch(str(record.get(k, ''))) for k in ('version', 'previous_version'))
                or any(not SHA256.fullmatch(str(record.get(k, ''))) for k in
                       ('guard_sha256', 'old_maintenance_sha256', 'new_maintenance_sha256', 'new_application_sha256'))
                or record['version'] == record['previous_version']
                or sha256_file(regular(root / GUARD)) != record['guard_sha256']
                or read_json(root / FACTORY_RECEIPTS['public_factory_receipt_sha256']).get('device_id')
                != expected_device_id):
            raise UpdateError('invalid spare staging receipt or factory guard')

        published = root / RELEASES / record['version']
        saved = transaction / 'application'
        if os.path.lexists(published) == os.path.lexists(saved):
            raise UpdateError('expected exactly one candidate application directory')
        _inventory(published if os.path.lexists(published) else saved,
                   record['new_application_sha256'], record['version'])

        old = (record['old_maintenance_sha256'], record['previous_version'])
        new = (record['new_maintenance_sha256'], record['version'])
        if sha256_file(regular(maintenance / 'SHA256SUMS')) == old[0]:
            _inventory(maintenance, *old)
            _inventory(alternate, *new)
        else:
            _inventory(maintenance, *new)
            _inventory(alternate, *old)
            _exchange(alternate, maintenance)
            _sync_directory(maintenance.parent)
            _sync_directory(transaction)
        if os.path.lexists(published):
            _rename(published, saved)
        record['state'] = 'ROLLED_BACK'
        _atomic_json(record_path, record)
        return record
