"""Read-only first-install review of a guarded offline factory root."""

import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import tarfile

from studica_robot_platform.configuration import compose
from studica_robot_platform.minimal_runtime import load_config
from studica_robot_platform.network_config import verify as verify_network
from studica_robot_platform.updates import (
    MAX_ARTIFACT_BYTES, MAX_MANIFEST_BYTES, SHA256, UpdateError, _safe_member, sha256_file,
    sha256_stream, validate_signed_qualification, verify_manifest,
)


def regular(path):
    if path.resolve() != path or not path.is_file():
        raise UpdateError(f'expected a regular file: {path.name}')
    return path


def read_json(path):
    document = json.loads(regular(path).read_text(encoding='utf-8'))
    if not isinstance(document, dict):
        raise UpdateError(f'expected a JSON object: {path.name}')
    return document


def check_inventory(directory):
    inventory = regular(directory / 'SHA256SUMS')
    entries = {}
    for line in inventory.read_text().splitlines():
        digest, separator, name = line.partition('  ')
        relative = PurePosixPath(name)
        if (not separator or not SHA256.fullmatch(digest) or not name
                or relative.is_absolute() or '..' in relative.parts
                or relative.as_posix() != name or name in entries):
            raise UpdateError('invalid installed file inventory')
        path = directory / name
        if (not path.resolve().is_relative_to(directory) or not path.is_file()
                or sha256_file(path) != digest):
            raise UpdateError(f'installed file checksum mismatch: {name}')
        entries[name] = digest
    if not entries:
        raise UpdateError('installed file inventory is empty')
    extras = sorted(path.relative_to(directory).as_posix() for path in directory.rglob('*')
                    if (path.is_file() or path.is_symlink()) and path != inventory
                    and path.relative_to(directory).as_posix() not in entries)
    return entries, extras


def check_archive(archive, signed, entries):
    if (regular(archive).stat().st_size != signed['artifact_bytes']
            or sha256_file(archive) != signed['artifact_sha256']):
        raise UpdateError('signed commissioning archive differs')
    prefix = signed['release_root']
    with tarfile.open(archive, 'r:gz') as package:
        members = package.getmembers()
        if len(members) > 100_000 or sum(member.size for member in members) > 4 * MAX_ARTIFACT_BYTES:
            raise UpdateError('commissioning archive expands beyond accepted limits')
        names = {str(PurePosixPath(member.name)) for member in members}
        if len(names) != len(members):
            raise UpdateError('duplicate archive member')
        for member in members:
            _safe_member(member, prefix)
        with package.extractfile(f'{prefix}/metadata/release.json') as stream:
            metadata = json.load(stream)
        if (not isinstance(metadata, dict) or metadata.get('product') != signed['product']
                or metadata.get('release_version') != signed['version']
                or metadata.get('platform') != signed['platform']
                or (metadata.get('channel'), metadata.get('activation_authorized')) not in
                (('development', False), ('production', True))
                or not package.getmember(f'{prefix}/install/setup.bash').isfile()):
            raise UpdateError('commissioning archive metadata or runtime is invalid')
        for name, digest in entries.items():
            with package.extractfile(f'{prefix}/{name}') as stream:
                if sha256_stream(stream) != digest:
                    raise UpdateError(f'staged application differs from archive: {name}')


def review(root, manifest, archive, public_key, validator, *, allow_live=False):
    """Verify inputs and report remaining authorization gates; never change the root."""
    root = Path(root).absolute()
    if (root == Path('/') and not allow_live) or root.resolve() != root or not root.is_dir():
        raise UpdateError('commissioning review requires a separate offline root')
    regular(root / 'etc/studica-factory-uncommissioned')
    receipt = read_json(root / 'etc/studica-factory-image.json')
    if (receipt.get('schema') != 'studica.factory-image/1'
            or receipt.get('activation_authorized') is not False
            or receipt.get('startup_mode') != 'status_only'
            or os.path.lexists(root / 'opt/studica/current')):
        raise UpdateError('expected a guarded uncommissioned factory root')

    config = root / 'etc/studica'
    minimal = load_config(regular(config / 'minimal.json'))
    device = read_json(config / 'device.json')
    calibration = read_json(config / 'calibration.json')
    if device != {**minimal, 'environment': 'hardware'}:
        raise UpdateError('minimal configuration differs from the persistent device')
    profile = config / 'profiles' / minimal['robot_profile']
    for name in ('robot_profile.yaml', 'robot_controllers.yaml'):
        regular(profile / name)
    _, expected = compose(config / 'profiles', device, calibration, validator)
    stored = read_json(config / 'robot-configuration.json')
    selection = read_json(config / 'model-selection.json')
    for field in ('configuration_sha256', 'profile_sha256', 'calibration_sha256'):
        if stored.get(field) != expected[field]:
            raise UpdateError(f'configuration digest mismatch: {field}')
    if (selection.get('configuration_sha256') != expected['configuration_sha256']
            or selection.get('device_id') != minimal['device_id']
            or selection.get('profile_id') != minimal['robot_profile']
            or receipt.get('device_id') != minimal['device_id']
            or receipt.get('model_id') != selection.get('model_id')):
        raise UpdateError('model selection or device identity differs')
    env = regular(config / 'minimal.env').read_text().splitlines()
    if sorted(env) != sorted([f"ROS_DOMAIN_ID={minimal['domain_id']}",
                             'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', 'ROS_LOCALHOST_ONLY=0']):
        raise UpdateError('runtime environment differs from the device configuration')
    network_root = config / 'network-review'
    network_digest = None
    if os.path.lexists(network_root):
        network = verify_network(network_root, read_json(network_root / 'network.json'), device)
        network_digest = network['network_sha256']

    manifest, archive, public_key = (Path(path).absolute() for path in (manifest, archive, public_key))
    with regular(manifest).open('rb') as stream:
        manifest_bytes = stream.read(MAX_MANIFEST_BYTES + 1)
    if len(manifest_bytes) > MAX_MANIFEST_BYTES:
        raise UpdateError('commissioning manifest is too large')
    signed = verify_manifest(json.loads(manifest_bytes), regular(public_key))
    application = root / signed['release_root']
    maintenance = root / 'opt/studica/maintenance'
    for directory in (application, maintenance):
        if directory.resolve() != directory or not directory.is_dir():
            raise UpdateError('expected independent staged application and maintenance directories')
    entries, app_extras = check_inventory(application)
    maintenance_entries, maintenance_extras = check_inventory(maintenance)
    check_archive(archive, signed, entries)

    maintenance_digest = sha256_file(maintenance / 'SHA256SUMS')
    blockers = []
    if app_extras:
        blockers.append('staged application contains unlisted files')
    if maintenance_extras:
        blockers.append('independent maintenance contains unlisted files')
    trusted = config / 'update-public.pem'
    if not trusted.is_file() or trusted.resolve() != trusted or trusted.read_bytes() != public_key.read_bytes():
        blockers.append('production signing trust is not provisioned for this key')
    qualification = signed.get('qualification')
    if qualification is None:
        blockers.append('exact-artifact physical qualification is missing')
    else:
        validate_signed_qualification(qualification, signed['artifact_sha256'])
        for key, value in (('device_id', minimal['device_id']),
                           ('tested_configuration_sha256', expected['configuration_sha256']),
                           ('tested_maintenance_inventory_sha256', maintenance_digest)):
            if qualification.get(key) != value:
                blockers.append(f'physical qualification is not bound to {key}')
        if qualification.get('native_arm64_verified') is not True:
            blockers.append('native ARM64 release verification is missing')

    return {'schema': 'studica.commissioning-review/1',
            'state': 'BLOCKED' if blockers else 'REVIEW_COMPLETE', 'activation_authorized': False,
            'device_id': minimal['device_id'], 'robot_profile': minimal['robot_profile'],
            'domain_id': minimal['domain_id'], 'version': signed['version'],
            'artifact_sha256': signed['artifact_sha256'], 'signature_verified': True,
            'manifest_sha256': hashlib.sha256(manifest_bytes).hexdigest(),
            'qualified_startup_policy_sha256': (
                qualification.get('tested_startup_policy_sha256') if qualification else None),
            'configuration_sha256': expected['configuration_sha256'],
            'network_review_sha256': network_digest,
            'maintenance_inventory_sha256': maintenance_digest,
            'application_files_verified': len(entries), 'maintenance_files_verified': len(maintenance_entries),
            'unlisted_application_files': app_extras, 'unlisted_maintenance_files': maintenance_extras,
            'blockers': blockers}
