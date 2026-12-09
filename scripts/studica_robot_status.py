#!/usr/bin/env python3
"""Bounded, read-only Studica status snapshot; no ROS or management mutations."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import stat
import subprocess
import time
import uuid

SCHEMA = 'studica.robot-status/1'
VERSION = re.compile(r'[0-9A-Za-z][0-9A-Za-z.+-]{0,63}')
IDENTITY = re.compile(r'[a-z][a-z0-9_-]{0,63}')
DIGEST = re.compile(r'[0-9a-f]{64}')
COMMIT = re.compile(r'[0-9a-f]{40}')
LIMIT = 256 * 1024
UNITS = ('studica-factory-status.service', 'studica-minimal.service',
         'studica-hardware.service', 'studica-robot.target', 'studica-classroom.service',
         'studica-training-lidar.service', 'studica-training-camera.service',
         'studica-lidar.service', 'studica-camera.service', 'studica-joystick.service',
         'studica-minimal-recovery.service', 'studica-network-recovery.service',
         'studica-update-recovery.service', 'studica-update.service')


def token(value, pattern):
    return value if isinstance(value, str) and pattern.fullmatch(value) else None


def bounded_read(path):
    """Read only a bounded regular file with no symlink traversal."""
    if path.resolve() != path:
        raise ValueError('unsafe path')
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, 'rb') as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size > LIMIT:
            raise ValueError('not a bounded regular file')
        data = stream.read(LIMIT + 1)
        if len(data) > LIMIT:
            raise ValueError('file exceeds limit')
        return data


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate JSON key')
        result[key] = value
    return result


def read_object(path):
    value = json.loads(bounded_read(path), object_pairs_hook=unique_object)
    if not isinstance(value, dict):
        raise ValueError('expected object')
    return value


def presence(path, regular=False):
    try:
        info = path.lstat()
    except FileNotFoundError:
        return 'absent'
    except OSError:
        return 'unknown'
    if regular and (not stat.S_ISREG(info.st_mode) or path.resolve() != path):
        return 'invalid'
    return 'present'


def selected_version(root):
    """Interpret only direct release links, including absolute links in an offline root."""
    path = root / 'opt/studica/current'
    if path.parent.resolve() != path.parent:
        return 'invalid', None
    state = presence(path)
    if state != 'present':
        return state, None
    if not path.is_symlink() or path.parent.resolve() != path.parent:
        return 'invalid', None
    target = Path(os.readlink(path))
    if target.is_absolute():
        if target.parent != Path('/opt/studica/releases'):
            return 'invalid', None
    elif target.parent != Path('releases'):
        return 'invalid', None
    version = token(target.name, VERSION)
    directory = root / 'opt/studica/releases' / target.name
    if not version or directory.resolve() != directory or not directory.is_dir():
        return 'invalid', None
    return 'selected', version


def release_record(directory, version):
    """Metadata/inventory fingerprints, never claim archive or runtime verification."""
    if not version or directory.resolve() != directory or not directory.is_dir():
        return None
    try:
        data = read_object(directory / 'metadata/release.json')
        if data.get('product') != 'studica-robot' or data.get('release_version') != version:
            return None
        source = data.get('source')
        source = source if isinstance(source, dict) else {}
        inventory = hashlib.sha256(bounded_read(directory / 'SHA256SUMS')).hexdigest()
        return {'version': version, 'channel': data.get('channel')
                if data.get('channel') in ('development', 'production') else None,
                'source_commit': token(source.get('commit'), COMMIT),
                'inventory_sha256': inventory, 'inventory_contents_verified': False}
    except (OSError, ValueError, RuntimeError):
        return None


def service_states():
    """Only fixed systemd observations; never start an action or node."""
    states = dict.fromkeys(UNITS)
    try:
        result = subprocess.run(
            ['/usr/bin/systemctl', 'show', '--no-pager', '-p', 'Id', '-p', 'ActiveState', *UNITS],
            capture_output=True, text=True, timeout=3, check=False)
        for section in result.stdout.strip().split('\n\n'):
            fields = dict(line.split('=', 1) for line in section.splitlines() if '=' in line)
            name, state = fields.get('Id'), fields.get('ActiveState')
            if name in states and state in ('active', 'inactive', 'failed', 'activating',
                                            'deactivating', 'reloading', 'maintenance'):
                states[name] = state
    except (OSError, subprocess.SubprocessError):
        pass
    return states


def snapshot(root):
    root = Path(root).absolute()
    if root.resolve() != root or not root.is_dir():
        raise ValueError('root must be a real directory')
    live = root == Path('/')
    issues = []

    def optional(relative, issue):
        try:
            return read_object(root / relative)
        except (OSError, ValueError, RuntimeError):
            issues.append(issue)
            return {}

    public = optional('etc/studica-factory-image.json', 'public_factory_receipt_unavailable')
    private = optional('etc/studica/factory-image.json', 'private_factory_receipt_unavailable')
    config = optional('etc/studica/robot-configuration.json', 'configuration_unavailable')
    marker = presence(root / 'etc/studica-factory-uncommissioned', regular=True)
    pointer, selected = selected_version(root)
    public_valid = (public.get('schema') == 'studica.factory-image/1'
                    and public.get('startup_mode') == 'status_only'
                    and public.get('activation_authorized') is False
                    and token(public.get('device_id'), IDENTITY) is not None
                    and token(public.get('model_id'), IDENTITY) is not None)
    declared = config if (config.get('schema') == 'studica.robot-configuration/1'
                          and config.get('evidence_scope') == 'offline_configuration'
                          and config.get('environment') == 'hardware'
                          and config.get('motion_authorized') is False) else {}
    if config and not declared:
        issues.append('configuration_schema_unrecognized')
    if marker == 'present' and public_valid:
        fallback = public
    else:
        fallback = {}
    device = token(declared.get('device_id', fallback.get('device_id')), IDENTITY)
    profile = token(declared.get('profile_id', fallback.get('robot_profile')), IDENTITY)
    model = token(fallback.get('model_id'), IDENTITY)
    domain = declared.get('domain_id', fallback.get('domain_id'))
    domain = domain if type(domain) is int and 0 <= domain <= 100 else None
    config_digest = token(declared.get('configuration_sha256', fallback.get('configuration_sha256')), DIGEST)
    if declared and fallback and (device != token(fallback.get('device_id'), IDENTITY)
                                  or (fallback.get('robot_profile') is not None
                                      and profile != fallback.get('robot_profile'))
                                  or (fallback.get('domain_id') is not None and domain != fallback.get('domain_id'))
                                  or (fallback.get('configuration_sha256') is not None
                                      and config_digest != fallback.get('configuration_sha256'))):
        issues.append('identity_conflict')
        device = profile = model = domain = config_digest = None

    # Older sealed images carried the exact rebuilt version/digest in the
    # restricted receipt; the original application record may name its base.
    receipt = private if private.get('schema') == 'studica.factory-image/1' else fallback
    if fallback and receipt is private:
        for name in ('device_id', 'model_id', 'configuration_sha256', 'release_version', 'arm64_archive_sha256'):
            if name in fallback and name in private and fallback[name] != private[name]:
                issues.append('factory_receipt_conflict')
                break
    app = receipt.get('application')
    app = app if isinstance(app, dict) else {}
    factory_version = token(receipt.get('release_version', app.get('release_version')), VERSION)
    archive = token(receipt.get('arm64_archive_sha256', app.get('archive_sha256')), DIGEST)
    factory = release_record(root / 'opt/studica/releases' / (factory_version or ''),
                             factory_version) if factory_version else None
    if factory_version and factory is None:
        issues.append('factory_declared_release_not_observed')
    active = release_record(root / 'opt/studica/releases' / (selected or ''), selected) if selected else None
    maintenance_dir = root / 'opt/studica/maintenance'
    maintenance = None
    try:
        data = read_object(maintenance_dir / 'metadata/release.json')
        maintenance = release_record(maintenance_dir, token(data.get('release_version'), VERSION))
    except (OSError, ValueError, RuntimeError):
        issues.append('maintenance_metadata_unavailable')

    if maintenance is None and 'maintenance_metadata_unavailable' not in issues:
        issues.append('maintenance_metadata_unavailable')
    services = service_states() if live else dict.fromkeys(UNITS)
    runtime_conflict = any(services[name] in ('active', 'activating', 'reloading', 'deactivating')
                           for name in UNITS[1:])
    if marker == 'present' and public_valid and pointer == 'absent' and not runtime_conflict \
            and not {'identity_conflict', 'factory_receipt_conflict'}.intersection(issues):
        state = 'UNCOMMISSIONED'
    elif marker == 'absent' and pointer == 'selected' and active is not None and device is not None:
        state = 'SELECTED_RUNTIME_UNVERIFIED'
    else:
        state = 'BLOCKED'
    if marker == 'present' and runtime_conflict:
        issues.append('unexpected_runtime_service')
    if marker not in ('present', 'absent') or pointer not in ('selected', 'absent'):
        issues.append('factory_guard_or_pointer_unavailable')
    if pointer == 'selected' and active is None:
        issues.append('selected_release_metadata_unavailable')
    # A read-only observation never takes the updater's locks. Refuse to present
    # a selected release if the guard or pointer changed across the snapshot.
    if (presence(root / 'etc/studica-factory-uncommissioned', regular=True) != marker
            or selected_version(root) != (pointer, selected)):
        state = 'BLOCKED'
        selected, active = None, None
        pointer = 'unknown'
        issues.append('status_changed_during_observation')
    boot = None
    if live:
        try:
            boot = str(uuid.UUID(bounded_read(Path('/proc/sys/kernel/random/boot_id')).decode().strip()))
        except (OSError, ValueError, RuntimeError):
            issues.append('boot_identity_unavailable')

    return {'schema': SCHEMA, 'evidence_scope': 'host_observation' if live else 'offline_fixture',
            'observed_at_unix_ns': time.time_ns() if live else None, 'boot_id': boot,
            'state': state, 'identity': {'device_id': device, 'domain_id': domain,
                                         'model_id': model, 'profile_id': profile,
                                         'configuration_sha256': config_digest,
                                         'authenticated': False},
            'host': {'architecture': platform.machine() if live else None,
                     'kernel': platform.release() if live else None},
            'release': {'factory_version_declared': factory_version,
                        'factory_archive_sha256_declared': archive,
                        'factory_installed_metadata': factory,
                        'selected_version': selected, 'selected_metadata': active,
                        'maintenance_metadata': maintenance,
                        'executing_artifact_sha256': None,
                        'signature_verified': False},
            'runtime': {'factory_guard': marker, 'selection': pointer,
                        'services': services, 'ready_disarmed': None},
            'qualification': 'unqualified', 'motion_authorized': False,
            'issues': issues}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('/'),
                        help='Read a separate offline fixture root (no systemd query)')
    args = parser.parse_args()
    try:
        value = snapshot(args.root)
    except (OSError, ValueError, RuntimeError):
        parser.exit(2, 'status snapshot unavailable\n')
    print(json.dumps(value, sort_keys=True, separators=(',', ':')))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
