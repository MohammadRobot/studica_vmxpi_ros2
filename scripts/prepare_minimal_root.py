#!/usr/bin/env python3
"""Prepare policy/configuration in a new offline root; never enable or start services."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import stat
import tempfile

import yaml
from studica_robot_platform.catalog import load_catalog, select
from studica_robot_platform.configuration import compose
from studica_robot_platform.minimal_runtime import load_config
from studica_robot_platform.network_config import export as export_network


ROOT = Path(__file__).resolve().parents[1]


def prepare(output, device_path, calibration_path, source=ROOT, model_id=None, network_path=None):
    output = Path(output).absolute()
    if output.exists() or output.is_symlink():
        raise ValueError('output must be a new offline directory')
    if output.parent.resolve() != output.parent:
        raise ValueError('output parent must not contain symlinks')
    device = json.loads(Path(device_path).read_text())
    calibration = json.loads(Path(calibration_path).read_text())
    if device.get('environment') != 'hardware':
        raise ValueError('offline hardware image requires hardware configuration')
    profiles = source / 'bringup/config/profiles'
    validator = source / 'bringup/launch/profile_validation.py'
    selection = None
    if model_id is not None:
        catalog = load_catalog(source / 'catalog/ground-robots-v1.json')
        inputs, metadata, selection = select(catalog, model_id, device, calibration, profiles, validator)
    else:
        inputs, metadata = compose(profiles, device, calibration, validator)
    minimal = {key: value for key, value in device.items() if key != 'environment'}
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        staging = Path(temporary) / 'root'
        config = staging / 'etc/studica'
        config.mkdir(parents=True)
        (config / 'minimal.json').write_text(json.dumps(minimal, indent=2) + '\n')
        load_config(config / 'minimal.json')
        (config / 'minimal.env').write_text(
            f"ROS_DOMAIN_ID={device['domain_id']}\nRMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n"
            'ROS_LOCALHOST_ONLY=0\n')
        profile = config / 'profiles' / device['robot_profile']
        profile.mkdir(parents=True)
        for name, data in [('robot_profile', inputs['profile']),
                           ('robot_controllers', inputs['controllers'])]:
            (profile / (name + '.yaml')).write_text(yaml.safe_dump(data, sort_keys=True))
        for name, data in [('device', device), ('calibration', calibration),
                           ('robot-configuration', metadata)]:
            (config / (name + '.json')).write_text(json.dumps(data, indent=2) + '\n')
        if selection is not None:
            (config / 'model-selection.json').write_text(json.dumps(selection, indent=2) + '\n')
        network_review = None
        network_root = config / 'network-review'
        if network_path is not None:
            network_review = export_network(network_root, json.loads(Path(network_path).read_text()), device)
        assets = source / 'deployment/minimal'
        for name in ('studica-minimal.service', 'studica-minimal-recovery.service',
                     'studica-minimal-activate@.service', 'studica-network-recovery.service'):
            destination = staging / 'etc/systemd/system' / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(assets / name, destination)
        for name, destination in [
                ('studica-minimal.logrotate', 'etc/logrotate.d/studica-minimal'),
                ('studica-minimal.tmpfiles', 'etc/tmpfiles.d/studica-minimal.conf')]:
            target = staging / destination
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(assets / name, target)
        for name in ('var/lib/studica/updates', 'var/log/studica-minimal'):
            (staging / name).mkdir(parents=True, mode=0o750)
        staging.chmod(0o755)
        files = {}
        restricted = {staging / 'var/lib/studica/updates', staging / 'var/log/studica-minimal'}
        for path in sorted(staging.rglob('*')):
            if path.is_relative_to(network_root):
                # Preserve the more restrictive network candidate modes.
                if path.is_file():
                    files[path.relative_to(staging).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
                continue
            if path.is_dir():
                path.chmod(0o750 if path.is_relative_to(config) or path in restricted else 0o755)
            elif path.is_file():
                path.chmod(0o640 if path.is_relative_to(config) else 0o644)
                files[path.relative_to(staging).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
        report = {'schema_version': 1, 'evidence_scope': 'offline_root_preparation',
                  'activation_authorized': False, 'services_enabled': False,
                  'configuration_sha256': metadata['configuration_sha256'], 'files': files,
                  'remaining': ['verified ARM64 application and independent maintenance runtime',
                                'target root ownership, OS dependencies and signing trust',
                                'clean-image boot, recovery and physical qualification']}
        if network_review is not None:
            report['network_review'] = network_review
        (staging / 'OFFLINE_PREPARATION.json').write_text(json.dumps(report, indent=2) + '\n')
        (staging / 'OFFLINE_PREPARATION.json').chmod(0o644)
        # Exclusive destination creation preserves existing images/configuration.
        # On failure a partial tree is evidence, never an activated installation.
        shutil.copytree(staging, output)
    return report


def verify(output, device_path, calibration_path, source=ROOT, model_id=None, network_path=None):
    """Compare an offline tree against independently supplied source/config inputs."""
    output = Path(output).absolute()
    if output.resolve() != output or not output.is_dir():
        raise ValueError('verification requires a real offline directory')

    def inventory(root):
        entries = {'.': ('directory', stat.S_IMODE(root.stat().st_mode))}
        for path in sorted(root.rglob('*')):
            relative = path.relative_to(root).as_posix()
            mode = path.lstat().st_mode
            if stat.S_ISDIR(mode):
                if mode & 0o022:
                    raise ValueError(f'writable offline directory: {relative}')
                entries[relative] = ('directory', stat.S_IMODE(mode))
            elif stat.S_ISREG(mode):
                entries[relative] = ('file', stat.S_IMODE(mode),
                                     hashlib.sha256(path.read_bytes()).hexdigest())
            else:
                raise ValueError(f'symlink or special file in offline tree: {relative}')
        return entries

    # Recreate the expected tree rather than trusting a potentially modified
    # manifest. Temporary files are outside the verified directory.
    with tempfile.TemporaryDirectory() as temporary:
        expected = Path(temporary) / 'expected'
        report = prepare(expected, device_path, calibration_path, source, model_id, network_path)
        actual_files, expected_files = inventory(output), inventory(expected)
        if actual_files != expected_files:
            changed = sorted(name for name in actual_files.keys() | expected_files.keys()
                             if actual_files.get(name) != expected_files.get(name))
            raise ValueError('offline tree differs from expected: ' + ', '.join(changed))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--verify', action='store_true', help='read-only comparison of an existing tree')
    parser.add_argument('--model', help='optional reviewed catalog selection')
    parser.add_argument('--network', type=Path, help='optional offline network plan')
    parser.add_argument('--device', type=Path, required=True)
    parser.add_argument('--calibration', type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.verify:
            verify(args.output, args.device, args.calibration, model_id=args.model, network_path=args.network)
            print('Offline policy matches reviewed inputs; activation remains unauthorized')
        else:
            prepare(args.output, args.device, args.calibration, model_id=args.model, network_path=args.network)
            print('Offline policy prepared; no releases installed or services enabled')
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.exit(2, f'offline preparation rejected: {error}\n')


if __name__ == '__main__':
    main()
