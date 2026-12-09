#!/usr/bin/env python3
"""Assemble a new offline development factory overlay, never activate hardware."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile

from install_inactive_release import InstallationError, install_inactive_release
from prepare_minimal_root import prepare

ROOT = Path(__file__).resolve().parents[1]
STATUS_UNIT = 'studica-factory-status.service'
RT_HEADLESS_MASK = 'brltty.service'


def assemble(output, device, calibration, model, application, application_commit,
             maintenance, maintenance_commit, source=ROOT, network=None,
             studica_rt_headless=False):
    output = Path(output).absolute()
    if output.exists() or output.is_symlink() or output.parent.resolve() != output.parent:
        raise ValueError('factory output must be a new directory in a real parent')
    # This is explicitly a development overlay. A complete bootable OS and
    # signed qualification are separate inputs, never inferred from hashes.
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        working = Path(temporary)
        staging = working / 'root'
        policy = prepare(staging, device, calibration, source, model_id=model, network_path=network)
        app_record = install_inactive_release(Path(application), application_commit, staging)
        maintenance_root = working / 'maintenance-root'
        maintenance_root.mkdir()
        maintenance_record = install_inactive_release(
            Path(maintenance), maintenance_commit, maintenance_root)
        staged_maintenance = maintenance_root / maintenance_record['release_path'].lstrip('/')
        # Independent bytes and path: never use a symlink to the application.
        shutil.copytree(staged_maintenance, staging / 'opt/studica/maintenance', symlinks=True)
        selection = json.loads((staging / 'etc/studica/model-selection.json').read_text())
        receipt = {
            'schema': 'studica.factory-image/1',
            'evidence_scope': 'offline_development_overlay',
            'activation_authorized': False,
            'startup_mode': 'status_only',
            'bootable_os_present': False,
            'model_id': selection['model_id'],
            'device_id': selection['device_id'],
            'configuration_sha256': selection['configuration_sha256'],
            'catalog_sha256': selection['catalog_sha256'],
            'offline_policy_files': policy['files'],
            'application': app_record,
            'maintenance': maintenance_record,
            'maintenance_path': '/opt/studica/maintenance',
            'cryptographic_signature_verified': False,
        }
        if 'network_review' in policy:
            receipt['network_review'] = policy['network_review']
        units = staging / 'etc/systemd/system'
        if studica_rt_headless:
            # The legacy vendor Braille startup pulls a global udev wait into sysinit.
            (units / RT_HEADLESS_MASK).symlink_to('/dev/null')
            receipt['studica_rt_headless_unit_masks'] = [RT_HEADLESS_MASK]
        receipt_path = staging / 'etc/studica/factory-image.json'
        receipt_path.write_text(json.dumps(receipt, indent=2) + '\n')
        receipt_path.chmod(0o644)
        # /etc/studica is restricted; public status is outside it and contains
        # no calibration, credentials or network secrets.
        public_dir = staging / 'usr/local/lib/studica'
        public_dir.mkdir(parents=True)
        shutil.copyfile(source / 'scripts/factory_status.py', public_dir / 'factory_status.py')
        (public_dir / 'factory_status.py').chmod(0o644)
        status_bin = staging / 'usr/local/bin'
        status_bin.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / 'scripts/studica_robot_status.py', status_bin / 'studica-robot-status')
        (status_bin / 'studica-robot-status').chmod(0o755)
        shutil.copyfile(source / 'deployment/factory' / STATUS_UNIT, units / STATUS_UNIT)
        (units / STATUS_UNIT).chmod(0o644)
        wants = units / 'multi-user.target.wants'
        wants.mkdir()
        (wants / STATUS_UNIT).symlink_to('../' + STATUS_UNIT)
        # The status unit needs access to the non-secret receipt, without
        # access to the persistent configuration directory.
        public_receipt = staging / 'etc/studica-factory-image.json'
        public_receipt.write_text(json.dumps({
            'schema': receipt['schema'], 'startup_mode': receipt['startup_mode'],
            'activation_authorized': False, 'model_id': receipt['model_id'],
            'device_id': receipt['device_id'],
            'robot_profile': selection['profile_id'],
            'domain_id': json.loads((staging / 'etc/studica/minimal.json').read_text())['domain_id'],
            'configuration_sha256': receipt['configuration_sha256'],
            'release_version': app_record['release_version'],
            'arm64_archive_sha256': app_record['archive_sha256'],
        }, indent=2) + '\n')
        public_receipt.chmod(0o644)
        marker = staging / 'etc/studica-factory-uncommissioned'
        marker.write_text('Uncommissioned development factory overlay\n')
        marker.chmod(0o644)
        shutil.copytree(staging, output, symlinks=True)
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('output', 'device', 'calibration', 'application', 'maintenance'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--network', type=Path, help='optional offline network plan')
    parser.add_argument('--studica-rt-headless', action='store_true',
                        help='mask the legacy Braille startup service on Studica RT images')
    for name in ('model', 'application-commit', 'maintenance-commit'):
        parser.add_argument('--' + name, required=True)
    args = parser.parse_args()
    try:
        receipt = assemble(**vars(args))
        print(json.dumps(receipt, indent=2))
    except (OSError, ValueError, TypeError, KeyError, InstallationError) as error:
        parser.exit(2, f'factory assembly rejected: {error}\n')


if __name__ == '__main__':
    main()
