#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify a local review release from the guarded RT image under systemd."""

import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile

from cryptography.hazmat.primitives.serialization import load_pem_public_key
from studica_robot_platform.updates import (
    UpdateError, extract_verified_release, sha256_file, verify_manifest,
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def review_release(candidate, *, image_sha256=None):
    """Check the factory receipt, manifest, and exact signed archive."""
    key = candidate / 'local-review-public.pem'
    receipt_bytes = (candidate / 'factory-candidate.json').read_bytes()
    signature = (candidate / 'factory-candidate.json.sig').read_bytes()
    load_pem_public_key(key.read_bytes()).verify(signature, receipt_bytes)
    receipt = json.loads(receipt_bytes)
    require(receipt['signing_scope'] == 'local-review-only'
            and receipt['activation_authorized'] is False, 'expected a review-only receipt')
    if 'studica_rt_headless_unit_masks' in receipt:
        require(receipt['studica_rt_headless_unit_masks'] == ['brltty.service'],
                'unexpected signed RT unit mask policy')
    if image_sha256 is not None:
        require(receipt['factory_image']['sha256'] == image_sha256, 'signed image digest differs')
    manifest = candidate / 'manifest.json'
    require(sha256_file(manifest) == receipt['signed_update_manifest_sha256'], 'manifest differs')
    signed = verify_manifest(json.loads(manifest.read_text()), key)
    name = receipt['application_archive']['file']
    require(Path(name).name == name and name.endswith('.tar.gz'), 'invalid review archive name')
    archive = candidate / 'application' / name
    require(archive.stat().st_size == signed['artifact_bytes']
            and sha256_file(archive) == signed['artifact_sha256']
            == receipt['application_archive']['sha256'], 'review archive differs')
    return {'receipt': receipt, 'signed': signed, 'key': key, 'archive': archive}


def property_value(unit, name):
    return subprocess.check_output(
        ['/usr/bin/systemctl', 'show', '--property', name, '--value', unit],
        text=True, timeout=10).strip()


def guard_boot():
    require(Path('/proc/1/comm').read_text().strip() == 'systemd', 'expected systemd PID 1')
    require(property_value('brltty.service', 'LoadState') == 'masked', 'legacy unit is unmasked')
    require(property_value('systemd-udev-settle.service', 'ActiveState') == 'inactive',
            'global device wait ran despite the mask')
    for unit in ('systemd-udevd.service', 'studica-factory-status.service', 'boot-firmware.mount'):
        require(property_value(unit, 'ActiveState') == 'active', f'{unit} is inactive')
    for unit in ('studica-minimal.service', 'studica-minimal-recovery.service',
                 'studica-network-recovery.service'):
        require(property_value(unit, 'ActiveState') == 'inactive', f'{unit} started')
    require(Path('/etc/studica-factory-uncommissioned').is_file()
            and not os.path.lexists('/opt/studica/current'), 'factory activation guard changed')


def check_activation_rejected(candidate, release):
    """Use the shipped verifier in private scratch with the original signed bundle."""
    version = release['signed']['version']
    with tempfile.TemporaryDirectory(prefix='studica-review-') as directory:
        state = Path(directory)
        slot = state / 'staged' / version
        releases = state / 'releases'
        slot.mkdir(parents=True)
        shutil.copyfile(candidate / 'manifest.json', slot / 'manifest.json')
        shutil.copyfile(release['archive'], slot / 'release.tar.gz')
        try:
            extract_verified_release(version, state, releases, release['key'])
        except UpdateError as error:
            require(str(error) == 'release metadata does not authorize production activation',
                    f'unexpected activation error: {error}')
        else:
            raise RuntimeError('production verifier accepted the review-only release')
        require(not (releases / version).exists(), 'review release was extracted for activation')


def check_ros_readiness(fixture, install):
    """Use the staged release inside the fixture service's private network."""
    command = '''unset CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
source "$1/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=/tmp/studica-rt-readiness PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -B "$2" "$1/lib/studica_vmxpi_ros2/studica_minimal_status.py"
'''
    run = subprocess.run(['/bin/bash', '-ec', command, 'ros-readiness', str(install), str(fixture)],
                         check=False, capture_output=True, text=True, timeout=120)
    require(run.returncode == 0, f'guest readiness probe failed: {run.stderr}')
    return json.loads(run.stdout)


def main():
    candidate = Path(sys.argv[1])
    guard_boot()
    release = review_release(candidate)
    signed = release['signed']
    receipt = release['receipt']
    require(platform.machine() == 'aarch64' and platform.release() == receipt['vendor_rt_kernel'],
            'wrong guest architecture or RT kernel')
    app_inventory = Path('/') / signed['release_root'] / 'SHA256SUMS'
    maintenance_inventory = Path('/opt/studica/maintenance/SHA256SUMS')
    require(sha256_file(app_inventory) == receipt['application_image_inventory_sha256']
            and sha256_file(maintenance_inventory) == receipt['maintenance_image_inventory_sha256'],
            'installed inventories differ from the signed receipt')
    if 'studica_rt_headless_unit_masks' in receipt:
        internal = Path('/etc/studica/factory-image.json')
        require(sha256_file(internal) == receipt['internal_factory_receipt_sha256'],
                'installed factory receipt differs from the signed receipt')
    check_activation_rejected(candidate, release)
    guard_boot()
    result = {'phase': 'UNCOMMISSIONED', 'activation_authorized': False,
              'artifact_sha256': signed['artifact_sha256'], 'kernel': platform.release(),
              'signed_activation': 'rejected', 'udev_settle': 'inactive'}
    fixture = candidate / 'ros_minimal_readiness.py'
    if fixture.is_file():
        result['synthetic_ros_readiness'] = check_ros_readiness(
            fixture, Path('/') / signed['release_root'] / 'install')
        guard_boot()
    print('STUDICA_RT_NORMAL_BOOT=' + json.dumps(result, sort_keys=True), flush=True)


if __name__ == '__main__':
    main()
