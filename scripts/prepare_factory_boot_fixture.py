#!/usr/bin/env python3
"""Prepare NoCloud seed for a disposable, non-actuating systemd boot test."""
import argparse
import hashlib
import json
from pathlib import Path
import re

import yaml


ROOT = Path(__file__).resolve().parents[1]
UNITS = ('studica-minimal.service', 'studica-minimal-recovery.service',
         'studica-minimal-activate@.service', 'studica-network-recovery.service')
ASSERT_UNIT = """[Unit]
Description=Non-actuating Studica boot fixture assertions
Wants=studica-factory-status.service studica-minimal.service
After=studica-factory-status.service studica-minimal.service
[Service]
Type=oneshot
ExecStart=/usr/local/lib/studica-fixture/verify.sh
StandardOutput=journal+console
StandardError=journal+console
[Install]
WantedBy=multi-user.target
"""
VERIFY = """#!/bin/sh
set -eu
failed() {
    echo STUDICA_BOOT_RESULT=FAIL
    systemctl --no-block poweroff
}
trap failed EXIT
echo STUDICA_BOOT_ARCH=$(uname -m)
echo STUDICA_BOOT_SYSTEMD=$(systemctl --version | head -1)
test "$(systemctl is-active studica-factory-status.service)" = active
test "$(systemctl show -p Result --value studica-factory-status.service)" = success
journalctl -b -u studica-factory-status.service --no-pager -o cat | grep '"state": "UNCOMMISSIONED"'
systemctl start studica-minimal-activate@fixture.service
for unit in studica-minimal.service studica-minimal-recovery.service \
    studica-minimal-activate@fixture.service studica-network-recovery.service; do
    test "$(systemctl show -p ConditionResult --value "$unit")" = no
    test "$(systemctl show -p ActiveState --value "$unit")" = inactive
    echo "STUDICA_BOOT_BLOCKED=$unit"
done
test ! -e /run/studica-fixture-executed
test ! -e /opt/studica/current
test ! -e /dev/can0
test "$(ls /sys/class/net | wc -l)" -eq 1
test -d /sys/class/net/lo
echo STUDICA_BOOT_RESULT=PASS
trap - EXIT
systemctl --no-block poweroff
"""


def text_entry(path, content, mode='0644'):
    return {'path': path, 'content': content, 'owner': 'root:root', 'permissions': mode}


def prepare(output, source=ROOT):
    output = Path(output).absolute()
    if output.exists() or output.is_symlink() or output.parent.resolve() != output.parent:
        raise ValueError('fixture output must be a fresh directory in a real parent')
    entries = [
        text_entry('/usr/local/lib/studica/factory_status.py', (source / 'scripts/factory_status.py').read_text()),
        text_entry('/etc/systemd/system/studica-factory-status.service',
                   (source / 'deployment/factory/studica-factory-status.service').read_text()),
        text_entry('/etc/studica-factory-uncommissioned', 'Disposable non-actuating fixture\n'),
        text_entry('/etc/studica-factory-image.json', json.dumps({
            'schema': 'studica.factory-image/1', 'startup_mode': 'status_only',
            'activation_authorized': False, 'device_id': 'vm-fixture', 'model_id': 'stack_4wd'})),
        text_entry('/etc/studica/minimal.env', 'ROS_DOMAIN_ID=95\n'),
        text_entry('/etc/systemd/system/studica-boot-assert.service', ASSERT_UNIT),
        text_entry('/usr/local/lib/studica-fixture/verify.sh', VERIFY, '0755'),
        text_entry('/usr/local/lib/studica-fixture/never-run.sh',
                   '#!/bin/sh\ntouch /run/studica-fixture-executed\nexit 1\n', '0755'),
    ]
    hashes = {}
    for name in UNITS:
        path = source / 'deployment/minimal' / name
        original = path.read_text()
        hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        # Copy the real systemd dependency/condition policy, but never copy
        # hardware start or update execution commands into this VM.
        fixture, count = re.subn(r'^ExecStart=.*$', 'ExecStart=/usr/local/lib/studica-fixture/never-run.sh',
                                 original, flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f'expected one ExecStart in {name}')
        entries.append(text_entry('/etc/systemd/system/' + name, fixture))
    config = {
        # NoCloud is selected by the local seed; actual isolation is provided
        # by QEMU -nic none. Network configuration is a separate seed file.
        'ssh_pwauth': False, 'disable_root': True,
        'package_update': False, 'package_upgrade': False,
        'write_files': entries,
        # On provisioning boot enable only the reporter and test assertions.
        # The next cold boot tests the actual automatically started units.
        'runcmd': [
            ['systemctl', 'daemon-reload'],
            ['systemctl', 'enable', 'studica-factory-status.service', 'studica-boot-assert.service'],
            ['sh', '-c', 'echo STUDICA_FIXTURE_SETUP=PASS > /dev/console'],
        ],
        'power_state': {'mode': 'poweroff', 'delay': 'now', 'timeout': 120},
    }
    output.mkdir()
    (output / 'user-data').write_text('#cloud-config\n' + yaml.safe_dump(config, sort_keys=False))
    (output / 'meta-data').write_text('instance-id: studica-factory-boot-fixture\nlocal-hostname: studica-fixture\n')
    (output / 'network-config').write_text('version: 2\nethernets: {}\n')
    (output / 'fixture-source.json').write_text(json.dumps({
        'evidence_scope': 'non_actuating_guest_boot_fixture',
        'original_minimal_unit_sha256': hashes,
        'hardware_exec_commands_replaced': True,
        'activation_authorized': False,
    }, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    prepare(args.output)


if __name__ == '__main__':
    main()
