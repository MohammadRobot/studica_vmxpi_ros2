#!/usr/bin/env python3
"""Prepare NoCloud data for the disposable Studica ARM64 network reboot test."""
import argparse
import hashlib
import json
from pathlib import Path
import re

import yaml

from prepare_factory_boot_fixture import text_entry


ROOT = Path(__file__).resolve().parents[1]
DEST = '/usr/local/lib/studica-network-fixture'
UNITS = {
    'studica-minimal.service': f'{DEST}/run runtime',
    'studica-minimal-recovery.service': '/bin/true',
    'studica-network-recovery.service': f'{DEST}/run recover',
}
LINKS = """#!/bin/sh
set -eu
test -f /etc/studica-disposable-network-fixture
test "$(uname -m)" = aarch64
test "$(ls /sys/class/net)" = lo
ip link add fixture0 type dummy
ip link add fixture1 type dummy
ip link set fixture0 up
ip link set fixture1 up
"""
NM_CONFIG = """[main]
plugins=keyfile
dns=none
rc-manager=unmanaged
auth-polkit=false
[connectivity]
enabled=false
[keyfile]
unmanaged-devices=none
[device-fixture0]
match-device=interface-name:fixture0
managed=1
[device-fixture1]
match-device=interface-name:fixture1
managed=1
"""
FIXTURE_PREFIX = '/opt/studica-network-fixture'
LIB = FIXTURE_PREFIX + '/usr/lib/aarch64-linux-gnu'
GUEST_SETUP = f"""#!/bin/sh
set -eu
exec >/dev/console 2>&1
test -f /etc/studica-disposable-network-fixture
test "$(uname -m)" = aarch64
test "$(ls /sys/class/net)" = lo
install -d -m 0750 /var/lib/studica
mkdir -p /mnt/studica-seed {FIXTURE_PREFIX}
mount -o ro /dev/disk/by-label/cidata /mnt/studica-seed
trap 'umount /mnt/studica-seed' EXIT
for deb in /mnt/studica-seed/debs/*.deb; do
    dpkg-deb -x "$deb" {FIXTURE_PREFIX}
done
install -d /etc/dbus-1/system.d
install -m 0644 {FIXTURE_PREFIX}/usr/share/dbus-1/system.d/org.freedesktop.NetworkManager.conf /etc/dbus-1/system.d/
systemctl reload dbus.service
systemctl daemon-reload
if ! systemctl start NetworkManager.service; then
    journalctl -b -u NetworkManager.service --no-pager -o cat
    exit 1
fi
{DEST}/run stage
systemctl enable NetworkManager.service studica-network-fixture-assert.service
echo STUDICA_NET_SETUP=PASS > /dev/console
"""
RUN = f"""#!/bin/sh
set -eu
export LD_LIBRARY_PATH={LIB}
export GI_TYPELIB_PATH={LIB}/girepository-1.0
export PYTHONPATH={DEST}:{FIXTURE_PREFIX}/usr/lib/python3/dist-packages
exec /usr/bin/python3 {DEST}/network_reboot.py "$@"
"""
VERIFY = f"""#!/bin/sh
set -eu
trap 'echo STUDICA_NET_REBOOT=FAIL; systemctl --no-block poweroff' EXIT
journalctl -b -u studica-network-recovery.service --no-pager -o cat | grep STUDICA_NET_RECOVERY=PASS
{DEST}/run verify
trap - EXIT
systemctl --no-block poweroff
"""


def prepare(output, source=ROOT):
    output = Path(output).absolute()
    if output.exists() or output.is_symlink() or output.parent.resolve() != output.parent:
        raise ValueError('fixture output must be a fresh directory in a real parent')
    files = [
        text_entry('/etc/studica-disposable-network-fixture', 'isolated ARM64 fixture\n'),
        text_entry('/etc/studica/minimal.env', 'ROS_DOMAIN_ID=95\n'),
        text_entry('/etc/studica/device.json',
                   (source / 'contracts/robot-configuration-v1/device.example.json').read_text()),
        text_entry('/etc/studica/network-review/network.json',
                   (source / 'contracts/network-configuration-v1/network.example.json').read_text()),
        text_entry('/etc/NetworkManager/NetworkManager.conf', NM_CONFIG),
        text_entry(f'{DEST}/links', LINKS, '0755'),
        text_entry(f'{DEST}/setup', GUEST_SETUP, '0755'),
        text_entry(f'{DEST}/run', RUN, '0755'),
        text_entry(f'{DEST}/verify', VERIFY, '0755'),
        text_entry(f'{DEST}/network_reboot.py', (source / 'test/fixtures/network_reboot.py').read_text()),
        text_entry('/etc/systemd/system/studica-network-fixture-links.service', f"""[Unit]
Description=Create disposable dummy interfaces
[Service]
Type=oneshot
ExecStart={DEST}/links
RemainAfterExit=yes
"""),
        text_entry('/etc/systemd/system/NetworkManager.service', f"""[Unit]
Description=Disposable fixture NetworkManager
Requires=studica-network-fixture-links.service dbus.service
After=studica-network-fixture-links.service dbus.service
[Service]
Type=dbus
BusName=org.freedesktop.NetworkManager
Environment=LD_LIBRARY_PATH={LIB}
ExecStart={FIXTURE_PREFIX}/usr/sbin/NetworkManager --no-daemon
[Install]
WantedBy=multi-user.target
"""),
        text_entry('/etc/systemd/system/studica-network-fixture-assert.service', f"""[Unit]
Description=Check ARM64 reboot recovery
Wants=studica-minimal.service NetworkManager.service
After=studica-minimal.service NetworkManager.service
[Service]
Type=oneshot
ExecStart={DEST}/verify
StandardOutput=journal+console
StandardError=journal+console
[Install]
WantedBy=multi-user.target
"""),
    ]
    for name in ('__init__', 'configuration', 'network_config', 'network_transaction',
                 'networkmanager_backend', 'network_interlock'):
        files.append(text_entry(f'{DEST}/studica_robot_platform/{name}.py',
                                (source / f'studica_robot_platform/{name}.py').read_text()))
    hashes = {}
    for name, command in UNITS.items():
        unit = source / 'deployment/minimal' / name
        original = unit.read_text()
        hashes[name] = hashlib.sha256(unit.read_bytes()).hexdigest()
        stub, count = re.subn(r'^ExecStart=.*$', 'ExecStart=' + command, original, flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f'expected one ExecStart in {name}')
        files.append(text_entry(f'/etc/systemd/system/{name}', stub))
    config = {
        'ssh_pwauth': False, 'disable_root': True, 'package_update': False,
        'package_upgrade': False, 'write_files': files, 'runcmd': [[f'{DEST}/setup']],
        # The unrelated cloud-image snap seeding can stall on an offline guest.
        'bootcmd': [['systemctl', 'mask', '--runtime', 'snapd.seeded.service',
                     'snapd.service', 'snapd.socket']],
        'power_state': {'mode': 'reboot', 'delay': 'now', 'timeout': 240},
    }
    output.mkdir()
    (output / 'user-data').write_text('#cloud-config\n' + yaml.safe_dump(config, sort_keys=False))
    (output / 'meta-data').write_text(
        'instance-id: studica-network-reboot-fixture\nlocal-hostname: studica-net-fixture\n')
    (output / 'network-config').write_text('version: 2\nethernets: {}\n')
    (output / 'fixture-source.json').write_text(json.dumps({'unit_sha256': hashes}, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    prepare(parser.parse_args().output)


if __name__ == '__main__':
    main()
