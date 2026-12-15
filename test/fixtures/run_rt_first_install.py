#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Prepare and boot disposable QCOW2 overlays of a sealed RT factory image."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import re
import shutil
import signal
import subprocess

import pexpect

from studica_robot_platform.commissioning_trial import VERSION, input_paths
from first_install_bundle import create_bundle
from studica_robot_platform.updates import sha256_file
from verify_rt_review_boot import review_release


UNIT = """[Unit]
Description=Studica first-install boot fixture (synthetic state only)
After=local-fs.target studica-factory-status.service
Requires=studica-factory-status.service
Before=multi-user.target
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.first-install-fixture

[Service]
Type=oneshot
Environment=PYTHONPATH=/usr/local/lib/studica-first-install-fixture
PassEnvironment=STUDICA_FIRST_INSTALL_FAULT
ExecStartPre=/usr/bin/test ! -e /opt/studica/current
ExecStartPre=/usr/bin/test ! -L /opt/studica/current
ExecStart=/usr/bin/python3 -B \
    /usr/local/lib/studica-first-install-fixture/first_install.py boot --root /
RemainAfterExit=yes
TimeoutStartSec=180
NoNewPrivileges=yes
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ReadWritePaths=/var/lib/studica/first-install-fixture
StandardOutput=journal+console
StandardError=journal+console

[Install]
WantedBy=multi-user.target
"""

REVIEW_UNIT = """[Unit]
Description=Verify the signed RT review artifact on a normal factory boot
Requires=studica-factory-status.service
After=studica-factory-status.service
Before=multi-user.target
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=!studica.first-install-fixture

[Service]
Type=oneshot
WorkingDirectory=/
Environment=PYTHONPATH=/opt/studica/maintenance/install/local/lib/python3.10/dist-packages
ExecStart=/usr/bin/python3 -B -s /var/lib/studica/rt-review/verify_rt_review_boot.py /var/lib/studica/rt-review
TimeoutStartSec=180
NoNewPrivileges=yes
PrivateDevices=yes
PrivateNetwork=yes
PrivateTmp=yes
ProtectSystem=strict
StandardOutput=journal+console
StandardError=journal+console

[Install]
WantedBy=multi-user.target
"""

OBSERVER_UNIT = """[Unit]
Description=Observe completion of the disposable RT systemd boot
After=multi-user.target

[Service]
Type=oneshot
ExecStart=/bin/sh -ec '/usr/bin/systemctl is-active --quiet multi-user.target; echo STUDICA_RT_MULTI_USER=ACTIVE'
TimeoutStartSec=15
StandardOutput=journal+console
StandardError=journal+console
"""

OBSERVER_TIMER = """[Unit]
Description=Schedule the disposable RT boot observer

[Timer]
OnBootSec=1s

[Install]
WantedBy=timers.target
"""

PROVISION = """#!/bin/bash
set -euo pipefail
test "$(uname -m)" = aarch64
test "$(cat /proc/1/comm)" = bash
test "$(ls /sys/class/net)" = lo
test -f /etc/studica-factory-uncommissioned
test ! -e /opt/studica/current
test ! -L /opt/studica/current
if test -f /mnt/first-install-seed/require-baked-rt-mask; then
    test "$(readlink /etc/systemd/system/brltty.service)" = /dev/null
else
    # Earlier RT baselines need the headless policy applied to the test copy.
    systemctl --root=/ mask brltty.service
fi
for unit in studica-minimal.service studica-minimal-recovery.service \
    studica-minimal-activate@.service studica-network-recovery.service \
    studica-classroom.service studica-hardware.service studica-robot.target \
    studica-training-lidar.service studica-training-camera.service; do
    ln -sfn /dev/null "/etc/systemd/system/$unit"
done
install -d -m 0700 /etc/studica/first-install-fixture /var/lib/studica/first-install-fixture
cp -r /mnt/first-install-seed/trust/. /etc/studica/first-install-fixture/
cp -r /mnt/first-install-seed/staged /var/lib/studica/first-install-fixture/
cp -r /mnt/first-install-seed/code /usr/local/lib/studica-first-install-fixture
export PYTHONPATH=/usr/local/lib/studica-first-install-fixture
/usr/bin/python3 -B "$PYTHONPATH/first_install.py" prepare --root /
install -m 0644 /mnt/first-install-seed/studica-first-install-fixture.service /etc/systemd/system/
ln -s ../studica-first-install-fixture.service \
    /etc/systemd/system/multi-user.target.wants/studica-first-install-fixture.service
install -m 0644 /mnt/first-install-seed/studica-rt-boot-observer.{service,timer} /etc/systemd/system/
install -d /etc/systemd/system/timers.target.wants
ln -s ../studica-rt-boot-observer.timer \
    /etc/systemd/system/timers.target.wants/studica-rt-boot-observer.timer
if test -d /mnt/first-install-seed/rt-review; then
    cp -r /mnt/first-install-seed/rt-review /var/lib/studica/
    install -m 0644 /mnt/first-install-seed/studica-rt-review.service /etc/systemd/system/
    ln -s ../studica-rt-review.service \
        /etc/systemd/system/multi-user.target.wants/studica-rt-review.service
fi
sync
echo STUDICA_FIRST_INSTALL_PROVISIONED
"""


def run(*arguments, **options):
    return subprocess.run([str(value) for value in arguments], check=True, **options)


def seed_image(args, directory):
    probe_root = directory / 'read-only-inputs'
    seed = directory / 'seed'
    seed.mkdir()
    partitions = json.loads(run('sfdisk', '--json', args.image, capture_output=True).stdout)
    table = partitions['partitiontable']
    offset = table['partitions'][1]['start'] * table['sectorsize']
    partition = f'{args.image}?offset={offset}'
    profile = 'studica_stack_4wd'
    probe = run(
        'debugfs', '-R', f'stat /etc/studica/profiles/{profile}', partition, capture_output=True
    )
    if b'Type: directory' not in probe.stdout:
        profile = 'stack_4wd'
    for path in input_paths(profile):
        target = probe_root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        # debugfs opens its device read-only by default.
        run('debugfs', '-R', f'dump /{path} {target}', partition,
            capture_output=True)
        if not target.is_file():
            raise RuntimeError(f'could not read factory input {path}')
    create_bundle(probe_root, seed / 'staged' / VERSION, seed / 'trust')
    code = seed / 'code'
    platform = code / 'studica_robot_platform'
    platform.mkdir(parents=True)
    (platform / '__init__.py').touch()
    source = Path(__file__).resolve().parents[2]
    for name in ('updates.py', 'commissioning_trial.py', 'profile_names.py'):
        shutil.copyfile(source / 'studica_robot_platform' / name, platform / name)
    shutil.copyfile(Path(__file__).with_name('first_install.py'), code / 'first_install.py')
    (seed / 'studica-first-install-fixture.service').write_text(UNIT)
    (seed / 'studica-rt-boot-observer.service').write_text(OBSERVER_UNIT)
    (seed / 'studica-rt-boot-observer.timer').write_text(OBSERVER_TIMER)
    (seed / 'provision.sh').write_text(PROVISION)
    seed_size = 16 * 1024 * 1024
    if args.signed_candidate:
        release = review_release(args.signed_candidate, image_sha256=args.image_sha256)
        if 'studica_rt_headless_unit_masks' in release['receipt']:
            mask = run('debugfs', '-R', 'stat /etc/systemd/system/brltty.service',
                       f'{args.image}?offset={offset}', capture_output=True, text=True)
            if 'Fast link dest: "/dev/null"' not in mask.stdout:
                raise RuntimeError('the signed image is missing its baked RT mask')
            (seed / 'require-baked-rt-mask').touch()
        review = seed / 'rt-review'
        artifacts = review / 'application'
        artifacts.mkdir(parents=True)
        bundle = release['archive']
        shutil.copyfile(bundle, artifacts / bundle.name)
        for name in ('manifest.json', 'local-review-public.pem', 'factory-candidate.json',
                     'factory-candidate.json.sig'):
            shutil.copyfile(args.signed_candidate / name, review / name)
        shutil.copyfile(Path(__file__).with_name('verify_rt_review_boot.py'),
                        review / 'verify_rt_review_boot.py')
        if args.ros_readiness:
            shutil.copyfile(Path(__file__).with_name('ros_minimal_readiness.py'),
                            review / 'ros_minimal_readiness.py')
        (seed / 'studica-rt-review.service').write_text(REVIEW_UNIT)
        seed_size += bundle.stat().st_size + 16 * 1024 * 1024
    disk = directory / 'seed.ext4'
    with disk.open('xb') as stream:
        stream.truncate(seed_size)
    run('mkfs.ext4', '-q', '-F', '-L', 'first_install', '-d', seed, disk)
    return disk


def child_vm(args, arguments, log):
    child = pexpect.spawn(str(args.qemu), [str(value) for value in arguments] + [
        '-nographic', '-monitor', 'none', '-serial', 'stdio', '-nic', 'none', '-no-reboot',
    ], encoding='utf-8', codec_errors='replace', timeout=300)
    child.logfile_read = log
    return child


def provision(args, seed, clone, serial_log):
    command = [
        '-machine', 'virt,accel=tcg', '-cpu', 'cortex-a57', '-smp', '4', '-m', '4096',
        '-kernel', args.generic_kernel, '-initrd', args.generic_initrd,
        '-drive', f'if=none,file={clone},format=qcow2,id=card',
        '-device', 'virtio-blk-pci,drive=card',
        '-drive', f'if=none,file={seed},format=raw,readonly=on,id=seed',
        '-device', 'virtio-blk-pci,drive=seed', '-device', 'virtio-rng-pci',
        '-append', 'root=/dev/vda2 rootfstype=ext4 rootwait rw console=ttyAMA0 init=/bin/bash',
    ]
    prompt = r'(?:bash-[\d.]+|root@[^\r\n ]+)# '
    with serial_log.open('w', encoding='utf-8') as log, child_vm(args, command, log) as child:
        child.expect(prompt)
        child.sendline('mount -o remount,rw / && mkdir -p /mnt/first-install-seed && '
                       'mount -o ro /dev/vdb /mnt/first-install-seed && '
                       '/bin/bash /mnt/first-install-seed/provision.sh')
        if child.expect([r'\nSTUDICA_FIRST_INSTALL_PROVISIONED\r*\n', prompt]) != 0:
            raise RuntimeError('guest provisioning failed')
        child.expect(prompt)
        child.sendline('sync && umount /mnt/first-install-seed && mount -o remount,ro / && '
                       'echo STUDICA_FIRST_INSTALL_ROOT_READ_ONLY')
        child.expect(r'\nSTUDICA_FIRST_INSTALL_ROOT_READ_ONLY\r*\n')


def boot(args, clone, log_path, fault='none', expected='READY_DISARMED'):
    fixture_options = '' if fault == 'normal' else (
        f' studica.first-install-fixture systemd.setenv=STUDICA_FIRST_INSTALL_FAULT={fault}')
    # QEMU's SD model may acknowledge guest fsync without flushing host writeback.
    # A crash test must cut power only after the recorded boundary is durable.
    cache = 'directsync' if fault == 'interrupt' else 'writeback'
    command = [
        '-M', 'raspi3b', '-m', '1G', '-smp', '4',
        '-kernel', args.rt_kernel, '-initrd', args.rt_initrd, '-dtb', args.rt_dtb,
        '-drive', f'file={clone},format=qcow2,if=sd,cache={cache}',
        '-append', 'root=LABEL=writable rootfstype=ext4 rootwait rw '
        'console=ttyAMA0,115200 earlycon=pl011,mmio32,0x3f201000 multipath=off '
        'systemd.show_status=1 systemd.log_color=0' + fixture_options,
    ]
    with log_path.open('w', encoding='utf-8') as log, child_vm(args, command, log) as child:
        if fault == 'interrupt':
            child.expect_exact('STUDICA_FIRST_INSTALL_CHECKING_DURABLE')
            child.kill(signal.SIGKILL)
            child.expect(pexpect.EOF, timeout=20)
            return None
        report = 'STUDICA_RT_NORMAL_BOOT' if fault == 'normal' else 'STUDICA_FIRST_INSTALL'
        pending = [('result', rf'{report}=(\{{[^\r\n]+\}})'),
                   ('target', r'STUDICA_RT_MULTI_USER=ACTIVE')]
        result = None
        while pending:
            label, _ = pending.pop(child.expect([pattern for _, pattern in pending], timeout=480))
            if label == 'result':
                result = json.loads(child.match.group(1))
        if result['phase'] != expected or result['activation_authorized'] is not False:
            raise RuntimeError(f'unexpected first-install outcome: {result}')
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('image', 'checksum', 'qemu', 'generic-kernel', 'generic-initrd', 'rt-kernel',
                 'rt-initrd', 'rt-dtb', 'output'):
        parser.add_argument('--' + name, type=lambda path: Path(path).resolve(), required=True)
    parser.add_argument('--signed-candidate', type=lambda path: Path(path).resolve())
    parser.add_argument('--ros-readiness', action='store_true',
                        help='exercise the shipped Humble probe with isolated synthetic feedback')
    scenarios = parser.add_mutually_exclusive_group()
    scenarios.add_argument('--normal-boot-only', action='store_true',
                           help='verify the signed artifact and normal boot without recovery scenarios')
    scenarios.add_argument('--recovery-only', action='store_true',
                           help='rerun interrupted-install and failed-health recovery scenarios')
    args = parser.parse_args()
    if args.normal_boot_only and args.signed_candidate is None:
        parser.error('--normal-boot-only requires --signed-candidate')
    if args.ros_readiness and (args.signed_candidate is None or args.recovery_only):
        parser.error('--ros-readiness requires a signed candidate and its normal boot scenario')
    expected, filename = args.checksum.read_text().split()
    if (not args.image.is_file() or filename != args.image.name
            or not re.fullmatch('[a-f0-9]{64}', expected)
            or sha256_file(args.image) != expected):
        parser.error('factory image failed exact SHA-256 verification')
    if any(char.isspace() or char in ',?' for path in (args.output, args.image)
           for char in str(path)):
        parser.error('image and evidence paths must use plain path names')
    args.image_sha256 = expected
    args.output.mkdir(mode=0o700)
    seed = seed_image(args, args.output)
    prepared = args.output / 'prepared.qcow2'
    run('qemu-img', 'create', '-f', 'qcow2', '-F', 'raw', '-b', args.image, prepared)
    provision(args, seed, prepared, args.output / 'provision.log')

    def clone(name):
        path = args.output / f'{name}.qcow2'
        run('qemu-img', 'create', '-f', 'qcow2', '-F', 'qcow2', '-b', prepared, path)
        run('qemu-img', 'resize', path, '16G')
        return path

    def log(name):
        return args.output / f'{name}.log'

    def healthy_test():
        card = clone('healthy')
        first = boot(args, card, log('healthy-first-boot'))
        print('Healthy first boot: ' + json.dumps(first), flush=True)
        again = boot(args, card, log('healthy-second-boot'))
        if not first['boot_id'] or first['boot_id'] == again['boot_id'] or again['samples'] != 3:
            raise RuntimeError('second boot did not generate fresh evidence')
        print('Second boot: ' + json.dumps(again), flush=True)

    def failed_health_test():
        failed = boot(args, clone('failed-health'), log('failed-health'), fault='health',
                      expected='ROLLED_BACK_UNCOMMISSIONED')
        if failed.get('reason') != 'first_boot_health_failed':
            raise RuntimeError('incorrect health failure outcome')
        print('Health failure: ' + json.dumps(failed), flush=True)

    def interruption_test():
        card = clone('interrupted')
        boot(args, card, log('interrupted-first-boot'), fault='interrupt')
        recovered = boot(args, card, log('interrupted-recovery'),
                         expected='ROLLED_BACK_UNCOMMISSIONED')
        if recovered.get('reason') != 'interrupted_first_install':
            raise RuntimeError('recovery did not recognize the interrupted health check')
        print('Interrupted first boot: ' + json.dumps(recovered), flush=True)

    def normal_boot_test():
        status = boot(args, clone('normal'), log('normal-boot'), fault='normal',
                      expected='UNCOMMISSIONED')
        print('Normal signed RT boot: ' + json.dumps(status), flush=True)

    scenarios = [failed_health_test] if args.recovery_only else (
        [] if args.normal_boot_only else [healthy_test, failed_health_test])
    if args.signed_candidate and not args.recovery_only:
        scenarios.insert(0, normal_boot_test)
    with ThreadPoolExecutor(max_workers=2) as pool:
        results = [pool.submit(scenario) for scenario in scenarios]
        for result in results:
            result.result()
    # Direct-sync SD emulation is substantially slower. Run the abrupt-cut
    # scenario alone so concurrent TCG guests cannot starve startup services.
    if not args.normal_boot_only:
        interruption_test()
    if sha256_file(args.image) != expected:
        raise RuntimeError('sealed image changed')
    print('Sealed factory image SHA-256 unchanged: ' + expected, flush=True)


if __name__ == '__main__':
    main()
