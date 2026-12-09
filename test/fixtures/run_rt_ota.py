#!/usr/bin/env python3
"""Test real HTTPS staging and journaled activation on a disposable RT overlay."""
import argparse
import json
from pathlib import Path
import shutil
import signal

import pexpect

from run_rt_first_install import PROVISION, child_vm, provision, run
from studica_robot_platform.updates import sha256_file
from verify_rt_review_boot import review_release

CODE = '/usr/local/lib/studica-ota-fixture'
PATH = '/var/lib/studica/ota-fixture'
MAINTENANCE = '/opt/studica/maintenance/install'
INSTALLED_PYTHON = (f'{MAINTENANCE}/local/lib/python3.10/dist-packages:'
                    f'{MAINTENANCE}/lib/studica_vmxpi_ros2')
SERVICE = f"""[Unit]
Description=Disposable synthetic Studica OTA acceptance
After=studica-factory-status.service studica-ota-recovery.service
Requires=studica-factory-status.service studica-ota-recovery.service
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.ota-fixture

[Service]
Type=oneshot
Environment=PYTHONPATH={CODE}
PassEnvironment=STUDICA_OTA_BOUNDARY
ExecStart=/usr/bin/python3 -B {CODE}/ota_guest.py
TimeoutStartSec=240
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ReadWritePaths={PATH}
StandardOutput=journal+console
StandardError=journal+console

[Install]
WantedBy=multi-user.target
"""
PROBE_SERVICE = f"""[Unit]
Description=Synthetic non-actuating OTA probe
After=studica-ota-recovery.service
Requires=studica-ota-recovery.service
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.ota-fixture

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/python3 -B {CODE}/ota_guest.py probe
Environment=PYTHONPATH={CODE}
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ReadWritePaths={PATH}
"""

RECOVERY_SERVICE = f"""[Unit]
Description=Disposable OTA recovery before synthetic runtime admission
After=studica-factory-status.service
Requires=studica-factory-status.service
Before=studica-ota-probe.service studica-ota-fixture.service
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.ota-recovery

[Service]
Type=oneshot
RemainAfterExit=yes
Environment=PYTHONPATH={CODE}
ExecStart=/usr/bin/python3 -B {CODE}/ota_guest.py recover
TimeoutStartSec=120
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ReadWritePaths={PATH}
StandardOutput=journal+console
StandardError=journal+console
"""


def boot(args, clone, log_path, boundary='normal', recovering=False):
    cutting = boundary != 'normal' and not recovering
    cache = 'directsync' if cutting else 'writeback'
    options = (' studica.ota-recovery' if recovering else
               f' systemd.setenv=STUDICA_OTA_BOUNDARY={boundary}')
    command = [
        '-M', 'raspi3b', '-m', '1G', '-smp', '4',
        '-kernel', args.rt_kernel, '-initrd', args.rt_initrd, '-dtb', args.rt_dtb,
        '-drive', f'file={clone},format=qcow2,if=sd,cache={cache}',
        '-append', 'root=LABEL=writable rootfstype=ext4 rootwait rw '
        'console=ttyAMA0,115200 multipath=off systemd.show_status=1 '
        'systemd.log_color=0 studica.ota-fixture' + options,
    ]
    with log_path.open('w') as log, child_vm(args, command, log) as child:
        if cutting:
            child.expect_exact('STUDICA_OTA_CUT_DURABLE=' + boundary, timeout=600)
            child.kill(signal.SIGKILL)
            child.expect(pexpect.EOF, timeout=20)
            return None
        marker = 'STUDICA_OTA_RECOVERY' if recovering else 'STUDICA_OTA_RESULT'
        child.expect(rf'{marker}=(\{{[^\r\n]+\}})', timeout=480)
        result = json.loads(child.match.group(1))
        assert result['real_runtime_inhibited'] is True
        assert result['platform'] == 'aarch64'
        if recovering:
            assert result['boundary'] == boundary
            assert result['state'] == ('ROLLED_BACK_INTERRUPTED' if boundary == 'switched' else 'ACTIVE_HEALTHY')
            assert result['selected'] == ('fixture-old' if boundary == 'switched' else 'fixture-good')
            assert result['synthetic_ready_disarmed'] and result['idempotent']
            assert result['first_boot'] != result['recovery_boot']
        else:
            assert result['fixture-good'] == 'ACTIVE_HEALTHY'
            assert result['fixture-bad'] == 'ROLLED_BACK_FAILED'
            assert result['selected'] == 'fixture-good'
        if args.signed_candidate:
            assert result['maintenance_agent'] == MAINTENANCE + '/lib/studica_vmxpi_ros2/studica_update_agent.py'
            assert result['updates_module'] == (MAINTENANCE + '/local/lib/python3.10/dist-packages/'
                                                'studica_robot_platform/updates.py')
            assert result['maintenance_agent_sha256'] == args.overlay['scripts/studica_update_agent.py']
            assert result['updates_module_sha256'] == args.overlay['studica_robot_platform/updates.py']
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('image', 'checksum', 'qemu', 'generic-kernel', 'generic-initrd',
                 'rt-kernel', 'rt-initrd', 'rt-dtb', 'output'):
        parser.add_argument('--' + name, type=lambda value: Path(value).resolve(), required=True)
    parser.add_argument('--signed-candidate', type=lambda value: Path(value).resolve())
    parser.add_argument('--scenario', choices=['normal', 'switched', 'unlocked', 'all'], default='normal')
    args = parser.parse_args()
    expected, filename = args.checksum.read_text().split()
    assert filename == args.image.name and sha256_file(args.image) == expected
    assert args.image.is_file() and not args.image.is_symlink()
    if args.signed_candidate:
        review = review_release(args.signed_candidate, image_sha256=expected)
        overlay = args.signed_candidate / 'ota-overlay.json'
        assert sha256_file(overlay) == review['receipt']['ota_overlay_sha256']
        args.overlay = json.loads(overlay.read_text())['source_file_sha256']
    args.output.mkdir(mode=0o700)
    seed = args.output / 'seed'
    code = seed / 'code'
    code.mkdir(parents=True)
    source = Path(__file__).resolve().parents[2]
    if not args.signed_candidate:
        shutil.copytree(source / 'studica_robot_platform', code / 'studica_robot_platform',
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        shutil.copyfile(source / 'scripts/studica_update_agent.py', code / 'studica_update_agent.py')
    shutil.copyfile(source / 'scripts/studica_ota_server.py', code / 'studica_ota_server.py')
    shutil.copyfile(Path(__file__).with_name('ota_guest.py'), code / 'ota_guest.py')
    for name, contents in [('fixture', SERVICE), ('probe', PROBE_SERVICE), ('recovery', RECOVERY_SERVICE)]:
        if args.signed_candidate:
            contents = contents.replace(f'PYTHONPATH={CODE}', f'PYTHONPATH={INSTALLED_PYTHON}')
        (seed / f'studica-ota-{name}.service').write_text(contents)
    # Reuse the proven read-only seed provisioning and actual hardware masks.
    shell = PROVISION.split('install -d -m 0700 /etc/studica/first-install-fixture')[0]
    shell += f"""
install -d -m 0700 {PATH}
cp -r /mnt/first-install-seed/code {CODE}
install -m 0644 /mnt/first-install-seed/studica-ota-*.service /etc/systemd/system/
ln -s ../studica-ota-fixture.service /etc/systemd/system/multi-user.target.wants/studica-ota-fixture.service
sync
echo STUDICA_FIRST_INSTALL_PROVISIONED
"""
    (seed / 'provision.sh').write_text(shell)
    disk = args.output / 'seed.ext4'
    with disk.open('xb') as stream:
        stream.truncate(32 * 1024 * 1024)
    run('mkfs.ext4', '-q', '-F', '-d', seed, disk)
    prepared = args.output / 'prepared.qcow2'
    run('qemu-img', 'create', '-f', 'qcow2', '-F', 'raw', '-b', args.image, prepared)
    provision(args, disk, prepared, args.output / 'provision.log')
    scenarios = ['normal', 'switched', 'unlocked'] if args.scenario == 'all' else [args.scenario]
    results = {}
    for boundary in scenarios:
        clone = args.output / f'{boundary}.qcow2'
        run('qemu-img', 'create', '-f', 'qcow2', '-F', 'qcow2', '-b', prepared, clone)
        run('qemu-img', 'resize', clone, '16G')
        result = boot(args, clone, args.output / f'{boundary}-boot.log', boundary)
        if boundary != 'normal':
            result = boot(args, clone, args.output / f'{boundary}-reboot.log', boundary, recovering=True)
        results[boundary] = result
        (args.output / 'result.json').write_text(json.dumps(results, indent=2) + '\n')
        print(json.dumps({boundary: result}, indent=2), flush=True)
    assert sha256_file(args.image) == expected
    print('Sealed image unchanged: ' + expected, flush=True)


if __name__ == '__main__':
    main()
