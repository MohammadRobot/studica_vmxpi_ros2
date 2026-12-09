#!/usr/bin/env python3
"""Boot a disposable signed RT image and read the installed status as vmx."""
import argparse
import base64
import json
from pathlib import Path
import shutil

import jsonschema

from run_rt_first_install import PROVISION, child_vm, provision, run
from verify_rt_review_boot import review_release
from studica_robot_platform.updates import sha256_file

UNIT = """[Unit]
Description=Disposable Studica read-only status observation
After=studica-factory-status.service
Requires=studica-factory-status.service
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.status-fixture

[Service]
Type=oneshot
User=vmx
NoNewPrivileges=yes
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ProtectHome=yes
ExecStart=/usr/bin/python3 -B /usr/local/lib/studica-status-fixture/observe.py
TimeoutStartSec=25
StandardOutput=journal+console
StandardError=journal+console

[Install]
WantedBy=multi-user.target
"""
OBSERVE = """import base64
import hashlib
import json
import os
import subprocess
from pathlib import Path

assert os.geteuid() != 0
assert Path('/etc/studica-factory-uncommissioned').is_file()
assert not os.path.lexists('/opt/studica/current')
assert sorted(p.name for p in Path('/sys/class/net').iterdir()) == ['lo']
command = Path('/usr/local/bin/studica-robot-status')
receipt = Path('/etc/studica-factory-image.json')
data = subprocess.check_output([str(command)], timeout=8)
assert len(data) < 65536
encoded = base64.b64encode(json.dumps({
    'status': json.loads(data),
    'command_sha256': hashlib.sha256(command.read_bytes()).hexdigest(),
    'public_receipt_sha256': hashlib.sha256(receipt.read_bytes()).hexdigest(),
    'non_root': True,
}).encode()).decode()
for start in range(0, len(encoded), 350):
    print('STUDICA_STATUS_CHUNK=' + encoded[start:start+350] + '!', flush=True)
print('STUDICA_STATUS_DONE', flush=True)
"""

SSH_UNIT = """[Unit]
Description=Disposable private-loopback SSH status transport acceptance
After=studica-status-fixture.service
Requires=studica-status-fixture.service
ConditionPathExists=/etc/studica-factory-uncommissioned
ConditionKernelCommandLine=studica.status-fixture

[Service]
Type=oneshot
NoNewPrivileges=no
PrivateDevices=yes
PrivateNetwork=yes
ProtectSystem=strict
ProtectHome=yes
ReadWritePaths=/run
ExecStart=/usr/bin/python3 -B /usr/local/lib/studica-status-fixture/ssh_observe.py
TimeoutStartSec=60
StandardOutput=journal+console
StandardError=journal+console

[Install]
WantedBy=multi-user.target
"""
SSH_OBSERVE = """import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

assert Path('/etc/studica-factory-uncommissioned').is_file()
assert not os.path.lexists('/opt/studica/current')
assert sorted(p.name for p in Path('/sys/class/net').iterdir()) == ['lo']
assert 'studica.status-fixture' in Path('/proc/cmdline').read_text().split()
with tempfile.TemporaryDirectory(prefix='studica-ssh-fixture-', dir='/run') as name:
    root = Path(name)
    root.chmod(0o755)
    for stem in ('host', 'client'):
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', str(root/stem)],
                       check=True, timeout=8)
    authorized = root/'authorized_keys'
    authorized.write_text((root/'client.pub').read_text())
    authorized.chmod(0o644)
    known = root/'known_hosts'
    known.write_text('127.0.0.1 ' + (root/'host.pub').read_text())
    rejected = root/'wrong_known_hosts'
    rejected.write_text('127.0.0.1 ' + (root/'client.pub').read_text())
    config = root/'sshd_config'
    config.write_text(f'''Port 22
ListenAddress 127.0.0.1
HostKey {root/'host'}
PidFile {root/'pid'}
AuthorizedKeysFile {authorized}
PermitRootLogin no
AllowUsers vmx
PasswordAuthentication no
KbdInteractiveAuthentication no
PubkeyAuthentication yes
UsePAM no
UseDNS no
PermitTTY no
AllowTcpForwarding no
AllowAgentForwarding no
X11Forwarding no
PermitTunnel no
ForceCommand /usr/local/bin/studica-robot-status
''')
    Path('/run/sshd').mkdir(mode=0o755, exist_ok=True)
    server = subprocess.Popen(['/usr/sbin/sshd','-D','-e','-f',str(config)],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(40):
            assert server.poll() is None
            try:
                with socket.create_connection(('127.0.0.1',22), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.1)
        else:
            raise RuntimeError('private SSH server not ready')
        common = [sys.executable, '-B', '/usr/local/lib/studica-status-fixture/status_collect.py',
                  '--host','127.0.0.1','--identity-file',str(root/'client'),'--domain-id','78']
        good = subprocess.run([*common,'--known-hosts',str(known),'--device-id','classroom-01'],
                              capture_output=True, check=True, timeout=15)
        result = json.loads(good.stdout)
        assert result['state']=='UNCOMMISSIONED' and result['identity']['device_id']=='classroom-01'
        assert result['motion_authorized'] is False and result['runtime']['ready_disarmed'] is None
        for path,device in [(rejected,'classroom-01'),(known,'wrong-device')]:
            bad = subprocess.run([*common,'--known-hosts',str(path),'--device-id',device],
                                 capture_output=True, timeout=15)
            assert bad.returncode==2 and not bad.stdout
        print('STUDICA_STATUS_SSH_PASS', flush=True)
    finally:
        server.terminate()
        server.wait(timeout=5)
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('image', 'checksum', 'qemu', 'generic-kernel', 'generic-initrd',
                 'rt-kernel', 'rt-initrd', 'rt-dtb', 'output', 'signed-candidate'):
        parser.add_argument('--' + name, type=lambda value: Path(value).resolve(), required=True)
    parser.add_argument('--collector', type=lambda value: Path(value).resolve())
    args = parser.parse_args()
    expected, filename = args.checksum.read_text().split()
    assert args.image.is_file() and filename == args.image.name
    assert sha256_file(args.image) == expected
    review = review_release(args.signed_candidate, image_sha256=expected)
    receipt = review['receipt']
    schema = json.loads((Path(__file__).resolve().parents[2] /
                         'contracts/robot-status-v1/status.schema.json').read_text())
    args.output.mkdir(mode=0o700)
    seed = args.output / 'seed'
    seed.mkdir()
    (seed / 'observe.py').write_text(OBSERVE)
    (seed / 'studica-status-fixture.service').write_text(UNIT)
    if args.collector:
        shutil.copyfile(args.collector, seed / 'status_collect.py')
        (seed / 'ssh_observe.py').write_text(SSH_OBSERVE)
        (seed / 'studica-status-ssh-fixture.service').write_text(SSH_UNIT)
    shell = PROVISION.split('install -d -m 0700 /etc/studica/first-install-fixture')[0]
    shell += """
install -d -m 0755 /usr/local/lib/studica-status-fixture
install -m 0644 /mnt/first-install-seed/observe.py /usr/local/lib/studica-status-fixture/
install -m 0644 /mnt/first-install-seed/studica-status-fixture.service /etc/systemd/system/
ln -s ../studica-status-fixture.service /etc/systemd/system/multi-user.target.wants/studica-status-fixture.service
if test -f /mnt/first-install-seed/status_collect.py; then
    install -m 0644 /mnt/first-install-seed/status_collect.py /mnt/first-install-seed/ssh_observe.py \
        /usr/local/lib/studica-status-fixture/
    install -m 0644 /mnt/first-install-seed/studica-status-ssh-fixture.service /etc/systemd/system/
    ln -s ../studica-status-ssh-fixture.service \
        /etc/systemd/system/multi-user.target.wants/studica-status-ssh-fixture.service
fi
sync
echo STUDICA_FIRST_INSTALL_PROVISIONED
"""
    (seed / 'provision.sh').write_text(shell)
    disk = args.output / 'seed.ext4'
    with disk.open('xb') as stream:
        stream.truncate(16 * 1024 * 1024)
    run('mkfs.ext4', '-q', '-F', '-d', seed, disk)
    clone = args.output / 'status.qcow2'
    run('qemu-img', 'create', '-f', 'qcow2', '-F', 'raw', '-b', args.image, clone)
    provision(args, disk, clone, args.output / 'provision.log')
    run('qemu-img', 'resize', clone, '16G')
    command = [
        '-M', 'raspi3b', '-m', '1G', '-smp', '4',
        '-kernel', args.rt_kernel, '-initrd', args.rt_initrd, '-dtb', args.rt_dtb,
        '-drive', f'file={clone},format=qcow2,if=sd,cache=writeback',
        '-append', 'root=LABEL=writable rootfstype=ext4 rootwait rw '
        'console=ttyAMA0,115200 multipath=off systemd.show_status=1 '
        'systemd.log_color=0 studica.status-fixture',
    ]
    with (args.output / 'boot.log').open('w') as log, child_vm(args, command, log) as child:
        chunks = []
        while child.expect([r'STUDICA_STATUS_CHUNK=([A-Za-z0-9+/=]+)!',
                            'STUDICA_STATUS_DONE'], timeout=480) == 0:
            chunks.append(child.match.group(1))
            assert len(chunks) < 300
        result = json.loads(base64.b64decode(''.join(chunks), validate=True))
        if args.collector:
            child.expect_exact('STUDICA_STATUS_SSH_PASS', timeout=180)
            result['isolated_ssh_transport'] = 'passed'
    status = result['status']
    jsonschema.Draft7Validator(schema).validate(status)
    assert result['non_root'] is True
    assert result['command_sha256'] == receipt['status_command_sha256']
    assert result['public_receipt_sha256'] == receipt['public_factory_receipt_sha256']
    assert status['state'] == 'UNCOMMISSIONED' and status['boot_id']
    assert status['host']['architecture'] == 'aarch64'
    assert status['host']['kernel'] == receipt['vendor_rt_kernel']
    assert status['identity']['device_id'] and status['identity']['domain_id'] is not None
    assert status['release']['factory_version_declared'] == receipt['release_version']
    assert status['release']['factory_archive_sha256_declared'] == receipt['application_archive']['sha256']
    assert status['runtime']['services']['studica-factory-status.service'] == 'active'
    assert status['runtime']['selection'] == 'absent'
    (args.output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    (args.output / 'status.json').write_text(json.dumps(status, indent=2) + '\n')
    print(json.dumps(result, indent=2), flush=True)
    assert sha256_file(args.image) == expected
    print('Sealed image unchanged:', expected, flush=True)


if __name__ == '__main__':
    main()
