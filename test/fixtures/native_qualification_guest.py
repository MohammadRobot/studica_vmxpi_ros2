"""Exercise a synthetic signed worker only on the isolated RT guest."""

import base64
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
import time

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

from studica_robot_platform import native_qualification as q
from studica_robot_platform.commissioning_spare import STAGING_RECEIPT, startup_policy_digest
from studica_robot_platform.network_interlock import require_runtime_stopped
from studica_robot_platform.spare_staging import BOOT_ID, SCHEMA, _require_guarded_boot
from studica_robot_platform.updates import PLATFORM, PRODUCT, UpdateError, canonical_json, sha256_file


ROOT = Path('/')
HERE = Path(__file__).resolve().parent
MANIFEST = HERE / 'manifest.json'
ARCHIVE = HERE / 'synthetic.tar.gz'
PERMIT = HERE / 'permit.json'
VALIDATOR = HERE / 'profile_validation.py'
PHASE = HERE / 'reboot-permit-id'
GUARD = ROOT / q.GUARD
HOLD = ROOT / q.HOLD
BOOT = (ROOT / BOOT_ID).read_text().strip()
WORKER = b"""#!/usr/bin/env bash
set -eu
test "$(ls /sys/class/net)" = lo
test "$(stat -c %a /etc/studica-factory-uncommissioned)" != ''
test -f /var/lib/studica/activation-in-progress
test ! -e /opt/studica/current
case "${STUDICA_RELEASE_ROOT:?}" in */0.0.0-native-qualification-fixture) ;; *) exit 34;; esac
echo NATIVE_SYNTHETIC_WORKER_STARTED
exec /usr/bin/sleep 120
"""


def envelope(key, payload, **extra):
    return {**extra, 'signed': payload, 'signature': base64.b64encode(key.sign(canonical_json(payload))).decode()}


def write(path, payload):
    path.write_text(json.dumps(payload))


def assert_guarded():
    assert GUARD.is_file() and not HOLD.exists() and not (ROOT / q.CURRENT).is_symlink()
    _require_guarded_boot(ROOT, BOOT)
    require_runtime_stopped(q.UNIT, transient=True)


def synthetic_release():
    version = '0.0.0-native-qualification-fixture'
    prefix = f'opt/studica/releases/{version}'
    application = ROOT / prefix
    release_key, permit_key = Ed25519PrivateKey.generate(), Ed25519PrivateKey.generate()
    for path, key in ((q.REVIEW_KEY, release_key), (q.PERMIT_KEY, permit_key)):
        (ROOT / path).write_bytes(key.public_key().public_bytes(Encoding.PEM, PublicFormat.SubjectPublicKeyInfo))
    files = {
        'install/setup.bash': b'',
        str(q.RUNTIME): WORKER,
        'metadata/release.json': canonical_json({'product': PRODUCT, 'platform': PLATFORM, 'release_version': version,
                                                 'activation_authorized': False, 'channel': 'development'}),
        'metadata/DO_NOT_ACTIVATE': b'synthetic test fixture\n',
    }
    inventory = []
    with tarfile.open(ARCHIVE, 'w:gz') as tar:
        for name, data in files.items():
            member = tarfile.TarInfo(f'{prefix}/{name}')
            member.size = len(data)
            tar.addfile(member, io.BytesIO(data))
            path = application / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            inventory.append(f'{sha256_file(path)}  {name}')
    (application / q.RUNTIME).chmod(0o755)
    (application / 'SHA256SUMS').write_text('\n'.join(inventory) + '\n')
    maintenance = ROOT / 'opt/studica/maintenance'
    # Keep the real detached maintenance and staged RT backing image untouched.
    write(MANIFEST, envelope(release_key, {
        'product': PRODUCT, 'platform': PLATFORM, 'version': version, 'release_root': prefix,
        'artifact_url': 'https://example.invalid/fixture.tar.gz', 'artifact_bytes': ARCHIVE.stat().st_size,
        'artifact_sha256': sha256_file(ARCHIVE),
    }, schema_version=1))
    receipt_path = ROOT / STAGING_RECEIPT
    receipt = json.loads(receipt_path.read_text())
    from studica_robot_platform.commissioning_review import check_inventory
    entries, extras = check_inventory(maintenance)
    assert not extras
    receipt.update(schema=SCHEMA, state='STAGED', version=version, artifact_sha256=sha256_file(ARCHIVE),
                   application_files=len(files), new_application_sha256=sha256_file(application / 'SHA256SUMS'),
                   maintenance_files=len(entries), new_maintenance_sha256=sha256_file(maintenance / 'SHA256SUMS'),
                   startup_policy_sha256=startup_policy_digest(ROOT))
    write(receipt_path, receipt)
    return permit_key


def run_signed():
    # Only board and console probes are replaced. Signature, staging, service
    # launch, cgroup, deadline, and recovery use the production code paths.
    q._host = lambda: {'board': 'RT ARM64 emulator fixture', 'kernel': os.uname().release, 'boot_id': BOOT}
    q._console = lambda: None
    return q.start(MANIFEST, ARCHIVE, VALIDATOR, PERMIT, motor_power_isolated=True)


def reject(message):
    try:
        run_signed()
    except UpdateError as error:
        assert message in str(error), error
    else:
        raise AssertionError('unexpected qualification start')
    assert_guarded()


def trial():
    assert os.uname().machine == 'aarch64' and '-rt' in os.uname().release
    assert os.listdir('/sys/class/net') == ['lo']
    assert_guarded()
    key = synthetic_release()

    def issue(seconds):
        return q.prepare(MANIFEST, ARCHIVE, VALIDATOR, operator='fixture-operator', reviewer='fixture-reviewer',
                         isolation_evidence_sha256='a' * 64, duration_seconds=seconds)

    q._host = lambda: {'board': 'RT ARM64 emulator fixture', 'kernel': os.uname().release, 'boot_id': BOOT}
    permit = issue(4)
    write(PERMIT, envelope(Ed25519PrivateKey.generate(), permit))
    reject('signature is invalid')
    write(PERMIT, envelope(key, {**permit, 'artifact_sha256': 'b' * 64}))
    reject('exact candidate and live boot')
    write(PERMIT, envelope(key, {**permit, 'boot_id': 'wrong-boot'}))
    reject('exact candidate and live boot')
    write(PERMIT, envelope(key, {**permit, 'issued_at': 0, 'expires_at': 30}))
    reject('stale')
    print('NATIVE_QUALIFICATION_PERMIT_REFUSALS=PASS', flush=True)

    write(PERMIT, envelope(key, permit))
    result = run_signed()
    assert result['state'] == 'STOPPED' and result['worker_exit_code'] != 0
    journal = subprocess.check_output(['journalctl', '-b', '-u', q.UNIT, '--no-pager'], text=True)
    assert 'NATIVE_SYNTHETIC_WORKER_STARTED' in journal and 'runtime time limit' in journal.lower(), journal
    assert_guarded()
    reject('already been consumed')
    print('NATIVE_QUALIFICATION_DEADLINE_AND_REPLAY=PASS', flush=True)

    def interrupt(sig):
        permit = issue(60)
        write(PERMIT, envelope(key, permit))
        process = subprocess.Popen([sys.executable, '-B', __file__, 'start'])
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline and process.poll() is None:
            if HOLD.is_file() and subprocess.run(['systemctl', '--quiet', 'is-active', q.UNIT]).returncode == 0:
                process.send_signal(sig)
                assert process.wait(timeout=25) != 0
                return permit
            time.sleep(0.2)
        process.kill()
        raise AssertionError('synthetic qualification failed to become active')

    ended = interrupt(signal.SIGTERM)
    assert_guarded()
    assert q.recover(ended['permit_id'])['state'] == 'STOPPED'
    print('NATIVE_QUALIFICATION_INTERRUPTION=PASS', flush=True)

    interrupted = interrupt(signal.SIGKILL)
    assert HOLD.is_file() and GUARD.is_file()
    write(PHASE, interrupted['permit_id'])
    os.sync()
    print('NATIVE_QUALIFICATION_REBOOT_REQUESTED', flush=True)
    subprocess.run(['systemctl', 'reboot', '--no-block'], check=True)


def reboot_recovery():
    assert HOLD.is_file() and GUARD.is_file() and not (ROOT / q.CURRENT).is_symlink()
    require_runtime_stopped(q.UNIT, transient=True)
    permit_id = json.loads(PHASE.read_text())
    result = q.recover(permit_id)
    assert result['state'] == 'STOPPED' and result['permit']['boot_id'] != BOOT
    assert result['recovery_boot_id'] == BOOT and result['activation_authorized'] is False
    assert_guarded()
    print('NATIVE_QUALIFICATION_REBOOT_RECOVERY=PASS', flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['start']:
        run_signed()
    elif PHASE.exists():
        reboot_recovery()
    else:
        trial()
