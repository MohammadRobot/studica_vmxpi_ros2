"""Offline review tests with disposable, synthetic signing material."""

import base64
import hashlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
import pytest

from studica_robot_platform.commissioning_review import review
from studica_robot_platform import commissioning_spare as spare
from studica_robot_platform import commissioning_ssh as ssh
from studica_robot_platform import spare_staging
from studica_robot_platform.updates import (
    PLATFORM, PRODUCT, UpdateError, canonical_json, sha256_file,
)


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from prepare_minimal_root import prepare  # noqa: E402


@pytest.fixture
def candidate(tmp_path):
    root = tmp_path / 'offline'
    config = ROOT / 'contracts/robot-configuration-v1'
    prepare(root, config / 'device.example.json', config / 'calibration.example.json',
            model_id='stack_4wd', network_path=ROOT / 'contracts/network-configuration-v1/network.example.json')
    (root / 'etc/studica-factory-uncommissioned').write_text('fixture\n')
    (root / 'etc/studica-factory-image.json').write_text(json.dumps({
        'schema': 'studica.factory-image/1', 'activation_authorized': False,
        'startup_mode': 'status_only', 'device_id': 'classroom-01', 'model_id': 'stack_4wd',
    }))
    version = '0.0.0-review-fixture'
    prefix = f'opt/studica/releases/{version}'
    application = root / prefix
    maintenance = root / 'opt/studica/maintenance'
    files = {'install/setup.bash': b'# synthetic test fixture\n',
             'metadata/release.json': canonical_json({
                 'product': PRODUCT, 'release_version': version, 'platform': PLATFORM,
                 'channel': 'development', 'activation_authorized': False})}
    for directory in (application, maintenance):
        inventory = []
        for name, content in files.items():
            path = directory / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(content)
            inventory.append(f'{sha256_file(path)}  {name}')
        (directory / 'SHA256SUMS').write_text('\n'.join(inventory)+'\n')
    archive = tmp_path / 'release.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for name, content in files.items():
            member = tarfile.TarInfo(f'{prefix}/{name}')
            member.size = len(content)
            tar.addfile(member, io.BytesIO(content))
    key = Ed25519PrivateKey.generate()
    public = tmp_path / 'fixture-public.pem'
    public.write_bytes(key.public_key().public_bytes(serialization.Encoding.PEM,
                                                     serialization.PublicFormat.SubjectPublicKeyInfo))
    signed = {'product': PRODUCT, 'version': version, 'platform': PLATFORM,
              'artifact_url': 'https://example.invalid/fixture.tar.gz', 'release_root': prefix,
              'artifact_bytes': archive.stat().st_size, 'artifact_sha256': sha256_file(archive)}
    manifest = tmp_path / 'manifest.json'

    def sign():
        manifest.write_text(json.dumps({'schema_version': 1, 'signed': signed,
                                        'signature': base64.b64encode(key.sign(canonical_json(signed))).decode()}))

    def run():
        return review(root, manifest, archive, public, ROOT / 'bringup/launch/profile_validation.py')

    sign()
    return root, application, maintenance, archive, public, signed, sign, run


def test_review_only_release_preserves_guard(candidate):
    root, _, _, _, _, _, _, run = candidate
    result = run()
    assert result['state'] == 'BLOCKED'
    assert result['signature_verified'] is True
    assert 'exact-artifact physical qualification is missing' in result['blockers']
    assert result['application_files_verified'] == 2
    assert result['maintenance_files_verified'] == 2
    assert (root / 'etc/studica-factory-uncommissioned').is_file()
    assert not (root / 'opt/studica/current').exists()


@pytest.mark.parametrize('change', [
    'calibration', 'application', 'maintenance', 'archive', 'guard', 'pointer', 'network'])
def test_changed_inputs_rejected(candidate, change):
    root, application, maintenance, archive, _, _, _, run = candidate
    if change == 'guard':
        (root / 'etc/studica-factory-uncommissioned').unlink()
    elif change == 'pointer':
        (root / 'opt/studica/current').symlink_to(application)
    elif change == 'calibration':
        (root / 'etc/studica/calibration.json').write_text('{}')
    elif change == 'archive':
        archive.write_bytes(b'changed')
    elif change == 'application':
        (application / 'install/setup.bash').write_text('changed')
    elif change == 'network':
        (root / 'etc/studica/network-review/network.json').write_text('{}')
    else:
        (maintenance / 'install/setup.bash').write_text('changed')
    with pytest.raises((UpdateError, ValueError)):
        run()


def test_fixture_qualification_is_bound_to_exact_inputs(candidate):
    # Synthetic acceptance document and ephemeral key are test-only. No actual
    # physical qualification or production trust is created by this fixture.
    root, _, maintenance, _, public, signed, sign, run = candidate
    initial = run()
    (root / 'etc/studica/update-public.pem').write_bytes(public.read_bytes())
    signed['qualification'] = {
        'schema_version': 1, 'tested_release_sha256': signed['artifact_sha256'],
        'cold_boots_passed': 50, 'independent_torque_removal': True,
        'failure_injection_passed': True, 'zero_motion_all_boots': True,
        'device_id': 'different-fixture', 'tested_configuration_sha256': initial['configuration_sha256'],
        'tested_maintenance_inventory_sha256': sha256_file(maintenance / 'SHA256SUMS'),
        'native_arm64_verified': True,
    }
    sign()
    assert run()['state'] == 'BLOCKED'
    signed['qualification']['device_id'] = initial['device_id']
    sign()
    completed = run()
    assert completed['state'] == 'REVIEW_COMPLETE'
    assert completed['activation_authorized'] is False
    assert (root / 'etc/studica-factory-uncommissioned').is_file()
    assert not (root / 'opt/studica/current').exists()


def test_unlisted_code_blocks_commissioning(candidate):
    _, application, maintenance, _, _, _, _, run = candidate
    (application / 'install/unlisted.pyc').write_bytes(b'fixture')
    (maintenance / 'install/unlisted.py').write_bytes(b'fixture')
    result = run()
    assert result['state'] == 'BLOCKED'
    assert result['unlisted_application_files'] == ['install/unlisted.pyc']
    assert result['unlisted_maintenance_files'] == ['install/unlisted.py']


@pytest.fixture
def spare_candidate(candidate):
    root, _, maintenance, archive, public, signed, sign, run = candidate
    units = root / spare.UNITS
    shutil.copyfile(ROOT / 'deployment/factory' / spare.FACTORY, units / spare.FACTORY)
    (root / spare.WANTS).mkdir()
    (root / spare.WANTS / spare.FACTORY).symlink_to('../' + spare.FACTORY)
    unqualified = run()
    (root / 'etc/studica/update-public.pem').write_bytes(public.read_bytes())
    signed['qualification'] = {
        'schema_version': 1, 'tested_release_sha256': signed['artifact_sha256'],
        'cold_boots_passed': 50, 'independent_torque_removal': True,
        'failure_injection_passed': True, 'zero_motion_all_boots': True,
        'device_id': unqualified['device_id'],
        'tested_configuration_sha256': unqualified['configuration_sha256'],
        'tested_maintenance_inventory_sha256': sha256_file(maintenance / 'SHA256SUMS'),
        'tested_startup_policy_sha256': spare.startup_policy_digest(root),
        'native_arm64_verified': True,
    }
    sign()
    inputs = (root, archive.parent / 'manifest.json', archive, public,
              ROOT / 'bringup/launch/profile_validation.py')
    return inputs, signed, sign


def test_offline_preparation_then_rollback(spare_candidate):
    inputs, signed, _ = spare_candidate
    root = inputs[0]
    guard = (root / spare.GUARD).read_bytes()
    prepared = spare.prepare(*inputs, expected_device_id='classroom-01')
    assert prepared['state'] == 'PENDING_FIRST_BOOT'
    assert (root / spare.CURRENT).resolve() == root / signed['release_root']
    assert (root / spare.WANTS / spare.MINIMAL).is_symlink()
    assert not (root / spare.WANTS / spare.FACTORY).is_symlink()
    assert not (root / spare.GUARD).exists()
    assert (root / spare.SAVED_GUARD).read_bytes() == guard
    recovered = spare.rollback(root, expected_device_id='classroom-01')
    assert recovered['state'] == 'ROLLED_BACK'
    assert (root / spare.GUARD).read_bytes() == guard
    assert not (root / spare.CURRENT).is_symlink()
    assert not (root / spare.WANTS / spare.MINIMAL).is_symlink()
    assert (root / spare.WANTS / spare.FACTORY).is_symlink()
    assert spare.rollback(root, expected_device_id='classroom-01') == recovered


@pytest.mark.parametrize('failure', ['no qualification', 'boot policy', 'wrong robot',
                                     'competing runtime'])
def test_spare_preparation_fails_closed(spare_candidate, failure):
    inputs, signed, sign = spare_candidate
    root = inputs[0]
    device = 'classroom-01'
    if failure == 'no qualification':
        signed.pop('qualification')
        sign()
    elif failure == 'boot policy':
        (root / spare.UNITS / spare.MINIMAL).write_text('changed startup policy')
    elif failure == 'wrong robot':
        device = 'different-device'
    else:
        (root / spare.WANTS / 'studica-robot.target').symlink_to('../studica-robot.target')
    with pytest.raises(UpdateError):
        spare.prepare(*inputs, expected_device_id=device)
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.RECEIPT).exists()
    assert not (root / spare.CURRENT).is_symlink()


def test_startup_policy_covers_unit_drop_ins(spare_candidate):
    inputs, _, _ = spare_candidate
    root = inputs[0]
    drop_ins = root / spare.UNITS / (spare.MINIMAL + '.d')
    drop_ins.mkdir()
    (drop_ins / 'override.conf').write_text('[Service]\nRestart=no\n')
    with pytest.raises(UpdateError, match='qualification does not cover'):
        spare.prepare(*inputs, expected_device_id='classroom-01')
    assert (root / spare.GUARD).is_file()


def test_offline_recovery_after_interrupted_selection(spare_candidate, monkeypatch):
    inputs, _, _ = spare_candidate
    root = inputs[0]
    sync = spare._sync_directory

    def interrupted(directory):
        if directory == root / spare.WANTS:
            raise OSError('interrupted before guard release')
        sync(directory)

    with monkeypatch.context() as fault:
        fault.setattr(spare, '_sync_directory', interrupted)
        with pytest.raises(OSError, match='interrupted'):
            spare.prepare(*inputs, expected_device_id='classroom-01')
    assert (root / spare.GUARD).is_file()
    assert (root / spare.CURRENT).is_symlink()
    assert spare.rollback(root, expected_device_id='classroom-01')['state'] == 'ROLLED_BACK'
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.CURRENT).is_symlink()


def test_offline_recovery_after_guard_rename(spare_candidate, monkeypatch):
    inputs, _, _ = spare_candidate
    root = inputs[0]
    sync = spare._sync_directory

    def interrupted(directory):
        if directory == root / spare.GUARD.parent:
            raise OSError('interrupted after guard rename')
        sync(directory)

    with monkeypatch.context() as fault:
        fault.setattr(spare, '_sync_directory', interrupted)
        with pytest.raises(OSError, match='interrupted'):
            spare.prepare(*inputs, expected_device_id='classroom-01')
    assert (root / spare.SAVED_GUARD).is_file()
    assert spare.rollback(root, expected_device_id='classroom-01')['state'] == 'ROLLED_BACK'
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.SAVED_GUARD).exists()


def test_rollback_restores_inhibition_but_keeps_foreign_link(spare_candidate):
    inputs, _, _ = spare_candidate
    root = inputs[0]
    spare.prepare(*inputs, expected_device_id='classroom-01')
    current = root / spare.CURRENT
    current.unlink()
    current.symlink_to('releases/foreign')
    with pytest.raises(UpdateError, match='unexpected commissioning link'):
        spare.rollback(root, expected_device_id='classroom-01')
    assert (root / spare.GUARD).is_file()
    assert current.readlink() == Path('releases/foreign')


def _sign_factory_bundle(directory, signed, archive, inventory, factory_image, **fields):
    directory.mkdir()
    application = directory / 'application'
    application.mkdir()
    shutil.copyfile(archive, application / archive.name)
    key = Ed25519PrivateKey.generate()
    public = directory / 'local-review-public.pem'
    public.write_bytes(key.public_key().public_bytes(serialization.Encoding.PEM,
                                                     serialization.PublicFormat.SubjectPublicKeyInfo))
    manifest = directory / 'manifest.json'
    manifest.write_bytes(canonical_json({
        'schema_version': 1, 'signed': signed,
        'signature': base64.b64encode(key.sign(canonical_json(signed))).decode(),
    }))
    receipt = canonical_json({
        'schema': 'studica.rt-factory-release-review/1', 'signing_scope': 'local-review-only',
        'activation_authorized': False, 'release_version': signed['version'],
        'application_archive': {'file': archive.name, 'sha256': signed['artifact_sha256']},
        'signed_update_manifest_sha256': sha256_file(manifest),
        'application_image_inventory_sha256': inventory,
        'maintenance_image_inventory_sha256': inventory,
        'factory_image': factory_image, 'vendor_rt_kernel': 'fixture',
        'vendor_boot_partition_sha256': 'a' * 64, 'target_hal_sha256': 'b' * 64,
        **fields,
    })
    (directory / 'factory-candidate.json').write_bytes(receipt)
    (directory / 'factory-candidate.json.sig').write_bytes(key.sign(receipt))
    return public


@pytest.fixture
def staging_candidate(candidate):
    root, app, _, base_archive, _, signed, _, _ = candidate
    parent = root.parent
    private = root / 'etc/studica/factory-image.json'
    public = root / 'etc/studica-factory-image.json'
    shutil.copyfile(public, private)
    units = root / spare.UNITS
    shutil.copyfile(ROOT / 'deployment/factory' / spare.FACTORY, units / spare.FACTORY)
    (root / spare.WANTS).mkdir()
    (root / spare.WANTS / spare.FACTORY).symlink_to('../' + spare.FACTORY)
    base = parent / 'base'
    factory_image = {'sha256': 'c' * 64, 'file': 'base.img'}
    baseline_key = _sign_factory_bundle(
        base, signed, base_archive, sha256_file(app / 'SHA256SUMS'), factory_image,
        internal_factory_receipt_sha256=sha256_file(private),
        public_factory_receipt_sha256=sha256_file(public))
    version = '0.0.0-staging-fixture'
    relative = f'opt/studica/releases/{version}'
    files = {
        'metadata/release.json': canonical_json({
            'product': PRODUCT, 'platform': PLATFORM, 'release_version': version,
            'channel': 'development', 'activation_authorized': False}),
        'metadata/DO_NOT_ACTIVATE': b'fixture\n',
        'install/setup.bash': b'# inactive replacement\n',
    }
    files['SHA256SUMS'] = ''.join(
        f'{hashlib.sha256(data).hexdigest()}  {name}\n' for name, data in files.items()).encode()
    archive = parent / 'next.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for name, data in files.items():
            member = tarfile.TarInfo(f'{relative}/{name}')
            member.size = len(data)
            tar.addfile(member, io.BytesIO(data))
    update = dict(signed, version=version, release_root=relative,
                  artifact_sha256=sha256_file(archive), artifact_bytes=archive.stat().st_size)
    successor = parent / 'successor'
    key = _sign_factory_bundle(successor, update, archive, hashlib.sha256(files['SHA256SUMS']).hexdigest(),
                               {'sha256': 'd' * 64}, base_factory_image=factory_image)
    args = (root, base, baseline_key, successor, key, ROOT / 'bringup/launch/profile_validation.py')
    return args, root / relative, successor / 'application' / archive.name


def test_staging_installs_a_distinct_maintenance_copy_and_rolls_back(staging_candidate):
    args, application, _ = staging_candidate
    root = args[0]
    maintenance = root / spare_staging.MAINTENANCE
    old_inode = maintenance.stat().st_ino
    prepared = spare_staging.stage(*args, expected_device_id='classroom-01')
    assert prepared['state'] == 'STAGED'
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.CURRENT).is_symlink()
    assert application.is_dir()
    assert (maintenance / 'install/setup.bash').stat().st_ino != (application / 'install/setup.bash').stat().st_ino
    old = (root / spare.STAGING_RECEIPT).parent / 'maintenance'
    assert old.stat().st_ino == old_inode
    recovered = spare_staging.rollback(root, expected_device_id='classroom-01')
    assert recovered['state'] == 'ROLLED_BACK'
    assert not application.exists()
    assert maintenance.stat().st_ino == old_inode
    assert spare_staging.rollback(root, expected_device_id='classroom-01') == recovered
    assert spare_staging.stage(*args, expected_device_id='classroom-01') == prepared
    assert len(list((root / spare_staging.STUDICA).glob('.spare-rolled-back-*'))) == 1


@pytest.mark.parametrize('boundary', ['before exchange', 'after exchange'])
def test_staging_recovers_each_publication_boundary(staging_candidate, monkeypatch, boundary):
    args, application, _ = staging_candidate
    root = args[0]
    old_inode = (root / spare_staging.MAINTENANCE).stat().st_ino
    atomic_json = spare_staging._atomic_json

    def fail_completion(path, receipt):
        if receipt['state'] == 'STAGED':
            raise OSError('interrupted after exchange')
        atomic_json(path, receipt)

    with monkeypatch.context() as fault:
        if boundary == 'before exchange':
            def fail_exchange(left, right):
                raise OSError('interrupted before exchange')
            fault.setattr(spare_staging, '_exchange', fail_exchange)
        else:
            fault.setattr(spare_staging, '_atomic_json', fail_completion)
        with pytest.raises(OSError, match=boundary):
            spare_staging.stage(*args, expected_device_id='classroom-01')
    assert application.is_dir()
    assert (root / spare.GUARD).is_file()
    assert spare_staging.rollback(root, expected_device_id='classroom-01')['state'] == 'ROLLED_BACK'
    assert (root / spare_staging.MAINTENANCE).stat().st_ino == old_inode
    assert not application.exists()


@pytest.mark.parametrize('fault', ['archive', 'signature', 'identity', 'baseline'])
def test_staging_rejects_unverified_inputs_without_publishing(staging_candidate, fault):
    args, application, archive = staging_candidate
    root = args[0]
    device = 'classroom-01'
    if fault == 'archive':
        with archive.open('ab') as stream:
            stream.write(b'changed')
    elif fault == 'signature':
        (archive.parent.parent / 'factory-candidate.json.sig').write_bytes(b'\0' * 64)
    elif fault == 'identity':
        device = 'another-robot'
    else:
        (root / 'etc/studica/factory-image.json').write_text('{}')
    with pytest.raises(UpdateError):
        spare_staging.stage(*args, expected_device_id=device)
    assert not application.exists()
    assert not (root / spare.STAGING_RECEIPT).exists()
    assert (root / spare.GUARD).is_file()


def test_commissioning_rejects_an_incomplete_staging_receipt(spare_candidate):
    inputs, _, _ = spare_candidate
    root = inputs[0]
    receipt = root / spare.STAGING_RECEIPT
    receipt.parent.mkdir()
    receipt.write_text(json.dumps({'state': 'PREPARED'}))
    with pytest.raises(UpdateError, match='does not describe a complete installation'):
        spare.prepare(*inputs, expected_device_id='classroom-01')
    assert (root / spare.GUARD).is_file()


@pytest.mark.parametrize('fault', ['boot ID changed', 'hardware service active', 'factory unit missing'])
def test_live_staging_rejects_an_unsafe_boot(staging_candidate, monkeypatch, fault):
    args, application, _ = staging_candidate
    root = args[0]
    boot = root / spare_staging.BOOT_ID
    boot.parent.mkdir(parents=True)
    boot.write_text('observed-boot\n')
    units = 'studica-factory-status.service loaded active exited\n'
    if fault == 'hardware service active':
        units += 'studica-minimal.service loaded activating start\n'
    if fault == 'factory unit missing':
        units = ''
    monkeypatch.setattr(spare_staging.subprocess, 'run',
                        lambda *args, **kwargs: subprocess.CompletedProcess(args, 0, stdout=units))
    expected = 'different-boot' if fault == 'boot ID changed' else 'observed-boot'
    with pytest.raises(UpdateError):
        spare_staging.stage(*args, expected_device_id='classroom-01', expected_live_boot_id=expected)
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.STAGING_RECEIPT).exists()
    assert not application.exists()


def test_live_staging_rechecks_guard_before_publishing(staging_candidate, monkeypatch):
    args, application, _ = staging_candidate
    root = args[0]
    boot = root / spare_staging.BOOT_ID
    boot.parent.mkdir(parents=True)
    boot.write_text('observed-boot\n')
    safe = 'studica-factory-status.service loaded active exited\n'
    observations = iter([safe, safe + 'studica-hardware.service loaded active running\n'])
    monkeypatch.setattr(spare_staging.subprocess, 'run',
                        lambda *args, **kwargs: subprocess.CompletedProcess(args, 0, stdout=next(observations)))
    with pytest.raises(UpdateError, match='requires inactive robot services'):
        spare_staging.stage(*args, expected_device_id='classroom-01', expected_live_boot_id='observed-boot')
    assert not (root / spare.STAGING_RECEIPT).exists()
    assert not application.exists()
    assert (root / spare.GUARD).is_file()


@pytest.fixture
def ssh_candidate(spare_candidate, monkeypatch):
    inputs, signed, sign = spare_candidate
    root = inputs[0]
    boot = root / spare_staging.BOOT_ID
    boot.parent.mkdir(parents=True)
    boot.write_text('observed-boot\n')
    services = {ssh.FACTORY: 'active', ssh.RECOVERY: 'inactive', ssh.MINIMAL: 'inactive'}
    invocations = {ssh.FACTORY: '1' * 32, ssh.RECOVERY: '2' * 32, ssh.MINIMAL: '3' * 32}

    def list_units(*args, **kwargs):
        output = ''.join(f'{unit} loaded {state} fixture\n' for unit, state in services.items())
        return subprocess.CompletedProcess(args, 0, stdout=output)

    def systemctl(action, unit):
        if action == 'start' and unit == ssh.RECOVERY:
            assert not (root / ssh.HOLD).exists()
            assert not (root / spare.CURRENT).is_symlink()
        elif action == 'start' and unit == ssh.MINIMAL:
            assert (root / ssh.HOLD).is_file()
            assert (root / spare.CURRENT).is_symlink()
        services[unit] = 'inactive' if action == 'stop' else 'active'

    def properties(unit):
        return {'ActiveState': services[unit], 'InvocationID': invocations[unit],
                'MainPID': '0' if services[unit] == 'inactive' else '1'}

    def ready(*args):
        assert (root / ssh.HOLD).is_file()
        assert services[ssh.MINIMAL] == 'active'
        return 'synthetic stationary evidence'

    monkeypatch.setattr(spare_staging.subprocess, 'run', list_units)
    monkeypatch.setattr(ssh, '_systemctl', systemctl)
    monkeypatch.setattr(ssh, '_properties', properties)
    monkeypatch.setattr(ssh, '_readiness', ready)
    options = {'expected_device_id': 'classroom-01', 'expected_boot_id': 'observed-boot'}
    return inputs, signed, sign, options, services


def _assert_ssh_guarded(root, services):
    assert (root / spare.GUARD).is_file()
    assert not (root / spare.SAVED_GUARD).exists()
    assert not (root / spare.CURRENT).is_symlink()
    assert not (root / spare.WANTS / spare.MINIMAL).is_symlink()
    assert (root / spare.WANTS / spare.FACTORY).is_symlink()
    assert not (root / ssh.HOLD).exists()
    assert services[ssh.MINIMAL] == services[ssh.RECOVERY] == 'inactive'
    assert services[ssh.FACTORY] == 'active'


def test_ssh_commission_requires_the_production_gate(ssh_candidate):
    inputs, signed, sign, options, services = ssh_candidate
    signed.pop('qualification')
    sign()
    with pytest.raises(UpdateError, match='exact-artifact physical qualification is missing'):
        ssh.commission(*inputs, **options)
    assert not (inputs[0] / spare.SSH_RECEIPT).exists()
    _assert_ssh_guarded(inputs[0], services)


def test_ssh_commission_commits_before_releasing_inhibition(ssh_candidate):
    inputs, _, _, options, services = ssh_candidate
    root = inputs[0]
    result = ssh.commission(*inputs, **options)
    assert result['state'] == 'READY_DISARMED'
    assert result['runtime_invocation'] == '3' * 32
    assert services[ssh.MINIMAL] == 'active'
    assert (root / spare.WANTS / spare.MINIMAL).is_symlink()
    assert not (root / spare.GUARD).exists()
    assert not (root / ssh.HOLD).exists()
    with pytest.raises(UpdateError, match='commissioning completed'):
        ssh.recover(root, **options)


def test_ssh_unhealthy_start_rolls_back_and_can_retry(ssh_candidate, monkeypatch):
    inputs, _, _, options, services = ssh_candidate
    root = inputs[0]

    def failed(*args):
        raise UpdateError('stationary feedback disappeared')

    with monkeypatch.context() as fault:
        fault.setattr(ssh, '_readiness', failed)
        with pytest.raises(UpdateError, match='rolled back to UNCOMMISSIONED'):
            ssh.commission(*inputs, **options)
    _assert_ssh_guarded(root, services)
    assert ssh.recover(root, **options)['state'] == 'ROLLED_BACK_UNCOMMISSIONED'
    assert ssh.commission(*inputs, **options)['state'] == 'READY_DISARMED'
    assert len(list((root / spare.STATE).glob('ssh-commissioning-*.json'))) == 1


@pytest.mark.parametrize('boundary', ['checking', 'completion'])
def test_ssh_recovery_restores_guard_after_interruption(ssh_candidate, monkeypatch, boundary):
    inputs, _, _, options, services = ssh_candidate
    root = inputs[0]

    def cut(*args):
        raise SystemExit(91)

    unlink = Path.unlink

    def hold_cleanup(path, *args, **kwargs):
        if path == root / ssh.HOLD:
            cut()
        return unlink(path, *args, **kwargs)

    with monkeypatch.context() as fault:
        if boundary == 'checking':
            fault.setattr(ssh, '_readiness', cut)
        else:
            fault.setattr(Path, 'unlink', hold_cleanup)
        with pytest.raises(SystemExit, match='91'):
            ssh.commission(*inputs, **options)
    assert (root / ssh.HOLD).is_file()
    (root / spare_staging.BOOT_ID).write_text('recovery-boot\n')
    assert ssh.recover(root, **dict(options, expected_boot_id='recovery-boot'))['state'] == 'ROLLED_BACK_UNCOMMISSIONED'
    _assert_ssh_guarded(root, services)


def test_ssh_failed_stop_retains_inhibition(ssh_candidate, monkeypatch):
    inputs, _, _, options, services = ssh_candidate
    root = inputs[0]
    original = ssh._systemctl

    def failed(*args):
        raise UpdateError('stationary feedback disappeared')

    def stuck(action, unit):
        if (action, unit) != ('stop', ssh.MINIMAL):
            original(action, unit)

    with monkeypatch.context() as fault:
        fault.setattr(ssh, '_readiness', failed)
        fault.setattr(ssh, '_systemctl', stuck)
        with pytest.raises(UpdateError, match='did not stop'):
            ssh.commission(*inputs, **options)
    assert (root / spare.GUARD).is_file()
    assert (root / ssh.HOLD).is_file()
    assert (root / spare.CURRENT).is_symlink()
    assert ssh.recover(root, **options)['state'] == 'ROLLED_BACK_UNCOMMISSIONED'
    _assert_ssh_guarded(root, services)
