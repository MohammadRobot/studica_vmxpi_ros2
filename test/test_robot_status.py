"""Offline status and provenance tests; never query the real host or robot."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

SOURCE = Path(__file__).resolve().parents[1]
SCRIPT = SOURCE / 'scripts/studica_robot_status.py'
SPEC = importlib.util.spec_from_file_location('status_snapshot', SCRIPT)
status = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(status)
VERSION = '0.1.0-local-ota.14e852ef5a14'
HASH = 'a' * 64


def write(root, name, value):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value))
    return path


@pytest.fixture
def factory(tmp_path, monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('offline snapshot must not call systemd')
    monkeypatch.setattr(status, 'service_states', forbidden)
    receipt = {'schema': 'studica.factory-image/1', 'startup_mode': 'status_only',
               'activation_authorized': False, 'device_id': 'classroom-01',
               'model_id': 'stack_4wd', 'robot_profile': 'studica_stack_4wd',
               'domain_id': 78, 'configuration_sha256': HASH,
               'release_version': VERSION, 'arm64_archive_sha256': HASH}
    write(tmp_path, 'etc/studica-factory-image.json', receipt)
    write(tmp_path, 'etc/studica-factory-uncommissioned', True)
    write(tmp_path, 'etc/studica/factory-image.json', {**receipt, 'secret': 'must-not-leak'})
    write(tmp_path, 'etc/studica/robot-configuration.json', {
        'schema': 'studica.robot-configuration/1', 'evidence_scope': 'offline_configuration',
        'environment': 'hardware', 'motion_authorized': False, 'device_id': 'classroom-01',
        'profile_id': 'studica_stack_4wd', 'domain_id': 78, 'configuration_sha256': HASH,
        'secret': 'must-not-leak'})
    for directory in [f'opt/studica/releases/{VERSION}', 'opt/studica/maintenance']:
        write(tmp_path, f'{directory}/metadata/release.json', {
            'product': 'studica-robot', 'release_version': VERSION, 'channel': 'development',
            'source': {'commit': 'b' * 40}, 'secret': 'must-not-leak'})
        (tmp_path / directory / 'SHA256SUMS').write_text('inventory only\n')
    return tmp_path


def test_factory_snapshot(factory):
    before = {p.relative_to(factory): p.read_bytes() for p in factory.rglob('*') if p.is_file()}
    result = status.snapshot(factory)
    assert result['state'] == 'UNCOMMISSIONED'
    assert result['identity']['device_id'] == 'classroom-01'
    assert result['identity']['domain_id'] == 78
    assert result['identity']['authenticated'] is False
    assert result['release']['factory_version_declared'] == VERSION
    assert result['release']['factory_archive_sha256_declared'] == HASH
    assert result['release']['selected_version'] is None
    assert result['release']['factory_installed_metadata']['source_commit'] == 'b' * 40
    assert result['release']['factory_installed_metadata']['inventory_contents_verified'] is False
    assert result['runtime']['ready_disarmed'] is None
    assert result['motion_authorized'] is False
    assert result['qualification'] == 'unqualified'
    assert result['observed_at_unix_ns'] is None and result['boot_id'] is None
    assert 'must-not-leak' not in json.dumps(result)
    assert before == {p.relative_to(factory): p.read_bytes() for p in factory.rglob('*') if p.is_file()}


def test_public_receipt_only(factory):
    for name in ('factory-image.json', 'robot-configuration.json'):
        (factory / 'etc/studica' / name).unlink()
    result = status.snapshot(factory)
    assert result['state'] == 'UNCOMMISSIONED'
    assert result['identity']['domain_id'] == 78
    assert result['release']['factory_version_declared'] == VERSION


@pytest.mark.parametrize('target', ['releases/' + VERSION, '/opt/studica/releases/' + VERSION])
def test_selected_is_not_ready(factory, target):
    (factory / 'opt/studica/current').symlink_to(target)
    assert status.snapshot(factory)['state'] == 'BLOCKED'
    (factory / 'etc/studica-factory-uncommissioned').unlink()
    observed = status.snapshot(factory)
    assert observed['state'] == 'SELECTED_RUNTIME_UNVERIFIED'
    assert observed['runtime']['ready_disarmed'] is None
    assert observed['release']['selected_version'] == VERSION
    assert not observed['motion_authorized']


@pytest.mark.parametrize('target', ['/etc', 'releases/missing', '../elsewhere'])
def test_invalid_pointer(factory, target):
    (factory / 'opt/studica/current').symlink_to(target)
    assert status.snapshot(factory)['state'] == 'BLOCKED'
    assert status.snapshot(factory)['release']['selected_version'] is None


def test_identity_conflict(factory):
    path = factory / 'etc/studica/robot-configuration.json'
    data = json.loads(path.read_text())
    data['domain_id'] = 79
    path.write_text(json.dumps(data))
    result = status.snapshot(factory)
    assert result['state'] == 'BLOCKED'
    assert result['identity']['device_id'] is None
    assert 'identity_conflict' in result['issues']


@pytest.mark.parametrize('invalid', ['duplicate', 'oversized', 'symlink', 'fifo'])
def test_invalid_public_receipt(factory, invalid):
    path = factory / 'etc/studica-factory-image.json'
    if invalid == 'duplicate':
        path.write_text('{"schema": "x", "schema": "y"}')
    elif invalid == 'oversized':
        path.write_text('x' * (status.LIMIT + 1))
    elif invalid == 'symlink':
        path.unlink()
        path.symlink_to('/etc/passwd')
    else:
        path.unlink()
        os.mkfifo(path)
    assert status.snapshot(factory)['state'] == 'BLOCKED'


def test_cli_offline(factory):
    run = subprocess.run([sys.executable, '-B', str(SCRIPT), '--root', str(factory)],
                         capture_output=True, text=True, check=True, timeout=5)
    assert json.loads(run.stdout)['schema'] == status.SCHEMA
    assert json.loads(run.stdout)['state'] == 'UNCOMMISSIONED'


def test_schema_and_checked_in_fixture(factory):
    import jsonschema
    contract = SOURCE / 'contracts/robot-status-v1'
    schema = json.loads((contract / 'status.schema.json').read_text())
    actual = status.snapshot(factory)
    jsonschema.Draft7Validator(schema).validate(actual)
    assert actual == json.loads((contract / 'uncommissioned.fixture.json').read_text())
    actual['motion_authorized'] = True
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.Draft7Validator(schema).validate(actual)


def test_unrecognized_schema_and_missing_inventory(factory):
    path = factory / 'etc/studica/robot-configuration.json'
    path.write_text('{"schema":"not-supported"}')
    (factory / f'opt/studica/releases/{VERSION}/SHA256SUMS').unlink()
    result = status.snapshot(factory)
    assert result['state'] == 'UNCOMMISSIONED'
    assert result['release']['factory_installed_metadata'] is None
    assert 'factory_declared_release_not_observed' in result['issues']
    assert 'configuration_schema_unrecognized' in result['issues']


def test_systemd_query_has_fixed_read_only_command(monkeypatch):
    def query(args, **kwargs):
        assert args == ['/usr/bin/systemctl', 'show', '--no-pager', '-p', 'Id',
                        '-p', 'ActiveState', *status.UNITS]
        assert kwargs['timeout'] == 3
        return subprocess.CompletedProcess(args, 0, stdout=(
            'Id=studica-factory-status.service\nActiveState=active\n\n'
            'Id=studica-minimal.service\nActiveState=inactive\n\n'
            'Id=unrelated.service\nActiveState=active\n'), stderr='')
    monkeypatch.setattr(status.subprocess, 'run', query)
    result = status.service_states()
    assert result['studica-factory-status.service'] == 'active'
    assert result['studica-minimal.service'] == 'inactive'
    assert result['studica-hardware.service'] is None
    assert 'unrelated.service' not in result


def test_conflicting_factory_receipts(factory):
    path = factory / 'etc/studica/factory-image.json'
    data = json.loads(path.read_text())
    data['release_version'] = 'other-release'
    path.write_text(json.dumps(data))
    result = status.snapshot(factory)
    assert result['state'] == 'BLOCKED'
    assert 'factory_receipt_conflict' in result['issues']


def test_pointer_changes_mid_observation(factory, monkeypatch):
    original = status.selected_version
    calls = []

    def changed(root):
        calls.append(root)
        if len(calls) == 2:
            (root / 'opt/studica/current').symlink_to('releases/' + VERSION)
        return original(root)

    monkeypatch.setattr(status, 'selected_version', changed)
    result = status.snapshot(factory)
    assert result['state'] == 'BLOCKED'
    assert result['release']['selected_version'] is None
    assert 'status_changed_during_observation' in result['issues']
