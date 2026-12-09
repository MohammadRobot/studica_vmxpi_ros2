"""Test qualification boundaries without any device or systemd interaction."""

import base64
import json
from pathlib import Path
from types import SimpleNamespace
import uuid

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
import pytest

from studica_robot_platform import native_qualification as qualification
from studica_robot_platform.updates import UpdateError, canonical_json, sha256_file


def _permit():
    return {'scope': qualification.SCHEMA, 'permit_id': str(uuid.uuid4()),
            'motor_power_isolated': True, 'isolation_evidence_sha256': 'a' * 64,
            'operator': 'operator', 'reviewer': 'reviewer',
            'issued_at': 20, 'expires_at': 500, 'duration_seconds': 100}


@pytest.mark.parametrize('change', [
    {'scope': 'studica.production/1'}, {'motor_power_isolated': False},
    {'reviewer': 'Operator'}, {'duration_seconds': True}, {'duration_seconds': 301},
    {'issued_at': 501}, {'expires_at': 921}, {'permit_id': '../recovery'},
])
def test_signed_permit_rejects_wrong_scope_or_bounds(tmp_path, change):
    key = Ed25519PrivateKey.generate()
    permit = {**_permit(), **change}
    document = {'signed': permit, 'signature': base64.b64encode(key.sign(canonical_json(permit))).decode()}
    path = tmp_path / 'permit.json'
    path.write_text(json.dumps(document))
    with pytest.raises((UpdateError, ValueError)):
        qualification._read_permit(path, key.public_key())


def test_same_keys_cannot_authorize_review_and_test(tmp_path, monkeypatch):
    monkeypatch.setattr(qualification, '_trusted_file', lambda path: path)
    key = Ed25519PrivateKey.generate().public_key().public_bytes(Encoding.PEM, PublicFormat.SubjectPublicKeyInfo)
    for relative in (qualification.REVIEW_KEY, qualification.PERMIT_KEY):
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(key)
    with pytest.raises(UpdateError, match='distinct keys'):
        qualification._keys(tmp_path)


@pytest.mark.parametrize('remote, active, allowed', [('yes', 'yes', False), ('no', 'no', False), ('no', 'yes', True)])
def test_pseudo_terminal_requires_active_local_console_session(monkeypatch, remote, active, allowed):
    monkeypatch.setattr(qualification.os, 'isatty', lambda fd: True)
    monkeypatch.setattr(qualification.os, 'ttyname', lambda fd: '/dev/pts/1')
    monkeypatch.setattr(
        qualification.subprocess, 'run',
        lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout=f'Remote={remote}\nTTY=tty1\nActive={active}\n'))
    if allowed:
        qualification._console()
    else:
        with pytest.raises(UpdateError, match='attended local'):
            qualification._console()


def test_recovery_preserves_foreign_hold(tmp_path, monkeypatch):
    monkeypatch.setattr(qualification, '_trusted_file', qualification.regular)
    guard = tmp_path / qualification.GUARD
    guard.parent.mkdir()
    guard.write_text('guard')
    permit = {**_permit(), 'device_id': 'classroom-01', 'guard_sha256': sha256_file(guard)}
    path = tmp_path / qualification.SESSIONS / (permit['permit_id'] + '.json')
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({'schema': qualification.SCHEMA, 'permit': permit}))
    monkeypatch.setattr(qualification, '_receipt_path', lambda *args: path)
    monkeypatch.setattr(qualification, 'load_config', lambda path: {'device_id': 'classroom-01'})
    config = tmp_path / 'etc/studica/minimal.json'
    config.parent.mkdir()
    config.touch()
    hold = tmp_path / qualification.HOLD
    hold.write_text(json.dumps({'owner': 'another-maintenance-owner'}))
    with pytest.raises(UpdateError, match='foreign hold'):
        qualification._restore(tmp_path, permit['permit_id'])
    assert hold.is_file()


def test_worker_command_fixed_and_network_isolated(monkeypatch):
    def run(command, **kwargs):
        assert command[0] == '/usr/bin/systemd-run'
        assert '--property=RuntimeMaxSec=17' in command
        assert '--property=Restart=no' in command
        assert '--property=PrivateNetwork=yes' in command
        assert '--property=KillMode=control-group' in command
        assert '--property=ProtectSystem=strict' in command
        assert '--setenv=STUDICA_RELEASE_ROOT=/opt/studica/releases/test' in command
        assert '--setenv=ROS_DOMAIN_ID=78' in command
        assert command[-1] == '/opt/studica/releases/test/' + str(qualification.RUNTIME)
        assert kwargs['timeout'] > 17
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(qualification.subprocess, 'run', run)
    assert qualification._run(Path('/opt/studica/releases/test') / qualification.RUNTIME, 78, 17) == 0
