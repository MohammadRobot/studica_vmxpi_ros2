"""New-root preparation and detached recovery; no services or robot access."""
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from studica_robot_platform import updates

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('offline_installer', ROOT / 'scripts/prepare_minimal_root.py')
INSTALLER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(INSTALLER)
DEVICE = ROOT / 'contracts/robot-configuration-v1/device.example.json'
CALIBRATION = ROOT / 'contracts/robot-configuration-v1/calibration.example.json'


def test_new_root_is_disabled_and_configuration_bound(tmp_path):
    output = tmp_path / 'image'
    report = INSTALLER.prepare(output, DEVICE, CALIBRATION)
    assert report['activation_authorized'] is False
    assert report['services_enabled'] is False
    assert not list(output.rglob('*.wants'))
    assert not (output / 'opt/studica/current').exists()
    assert 'ROS_DOMAIN_ID=78' in (output / 'etc/studica/minimal.env').read_text()
    import hashlib
    for name, digest in report['files'].items():
        assert hashlib.sha256((output / name).read_bytes()).hexdigest() == digest
    assert (output / 'etc/studica/calibration.json').stat().st_mode & 0o777 == 0o640
    recovery = (output / 'etc/systemd/system/studica-minimal-recovery.service').read_text()
    assert ('Environment=PYTHONPATH=/opt/studica/maintenance/install/'
            'local/lib/python3.10/dist-packages') in recovery
    command = next(line for line in recovery.splitlines() if line.startswith('ExecStart='))
    assert '/opt/studica/current' not in command
    original = (output / 'etc/studica/calibration.json').read_bytes()
    with pytest.raises(ValueError, match='new offline'):
        INSTALLER.prepare(output, DEVICE, CALIBRATION)
    assert (output / 'etc/studica/calibration.json').read_bytes() == original


@pytest.mark.parametrize('case', ['existing', 'symlink', 'parent_link', 'simulation', 'wrong_calibration'])
def test_invalid_preparation_preserves_inputs(tmp_path, case):
    output = tmp_path / 'image'
    device, calibration = json.loads(DEVICE.read_text()), json.loads(CALIBRATION.read_text())
    if case == 'existing':
        output.mkdir()
    elif case == 'symlink':
        output.symlink_to(tmp_path / 'absent')
    elif case == 'parent_link':
        (tmp_path / 'link').symlink_to(tmp_path, target_is_directory=True)
        output = tmp_path / 'link/image'
    elif case == 'simulation':
        device['environment'] = 'simulation'
    else:
        calibration['device_id'] = 'wrong-robot'
    d, c = tmp_path / 'device.json', tmp_path / 'calibration.json'
    d.write_text(json.dumps(device))
    c.write_text(json.dumps(calibration))
    before = d.read_bytes(), c.read_bytes()
    with pytest.raises(ValueError):
        INSTALLER.prepare(output, d, c)
    assert before == (d.read_bytes(), c.read_bytes())
    if case in ('simulation', 'wrong_calibration'):
        assert not output.exists()


@pytest.mark.parametrize('terminal', [False, True])
def test_detached_maintenance_recovers_broken_candidate(tmp_path, terminal):
    releases = tmp_path / 'releases'
    old, new = releases / 'old', releases / 'new'
    old.mkdir(parents=True)
    new.mkdir()
    # Candidate Python cannot import; the copied maintenance code must suffice.
    (new / 'rclpy.py').write_text("raise RuntimeError('broken candidate ROS')\n")
    (new / 'studica_robot_platform.py').write_text("raise RuntimeError('broken candidate')\n")
    current = tmp_path / 'current'
    current.symlink_to(old)
    state, lock = tmp_path / 'state', tmp_path / 'lock'
    updates.prepare_activation('new', state, releases, current, new)
    updates.create_maintenance_lock(state, lock)
    updates.switch_current(current, new)
    if terminal:
        updates.finalize_activation(state, 'ACTIVE_HEALTHY', retain_completion=True)
    maintenance = tmp_path / 'maintenance'
    maintenance.mkdir()
    shutil.copytree(ROOT / 'studica_robot_platform', maintenance / 'studica_robot_platform',
                    ignore=shutil.ignore_patterns('__pycache__'))
    shutil.copyfile(ROOT / 'scripts/studica_update_agent.py', maintenance / 'agent.py')
    harness = maintenance / 'recover_fixture.py'
    harness.write_text("""
import pathlib
import sys
from types import SimpleNamespace
import agent
root = pathlib.Path(sys.argv[1])
agent.CURRENT_RELEASE = root / 'current'
agent.RELEASES_ROOT = root / 'releases'
agent.MAINTENANCE_LOCK = root / 'lock'
def stopped(command, **kwargs):
    assert command == ['/usr/bin/systemctl', 'show', '--property=ActiveState', '--value',
                       'studica-minimal.service']
    return SimpleNamespace(stdout='inactive')
agent.subprocess.run = stopped
print(agent.recover(root / 'state', 'minimal'))
print(agent.recover(root / 'state', 'minimal'))
assert 'rclpy' not in sys.modules
""")
    result = subprocess.run([sys.executable, str(harness), str(tmp_path)], cwd=new,
                            env={'PATH': '/usr/bin:/bin', 'HOME': str(tmp_path),
                                 'PYTHONPATH': str(maintenance) + ':' + str(new), 'PYTHONDONTWRITEBYTECODE': '1'},
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    assert current.resolve() == (new if terminal else old)
    assert not lock.exists()
    assert not (state / 'activation.json').exists()
    assert 'no interrupted activation' in result.stdout


@pytest.mark.parametrize('change', ['content', 'manifest', 'mode', 'extra', 'missing', 'link', 'directory'])
def test_verify_offline_tree_rejects_drift(tmp_path, change):
    output = tmp_path / 'image'
    report = INSTALLER.prepare(output, DEVICE, CALIBRATION)
    assert INSTALLER.verify(output, DEVICE, CALIBRATION) == report
    target = output / 'etc/studica/minimal.env'
    if change == 'content':
        target.write_text('ROS_DOMAIN_ID=99\n')
    elif change == 'manifest':
        (output / 'OFFLINE_PREPARATION.json').write_text('{}')
    elif change == 'mode':
        target.chmod(0o666)
    elif change == 'extra':
        (output / 'unexpected').touch()
    elif change == 'missing':
        target.unlink()
    elif change == 'link':
        target.unlink()
        target.symlink_to(DEVICE)
    else:
        (output / 'etc/studica').chmod(0o777)
    with pytest.raises(ValueError):
        INSTALLER.verify(output, DEVICE, CALIBRATION)
    assert output.exists()


def test_model_bound_policy_preparation_and_verification(tmp_path):
    output = tmp_path / 'image'
    report = INSTALLER.prepare(output, DEVICE, CALIBRATION, model_id='stack_4wd')
    selection = json.loads((output / 'etc/studica/model-selection.json').read_text())
    assert selection['configuration_sha256'] == report['configuration_sha256']
    assert selection['motion_authorized'] is False
    assert INSTALLER.verify(output, DEVICE, CALIBRATION, model_id='stack_4wd') == report
    with pytest.raises(ValueError):
        INSTALLER.verify(output, DEVICE, CALIBRATION)
