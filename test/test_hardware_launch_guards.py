"""Validate launch decisions without executing any action or hardware process."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
import pytest

PATH = Path(__file__).resolve().parents[1] / 'bringup/launch/_robot_runtime.launch.py'
SPEC = importlib.util.spec_from_file_location('guarded_runtime', PATH)
RUNTIME = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RUNTIME)


def test_hardware_simulated_clock_rejected_before_profile_resolution():
    context = LaunchContext()
    context.launch_configurations.update(robot_profile='studica_stack_4wd', use_hardware='true',
                                         use_imu_odometry='true', use_sim_time='true')
    with pytest.raises(ValueError, match='use_sim_time'):
        RUNTIME._set_runtime_controller_file(context)


def test_spawner_success_continues_and_failure_stops_session():
    assert RUNTIME._hardware_spawner_exited(SimpleNamespace(returncode=0), None) == []
    assert len(RUNTIME._hardware_spawner_exited(SimpleNamespace(returncode=1), None)) == 1


def test_x_drive_blocks_uncommissioned_launch_and_direct_hardware_xacro(monkeypatch):
    from profile_validation import validate_profile_for_launch
    import xacro

    root = PATH.parents[2]
    name = 'studica_x_drive_hw'
    monkeypatch.delenv('STUDICA_PROFILE_ROOT', raising=False)
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', lambda _: str(root))
    with pytest.raises(RuntimeError, match='independent_stop_verified'):
        validate_profile_for_launch(str(root / 'bringup'), name, use_hardware=True)
    profile = root / 'bringup/config/profiles' / name / 'robot_profile.yaml'
    urdf = root / 'description/urdf/robot.urdf.xacro'
    with pytest.raises(xacro.XacroException, match='commissioning pending'):
        xacro.process_file(str(urdf), mappings={'profile_file': str(profile), 'use_hardware': 'true'})
    with pytest.raises(xacro.XacroException, match='Hardware-only'):
        xacro.process_file(str(urdf), mappings={'profile_file': str(profile), 'use_gz_sim': 'true'})


def test_x_drive_controller_and_lateral_odometry(monkeypatch):
    import math

    from _launch_helpers import _hardware_ekf_config, _profile_assets
    import yaml

    monkeypatch.delenv('STUDICA_PROFILE_ROOT', raising=False)
    monkeypatch.setattr('_launch_helpers.get_package_share_directory', lambda _: str(PATH.parents[2] / 'bringup'))
    name = 'studica_x_drive_hw'
    profile, config = _profile_assets(name, control_rate_hz=25, enable_odom_tf=False)
    assert yaml.safe_load(Path(profile).read_text())['drive']['wheel_radius_m'] == 0.05
    params = yaml.safe_load(Path(config).read_text())
    assert params['controller_manager']['ros__parameters']['update_rate'] == 25
    drive = params['omni_base_controller']['ros__parameters']
    assert drive['kinematics.wheels_radius'] == pytest.approx(0.05 * math.sqrt(2))
    assert drive['kinematics.sum_of_robot_center_projection_on_X_Y_axis'] == 0.26
    assert drive['reference_timeout'] == 0.36
    assert drive['enable_odom_tf'] is False
    for profile_id, lateral in [(name, True), ('studica_stack_4wd', False)]:
        ekf = yaml.safe_load(Path(_hardware_ekf_config(profile_id, config)).read_text())
        mask = ekf['hardware_odometry_filter']['ros__parameters']['odom0_config']
        assert mask[6:8] == [True, lateral]


@pytest.mark.parametrize('field', ['wheel_radius_calibrated', 'independent_stop_verified'])
def test_x_drive_requires_both_commissioning_checks(tmp_path, monkeypatch, field):
    from profile_validation import validate_profile_for_launch
    import xacro
    import yaml

    # Offline expansion only. Keep the candidate on disk unchanged.
    name = 'studica_x_drive_hw'
    root = PATH.parents[2]
    source = root / 'bringup/config/profiles' / name
    target = tmp_path / name
    target.mkdir()
    profile = yaml.safe_load((source / 'robot_profile.yaml').read_text())
    hw = profile['hardware']
    hw[field] = True
    path = target / 'robot_profile.yaml'
    path.write_text(yaml.safe_dump(profile))
    (target / 'robot_controllers.yaml').write_bytes((source / 'robot_controllers.yaml').read_bytes())
    monkeypatch.setenv('STUDICA_PROFILE_ROOT', str(tmp_path))
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', lambda _: str(root))
    with pytest.raises(RuntimeError, match='commissioning pending'):
        validate_profile_for_launch(str(root), name, use_hardware=True)
    with pytest.raises(xacro.XacroException, match='commissioning pending'):
        xacro.process_file(str(root / 'description/urdf/robot.urdf.xacro'),
                           mappings={'profile_file': str(path), 'use_hardware': 'true'})


def test_offline_x_drive_urdf_preserves_physical_encoder_parameters(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET

    import xacro
    import yaml

    # Synthetic input for static XML inspection. No launch, node or device access.
    root = PATH.parents[2]
    profile = root / 'bringup/config/profiles/studica_x_drive_hw/robot_profile.yaml'
    candidate = yaml.safe_load(profile.read_text())
    candidate['hardware'].update(wheel_radius_calibrated=True, independent_stop_verified=True)
    fixture = tmp_path / 'fixture.yaml'
    fixture.write_text(yaml.safe_dump(candidate))
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', lambda _: str(root))
    xml = xacro.process_file(str(root / 'description/urdf/robot.urdf.xacro'),
                             mappings={'profile_file': str(fixture), 'use_hardware': 'true'})
    control = ET.fromstring(xml.toxml()).find('ros2_control')
    assert control.findtext('hardware/plugin') == 'studica_vmxpi_ros2/VmxSystemHardware'
    params = {p.get('name'): p.text for p in control.findall('hardware/param')}
    assert params['control_mode'] == 'velocity_pid'
    assert params['titan_encoder_cpr'] == params['ticks_per_rotation'] == '1464'
    assert float(params['wheel_radius']) == 0.05
    assert {j.get('name') for j in control.findall('joint')} == {
        'front_left_wheel_joint', 'front_right_wheel_joint',
        'rear_left_wheel_joint', 'rear_right_wheel_joint'}
