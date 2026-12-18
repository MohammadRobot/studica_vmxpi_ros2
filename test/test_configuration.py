"""Offline composition: no ROS graph or hardware access."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
from studica_robot_platform.configuration import compose

ROOT = Path(__file__).resolve().parents[1]


def inputs(profile='studica_stack_4wd'):
    device = json.loads((ROOT / 'contracts/robot-configuration-v1/device.example.json').read_text())
    calibration = json.loads((ROOT / 'contracts/robot-configuration-v1/calibration.example.json').read_text())
    device['robot_profile'] = calibration['robot_profile'] = profile
    return device, calibration


def export(device, calibration):
    return compose(ROOT / 'bringup/config/profiles', device, calibration,
                   ROOT / 'bringup/launch/profile_validation.py')


@pytest.mark.parametrize('profile,count', [
    ('worldskills_amr_2wd', 2),
    ('robot_4wd', 4),
    ('studica_stack_4wd', 4),
    ('worldskills_amr_mecanum', 4),
    ('worldskills_amr_omni', 4),
])
def test_profiles(profile, count):
    device, calibration = inputs(profile)
    _, result = export(device, calibration)
    assert len(result['drive']['motors']) == len(result['drive']['joints']) == count
    assert result['motion_authorized'] is False
    assert result['qualification'] == 'unqualified'
    assert result['software']['runtime_revision'] is None


def test_simulation_only_profile_cannot_be_exported_for_hardware():
    device, calibration = inputs('studica_x_drive')
    device['environment'] = 'hardware'
    with pytest.raises(ValueError, match='simulation-only profile cannot use hardware'):
        export(device, calibration)

    device['environment'] = 'simulation'
    _, result = export(device, calibration)
    assert result['environment'] == 'simulation'
    assert result['profile_id'] == 'studica_x_drive'
    assert result['motion_authorized'] is False


def test_digest_stability_and_sensitivity():
    device, calibration = inputs()
    _, original = export(device, calibration)
    assert export(dict(reversed(list(device.items()))), calibration)[1] == original
    calibration['controller_corrections']['left_wheel_radius_multiplier'] = 1.01
    effective, changed = export(device, calibration)
    assert changed['configuration_sha256'] != original['configuration_sha256']
    assert changed['profile_sha256'] == original['profile_sha256']
    assert effective['controllers']['robot_base_controller']['ros__parameters'][
        'left_wheel_radius_multiplier'] == 1.01
    assert export(*inputs())[1] == original  # Source profile was not rewritten.


@pytest.mark.parametrize('key,value', [
    ('domain_id', True), ('domain_id', 101), ('robot_profile', '../studica_stack_4wd'),
    ('use_lidar', 'yes'), ('environment', 'unknown')])
def test_invalid_device(key, value):
    device, calibration = inputs()
    device[key] = value
    with pytest.raises(ValueError):
        export(device, calibration)


@pytest.mark.parametrize('correction', [
    {'cmd_vel_timeout': 5}, {'left_wheel_radius_multiplier': float('nan')},
    {'left_wheel_radius_multiplier': True}, {'left_wheel_radius_multiplier': 0.1}])
def test_calibration_cannot_change_safety_or_use_invalid_values(correction):
    device, calibration = inputs()
    calibration['controller_corrections'] = correction
    with pytest.raises(ValueError):
        export(device, calibration)


def test_wrong_device_and_holonomic_corrections_rejected():
    device, calibration = inputs()
    other = deepcopy(calibration)
    other['device_id'] = 'another-robot'
    with pytest.raises(ValueError):
        export(device, other)
    device, calibration = inputs('worldskills_amr_mecanum')
    calibration['controller_corrections'] = {'left_wheel_radius_multiplier': 1.0}
    with pytest.raises(ValueError):
        export(device, calibration)


@pytest.mark.parametrize('name', ['worldskills_amr_2wd', 'studica_stack_4wd'])
def test_handoff_fixtures_match_generator(name):
    device, calibration = inputs(name)
    if name == 'worldskills_amr_2wd':
        device['environment'] = 'simulation'
    expected = json.loads((ROOT / 'contracts/robot-configuration-v1' / (name + '.fixture.json')).read_text())
    assert export(device, calibration)[1] == expected


def test_physical_x_drive_export_is_unqualified_and_keeps_titan_mapping():
    device, calibration = inputs('studica_x_drive_hw')
    effective, metadata = export(device, calibration)
    assert metadata['qualification'] == 'unqualified'
    assert metadata['motion_authorized'] is False
    assert metadata['drive']['layout'] == 'omni'
    hw = effective['profile']['hardware']
    assert hw['can_id'] == 42
    assert hw['ticks_per_rotation'] == hw['titan_encoder_cpr'] == 1464
    assert hw['control_mode'] == 'velocity_pid'
    assert hw['pid'] == {'type': 'mcv2', 'sensitivity': 5, 'require_supported': True}
    assert hw['wheel_radius_calibrated'] is hw['independent_stop_verified'] is False
    for slot, channel in [('left_front', 2), ('left_rear', 3), ('right_front', 0), ('right_rear', 1)]:
        assert hw[slot + '_motor'] == channel
        assert hw['invert_' + slot + '_motor'] is slot.startswith('right')
        assert hw['invert_' + slot + '_encoder'] is False
    device['environment'] = 'simulation'
    with pytest.raises(ValueError, match='hardware-only'):
        export(device, calibration)
