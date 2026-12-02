"""Catalog metadata and model selection are offline, never activation authority."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
from studica_robot_platform.catalog import describe, load_catalog, select
from studica_robot_platform.configuration import digest

ROOT = Path(__file__).resolve().parents[1]
CATALOG = ROOT / 'catalog/ground-robots-v1.json'
PROFILES = ROOT / 'bringup/config/profiles'
VALIDATOR = ROOT / 'bringup/launch/profile_validation.py'
CONTRACT = ROOT / 'contracts/robot-configuration-v1'


def inputs(profile):
    device = json.loads((CONTRACT / 'device.example.json').read_text())
    calibration = json.loads((CONTRACT / 'calibration.example.json').read_text())
    device['robot_profile'] = calibration['robot_profile'] = profile
    return device, calibration


def test_catalog_lists_complete_reference_profiles_and_pending_vendor_models():
    catalog = load_catalog(CATALOG)
    report = describe(catalog, PROFILES)
    candidates = {m['profile_id'] for m in report['models']
                  if m['configuration_status'] == 'offline_candidate'}
    assert candidates == {p.name for p in PROFILES.iterdir() if p.is_dir()}
    assert {m['product_code'] for m in report['models'] if m['product_code']} == {
        '70225', '70222', '70223', '70225B', '70405'}
    assert len([m for m in report['models'] if m['model_id'].startswith('shanghai_')]) == 4
    assert all(m['qualification'] == 'unqualified' and not m['motion_authorized']
               for m in report['models'])


@pytest.mark.parametrize('profile', ['stack_4wd', 'class_2wd', 'class_4wd', 'class_mecanum', 'class_omni'])
def test_select_binds_model_and_configuration_without_activation(profile):
    catalog = load_catalog(CATALOG)
    device, calibration = inputs(profile)
    before = deepcopy((device, calibration))
    _, configuration, selection = select(catalog, profile, device, calibration, PROFILES, VALIDATOR)
    assert selection['profile_id'] == configuration['profile_id'] == profile
    assert selection['configuration_sha256'] == configuration['configuration_sha256']
    assert selection['catalog_sha256'] == digest(catalog)
    assert selection['qualification'] == 'unqualified'
    assert not selection['motion_authorized']
    assert (device, calibration) == before
    assert select(catalog, profile, device, calibration, PROFILES, VALIDATOR)[2] == selection


@pytest.mark.parametrize('name', ['studica_70222', 'studica_70405', 'shanghai_x_drive', 'unknown'])
def test_pending_or_unknown_models_cannot_export(name):
    with pytest.raises(ValueError):
        select(load_catalog(CATALOG), name, *inputs('stack_4wd'), PROFILES, VALIDATOR)


def test_mismatched_device_and_calibration_rejected():
    catalog = load_catalog(CATALOG)
    device, calibration = inputs('class_2wd')
    with pytest.raises(ValueError, match='device profile'):
        select(catalog, 'stack_4wd', device, calibration, PROFILES, VALIDATOR)
    calibration['robot_profile'] = 'stack_4wd'
    with pytest.raises(ValueError, match='calibration belongs'):
        select(catalog, 'class_2wd', device, calibration, PROFILES, VALIDATOR)


def test_uninstalled_profiles_stay_visible_but_unavailable(tmp_path):
    report = describe(load_catalog(CATALOG), tmp_path)
    assert all(m['configuration_status'] != 'offline_candidate' for m in report['models'])
    with pytest.raises(ValueError, match='no available'):
        select(load_catalog(CATALOG), 'stack_4wd', *inputs('stack_4wd'), tmp_path, VALIDATOR)


@pytest.mark.parametrize('change', ['duplicate', 'escape', 'promotion', 'kit_profile', 'schema'])
def test_invalid_catalog_rejected(tmp_path, change):
    catalog = load_catalog(CATALOG)
    if change == 'duplicate':
        catalog['models'].append(deepcopy(catalog['models'][0]))
    elif change == 'escape':
        catalog['models'][0]['profile_id'] = '../stack_4wd'
    elif change == 'promotion':
        catalog['models'][0]['motion_authorized'] = True
    elif change == 'kit_profile':
        next(m for m in catalog['models'] if m['kind'] == 'kit')['profile_id'] = 'stack_4wd'
    else:
        catalog['schema'] = 'studica.robot-catalog/2'
    path = tmp_path / 'bad.json'
    path.write_text(json.dumps(catalog))
    with pytest.raises(ValueError):
        load_catalog(path)


def test_catalog_supports_colcon_symlink_install_assets(tmp_path):
    profile = tmp_path / 'stack_4wd'
    profile.mkdir()
    for name in ('robot_profile.yaml', 'robot_controllers.yaml'):
        (profile / name).symlink_to(PROFILES / 'stack_4wd' / name)
    catalog = load_catalog(CATALOG)
    report = describe(catalog, tmp_path)
    assert next(m for m in report['models'] if m['model_id'] == 'stack_4wd')[
        'configuration_status'] == 'offline_candidate'
    assert select(catalog, 'stack_4wd', *inputs('stack_4wd'), tmp_path, VALIDATOR)[2][
        'motion_authorized'] is False
