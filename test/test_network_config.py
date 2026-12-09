"""Offline network contracts; no system network changes."""
from copy import deepcopy
import configparser
import importlib.util
import json
from pathlib import Path
import stat

import pytest

from studica_robot_platform.network_config import classroom, export, keyfile, render, verify


ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'contracts/network-configuration-v1/network.example.json'
DEVICE = ROOT / 'contracts/robot-configuration-v1/device.example.json'
CALIBRATION = DEVICE.with_name('calibration.example.json')


@pytest.fixture
def inputs():
    return json.loads(NETWORK.read_text()), json.loads(DEVICE.read_text())


def second(network):
    other = deepcopy(network)
    other.update(device_id='classroom-02', hostname='robot-02', domain_id=79)
    other['hotspot'].update(ssid='Studica-02', address='192.168.81.1/24')
    return other


@pytest.mark.parametrize('mode', ['ethernet', 'wifi', 'hotspot'])
def test_network_manager_candidates(inputs, mode):
    network, device = inputs
    network['preferred_mode'] = mode
    files, receipt = render(network, device)
    assert receipt['preferred_mode'] == mode
    assert receipt['activation_authorized'] is False
    assert set(receipt['credentials_required']) == {'wifi', 'hotspot'}
    for name in ('ethernet', 'wifi', 'hotspot'):
        config = configparser.ConfigParser(interpolation=None)
        config.read_string(files[f'candidates/{name}.nmconnection'].decode())
        assert config['connection']['autoconnect'] == 'false'
        assert config['ipv6']['method'] == 'disabled'
        assert config['ipv4']['method'] == ('shared' if name == 'hotspot' else 'auto')
        if name != 'ethernet':
            assert config['wifi']['powersave'] == '2'
            assert config['wifi-security']['key-mgmt'] == 'wpa-psk'
            assert config['wifi-security']['psk-flags'] == '2'
            assert 'psk' not in config['wifi-security']
    assert files == render(network, device)[0]


@pytest.mark.parametrize('change', [
    {'domain_id': True}, {'domain_id': 0}, {'domain_id': 101},
    {'hostname': 'robot_01'}, {'device_id': '../robot'}, {'preferred_mode': 'auto'},
    {'wifi': {'interface': 'wlan0', 'ssid': 'abc\n[connection]'}},
    {'wifi': {'interface': 'wlan0', 'ssid': 'X' * 33}},
    {'wifi': {'interface': 'wlan0', 'ssid': 'classroom', 'psk': 'not-accepted'}},
    {'hotspot': {'interface': 'wlan0', 'ssid': 'Classroom', 'address': '192.168.80.1/24'}},
    {'hotspot': {'interface': 'wlan0', 'ssid': 'AP', 'address': '192.168.80.0/24'}},
    {'hotspot': {'interface': 'wlan0', 'ssid': 'AP', 'address': '8.8.8.1/24'}},
    {'hotspot': {'interface': 'wlan0', 'ssid': 'AP', 'address': '192.168.80.1/16'}},
    {'ethernet': {'interface': 'lo'}},
    {'ethernet': {'interface': 'wlan0'}},
])
def test_invalid_network(inputs, change):
    network, device = inputs
    network.update(change)
    with pytest.raises(ValueError):
        render(network, device)


@pytest.mark.parametrize('change', [{'domain_id': 79}, {'device_id': 'wrong-robot'},
                                    {'environment': 'simulation'}, {'schema_version': True}])
def test_reject_mismatched_identity(inputs, change):
    network, device = inputs
    device.update(change)
    with pytest.raises(ValueError, match='match the hardware device'):
        render(network, device)


def test_reject_null_device(inputs):
    with pytest.raises(ValueError):
        render(inputs[0], None)


def test_classroom_domains_and_reserved_identities(inputs):
    network, _ = inputs
    other = second(network)
    assert classroom([network, other], [20, 21])['domains'] == [20, 21, 78, 79]
    for key in ('device_id', 'hostname', 'domain_id', 'hotspot'):
        bad = deepcopy(other)
        bad[key] = deepcopy(network[key])
        with pytest.raises(ValueError, match='duplicate'):
            classroom([network, bad], [20, 21])
    with pytest.raises(ValueError, match='duplicate ROS domain'):
        classroom([network, other], [78])
    with pytest.raises(ValueError, match='duplicate simulation domain'):
        classroom([network, other], [20, 20])
    other['hotspot']['ssid'] = 'Other classroom'
    network['wifi']['ssid'] = 'Other classroom'
    with pytest.raises(ValueError, match='conflicts'):
        classroom([network, other], [20])


def test_ssid_uses_unambiguous_utf8_byte_list(inputs):
    network, _ = inputs
    network['wifi']['ssid'] = 'Café; 1'
    data = keyfile(network, 'wifi').decode()
    assert 'ssid=67;97;102;195;169;59;32;49;' in data


def test_export_and_verify_tamper_permissions_and_existing_path(inputs, tmp_path):
    network, device = inputs
    output = tmp_path / 'review'
    receipt = export(output, network, device)
    assert verify(output, network, device) == receipt
    assert stat.S_IMODE(output.stat().st_mode) == 0o700
    ethernet = output / 'candidates/ethernet.nmconnection'
    original = ethernet.read_bytes()
    assert stat.S_IMODE(ethernet.stat().st_mode) == 0o600
    with pytest.raises(ValueError, match='new directory'):
        export(output, network, device)
    assert ethernet.read_bytes() == original
    ethernet.chmod(0o644)
    with pytest.raises(ValueError, match='permissions'):
        verify(output, network, device)
    ethernet.chmod(0o600)
    ethernet.write_bytes(original + b'# changed')
    with pytest.raises(ValueError, match='content'):
        verify(output, network, device)
    ethernet.unlink()
    ethernet.symlink_to(output / 'network.json')
    with pytest.raises(ValueError, match='symlinks'):
        verify(output, network, device)


def test_optional_network_binding_in_offline_policy(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'prepare_network_policy', ROOT / 'scripts/prepare_minimal_root.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    output = tmp_path / 'root'
    report = module.prepare(output, DEVICE, CALIBRATION, network_path=NETWORK)
    assert report['network_review']['activation_authorized'] is False
    assert not (output / 'etc/NetworkManager').exists()
    candidate = output / 'etc/studica/network-review'
    assert verify(candidate, json.loads(NETWORK.read_text()),
                  json.loads(DEVICE.read_text())) == report['network_review']
    assert module.verify(output, DEVICE, CALIBRATION, network_path=NETWORK) == report
    with pytest.raises(ValueError, match='differs'):
        module.verify(output, DEVICE, CALIBRATION)


def test_optional_libnm_offline_parser(inputs):
    gi = pytest.importorskip('gi')
    try:
        gi.require_version('NM', '1.0')
    except ValueError:
        pytest.skip('NetworkManager introspection not installed')
    from gi.repository import GLib, NM
    network, _ = inputs
    network['wifi']['ssid'] = 'Café; 1'
    for mode in ('ethernet', 'wifi', 'hotspot'):
        content = keyfile(network, mode).decode()
        parsed = GLib.KeyFile()
        parsed.load_from_data(content, len(content.encode()), GLib.KeyFileFlags.NONE)
        connection = NM.keyfile_read(parsed, '/tmp', NM.KeyfileHandlerFlags.NONE)
        assert connection.verify()
        assert not connection.get_setting_connection().get_autoconnect()
        assert connection.get_setting_ip4_config().get_method() == ('shared' if mode == 'hotspot' else 'auto')
        if mode != 'ethernet':
            assert bytes(connection.get_setting_wireless().get_ssid().get_data()).decode() == network[mode]['ssid']
            assert not connection.get_setting_wireless_security().get_psk()
