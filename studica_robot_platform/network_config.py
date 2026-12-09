"""
Offline NetworkManager candidates and classroom identity checks.

No D-Bus, nmcli, process launch, credential storage or activation authority.
"""
import hashlib
import ipaddress
import json
from pathlib import Path
import re
import shutil
import stat
import tempfile
import uuid

from studica_robot_platform.configuration import digest, exact


MODES = ('ethernet', 'wifi', 'hotspot')
PRIVATE = tuple(ipaddress.ip_network(net) for net in
                ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))


def domain(value):
    if type(value) is not int or not 1 <= value <= 100:
        raise ValueError('classroom domain_id must be an integer in 1..100')
    return value


def identifier(value, pattern, label):
    if not isinstance(value, str) or not re.fullmatch(pattern, value):
        raise ValueError(f'invalid {label}')
    return value


def interface(value):
    identifier(value, r'[A-Za-z0-9][A-Za-z0-9_.-]{0,14}', 'interface')
    if value == 'lo':
        raise ValueError('physical network cannot use loopback')
    return value


def ssid(value):
    if not isinstance(value, str) or not value or not value.isprintable():
        raise ValueError('SSID must be a nonempty printable string')
    try:
        raw = value.encode('utf-8')
    except UnicodeError as error:
        raise ValueError('invalid SSID encoding') from error
    if len(raw) > 32:
        raise ValueError('SSID exceeds 32 bytes')
    # Keyfile byte-list syntax avoids ambiguity, escaping and line injection.
    return ''.join(f'{byte};' for byte in raw)


def hotspot_address(value):
    if not isinstance(value, str):
        raise ValueError('hotspot address must be an IPv4 interface string')
    address = ipaddress.IPv4Interface(value)
    if (str(address) != value or address.network.prefixlen != 24
            or not any(address.network.subnet_of(net) for net in PRIVATE)
            or address.ip in (address.network.network_address, address.network.broadcast_address)):
        raise ValueError('hotspot requires a canonical private /24 host address')
    return address


def validate(network, device=None):
    exact(network, ['schema_version', 'device_id', 'hostname', 'domain_id',
                    'preferred_mode', 'ethernet', 'wifi', 'hotspot'], 'network')
    if type(network['schema_version']) is not int or network['schema_version'] != 1:
        raise ValueError('unsupported network schema')
    identifier(network['device_id'], r'[a-z][a-z0-9_-]{0,63}', 'device_id')
    identifier(network['hostname'], r'[a-z][a-z0-9-]{0,61}[a-z0-9]|[a-z]', 'hostname')
    domain(network['domain_id'])
    if network['preferred_mode'] not in MODES:
        raise ValueError('preferred_mode must be ethernet, wifi or hotspot')
    exact(network['ethernet'], ['interface'], 'ethernet')
    exact(network['wifi'], ['interface', 'ssid'], 'wifi')
    exact(network['hotspot'], ['interface', 'ssid', 'address'], 'hotspot')
    wired = interface(network['ethernet']['interface'])
    radio = interface(network['wifi']['interface'])
    if wired == radio or interface(network['hotspot']['interface']) != radio:
        raise ValueError('Ethernet and Wi-Fi differ; client and hotspot use the same radio')
    ssid(network['wifi']['ssid'])
    ssid(network['hotspot']['ssid'])
    if network['wifi']['ssid'] == network['hotspot']['ssid']:
        raise ValueError('hotspot and classroom router SSIDs must differ')
    hotspot_address(network['hotspot']['address'])
    if device is not None:
        if (not isinstance(device, dict) or type(device.get('schema_version')) is not int
                or device['schema_version'] != 1 or device.get('environment') != 'hardware'
                or device.get('device_id') != network['device_id']
                or type(device.get('domain_id')) is not int
                or device['domain_id'] != network['domain_id']):
            raise ValueError('network identity/domain must match the hardware device record')
    return network


def classroom(networks, simulation_domains=()):
    if not networks:
        raise ValueError('at least one robot network plan is required')
    domains = set()
    for value in simulation_domains:
        value = domain(value)
        if value in domains:
            raise ValueError('duplicate simulation domain')
        domains.add(value)
    seen = {key: set() for key in ('device_id', 'hostname', 'hotspot_ssid', 'hotspot_subnet')}
    for network in networks:
        validate(network)
        if network['domain_id'] in domains:
            raise ValueError('duplicate ROS domain')
        domains.add(network['domain_id'])
        values = {'device_id': network['device_id'], 'hostname': network['hostname'],
                  'hotspot_ssid': network['hotspot']['ssid'],
                  'hotspot_subnet': str(hotspot_address(network['hotspot']['address']).network)}
        for key, value in values.items():
            if value in seen[key]:
                raise ValueError(f'duplicate {key}')
            seen[key].add(value)
    # A robot hotspot must not impersonate a classroom router in the plan.
    if seen['hotspot_ssid'] & {network['wifi']['ssid'] for network in networks}:
        raise ValueError('hotspot SSID conflicts with a classroom router')
    return {'robots': len(networks), 'domains': sorted(domains),
            'evidence_scope': 'offline_inventory', 'activation_authorized': False}


def keyfile(network, mode):
    validate(network)
    if mode not in MODES:
        raise ValueError('unknown network mode')
    profile = network[mode]
    name = f"studica-{network['device_id']}-{mode}"
    connection_uuid = uuid.uuid5(uuid.NAMESPACE_URL, 'studica-network-v1/' + name)
    sections = [
        '[connection]', f'id={name}', f'uuid={connection_uuid}',
        'type=' + ('ethernet' if mode == 'ethernet' else 'wifi'),
        f"interface-name={profile['interface']}", 'autoconnect=false', '',
    ]
    if mode == 'ethernet':
        sections += ['[ethernet]', '']
    else:
        sections += ['[wifi]', 'mode=' + ('ap' if mode == 'hotspot' else 'infrastructure'),
                     'ssid=' + ssid(profile['ssid']), 'powersave=2', '',
                     '[wifi-security]', 'key-mgmt=wpa-psk', 'proto=rsn;',
                     'psk-flags=2', '']
    if mode == 'hotspot':
        sections += ['[ipv4]', 'method=shared', f"address1={profile['address']}",
                     'never-default=true', '']
    else:
        sections += ['[ipv4]', 'method=auto', '']
    sections += ['[ipv6]', 'method=disabled', '']
    return '\n'.join(sections).encode('utf-8')


def render(network, device):
    if not isinstance(device, dict):
        raise ValueError("hardware device record required")
    validate(network, device)
    files = {f'candidates/{mode}.nmconnection': keyfile(network, mode) for mode in MODES}
    files['network.json'] = (json.dumps(network, indent=2, sort_keys=True) + '\n').encode()
    receipt = {
        'schema': 'studica.network-review/1', 'evidence_scope': 'offline_candidate',
        'device_id': network['device_id'], 'domain_id': network['domain_id'],
        'hostname': network['hostname'], 'preferred_mode': network['preferred_mode'],
        'network_sha256': digest(network), 'device_sha256': digest(device),
        'credentials_required': ['wifi', 'hotspot'], 'activation_authorized': False,
        'files': {name: hashlib.sha256(content).hexdigest() for name, content in files.items()},
    }
    files['receipt.json'] = (json.dumps(receipt, indent=2, sort_keys=True) + '\n').encode()
    return files, receipt


def export(output, network, device):
    files, receipt = render(network, device)
    output = Path(output).absolute()
    if output.exists() or output.is_symlink() or output.parent.resolve() != output.parent:
        raise ValueError('output must be a new directory in a real parent')
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        root = Path(temporary) / 'review'
        root.mkdir(mode=0o700)
        (root / 'candidates').mkdir(mode=0o700)
        for name, content in files.items():
            path = root / name
            path.write_bytes(content)
            path.chmod(0o600)
        shutil.copytree(root, output)
    return receipt


def verify(output, network, device):
    files, receipt = render(network, device)
    output = Path(output).absolute()
    if output.resolve() != output or not output.is_dir():
        raise ValueError('review directory must be a real directory')
    entries = {str(path.relative_to(output)): path for path in output.rglob('*')}
    if set(entries) != set(files) | {'candidates'}:
        raise ValueError('review inventory differs from expected inputs')
    for name, path in entries.items():
        if path.is_symlink():
            raise ValueError('review may not contain symlinks')
        mode = stat.S_IMODE(path.stat().st_mode)
        if name == 'candidates':
            if not path.is_dir() or mode != 0o700:
                raise ValueError('unexpected candidate directory permissions')
        elif not path.is_file() or mode != 0o600 or path.read_bytes() != files[name]:
            raise ValueError(f'review content or permissions differ: {name}')
    if stat.S_IMODE(output.stat().st_mode) != 0o700:
        raise ValueError('unexpected review directory permissions')
    return receipt
