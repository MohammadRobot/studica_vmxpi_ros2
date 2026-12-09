"""Local credential-bearing candidate generation, never installs live profiles."""
import hashlib
import json
import os
from pathlib import Path
import re
import stat

from studica_robot_platform.network_config import MODES, render
from studica_robot_platform.networkmanager_backend import public_digest


def psk(secret, ssid, *, hotspot=False):
    """Convert WPA2 passphrase to the standard 256-bit PSK without logging it."""
    if not isinstance(secret, str):
        raise ValueError('invalid wireless credential')
    if re.fullmatch(r'[0-9a-fA-F]{64}', secret):
        return secret.lower()
    minimum = 16 if hotspot else 8
    if not minimum <= len(secret) <= 63 or not re.fullmatch(r'[ -~]+', secret):
        raise ValueError('invalid wireless credential length or character set')
    return hashlib.pbkdf2_hmac('sha1', secret.encode('ascii'), ssid.encode('utf-8'), 4096, 32).hex()


def provision(output, network, device, wifi_secret, hotspot_secret):
    """Emit a private new directory only; do not include secrets in the receipt."""
    files, review = render(network, device)
    if wifi_secret == hotspot_secret:
        raise ValueError('hotspot and Wi-Fi require distinct credentials')
    keys = {
        'wifi': psk(wifi_secret, network['wifi']['ssid']),
        'hotspot': psk(hotspot_secret, network['hotspot']['ssid'], hotspot=True),
    }
    if keys['wifi'] == keys['hotspot']:
        raise ValueError('hotspot and Wi-Fi require distinct keys')
    output = Path(output).absolute()
    if output.parent.resolve() != output.parent or output.exists() or output.is_symlink():
        raise ValueError('credential output must be a new directory in a real parent')
    receipt = {
        'schema': 'studica.network-credential-review/1',
        'device_id': review['device_id'], 'network_sha256': review['network_sha256'],
        'device_sha256': review['device_sha256'], 'activation_authorized': False,
        'credential_files_sensitive': True,
    }
    if output.is_relative_to(Path('/etc')) or any((parent / '.git').exists() for parent in output.parents):
        raise ValueError('credential output must be outside Git and live system configuration')
    # Never use copytree here: the destination must be private from the
    # instant it exists, not just after copy metadata has been applied.
    output.mkdir(mode=0o700)
    output.chmod(0o700)

    def private_write(name, content):
        fd = os.open(output / name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        with os.fdopen(fd, 'wb') as stream:
            os.fchmod(stream.fileno(), 0o600)
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())

    for mode in MODES:
        content = files[f'candidates/{mode}.nmconnection']
        if mode in keys:
            content = content.replace(b'psk-flags=2\n',
                                      f'psk-flags=0\npsk={keys[mode]}\n'.encode('ascii'))
        private_write(f'{mode}.nmconnection', content)
    private_write('receipt.json', (json.dumps(receipt, indent=2) + '\n').encode())
    return receipt


def review_fingerprints(output, network, device):
    """Verify private bundle against reviewed inputs; fingerprint only public settings."""
    import gi
    gi.require_version('NM', '1.0')
    from gi.repository import GLib, NM
    files, review = render(network, device)
    root = Path(output).absolute()
    if (root.resolve() != root or not root.is_dir()
            or stat.S_IMODE(root.stat().st_mode) != 0o700):
        raise ValueError('private credential directory required')
    expected_names = {f'{mode}.nmconnection' for mode in MODES} | {'receipt.json'}
    if {path.name for path in root.iterdir()} != expected_names:
        raise ValueError('unexpected credential bundle inventory')
    for path in root.iterdir():
        if path.is_symlink() or not path.is_file() or stat.S_IMODE(path.stat().st_mode) != 0o600:
            raise ValueError('credential file must be private and regular')
    receipt = json.loads((root / 'receipt.json').read_text())
    expected_receipt = {
        'schema': 'studica.network-credential-review/1', 'device_id': review['device_id'],
        'network_sha256': review['network_sha256'], 'device_sha256': review['device_sha256'],
        'activation_authorized': False, 'credential_files_sensitive': True,
    }
    if receipt != expected_receipt:
        raise ValueError('credential receipt does not match reviewed inputs')
    fingerprints = {}
    keys = set()
    for mode in MODES:
        content = (root / f'{mode}.nmconnection').read_bytes()
        normalized = content
        if mode != 'ethernet':
            matches = re.findall(rb'(?m)^psk=([0-9a-f]{64})$', content)
            if len(matches) != 1 or matches[0] in keys:
                raise ValueError('missing or duplicate wireless key')
            keys.add(matches[0])
            normalized = normalized.replace(b'psk-flags=0\npsk=' + matches[0] + b'\n', b'psk-flags=2\n')
        if normalized != files[f'candidates/{mode}.nmconnection']:
            raise ValueError('credential candidate differs from reviewed network policy')
        try:
            parsed = GLib.KeyFile()
            parsed.load_from_data(content.decode('utf-8'), len(content), GLib.KeyFileFlags.NONE)
            connection = NM.keyfile_read(parsed, str(root), NM.KeyfileHandlerFlags.NONE)
            if not connection.verify():
                raise ValueError('invalid connection')
            settings = connection.to_dbus(NM.ConnectionSerializationFlags.NO_SECRETS).unpack()
            fingerprints[mode] = public_digest(settings)
        except Exception:
            # Do not propagate parser diagnostics that might contain key material.
            raise ValueError('NetworkManager candidate verification failed') from None
    return {'schema': 'studica.network-profile-review/1', 'network_sha256': review['network_sha256'],
            'device_sha256': review['device_sha256'], 'fingerprints': fingerprints,
            'activation_authorized': False}
