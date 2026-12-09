"""Credential custody, reviewed profile and actual loopback mTLS tests."""
from concurrent.futures import ThreadPoolExecutor
import configparser
import datetime
import hashlib
import json
from pathlib import Path
import secrets
import socket
import ssl
import stat

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID
import ipaddress
import pytest

from studica_robot_platform.network_config import MODES
from studica_robot_platform.network_credentials import provision, psk, review_fingerprints
from studica_robot_platform.network_management import InstructorAuthority, NetworkManagement, server_context
from studica_robot_platform.networkmanager_backend import NetworkManagerBackend, public_digest, reviewed_profiles
from studica_robot_platform.network_transaction import TransactionError


ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'contracts/network-configuration-v1/network.example.json'
DEVICE = ROOT / 'contracts/robot-configuration-v1/device.example.json'


@pytest.fixture
def inputs():
    return json.loads(NETWORK.read_text()), json.loads(DEVICE.read_text())


def test_local_credential_generation_private_and_no_receipt_secrets(inputs, tmp_path):
    network, device = inputs
    wifi = secrets.token_hex(12)
    hotspot = secrets.token_hex(16)
    output = tmp_path / 'credentials'
    receipt = provision(output, network, device, wifi, hotspot)
    assert not receipt['activation_authorized']
    assert stat.S_IMODE(output.stat().st_mode) == 0o700
    for mode in MODES:
        path = output / f'{mode}.nmconnection'
        assert stat.S_IMODE(path.stat().st_mode) == 0o600
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        assert config['connection']['autoconnect'] == 'false'
        if mode != 'ethernet':
            expected = psk(wifi if mode == 'wifi' else hotspot, network[mode]['ssid'])
            assert config['wifi-security']['psk'] == expected
            assert config['wifi-security']['psk-flags'] == '0'
            assert expected not in (output / 'receipt.json').read_text()
    assert wifi not in json.dumps(receipt) and hotspot not in json.dumps(receipt)
    with pytest.raises(ValueError, match='new directory'):
        provision(output, network, device, wifi, hotspot)


@pytest.mark.parametrize('wifi,hotspot', [
    ('short', 'hotspot-credential-1'), ('wifi-credential', 'short'),
    ('wifi-credential', 'wifi-credential'), ('wifi\ncredential', 'hotspot-credential-1'),
])
def test_reject_bad_credentials_without_output(inputs, tmp_path, wifi, hotspot):
    with pytest.raises(ValueError):
        provision(tmp_path / 'no-output', *inputs, wifi, hotspot)
    assert not (tmp_path / 'no-output').exists()


def test_reviewed_profile_digest_ignores_only_known_volatile_metadata(inputs):
    network, _ = inputs
    profile = {'connection': {'uuid': 'example', 'timestamp': 12, 'autoconnect': False}}
    expected = public_digest(profile)
    profile['connection']['timestamp'] = 13
    assert public_digest(profile) == expected
    profile['connection']['autoconnect'] = True
    assert public_digest(profile) != expected
    with pytest.raises(TransactionError):
        public_digest({'802-11-wireless-security': {'psk': 'unexpected'}})
    specs = reviewed_profiles(network, dict.fromkeys(MODES, expected))
    assert specs['ethernet'].interface == network['ethernet']['interface']
    assert specs['hotspot'].address == network['hotspot']['address']
    assert len({spec.uuid for spec in specs.values()}) == 3


def issue(tmp_path, name, issuer=None, client=False):
    key = ec.generate_private_key(ec.SECP256R1())
    subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, name)])
    now = datetime.datetime.now(datetime.timezone.utc)
    builder = (x509.CertificateBuilder().subject_name(subject)
               .issuer_name(issuer[0].subject if issuer else subject)
               .public_key(key.public_key()).serial_number(x509.random_serial_number())
               .not_valid_before(now - datetime.timedelta(minutes=5))
               .not_valid_after(now + datetime.timedelta(hours=1))
               .add_extension(x509.BasicConstraints(ca=issuer is None, path_length=None), critical=True))
    if issuer:
        builder = builder.add_extension(x509.ExtendedKeyUsage([
            ExtendedKeyUsageOID.CLIENT_AUTH if client else ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
        if not client:
            builder = builder.add_extension(x509.SubjectAlternativeName([
                x509.IPAddress(ipaddress.IPv4Address('127.0.0.1'))]), critical=False)
    cert = builder.sign(issuer[1] if issuer else key, hashes.SHA256())
    cert_file, key_file = tmp_path / (name + '.crt'), tmp_path / (name + '.key')
    cert_file.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    key_file.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                           serialization.NoEncryption()))
    key_file.chmod(0o600)
    return cert, key, cert_file, key_file


@pytest.fixture
def tls(tmp_path):
    ca = issue(tmp_path, 'ca')
    server = issue(tmp_path, 'server', ca)
    instructor = issue(tmp_path, 'instructor', ca, True)
    other = issue(tmp_path, 'other', ca, True)
    authority = InstructorAuthority({
        hashlib.sha256(instructor[0].public_bytes(serialization.Encoding.DER)).hexdigest(): 'alice'})
    context = server_context(server[2], server[3], ca[2])

    def client_context(cert):
        client = ssl.create_default_context(cafile=str(ca[2]))
        if cert:
            client.load_cert_chain(cert[2], cert[3])
        return client
    return context, client_context, instructor, other, authority


def exchange(context, client, operation, *, bind=True):
    # Test listener is loopback only, no real management service.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        if bind:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b'lo\x00')
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        listener.settimeout(3)

        def server():
            conn, _ = listener.accept()
            with conn:
                conn.settimeout(3)
                with context.wrap_socket(conn, server_side=True) as session:
                    return operation(session)

        with ThreadPoolExecutor(max_workers=1) as executor:
            future = executor.submit(server)
            with socket.create_connection(listener.getsockname(), timeout=3) as raw:
                try:
                    with client.wrap_socket(raw, server_hostname='127.0.0.1') as session:
                        session.settimeout(3)
                        # Wait for operation or certificate rejection.
                        return future.result(timeout=5)
                except ssl.SSLError:
                    return future.result(timeout=5)


def test_actual_mtls_and_bound_ingress(tls):
    context, clients, instructor, _, authority = tls

    def inspect(session):
        assert authority.instructor(session, 'status', None) == 'alice'
        assert authority.candidate_ingress(session, 'lo', {'127.0.0.1'})
        assert not authority.candidate_ingress(session, 'eth0', {'127.0.0.1'})
        assert not authority.candidate_ingress(session, 'lo', {'127.0.0.2'})
        return True
    assert exchange(context, clients(instructor), inspect)


def test_unbound_listener_cannot_prove_ingress(tls):
    context, clients, instructor, _, authority = tls
    assert exchange(context, clients(instructor),
                    lambda session: not authority.candidate_ingress(session, 'lo', {'127.0.0.1'}),
                    bind=False)


def test_unapproved_certificate_and_missing_certificate(tls):
    context, clients, _, other, authority = tls
    with pytest.raises(PermissionError):
        exchange(context, clients(other), lambda session: authority.instructor(session, 'status', None))
    with pytest.raises(ssl.SSLError):
        exchange(context, clients(None), lambda session: authority.instructor(session, 'status', None))
    with pytest.raises(PermissionError):
        authority.instructor({'role': 'instructor'}, 'status', None)


def test_management_dispatch_strict_request_and_redacted_status(tls):
    context, clients, instructor, _, authority = tls

    class Manager:

        binding = {'device_id': 'robot-01', 'network_sha256': 'a' * 64}

        def status(self):
            return {**self.binding, 'domain_id': 10, 'current_mode': 'ethernet',
                    'generation': 3, 'pending': None}

        def stage(self, session, mode, timeout, *, expected_generation):
            assert mode == 'wifi' and timeout == 60 and expected_generation == 3
            return self.status()

    def operation(session):
        manager = NetworkManagement(Manager(), authority)
        request = {'action': 'status', **Manager.binding}
        report = manager.dispatch(session, request)
        assert report['motion_authorized'] is False and report['generation'] == 3
        with pytest.raises(ValueError):
            manager.dispatch(session, {**request, 'role': 'instructor'})
        with pytest.raises(TransactionError):
            manager.dispatch(session, {**request, 'device_id': 'other'})
        manager.dispatch(session, {**request, 'action': 'stage', 'mode': 'wifi',
                                   'timeout_seconds': 60, 'generation': 3})
        return True
    assert exchange(context, clients(instructor), operation)


def test_private_profile_review_no_secret_hash_and_policy_drift(inputs, tmp_path):
    gi = pytest.importorskip('gi')
    try:
        gi.require_version('NM', '1.0')
    except ValueError:
        pytest.skip('NetworkManager introspection not installed')
    network, device = inputs
    a, b = tmp_path / 'a', tmp_path / 'b'
    provision(a, network, device, secrets.token_hex(16), secrets.token_hex(20))
    provision(b, network, device, secrets.token_hex(16), secrets.token_hex(20))
    report = review_fingerprints(a, network, device)
    assert report == review_fingerprints(b, network, device)
    backend = NetworkManagerBackend.for_reviewed_plan(None, network, device, report,
                                                      tmp_path / 'checkpoint', None, None)
    assert backend.binding['network_sha256'] == report['network_sha256']
    tampered = json.loads(json.dumps(report))
    tampered['network_sha256'] = '0' * 64
    with pytest.raises(ValueError, match='bind'):
        NetworkManagerBackend.for_reviewed_plan(None, network, device, tampered,
                                                tmp_path / 'checkpoint', None, None)
    path = a / 'wifi.nmconnection'
    path.write_bytes(path.read_bytes().replace(b'autoconnect=false', b'autoconnect=true'))
    with pytest.raises(ValueError, match='differs'):
        review_fingerprints(a, network, device)


def test_legacy_address_normalization_checks_equivalence():
    ip = '192.168.80.1'
    profile = {'ipv4': {'address-data': [{'address': ip, 'prefix': 24}], 'method': 'shared'}}
    expected = public_digest(profile)
    profile['ipv4']['addresses'] = [[socket.htonl(int(ipaddress.IPv4Address(ip))), 24, 0]]
    assert public_digest(profile) == expected
    profile['ipv4']['addresses'][0][1] = 16
    with pytest.raises(TransactionError, match='differs'):
        public_digest(profile)


def test_credential_bundle_rejects_git_workspace(inputs, tmp_path):
    (tmp_path / '.git').mkdir()
    with pytest.raises(ValueError, match='outside Git'):
        provision(tmp_path / 'credentials', *inputs, secrets.token_hex(16), secrets.token_hex(20))
    assert not (tmp_path / 'credentials').exists()
