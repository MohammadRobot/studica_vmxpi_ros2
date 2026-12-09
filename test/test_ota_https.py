"""Local HTTPS tests: no ROS, device access, or activation."""
import contextlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import ssl
import sys
import threading

import pytest
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

SOURCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SOURCE / 'scripts'))
sys.path.insert(0, str(SOURCE / 'test/fixtures'))
import ota_guest  # noqa: E402
import studica_ota_server as publisher  # noqa: E402
from studica_robot_platform import updates as u  # noqa: E402


@pytest.fixture
def publication(tmp_path):
    key = Ed25519PrivateKey.generate()
    public = tmp_path / 'public.pem'
    public.write_bytes(key.public_key().public_bytes(
        serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))
    cert, tls_key = ota_guest.certificate(tmp_path)
    return key, public, cert, tls_key


@contextlib.contextmanager
def running(server):
    with server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()


def publish(tmp_path, publication, version):
    key, public, cert, tls_key = publication
    # The signed URL must be established before the publisher starts.
    with ThreadingHTTPServer(('127.0.0.1', 0), BaseHTTPRequestHandler) as reservation:
        port = reservation.server_port
    manifest, artifact = ota_guest.bundle(tmp_path / version, key, version,
                                          'READY_DISARMED', port)
    server = publisher.create_server('127.0.0.1', port, cert, tls_key,
                                     manifest, artifact, public)
    return server, manifest, artifact, f'https://127.0.0.1:{port}/manifest.json'


def test_https_signed_download_and_no_activation(tmp_path, publication):
    _, public, cert, _ = publication
    server, manifest, artifact, url = publish(tmp_path, publication, 'fixture-good')
    state = tmp_path / 'state'
    with running(server):
        with pytest.raises(u.UpdateError):
            u.read_https_json(url)
        envelope = u.read_https_json(url, cert)
        changed = json.loads(manifest.read_text())
        changed['signed']['version'] = 'changed'
        with pytest.raises(u.UpdateError, match='signature'):
            u.stage_update(changed, public, state, cert)
        status = u.stage_update(envelope, public, state, cert)
        assert status['state'] == 'VERIFIED_PENDING_APPROVAL'
        assert status['activation_approved'] is False
        assert u.sha256_file(state / 'staged/fixture-good/release.tar.gz') == u.sha256_file(artifact)
        assert not (state / 'activation.json').exists()
        assert u.stage_update(envelope, public, state, cert) == status
        with pytest.raises(u.UpdateError):
            u.read_https_json(url.replace('/manifest.json', '/unknown'), cert)


def test_corrupt_artifact_not_staged_or_published(tmp_path, publication):
    _, public, cert, tls_key = publication
    server, manifest, artifact, url = publish(tmp_path, publication, 'fixture-corrupt')
    state = tmp_path / 'state'
    with running(server):
        envelope = u.read_https_json(url, cert)
        value = artifact.read_bytes()
        artifact.write_bytes(value[:-1] + bytes([value[-1] ^ 1]))
        with pytest.raises(u.UpdateError, match='SHA-256'):
            u.stage_update(envelope, public, state, cert)
        assert not list(state.iterdir())
    with pytest.raises(u.UpdateError, match='does not match'):
        publisher.create_server('127.0.0.1', 0, cert, tls_key, manifest, artifact, public)


@pytest.mark.parametrize('location', ['http://127.0.0.1/manifest.json',
                                      'https://127.0.0.1/other.json'])
def test_https_redirect_rejected(publication, location):
    _, _, cert, key = publication

    class Redirect(BaseHTTPRequestHandler):

        def do_GET(self):
            self.send_response(302)
            self.send_header('Location', location)
            self.end_headers()

    server = ThreadingHTTPServer(('127.0.0.1', 0), Redirect)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert, key)
    server.socket = context.wrap_socket(server.socket, server_side=True)
    with running(server):
        with pytest.raises(u.UpdateError, match='redirect'):
            u.read_https_json(f'https://127.0.0.1:{server.server_port}/manifest.json', cert)
