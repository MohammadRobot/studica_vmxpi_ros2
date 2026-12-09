#!/usr/bin/env python3
"""Serve one verified Studica release over HTTPS, with no activation access."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import shutil
import ssl
from urllib.parse import urlsplit

from studica_robot_platform.updates import (
    MAX_MANIFEST_BYTES, UpdateError, sha256_file, verify_manifest,
)


def create_server(bind, port, certificate, tls_key, manifest, artifact, public_key):
    with manifest.open('rb') as stream:
        payload = stream.read(MAX_MANIFEST_BYTES + 1)
    if len(payload) > MAX_MANIFEST_BYTES:
        raise UpdateError('manifest size exceeds limit')
    signed = verify_manifest(json.loads(payload), public_key)
    route = f'/releases/{signed["version"]}.tar.gz'
    url = urlsplit(signed['artifact_url'])
    if url.path != route or url.query or url.fragment or url.username is not None:
        raise UpdateError(f'signed artifact URL must use the exact route {route}')
    if artifact.stat().st_size != signed['artifact_bytes'] or (
            sha256_file(artifact) != signed['artifact_sha256']):
        raise UpdateError('publisher artifact does not match signed manifest')

    class Handler(BaseHTTPRequestHandler):

        def reply(self, body):
            if self.path == '/manifest.json':
                size, kind = len(payload), 'application/json'
                stream = None
            elif self.path == route:
                stream = artifact.open('rb')
                size, kind = signed['artifact_bytes'], 'application/gzip'
            else:
                self.send_error(404)
                return
            try:
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(size))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.end_headers()
                if body:
                    if stream is None:
                        self.wfile.write(payload)
                    else:
                        shutil.copyfileobj(stream, self.wfile)
            finally:
                if stream is not None:
                    stream.close()

        def do_GET(self):
            self.reply(True)

        def do_HEAD(self):
            self.reply(False)

    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(certificate), str(tls_key))
    server = ThreadingHTTPServer((bind, port), Handler)
    try:
        server.socket = context.wrap_socket(server.socket, server_side=True)
    except Exception:
        server.server_close()
        raise
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8443)
    for name in ('certificate', 'tls-key', 'manifest', 'artifact', 'public-key'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    try:
        with create_server(args.bind, args.port, args.certificate, args.tls_key,
                           args.manifest, args.artifact, args.public_key) as server:
            print(f'HTTPS publisher listening on {args.bind}:{server.server_port}', flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError, UpdateError) as error:
        parser.exit(1, f'publisher refused: {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
