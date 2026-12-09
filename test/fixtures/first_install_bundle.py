# SPDX-License-Identifier: Apache-2.0
"""Create a signed release containing only a synthetic boot probe."""

import base64
from hashlib import sha256
import io
import json
import tarfile

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from studica_robot_platform.commissioning_trial import SCOPE, VERSION, input_digests
from studica_robot_platform.updates import PLATFORM, PRODUCT, canonical_json


PROBE = b"""import json
import sys
import time

boot_id, fault = sys.argv[1:3]
if fault == 'stale':
    boot_id = '00000000-0000-0000-0000-000000000000'
samples = []
for sequence in range(1, 4):
    time.sleep(0.1)
    samples.append({'boot_id': boot_id, 'sequence': sequence,
                    'state': 'FAULT' if fault == 'health' else 'READY_DISARMED',
                    'motion_enabled': False, 'target': [0, 0, 0, 0]})
print(json.dumps(samples))
"""


def create_bundle(root, staging, trust):
    prefix = f'opt/studica/releases/{VERSION}'
    metadata = {'product': PRODUCT, 'release_version': VERSION, 'channel': 'production',
                'activation_authorized': True, 'evidence_scope': SCOPE}
    # This sandbox-only package uses the production-shaped archive format.
    # Only a disposable fixture trusts this key. There is no hardware code.
    files = {
        f'{prefix}/install/setup.bash': b'# Synthetic fixture. No hardware entry point.\n',
        f'{prefix}/install/boot_probe.py': PROBE,
        f'{prefix}/metadata/release.json': canonical_json(metadata),
    }
    staging.mkdir(parents=True)
    trust.mkdir(parents=True)
    artifact = staging / 'release.tar.gz'
    with tarfile.open(artifact, 'w:gz') as archive:
        for name, content in files.items():
            entry = tarfile.TarInfo(name)
            entry.size = len(content)
            entry.mode = 0o644
            archive.addfile(entry, io.BytesIO(content))
    signed = {
        'product': PRODUCT, 'version': VERSION, 'platform': PLATFORM,
        'artifact_url': 'https://example.invalid/test-only.tar.gz',
        'artifact_sha256': sha256(artifact.read_bytes()).hexdigest(),
        'artifact_bytes': artifact.stat().st_size, 'release_root': prefix,
        'first_install_scope': SCOPE, 'probe_sha256': sha256(PROBE).hexdigest(),
        'inputs': input_digests(root),
    }
    key = Ed25519PrivateKey.generate()
    envelope = {'schema_version': 1, 'signed': signed,
                'signature': base64.b64encode(key.sign(canonical_json(signed))).decode()}
    (staging / 'manifest.json').write_text(json.dumps(envelope) + '\n')
    (trust / 'fixture-public.pem').write_bytes(key.public_key().public_bytes(
        serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))
    (trust / 'scope').write_text(SCOPE + '\n')
