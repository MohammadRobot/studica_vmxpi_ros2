#!/usr/bin/env python3
"""Isolated synthetic OTA acceptance; never operates the real robot runtime."""
import base64
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import threading
import time

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

import studica_ota_server as publisher
import studica_update_agent as agent
from studica_robot_platform import updates as u

ROOT = Path('/var/lib/studica/ota-fixture')
UNIT = 'studica-ota-probe.service'


def bundle(directory, key, version, health, port=8443):
    directory.mkdir(parents=True)
    prefix = f'opt/studica/releases/{version}'
    files = {
        f'{prefix}/install/setup.bash': b'# Synthetic probe only\n',
        f'{prefix}/install/health': health.encode(),
        f'{prefix}/metadata/release.json': u.canonical_json({
            'product': u.PRODUCT, 'release_version': version,
            'channel': 'production', 'activation_authorized': True,
            'evidence_scope': 'DISPOSABLE_SYNTHETIC_OTA_ONLY'}),
    }
    artifact = directory / 'release.tar.gz'
    with tarfile.open(artifact, 'w:gz') as archive:
        for name, data in files.items():
            entry = tarfile.TarInfo(name)
            entry.mode = 0o644
            entry.size = len(data)
            archive.addfile(entry, io.BytesIO(data))
    signed = {
        'product': u.PRODUCT, 'version': version, 'platform': u.PLATFORM,
        'artifact_url': f'https://127.0.0.1:{port}/releases/{version}.tar.gz',
        'artifact_sha256': u.sha256_file(artifact),
        'artifact_bytes': artifact.stat().st_size, 'release_root': prefix,
    }
    manifest = directory / 'manifest.json'
    manifest.write_text(json.dumps({'schema_version': 1, 'signed': signed,
                                    'signature': base64.b64encode(
                                        key.sign(u.canonical_json(signed))).decode()}))
    return manifest, artifact


def certificate(root):
    cert, tls_key = root / 'tls.pem', root / 'tls-key.pem'
    subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes',
                    '-days', '2', '-subj', '/CN=ota-fixture',
                    '-addext', 'subjectAltName=IP:127.0.0.1',
                    '-keyout', str(tls_key), '-out', str(cert)],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return cert, tls_key


def rejected(call):
    try:
        call()
    except u.UpdateError:
        return
    raise AssertionError('expected rejection')


def probe():
    # No ROS imports, no device access, no motor commands.
    value = (ROOT / 'current/install/health').read_text()
    (ROOT / 'observed').write_text(value)


def verify_guard():
    assert Path('/etc/studica-factory-uncommissioned').is_file()
    assert not os.path.lexists('/opt/studica/current')
    assert sorted(p.name for p in Path('/sys/class/net').iterdir()) == ['lo']
    assert Path('/etc/systemd/system/studica-minimal.service').resolve() == Path('/dev/null')
    assert 'studica.ota-fixture' in Path('/proc/cmdline').read_text().split()


def fixture_paths():
    agent.CURRENT_RELEASE = ROOT / 'current'
    agent.RELEASES_ROOT = ROOT / 'releases'
    agent.MAINTENANCE_LOCK = ROOT / 'activation-in-progress'
    return ROOT / 'updates', agent.RELEASES_ROOT, agent.CURRENT_RELEASE


def provenance():
    return {'maintenance_agent': str(Path(agent.__file__).resolve()),
            'maintenance_agent_sha256': u.sha256_file(Path(agent.__file__)),
            'updates_module': str(Path(u.__file__).resolve()),
            'updates_module_sha256': u.sha256_file(Path(u.__file__))}


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def cut_boundary(mode):
    """Only in the disposable guest; the host terminates QEMU after the durable marker."""
    verify_guard()
    state = ROOT / 'updates'
    journal = json.loads((state / 'activation.json').read_text())
    assert (ROOT / 'current').resolve().name == 'fixture-good'
    if mode == 'switched':
        assert journal['state'] == 'PREPARED' and agent.MAINTENANCE_LOCK.is_file()
    elif mode == 'unlocked':
        assert journal['state'] == 'ACTIVE_HEALTHY' and not agent.MAINTENANCE_LOCK.exists()
    else:
        raise AssertionError(mode)
    (ROOT / 'cut.json').write_text(json.dumps({'boundary': mode, 'boot_id': boot_id(),
                                              'transaction_id': journal['transaction_id']}))
    os.sync()
    print('STUDICA_OTA_CUT_DURABLE=' + mode, flush=True)
    while True:
        time.sleep(1)


def recovery():
    """Boot only from detached maintenance code; map query to the harmless probe."""
    verify_guard()
    state, releases, current = fixture_paths()
    cut = json.loads((ROOT / 'cut.json').read_text())
    assert cut['boot_id'] != boot_id()
    assert subprocess.run(['systemctl', 'is-active', '--quiet', UNIT]).returncode != 0
    journal = json.loads((state / 'activation.json').read_text())
    assert journal['transaction_id'] == cut['transaction_id']
    expected = 'fixture-old' if cut['boundary'] == 'switched' else 'fixture-good'
    expected_state = 'ROLLED_BACK_INTERRUPTED' if cut['boundary'] == 'switched' else 'ACTIVE_HEALTHY'
    assert cut['boundary'] in {'switched', 'unlocked'}
    original = agent.subprocess.run

    def mapped_query(command, *args, **kwargs):
        assert command == ['/usr/bin/systemctl', 'show', '--property=ActiveState',
                           '--value', 'studica-minimal.service']
        return original([*command[:-1], UNIT], *args, **kwargs)

    agent.subprocess.run = mapped_query
    try:
        outcome = agent.recover(state, 'minimal')
        assert agent.recover(state, 'minimal') == 'no interrupted activation'
    finally:
        agent.subprocess.run = original
    assert current.resolve() == releases / expected
    status = json.loads((state / 'staged/fixture-good/status.json').read_text())
    assert status['state'] == expected_state
    assert not agent.MAINTENANCE_LOCK.exists() and not (state / 'activation.json').exists()
    assert not os.path.lexists('/opt/studica/current')
    (ROOT / 'recovery.json').write_text(json.dumps({
        'boundary': cut['boundary'], 'first_boot': cut['boot_id'],
        'recovery_boot': boot_id(), 'state': expected_state, 'selected': expected,
        'outcome': outcome, 'idempotent': True, 'real_runtime_inhibited': True,
        'platform': os.uname().machine, **provenance()}))
    os.sync()


def verify_recovery():
    verify_guard()
    report = json.loads((ROOT / 'recovery.json').read_text())
    assert report['recovery_boot'] == boot_id()
    assert subprocess.run(['systemctl', 'is-active', '--quiet',
                           'studica-ota-recovery.service']).returncode == 0
    subprocess.run(['systemctl', 'start', UNIT], check=True)
    assert (ROOT / 'observed').read_text() == 'READY_DISARMED'
    report['synthetic_ready_disarmed'] = True
    print('STUDICA_OTA_RECOVERY=' + json.dumps(report), flush=True)


def run(mode='normal'):
    verify_guard()
    assert ROOT.is_dir() and not (ROOT / 'current').exists()
    state, releases = ROOT / 'updates', ROOT / 'releases'
    old = releases / 'fixture-old'
    (old / 'install').mkdir(parents=True)
    (old / 'install/health').write_text('READY_DISARMED')
    current = ROOT / 'current'
    current.symlink_to(old)
    public = ROOT / 'fixture-public.pem'
    key = Ed25519PrivateKey.generate()
    public.write_bytes(key.public_key().public_bytes(
        serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))
    cert, tls_key = certificate(ROOT)
    fixture_paths()
    systemctl = agent._systemctl

    def mapped(verb, unit):
        assert unit == 'studica-minimal.service'
        assert verb in {'start', 'stop'}
        if verb == 'stop':
            (ROOT / 'observed').unlink(missing_ok=True)
        systemctl(verb, UNIT)

    def healthy(timeout, request_disarm, runtime):
        assert runtime == 'minimal' and not request_disarm
        return (subprocess.run(['systemctl', 'is-active', '--quiet', UNIT]).returncode == 0
                and (ROOT / 'observed').read_text() == 'READY_DISARMED')

    agent._systemctl, agent._wait_disarmed = mapped, healthy
    mapped('start', 'studica-minimal.service')
    if mode == 'switched':
        switch = agent.switch_current

        def interrupted_switch(current, release):
            switch(current, release)
            cut_boundary(mode)

        agent.switch_current = interrupted_switch
    elif mode == 'unlocked':
        sync_directory = u._sync_directory

        def interrupted_cleanup(path):
            sync_directory(path)
            journal = state / 'activation.json'
            if (path == ROOT and journal.is_file() and not agent.MAINTENANCE_LOCK.exists()
                    and json.loads(journal.read_text())['state'] == 'ACTIVE_HEALTHY'):
                cut_boundary(mode)

        u._sync_directory = interrupted_cleanup
    assert mode in {'normal', 'switched', 'unlocked'}
    results = {}
    for version, health in [('fixture-good', 'READY_DISARMED'), ('fixture-bad', 'FAULT')]:
        manifest, artifact = bundle(ROOT / version, key, version, health)
        with publisher.create_server('127.0.0.1', 8443, cert, tls_key,
                                     manifest, artifact, public) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                url = 'https://127.0.0.1:8443/manifest.json'
                rejected(lambda: u.read_https_json(url))
                envelope = u.read_https_json(url, cert)
                tampered = json.loads(json.dumps(envelope))
                tampered['signed']['version'] = 'tampered'
                rejected(lambda: u.stage_update(tampered, public, state, cert))
                # Invoke the actual check CLI; it must not switch the pointer.
                url_file = ROOT / 'manifest-url'
                url_file.write_text(url)
                before = current.resolve()
                subprocess.run([sys.executable, '-B', str(Path(agent.__file__)),
                                '--state-root', str(state), '--public-key', str(public),
                                '--manifest-url-file', str(url_file),
                                '--ca-file', str(cert), 'check'], check=True)
                status = json.loads((state / 'staged' / version / 'status.json').read_text())
                assert status['state'] == 'VERIFIED_PENDING_APPROVAL'
                assert current.resolve() == before
            finally:
                server.shutdown()
                thread.join()
        if health == 'READY_DISARMED':
            agent.activate(version, state, public, 'minimal')
            assert current.resolve() == releases / version
            expected = 'ACTIVE_HEALTHY'
        else:
            rejected(lambda: agent.activate(version, state, public, 'minimal'))
            assert current.resolve() == releases / 'fixture-good'
            expected = 'ROLLED_BACK_FAILED'
        status = json.loads((state / 'staged' / version / 'status.json').read_text())
        assert status['state'] == expected, status
        assert healthy(0, False, 'minimal')
        assert not agent.MAINTENANCE_LOCK.exists()
        assert not (state / 'activation.json').exists()
        results[version] = expected
    verify_guard()
    results.update({'tls_untrusted_rejected': True, 'tampered_signature_rejected': True,
                    'staging_without_activation': True, 'runtime': 'synthetic',
                    'platform': os.uname().machine, 'real_runtime_inhibited': True,
                    'selected': current.resolve().name, **provenance()})
    print('STUDICA_OTA_RESULT=' + json.dumps(results), flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['probe']:
        probe()
    elif sys.argv[1:] == ['recover']:
        recovery()
    elif 'studica.ota-recovery' in Path('/proc/cmdline').read_text().split():
        verify_recovery()
    else:
        run(os.environ.get('STUDICA_OTA_BOUNDARY', 'normal'))
