#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Durable first-install commissioning trial, isolated from real hardware activation."""

from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import stat
import subprocess

from studica_robot_platform.profile_names import resolve_profile_directory
from studica_robot_platform.updates import (
    UpdateError, _atomic_json, _sync_directory, extract_verified_release,
    sha256_file, switch_current, verify_manifest,
)


SCOPE = 'studica.local-first-install-fixture/1'
VERSION = '0.0.0-first-install-fixture'
FIXTURE = Path('var/lib/studica/first-install-fixture')
TRUST = Path('etc/studica/first-install-fixture')
MARKER = Path('etc/studica-factory-uncommissioned')
PUBLIC_RECEIPT = Path('etc/studica-factory-image.json')
CONFIG_FILES = (
    'minimal.json', 'minimal.env', 'device.json', 'calibration.json',
    'model-selection.json', 'robot-configuration.json',
    'network-review/receipt.json',
)
MAINTENANCE = Path('opt/studica/maintenance')
BOOT_ID = re.compile(r'[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}')
PHASES = {'PREPARING', 'PREPARED', 'CHECKING', 'READY_DISARMED',
          'ROLLING_BACK', 'ROLLED_BACK_UNCOMMISSIONED'}


def read_json(path):
    if path.resolve() != path or not path.is_file():
        raise UpdateError(f'missing regular JSON file: {path.name}')
    value = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(value, dict):
        raise UpdateError(f'invalid JSON object: {path.name}')
    return value


def input_paths(profile_name):
    """Return the paths bound by a first-install fixture's signed manifest."""
    config = Path('etc/studica')
    profile = config / 'profiles' / profile_name
    paths = [config / name for name in CONFIG_FILES]
    paths.extend(profile / name for name in ('robot_profile.yaml', 'robot_controllers.yaml'))
    paths.append(MAINTENANCE / 'SHA256SUMS')
    return paths


def input_digests(root):
    profile = resolve_profile_directory(root / 'etc/studica/profiles', 'studica_stack_4wd')
    result = {}
    for path in input_paths(profile.name):
        full = root / path
        if full.resolve() != full or not full.is_file():
            raise UpdateError(f'fixture input is missing or linked: {path}')
        result[path.as_posix()] = sha256_file(full)
    return result


class CommissioningTrial:
    """Only select a synthetic release below the fixture state directory."""

    def __init__(self, root):
        self.root = root.resolve(strict=True)
        self.state = self.root / FIXTURE
        self.trust = self.root / TRUST
        self.receipt = self.state / 'receipt.json'
        self.releases = self.state / 'opt/studica/releases'
        self.current = self.releases.parent / 'current'
        self.selected = self.releases / VERSION
        self.inputs = self.state / 'staged' / VERSION
        self.require_guard()
        if (self.state.resolve() != self.state or self.trust.resolve() != self.trust
                or not self.state.is_dir() or not self.trust.is_dir()
                or (self.trust / 'scope').read_text().strip() != SCOPE):
            raise UpdateError('missing disposable fixture enrollment')

    def require_guard(self):
        marker = self.root / MARKER
        if (not marker.is_file() or marker.resolve() != marker
                or read_json(self.root / PUBLIC_RECEIPT).get('activation_authorized') is not False
                or os.path.lexists(self.root / 'opt/studica/current')):
            raise UpdateError('fixture requires the guarded factory image')

    @contextmanager
    def locked(self):
        fd = os.open(self.state / 'transaction.lock',
                     os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
        try:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_uid != os.geteuid():
                raise UpdateError('invalid first-install transaction lock')
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            yield
        finally:
            os.close(fd)

    def signed_input(self):
        key = self.trust / 'fixture-public.pem'
        if key.is_symlink():
            raise UpdateError('fixture key must be a regular file')
        signed = verify_manifest(read_json(self.inputs / 'manifest.json'), key)
        if (signed.get('first_install_scope') != SCOPE or signed['version'] != VERSION
                or signed.get('inputs') != input_digests(self.root)):
            raise UpdateError('signed first-install input does not match this factory root')
        archive = self.inputs / 'release.tar.gz'
        if (archive.resolve() != archive or not archive.is_file()
                or archive.stat().st_size != signed['artifact_bytes']
                or sha256_file(archive) != signed['artifact_sha256']):
            raise UpdateError('signed first-install artifact changed')
        return signed

    def report(self, phase, **details):
        return {'schema': SCOPE, 'phase': phase, 'version': VERSION,
                'activation_authorized': False, **details}

    def write_phase(self, phase, **details):
        result = self.report(phase, **details)
        _atomic_json(self.receipt, result)
        return result

    def remove_selection(self):
        if not os.path.lexists(self.current):
            return
        if not self.current.is_symlink() or Path(os.readlink(self.current)) != self.selected:
            raise UpdateError('unexpected fixture pointer; rollback blocked')
        self.current.unlink()
        _sync_directory(self.current.parent)

    def rollback(self, reason):
        self.require_guard()
        self.write_phase('ROLLING_BACK', reason=reason)
        self.remove_selection()
        return self.write_phase('ROLLED_BACK_UNCOMMISSIONED', reason=reason)

    def prepare(self):
        with self.locked():
            self.require_guard()
            if os.path.lexists(self.receipt) or os.path.lexists(self.current):
                raise UpdateError('first-install fixture already prepared; use a fresh clone')
            signed = self.signed_input()
            self.write_phase('PREPARING', artifact_sha256=signed['artifact_sha256'])
            try:
                release = extract_verified_release(
                    VERSION, self.state, self.releases, self.trust / 'fixture-public.pem')
                if release != self.selected:
                    raise UpdateError('unexpected fixture release path')
                switch_current(self.current, release)
            except (OSError, UpdateError, ValueError):
                self.rollback('prepare_failed')
                raise
            return self.write_phase('PREPARED', artifact_sha256=signed['artifact_sha256'])

    def check_boot(self, boot_id, probe):
        if not BOOT_ID.fullmatch(boot_id):
            raise UpdateError('invalid boot identity')
        with self.locked():
            self.require_guard()
            receipt = read_json(self.receipt)
            phase = receipt.get('phase')
            if (phase not in PHASES or receipt.get('schema') != SCOPE
                    or receipt.get('version') != VERSION
                    or receipt.get('activation_authorized') is not False):
                raise UpdateError('malformed first-install receipt')
            if phase in {'PREPARING', 'CHECKING', 'ROLLING_BACK'}:
                return self.rollback(receipt.get('reason', 'interrupted_first_install'))
            if phase == 'ROLLED_BACK_UNCOMMISSIONED':
                if os.path.lexists(self.current):
                    raise UpdateError('rolled back fixture still has a release pointer')
                return receipt
            try:
                signed = self.signed_input()
                program = self.selected / 'install/boot_probe.py'
                if (not self.current.is_symlink()
                        or Path(os.readlink(self.current)) != self.selected
                        or program.resolve() != program
                        or receipt.get('artifact_sha256') != signed['artifact_sha256']
                        or sha256_file(program) != signed.get('probe_sha256')):
                    raise UpdateError('selected release or probe changed after verification')
                self.write_phase('CHECKING', boot_id=boot_id,
                                 artifact_sha256=signed['artifact_sha256'])
                evidence = probe(program, boot_id)
                expected = [{'sequence': sequence, 'boot_id': boot_id,
                             'state': 'READY_DISARMED', 'motion_enabled': False,
                             'target': [0, 0, 0, 0]} for sequence in range(1, 4)]
                if evidence != expected:
                    raise UpdateError('first boot did not prove fresh disarmed readiness')
            except (OSError, UpdateError, ValueError, subprocess.SubprocessError):
                return self.rollback('first_boot_health_failed')
            self.require_guard()
            return self.write_phase('READY_DISARMED', boot_id=boot_id, samples=len(evidence),
                                    artifact_sha256=signed['artifact_sha256'])
