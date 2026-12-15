# SPDX-License-Identifier: Apache-2.0
"""First-install policy tests. No actual hardware runtime or systemd calls."""

import json
from pathlib import Path
import select
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent / 'fixtures'))
from first_install import run_probe  # noqa: E402
from studica_robot_platform.commissioning_trial import (  # noqa: E402
    CommissioningTrial as FirstInstallFixture, FIXTURE, MAINTENANCE, MARKER,
    PUBLIC_RECEIPT, TRUST, VERSION, input_paths,
)
from first_install_bundle import create_bundle  # noqa: E402
from studica_robot_platform.updates import UpdateError  # noqa: E402


FIRST = '14320f44-172f-45be-85b2-104126bf3d06'
SECOND = '14320f44-172f-45be-85b2-104126bf3d07'


@pytest.fixture
def installation(tmp_path, request):
    profile_name = getattr(request, 'param', 'studica_stack_4wd')
    for path in (MARKER, *input_paths(profile_name)):
        target = tmp_path / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(f'fixed input for {path}\n')
    (tmp_path / PUBLIC_RECEIPT).write_text(json.dumps({'activation_authorized': False}))
    create_bundle(tmp_path, tmp_path / FIXTURE / 'staged' / VERSION, tmp_path / TRUST)
    return FirstInstallFixture(tmp_path)


@pytest.mark.parametrize('installation', ['studica_stack_4wd', 'stack_4wd'], indirect=True)
def test_verified_first_install_and_fresh_boot(installation, monkeypatch):
    monkeypatch.delenv('STUDICA_FIRST_INSTALL_FAULT', raising=False)
    assert installation.prepare()['phase'] == 'PREPARED'
    assert installation.current.resolve() == installation.selected
    for boot_id in (FIRST, SECOND):
        receipt = installation.check_boot(boot_id, run_probe)
        assert receipt['phase'] == 'READY_DISARMED'
        assert receipt['activation_authorized'] is False
        assert receipt['boot_id'] == boot_id
        assert receipt['samples'] == 3
    assert (installation.root / MARKER).is_file()
    assert not (installation.root / 'opt/studica/current').is_symlink()


@pytest.mark.parametrize('failure', ['signature', 'configuration', 'artifact'])
def test_unverified_initial_selection_rejected(installation, failure):
    if failure == 'signature':
        path = installation.inputs / 'manifest.json'
        manifest = json.loads(path.read_text())
        manifest['signed']['probe_sha256'] = '0' * 64
        path.write_text(json.dumps(manifest))
    elif failure == 'configuration':
        (installation.root / 'etc/studica/calibration.json').write_text('changed\n')
    else:
        with (installation.inputs / 'release.tar.gz').open('ab') as stream:
            stream.write(b'changed')
    with pytest.raises(UpdateError):
        installation.prepare()
    assert not installation.current.is_symlink()


@pytest.mark.parametrize('fault', ['health', 'stale', 'timeout', 'tampered_probe'])
def test_failed_health_rolls_back(installation, monkeypatch, fault):
    installation.prepare()
    monkeypatch.setenv('STUDICA_FIRST_INSTALL_FAULT', fault)
    probe = run_probe
    if fault == 'timeout':
        def probe(program, boot_id):
            raise subprocess.TimeoutExpired(str(program), 15)
    if fault == 'tampered_probe':
        (installation.selected / 'install/boot_probe.py').write_text('raise SystemExit(1)\n')
    result = installation.check_boot(FIRST, probe)
    assert result['phase'] == 'ROLLED_BACK_UNCOMMISSIONED'
    assert result['reason'] == 'first_boot_health_failed'
    assert not installation.current.is_symlink()
    assert installation.check_boot(SECOND, probe) == result


@pytest.mark.parametrize('phase', ['PREPARING', 'CHECKING', 'ROLLING_BACK'])
def test_interrupted_boundary_recovers_without_running_probe(installation, phase):
    installation.prepare()
    installation.write_phase(phase)

    def never(program, boot_id):
        pytest.fail('interrupted install cannot proceed to readiness')

    result = installation.check_boot(SECOND, never)
    assert result['phase'] == 'ROLLED_BACK_UNCOMMISSIONED'
    assert not installation.current.is_symlink()
    assert (installation.root / MARKER).is_file()


def test_foreign_pointer_never_removed(installation):
    installation.prepare()
    installation.current.unlink()
    installation.current.symlink_to(installation.root / MAINTENANCE)
    with pytest.raises(UpdateError, match='unexpected fixture pointer'):
        installation.check_boot(FIRST, run_probe)
    assert installation.current.resolve() == installation.root / MAINTENANCE


def test_actual_selected_release_refuses_enrollment(installation):
    (installation.root / 'opt/studica/current').symlink_to(installation.root / MAINTENANCE)
    with pytest.raises(UpdateError, match='guarded factory'):
        FirstInstallFixture(installation.root)


def test_guard_rechecked_after_enrollment(installation):
    installation.prepare()
    (installation.root / MARKER).unlink()
    with pytest.raises(UpdateError, match='guarded factory'):
        installation.check_boot(FIRST, run_probe)


def test_staged_archive_change_after_prepare_rolls_back(installation):
    installation.prepare()
    with (installation.inputs / 'release.tar.gz').open('ab') as stream:
        stream.write(b'changed')
    result = installation.check_boot(FIRST, run_probe)
    assert result['phase'] == 'ROLLED_BACK_UNCOMMISSIONED'
    assert not installation.current.is_symlink()


def test_guard_loss_during_probe_cannot_commit_readiness(installation):
    installation.prepare()

    def probe(program, boot_id):
        evidence = run_probe(program, boot_id)
        (installation.root / MARKER).unlink()
        return evidence

    with pytest.raises(UpdateError, match='guarded factory'):
        installation.check_boot(FIRST, probe)
    assert json.loads(installation.receipt.read_text())['phase'] == 'CHECKING'


def test_guard_loss_during_failed_probe_cannot_claim_rollback(installation):
    installation.prepare()

    def probe(program, boot_id):
        (installation.root / MARKER).unlink()
        return []

    with pytest.raises(UpdateError, match='guarded factory'):
        installation.check_boot(FIRST, probe)
    assert json.loads(installation.receipt.read_text())['phase'] == 'CHECKING'


def test_process_death_after_durable_checking_recovers(installation):
    installation.prepare()
    program = """
from pathlib import Path
import sys
import time
from studica_robot_platform.commissioning_trial import CommissioningTrial

def pause(program, boot_id):
    print('CHECKING_DURABLE', flush=True)
    time.sleep(120)

CommissioningTrial(Path(sys.argv[1])).check_boot(sys.argv[2], pause)
"""
    with subprocess.Popen([sys.executable, '-B', '-c', program, str(installation.root), FIRST],
                          cwd=Path(__file__).resolve().parents[1], stdout=subprocess.PIPE,
                          text=True) as child:
        try:
            assert select.select([child.stdout], [], [], 15)[0]
            assert child.stdout.readline().strip() == 'CHECKING_DURABLE'
            assert json.loads(installation.receipt.read_text())['phase'] == 'CHECKING'
        finally:
            child.kill()
            child.wait(timeout=10)
    restarted = FirstInstallFixture(installation.root)
    result = restarted.check_boot(SECOND, run_probe)
    assert result['phase'] == 'ROLLED_BACK_UNCOMMISSIONED'
    assert result['reason'] == 'interrupted_first_install'
    assert not restarted.current.is_symlink()
