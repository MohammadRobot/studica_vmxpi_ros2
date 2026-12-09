"""Owner-preserving first activation over SSH on an approved guarded boot."""

import json
import os
import re
import subprocess
import uuid

from .commissioning_review import read_json, regular
from .commissioning_spare import (
    CURRENT, FACTORY, GUARD, MINIMAL, SAVED_GUARD, SSH_RECEIPT, STATE, WANTS,
    _link_is, _locked_root, _qualified_release,
)
from .spare_staging import BOOT_ID, _require_guarded_boot
from .updates import SHA256, VERSION, UpdateError, _atomic_json, _sync_directory, sha256_file


SCHEMA = 'studica.ssh-commissioning/1'
HOLD = STATE / 'activation-in-progress'
RECOVERY = 'studica-minimal-recovery.service'


def _systemctl(*args):
    return subprocess.run(['/usr/bin/systemctl', *args], capture_output=True, text=True,
                          check=True, timeout=60).stdout.strip()


def _properties(unit):
    return dict(line.split('=', 1) for line in _systemctl(
        'show', '--no-pager', '-p', 'ActiveState', '-p', 'InvocationID', '-p', 'MainPID', unit).splitlines())


def _active_invocation(unit):
    report = _properties(unit)
    invocation = report.get('InvocationID', '')
    if report.get('ActiveState') != 'active' or re.fullmatch(r'[0-9a-f]{32}', invocation) is None:
        raise UpdateError(f'{unit} did not reach a stable active invocation')
    return invocation


def _readiness(root, version, domain):
    install = root / 'opt/studica/releases' / version / 'install'
    command = '''set -e
source /opt/ros/humble/setup.bash
source "$1/setup.bash"
export ROS_DOMAIN_ID="$2" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
exec /usr/bin/python3 -B "$1/lib/studica_vmxpi_ros2/studica_minimal_status.py" --timeout 25
'''
    outcome = subprocess.run(
        ['/bin/bash', '-c', command, 'studica-readiness', str(install), str(domain)],
        env={'PATH': '/usr/sbin:/usr/bin:/sbin:/bin', 'HOME': '/root',
             'PYTHONDONTWRITEBYTECODE': '1', 'ROS_LOG_DIR': '/var/log/studica-minimal'},
        capture_output=True, text=True, timeout=35, check=False)
    data = json.loads(outcome.stdout) if outcome.stdout.strip() else {}
    if not isinstance(data, dict):
        raise UpdateError('readiness probe returned an invalid report')
    if outcome.returncode or data.get('ready_disarmed') is not True:
        raise UpdateError(f'fresh READY_DISARMED check failed: {str(data.get("reason", ""))[:250]}')
    return str(data.get('reason', ''))[:250]


def _move_guard(source, destination):
    os.rename(source, destination)
    _sync_directory(source.parent)


def _write_hold(root, transaction):
    hold = root / HOLD
    temp = hold.with_name(f'.ssh-commissioning-hold-{transaction}')
    try:
        _atomic_json(temp, {'transaction_id': transaction, 'owner': SCHEMA})
        os.link(temp, hold)
        _sync_directory(hold.parent)
    finally:
        temp.unlink(missing_ok=True)


def _owned_hold(root, record):
    hold = root / HOLD
    if not os.path.lexists(hold):
        return False
    if read_json(hold) != {'transaction_id': record['transaction_id'], 'owner': SCHEMA}:
        raise UpdateError('a foreign maintenance lock requires investigation')
    return True


def _paths(root, version):
    return ((root / CURRENT, f'releases/{version}'),
            (root / WANTS / MINIMAL, '../' + MINIMAL),
            (root / WANTS / FACTORY, '../' + FACTORY))


def _restore_guarded(root, record):
    guard, saved = root / GUARD, root / SAVED_GUARD
    if os.path.lexists(guard) == os.path.lexists(saved):
        raise UpdateError('expected exactly one factory guard')
    marker = guard if os.path.lexists(guard) else saved
    if sha256_file(regular(marker)) != record.get('guard_sha256'):
        raise UpdateError('the recorded factory guard differs')
    hold = _owned_hold(root, record)
    if marker == saved:
        _move_guard(saved, guard)
    record['state'] = 'ROLLING_BACK'
    _atomic_json(root / SSH_RECEIPT, record)
    for unit in (MINIMAL, RECOVERY):
        _systemctl('stop', unit)
        properties = _properties(unit)
        if properties.get('ActiveState') not in ('inactive', 'failed') or properties.get('MainPID') != '0':
            raise UpdateError(f'{unit} did not stop; recovery receipt retained')
    links = _paths(root, record['version'])
    for path, target in links:
        _link_is(path, target, optional=True)
    for path, _ in links[:2]:
        path.unlink(missing_ok=True)
        _sync_directory(path.parent)
    factory_link, factory_target = links[2]
    if not os.path.lexists(factory_link):
        factory_link.symlink_to(factory_target)
        _sync_directory(factory_link.parent)
    if hold:
        (root / HOLD).unlink()
        _sync_directory((root / HOLD).parent)
    _systemctl('restart', FACTORY)
    if _properties(FACTORY).get('ActiveState') != 'active':
        raise UpdateError('factory status did not recover')
    record['state'] = 'ROLLED_BACK_UNCOMMISSIONED'
    _atomic_json(root / SSH_RECEIPT, record)
    return record


def _start(root, evidence, policy, boot_id):
    """Use only already reviewed and locked inputs."""
    version = evidence['version']
    record = {
        'schema': SCHEMA, 'state': 'PREPARING', 'transaction_id': uuid.uuid4().hex,
        'boot_id': boot_id, 'device_id': evidence['device_id'], 'version': version,
        'manifest_sha256': evidence['manifest_sha256'], 'artifact_sha256': evidence['artifact_sha256'],
        'startup_policy_sha256': policy, 'guard_sha256': sha256_file(regular(root / GUARD)),
    }
    _atomic_json(root / SSH_RECEIPT, record)
    try:
        # With no current link, removing the guard only admits the stock
        # independent recovery service. That service must finish before the
        # commissioning hold is introduced and the application is selected.
        _move_guard(root / GUARD, root / SAVED_GUARD)
        _systemctl('start', RECOVERY)
        _active_invocation(RECOVERY)
        _write_hold(root, record['transaction_id'])
        (root / CURRENT).symlink_to(f'releases/{version}')
        _sync_directory((root / CURRENT).parent)
        record['state'] = 'CHECKING'
        _atomic_json(root / SSH_RECEIPT, record)
        _systemctl('start', MINIMAL)
        invocation = _active_invocation(MINIMAL)
        record['readiness'] = _readiness(root, version, evidence['domain_id'])
        if _active_invocation(MINIMAL) != invocation or not _owned_hold(root, record):
            raise UpdateError('runtime restarted or the commissioning hold changed during the check')
        record['runtime_invocation'] = invocation
        (root / WANTS / MINIMAL).symlink_to('../' + MINIMAL)
        (root / WANTS / FACTORY).unlink()
        _sync_directory(root / WANTS)
        _systemctl('stop', FACTORY)
        if _active_invocation(MINIMAL) != invocation:
            raise UpdateError('the minimal runtime restarted during finalization')
        record['state'] = 'READY_DISARMED'
        _atomic_json(root / SSH_RECEIPT, record)
    except (OSError, ValueError, UpdateError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        _restore_guarded(root, record)
        raise UpdateError(f'commissioning rolled back to UNCOMMISSIONED: {error}') from error
    # The successful transaction is durable before the motion inhibit is
    # released. The supervisor still requires a new local enable sequence.
    if not _owned_hold(root, record):
        raise UpdateError('commissioning hold disappeared before completion')
    (root / HOLD).unlink()
    _sync_directory((root / HOLD).parent)
    return record


def commission(root, manifest, archive, public_key, validator, *, expected_device_id, expected_boot_id):
    with _locked_root(root, allow_live=True) as root:
        existing = root / SSH_RECEIPT
        earlier = _receipt(root, expected_device_id) if os.path.lexists(existing) else None
        completed = earlier is not None and earlier['state'] == 'ROLLED_BACK_UNCOMMISSIONED'
        _require_guarded_boot(root, expected_boot_id, completed_ssh_rollback=completed)
        evidence, policy = _qualified_release(
            root, manifest, archive, public_key, validator, expected_device_id, live=True)
        _require_guarded_boot(root, expected_boot_id, completed_ssh_rollback=completed)
        if completed:
            history = existing.with_name(f"ssh-commissioning-{earlier['transaction_id']}.json")
            if os.path.lexists(history):
                raise UpdateError('the previous SSH commissioning history already exists')
            existing.rename(history)
            _sync_directory(existing.parent)
        return _start(root, evidence, policy, expected_boot_id)


def _receipt(root, device):
    record = read_json(root / SSH_RECEIPT)
    if (record.get('schema') != SCHEMA or record.get('device_id') != device
            or read_json(root / 'etc/studica-factory-image.json').get('device_id') != device
            or record.get('state') not in (
                'PREPARING', 'CHECKING', 'READY_DISARMED', 'ROLLING_BACK', 'ROLLED_BACK_UNCOMMISSIONED')
            or not VERSION.fullmatch(str(record.get('version', '')))
            or not SHA256.fullmatch(str(record.get('guard_sha256', '')))
            or re.fullmatch(r'[0-9a-f]{32}', str(record.get('transaction_id', ''))) is None):
        raise UpdateError('invalid SSH commissioning receipt')
    return record


def recover(root, *, expected_device_id, expected_boot_id):
    with _locked_root(root, allow_live=True) as root:
        if (root / BOOT_ID).read_text().strip() != expected_boot_id:
            raise UpdateError('the recovery boot ID differs from preflight')
        record = _receipt(root, expected_device_id)
        if record['state'] == 'READY_DISARMED' and not _owned_hold(root, record):
            raise UpdateError('commissioning completed; use the approved runtime maintenance procedure')
        if record['state'] == 'ROLLED_BACK_UNCOMMISSIONED':
            _require_guarded_boot(root, expected_boot_id, completed_ssh_rollback=True)
            return record
        return _restore_guarded(root, record)
