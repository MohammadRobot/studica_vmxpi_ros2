#!/usr/bin/env python3
"""Review, stage, or commission a Studica release in an offline root."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import uuid


def profile_validator():
    script = Path(__file__).resolve()
    source = script.parents[1] / 'bringup/launch/profile_validation.py'
    if source.is_file():
        return source
    return script.parents[2] / 'share/studica_vmxpi_ros2/launch/profile_validation.py'


def main():
    sys.dont_write_bytecode = True
    from studica_robot_platform.commissioning_review import review
    from studica_robot_platform import commissioning_spare
    from studica_robot_platform.updates import UpdateError

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    for name in ('manifest', 'artifact', 'public-key'):
        parser.add_argument('--' + name, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--prepare-spare', action='store_true',
                      help='set first-boot selection in the explicitly mounted offline spare root')
    mode.add_argument('--rollback-spare', action='store_true',
                      help='restore the factory state in the explicitly mounted offline spare root')
    mode.add_argument('--startup-policy-digest', action='store_true',
                      help='fingerprint the startup units of the guarded offline root')
    mode.add_argument('--stage-spare', action='store_true',
                      help='install a signed RT successor on a guarded offline spare root')
    mode.add_argument('--rollback-staging', action='store_true',
                      help='undo an offline spare-card staging operation')
    mode.add_argument('--commission-ssh', action='store_true',
                      help='start and verify the production-approved runtime on the guarded SSH target')
    mode.add_argument('--recover-ssh', action='store_true',
                      help='restore factory inhibition after interrupted SSH commissioning')
    parser.add_argument('--base-release', type=Path)
    parser.add_argument('--base-public-key', type=Path)
    parser.add_argument('--candidate-release', type=Path)
    parser.add_argument('--expected-device-id')
    parser.add_argument('--live-guarded-boot-id',
                        help='pin an SSH operation to the observed live boot')
    parser.add_argument('--profile-validator', type=Path,
                        default=profile_validator())
    args = parser.parse_args()
    try:
        live_boot = args.live_guarded_boot_id
        live_commission = args.commission_ssh or args.recover_ssh
        if live_commission and live_boot is None:
            raise UpdateError('SSH commissioning and recovery require the observed live boot ID')
        if live_boot is not None and (
                not (args.stage_spare or args.rollback_staging or live_commission) or args.root != Path('/')
                or os.geteuid() != 0 or str(uuid.UUID(live_boot)) != live_boot):
            raise UpdateError('a live SSH operation requires root, --root / and the observed boot ID')
        if args.startup_policy_digest:
            if args.root.resolve() == Path('/'):
                raise UpdateError('startup policy inspection requires a separate offline root')
            print(commissioning_spare.startup_policy_digest(args.root))
            return 0
        if args.prepare_spare or args.rollback_spare or args.stage_spare or args.rollback_staging or live_commission:
            if not args.expected_device_id:
                parser.error('spare-card operations require --expected-device-id')
            if live_boot is None:
                commissioning_spare.require_offline_mount(args.root)
        if live_commission:
            from studica_robot_platform import commissioning_ssh
            options = {'expected_device_id': args.expected_device_id, 'expected_boot_id': live_boot}
            if args.commission_ssh:
                if not all((args.manifest, args.artifact, args.public_key)):
                    parser.error('provide the production --manifest, --artifact and --public-key')
                result = commissioning_ssh.commission(
                    args.root, args.manifest, args.artifact, args.public_key, args.profile_validator, **options)
            else:
                result = commissioning_ssh.recover(args.root, **options)
        elif args.stage_spare or args.rollback_staging:
            from studica_robot_platform import spare_staging
            if args.stage_spare:
                if not all((args.base_release, args.base_public_key, args.candidate_release,
                            args.public_key)):
                    parser.error('provide --base-release, --base-public-key, --candidate-release and --public-key')
                result = spare_staging.stage(
                    args.root, args.base_release, args.base_public_key, args.candidate_release,
                    args.public_key, args.profile_validator, expected_device_id=args.expected_device_id,
                    expected_live_boot_id=live_boot)
            else:
                result = spare_staging.rollback(args.root, expected_device_id=args.expected_device_id,
                                                expected_live_boot_id=live_boot)
        elif args.rollback_spare:
            result = commissioning_spare.rollback(args.root, expected_device_id=args.expected_device_id)
        else:
            if not all((args.manifest, args.artifact, args.public_key)):
                parser.error('provide --manifest, --artifact and --public-key')
            inputs = (args.root, args.manifest, args.artifact, args.public_key, args.profile_validator)
            if args.prepare_spare:
                result = commissioning_spare.prepare(*inputs, expected_device_id=args.expected_device_id)
            else:
                result = review(*inputs)
    except (OSError, UpdateError, ValueError, KeyError, TypeError, tarfile.TarError,
            subprocess.SubprocessError) as error:
        parser.exit(2, f'commissioning review blocked: {error}\n')
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if result['state'] in ('REVIEW_COMPLETE', 'PENDING_FIRST_BOOT', 'STAGED', 'ROLLED_BACK',
                                    'READY_DISARMED', 'ROLLED_BACK_UNCOMMISSIONED') else 2


if __name__ == '__main__':
    raise SystemExit(main())
