#!/usr/bin/env python3
"""Prepare, start or recover a stationary native qualification session."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import tarfile


def main():
    sys.dont_write_bytecode = True
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='operation', required=True)
    prepare = subparsers.add_parser('prepare', help='emit unsigned permit input for the independent reviewer')
    start = subparsers.add_parser('start', help='start one guarded stationary run from the local console')
    recover = subparsers.add_parser('recover', help='restore the guarded state for a recorded permit')
    for command in (prepare, start):
        command.add_argument('--manifest', type=Path, required=True)
        command.add_argument('--artifact', type=Path, required=True)
    prepare.add_argument('--operator', required=True)
    prepare.add_argument('--reviewer', required=True)
    prepare.add_argument('--isolation-evidence-sha256', required=True)
    prepare.add_argument('--duration-seconds', type=int, default=120)
    start.add_argument('--permit', type=Path, required=True)
    start.add_argument('--motor-power-isolated', action='store_true', required=True)
    recover.add_argument('--permit-id', required=True)
    args = parser.parse_args()
    from studica_commission import profile_validator
    from studica_robot_platform import native_qualification as qualification
    from studica_robot_platform.network_interlock import TransactionError
    from studica_robot_platform.updates import UpdateError

    try:
        if args.operation == 'prepare':
            result = qualification.prepare(
                args.manifest, args.artifact, profile_validator(), operator=args.operator, reviewer=args.reviewer,
                isolation_evidence_sha256=args.isolation_evidence_sha256, duration_seconds=args.duration_seconds)
        elif args.operation == 'start':
            result = qualification.start(
                args.manifest, args.artifact, profile_validator(), args.permit,
                motor_power_isolated=args.motor_power_isolated)
        else:
            result = qualification.recover(args.permit_id)
    except (UpdateError, TransactionError, OSError, ValueError, KeyError, tarfile.TarError,
            subprocess.SubprocessError, KeyboardInterrupt) as error:
        parser.exit(2, f'qualification stopped or refused. Verify the guarded state and receipt. {error}\n')
    print(json.dumps(result, sort_keys=True))
    return 1 if args.operation == 'start' and result.get('worker_exit_code') != 0 else 0


if __name__ == '__main__':
    raise SystemExit(main())
