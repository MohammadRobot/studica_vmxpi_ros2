#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Systemd fixture adapter for the shared commissioning trial transaction."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from studica_robot_platform.commissioning_trial import CommissioningTrial
from studica_robot_platform.updates import UpdateError


def run_probe(program, boot_id):
    fault = os.environ.get('STUDICA_FIRST_INSTALL_FAULT', 'none')
    if fault == 'interrupt':
        # Flush the disposable VM before exposing the fault injection boundary.
        os.sync()
        print('STUDICA_FIRST_INSTALL_CHECKING_DURABLE', flush=True)
        time.sleep(150)
    result = subprocess.run(
        ['/usr/bin/python3', '-I', str(program), boot_id, fault],
        check=True, timeout=15, text=True, capture_output=True)
    return json.loads(result.stdout)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('prepare', 'boot'))
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    try:
        fixture = CommissioningTrial(args.root)
        if args.command == 'prepare':
            result = fixture.prepare()
        else:
            boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            result = fixture.check_boot(boot_id, run_probe)
        print('STUDICA_FIRST_INSTALL=' + json.dumps(result, sort_keys=True), flush=True)
    except (OSError, UpdateError, TypeError, ValueError) as error:
        parser.exit(2, f'first-install fixture blocked: {error}\n')


if __name__ == '__main__':
    main()
