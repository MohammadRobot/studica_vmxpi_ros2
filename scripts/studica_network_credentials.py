#!/usr/bin/env python3
"""Privately prepare credential-bearing NetworkManager candidates on a local PC."""
import argparse
import getpass
import json
from pathlib import Path
import sys
import warnings

from studica_robot_platform.network_credentials import provision, review_fingerprints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('network', 'device', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--review', action='store_true', help='read-only public profile fingerprints')
    args = parser.parse_args()
    try:
        if args.review:
            report = review_fingerprints(args.output, json.loads(args.network.read_text()),
                                         json.loads(args.device.read_text()))
            print(json.dumps(report, indent=2))
            return
        if not sys.stdin.isatty():
            raise ValueError('interactive local terminal required')
        with warnings.catch_warnings():
            warnings.simplefilter('error', getpass.GetPassWarning)
            wifi = getpass.getpass('Classroom Wi-Fi credential: ')
            hotspot = getpass.getpass('Unique robot hotspot credential: ')
            confirmation = getpass.getpass('Repeat hotspot credential: ')
        if hotspot != confirmation:
            raise ValueError('hotspot confirmation differs')
        receipt = provision(args.output, json.loads(args.network.read_text()),
                            json.loads(args.device.read_text()), wifi, hotspot)
        print(json.dumps(receipt, indent=2))
    except (OSError, ValueError, TypeError, ImportError, getpass.GetPassWarning, EOFError):
        # Never include credential values or parser diagnostics in output.
        parser.exit(2, 'credential preparation rejected; verify inputs and private output path\n')


if __name__ == '__main__':
    main()
