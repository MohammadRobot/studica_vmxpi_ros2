#!/usr/bin/env python3
"""Validate or export offline Ethernet, Wi-Fi and hotspot candidates."""
import argparse
import json
from pathlib import Path

from studica_robot_platform.network_config import classroom, export, render, verify


def load(path):
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for action in ('validate', 'export', 'verify'):
        command = commands.add_parser(action)
        command.add_argument('--device', type=Path, required=True)
        command.add_argument('--network', type=Path, required=True)
        if action != 'validate':
            command.add_argument('--output', type=Path, required=True)
    inventory = commands.add_parser('classroom')
    inventory.add_argument('--network', type=Path, nargs='+', required=True)
    inventory.add_argument('--simulation-domain', type=int, action='append', default=[])
    args = parser.parse_args()
    try:
        if args.command == 'classroom':
            report = classroom([load(path) for path in args.network], args.simulation_domain)
        else:
            network, device = load(args.network), load(args.device)
            if args.command == 'validate':
                _, report = render(network, device)
            else:
                action = export if args.command == 'export' else verify
                report = action(args.output, network, device)
        print(json.dumps(report, indent=2, sort_keys=True))
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(2, f'network review rejected: {error}\n')


if __name__ == '__main__':
    main()
