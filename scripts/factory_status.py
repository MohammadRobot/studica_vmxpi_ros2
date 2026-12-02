#!/usr/bin/env python3
"""Report a development factory overlay state without starting ROS or services."""
import argparse
import json
from pathlib import Path


def status(root):
    root = Path(root)
    try:
        if not (root / 'etc/studica-factory-uncommissioned').is_file():
            raise ValueError('uncommissioned marker missing')
        receipt = json.loads((root / 'etc/studica-factory-image.json').read_text())
        if (receipt.get('schema') != 'studica.factory-image/1'
                or receipt.get('activation_authorized') is not False
                or receipt.get('startup_mode') != 'status_only'):
            raise ValueError('unexpected factory receipt')
        current = root / 'opt/studica/current'
        if current.exists() or current.is_symlink():
            raise ValueError('current release unexpectedly selected')
        return {'state': 'UNCOMMISSIONED', 'reason': 'development factory overlay',
                'activation_authorized': False,
                'model_id': receipt['model_id'], 'device_id': receipt['device_id']}
    except (OSError, ValueError, TypeError, AttributeError, KeyError):
        return {'state': 'BLOCKED', 'reason': 'missing or inconsistent factory receipt',
                'activation_authorized': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('/'))
    args = parser.parse_args()
    result = status(args.root)
    print(json.dumps(result, sort_keys=True))
    return 0 if result['state'] == 'UNCOMMISSIONED' else 2


if __name__ == '__main__':
    raise SystemExit(main())
