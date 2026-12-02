#!/usr/bin/env python3
"""Inspect the installed ground robot catalog without starting ROS."""
import argparse
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from studica_robot_platform.catalog import describe, load_catalog


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog', type=Path)
    parser.add_argument('--profile-root', type=Path)
    args = parser.parse_args()
    share = Path(get_package_share_directory('studica_vmxpi_ros2'))
    try:
        catalog = load_catalog(args.catalog or share / 'catalog/ground-robots-v1.json')
        print(json.dumps(describe(catalog, args.profile_root or share / 'config/profiles'), indent=2))
    except (OSError, ValueError, TypeError) as error:
        parser.exit(2, f'catalog rejected: {error}\n')


if __name__ == '__main__':
    main()
