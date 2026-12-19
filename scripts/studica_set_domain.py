#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Show or set this robot's ROS_DOMAIN_ID in /etc/studica/robot.env.

Every robot and every simulation on a shared classroom network needs its own
domain, so the same topic names (cmd_vel, odom, scan) never mix between robots.
Students pick a robot by using its domain number on their computer.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import os

# Standalone on purpose: plain python3 with no ROS environment, so it also works
# under sudo on a factory image. Keep the rules in step with
# studica_robot_platform/provisioning.py (validate_domain_id, dds_port_range).
ENV_FILE = "/etc/studica/robot.env"
COMMON_DEFAULTS = {0: "the ROS 2 default", 42: "the shipped robot.env template value"}


class ProvisioningError(RuntimeError):
    """Unsafe domain value or env file."""


def validate_domain_id(value: int) -> int:
    if type(value) is not int or not 0 <= value <= 100:
        raise ProvisioningError("classroom ROS domain must be an integer from 0 through 100")
    return value


def dds_port_range(domain_id: int) -> str:
    """Unicast discovery/data ports for Cyclone participant indices 0..50."""
    first = 7410 + 250 * validate_domain_id(domain_id)
    return f"{first}:{first + 101}"


def env_path(root: Path) -> Path:
    if not root.is_absolute() or root.is_symlink() or not root.is_dir():
        raise ProvisioningError("--root must be an absolute, real directory")
    return root.resolve() / ENV_FILE.lstrip("/")


def write_domain(path: Path, domain_id: int) -> None:
    """Replace every ROS_DOMAIN_ID line atomically, keeping all other settings."""
    validate_domain_id(domain_id)
    lines = path.read_text(encoding="utf-8").splitlines() if path.exists() else []
    kept = [line for line in lines
            if not line.strip().removeprefix("export ").lstrip().startswith("ROS_DOMAIN_ID=")]
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_text("\n".join(kept + [f"ROS_DOMAIN_ID={domain_id}"]) + "\n",
                             encoding="utf-8")
        temporary.chmod(0o644)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def current_domain(path: Path) -> int | None:
    """Return the last ROS_DOMAIN_ID in an env file, or None when unset."""
    if not path.is_file():
        return None
    value = None
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        if line.startswith("ROS_DOMAIN_ID="):
            value = line.split("=", 1)[1].strip().strip("'\"")
    if value is None:
        return None
    try:
        return int(value)
    except ValueError as error:
        raise ProvisioningError(f"{path} has a non-numeric ROS_DOMAIN_ID: {value}") from error


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--domain-id", type=int,
                        help="unique classroom domain for this robot (0..100); omit to show it")
    parser.add_argument("--root", type=Path, default=Path("/"),
                        help="target filesystem root (default /), for preparing an SD card image")
    args = parser.parse_args(argv)
    try:
        path = env_path(args.root)
        before = current_domain(path)
        if args.domain_id is None:
            if before is None:
                print(f"{path}: ROS_DOMAIN_ID is not set (ROS 2 falls back to domain 0)")
                return 1
            print(f"{path}: ROS_DOMAIN_ID={before}")
            return 0
        write_domain(path, args.domain_id)
    except PermissionError:
        print(f"ERROR: cannot write {ENV_FILE}; rerun with sudo", file=sys.stderr)
        return 2
    except (OSError, ProvisioningError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    print(f"{path}: ROS_DOMAIN_ID {before if before is not None else 'unset'} -> {args.domain_id}")
    if args.domain_id in COMMON_DEFAULTS:
        print(f"WARNING: domain {args.domain_id} is {COMMON_DEFAULTS[args.domain_id]}; "
              "other robots may already use it", file=sys.stderr)
    print(f"DDS UDP ports for this domain: {dds_port_range(args.domain_id)}")
    print("Restart the robot stack (or reboot) for the new domain to take effect.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
