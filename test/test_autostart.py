#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Fail-closed checks for the power-on autostart runner and unit."""

import configparser
import os
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).parents[1]
RUNNER = ROOT / "scripts" / "studica_autostart"
UNIT = ROOT / "deployment" / "autostart" / "studica-autostart.service"


def run_runner(tmp_path, **env):
    environment = {"PATH": os.environ["PATH"], "STUDICA_WORKSPACE": str(tmp_path)}
    environment.update(env)
    return subprocess.run(
        ["bash", str(RUNNER)], env=environment, capture_output=True, text=True, timeout=10
    )


def test_runner_requires_a_profile(tmp_path):
    result = run_runner(tmp_path)
    assert result.returncode == 1
    assert "STUDICA_ROBOT_PROFILE is not set" in result.stderr


@pytest.mark.parametrize("profile", ["x;rm", "../etc", "a b", "$(id)"])
def test_runner_rejects_unsafe_profile_names(tmp_path, profile):
    result = run_runner(tmp_path, STUDICA_ROBOT_PROFILE=profile)
    assert result.returncode == 1
    assert "unsafe robot profile" in result.stderr


@pytest.mark.parametrize("args", ["use_lidar:=true;reboot", "use_lidar", "x:=$(id)"])
def test_runner_rejects_unsafe_launch_arguments(tmp_path, args):
    result = run_runner(
        tmp_path, STUDICA_ROBOT_PROFILE="studica_x_drive_hw", STUDICA_LAUNCH_ARGS=args
    )
    assert result.returncode == 1
    assert "unsafe launch argument" in result.stderr


def test_runner_requires_a_built_workspace(tmp_path):
    result = run_runner(tmp_path, STUDICA_ROBOT_PROFILE="studica_x_drive_hw")
    assert result.returncode == 1
    assert "No colcon install" in result.stderr


def test_unit_runs_as_root_and_excludes_other_hardware_owners():
    unit = configparser.ConfigParser(strict=False, interpolation=None)
    unit.read_string(UNIT.read_text(encoding="utf-8"))
    assert unit["Service"]["User"] == "root"
    assert unit["Service"]["ExecStart"] == "/usr/local/sbin/studica-autostart"
    assert unit["Service"]["EnvironmentFile"] == "-/etc/studica/robot.env"
    conflicts = unit["Unit"]["Conflicts"].split()
    for owner in ("studica-hardware.service", "studica-classroom.service",
                  "studica-minimal.service"):
        assert owner in conflicts
    assert unit["Install"]["WantedBy"] == "multi-user.target"


def test_installer_has_valid_syntax_and_refuses_non_root():
    installer = ROOT / "scripts" / "install_autostart.sh"
    subprocess.run(["bash", "-n", str(installer)], check=True)
    if os.geteuid() != 0:
        result = subprocess.run(
            ["bash", str(installer), "--profile", "studica_x_drive_hw"],
            capture_output=True, text=True, timeout=10,
        )
        assert result.returncode == 1
        assert "Run with sudo" in result.stderr


def test_installer_selects_cyclone_dds_without_overriding_a_choice():
    text = (ROOT / "scripts" / "install_autostart.sh").read_text(encoding="utf-8")
    assert "set_env RMW_IMPLEMENTATION rmw_cyclonedds_cpp" in text
    assert "if ! grep -q -E '^(export[[:space:]]+)?RMW_IMPLEMENTATION=' " in text
