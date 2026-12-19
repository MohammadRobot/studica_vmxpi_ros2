#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Per-robot classroom domain in /etc/studica/robot.env."""

import importlib.machinery
import importlib.util
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "studica_set_domain.py"
loader = importlib.machinery.SourceFileLoader("studica_set_domain", str(SCRIPT))
spec = importlib.util.spec_from_loader(loader.name, loader)
TOOL = importlib.util.module_from_spec(spec)
loader.exec_module(TOOL)


def run(*args):
    return subprocess.run([sys.executable, "-I", str(SCRIPT), *args],
                          capture_output=True, text=True, check=False)


def test_replaces_template_domain_and_keeps_other_settings(tmp_path):
    env = tmp_path / "etc/studica/robot.env"
    env.parent.mkdir(parents=True)
    env.write_text((ROOT / "deployment/config/robot.env").read_text())
    result = run("--root", str(tmp_path), "--domain-id", "3")
    assert result.returncode == 0, result.stderr
    text = env.read_text()
    assert [line for line in text.splitlines() if line.startswith("ROS_DOMAIN_ID=")] == [
        "ROS_DOMAIN_ID=3"]
    assert TOOL.current_domain(env) == 3
    assert "CYCLONEDDS_URI=file:///etc/studica/cyclonedds.xml" in text
    assert "8160:8261" in result.stdout


def test_creates_missing_file_and_shows_value(tmp_path):
    assert run("--root", str(tmp_path)).returncode == 1
    assert run("--root", str(tmp_path), "--domain-id", "12").returncode == 0
    shown = run("--root", str(tmp_path))
    assert shown.returncode == 0 and "ROS_DOMAIN_ID=12" in shown.stdout


def test_warns_on_shared_defaults_and_rejects_out_of_range(tmp_path):
    assert "WARNING" in run("--root", str(tmp_path), "--domain-id", "42").stderr
    assert run("--root", str(tmp_path), "--domain-id", "101").returncode == 2
    assert TOOL.current_domain(tmp_path / "etc/studica/robot.env") == 42


def test_export_form_is_replaced(tmp_path):
    env = tmp_path / "etc/studica/robot.env"
    env.parent.mkdir(parents=True)
    env.write_text("export ROS_DOMAIN_ID=5\nROBOT_PROFILE=studica_x_drive_hw\n")
    TOOL.write_domain(env, 7)
    assert env.read_text() == "ROBOT_PROFILE=studica_x_drive_hw\nROS_DOMAIN_ID=7\n"


def test_rules_match_platform_provisioning():
    platform = pytest.importorskip("studica_robot_platform.provisioning")
    for domain in (0, 3, 100):
        assert TOOL.dds_port_range(domain) == platform.dds_port_range(domain)
