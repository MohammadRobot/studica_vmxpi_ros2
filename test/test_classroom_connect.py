#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Classroom networking: robot N = domain N, unicast Cyclone DDS on both sides."""

import importlib.machinery
import importlib.util
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    loader = importlib.machinery.SourceFileLoader(name, str(ROOT / "scripts" / f"{name}.py"))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


NETWORK = load("studica_network")
CONNECT = load("studica_connect")
NS = {"c": "https://cdds.io/config"}


def run(script, *args):
    return subprocess.run([sys.executable, "-I", str(ROOT / "scripts" / script), *args],
                          capture_output=True, text=True, check=False, timeout=20)


def peers(xml_text):
    root = ET.fromstring(xml_text)
    assert root.find(".//c:AllowMulticast", NS).text == "false"
    return [peer.get("Address") for peer in root.findall(".//c:Peer", NS)]


def test_robot_setup_sets_domain_cyclone_and_keeps_other_settings(tmp_path):
    env = tmp_path / "etc/studica/robot.env"
    env.parent.mkdir(parents=True)
    env.write_text("STUDICA_ROBOT_PROFILE=studica_x_drive_hw\nROS_DOMAIN_ID=30\n"
                   "export RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n")
    result = run("studica_network.py", "--root", str(tmp_path), "--robot", "21",
                 "--peer", "192.168.2.10")
    assert result.returncode == 0, result.stderr
    lines = env.read_text().splitlines()
    assert "STUDICA_ROBOT_PROFILE=studica_x_drive_hw" in lines
    assert [line for line in lines if "ROS_DOMAIN_ID" in line] == ["ROS_DOMAIN_ID=21"]
    assert [line for line in lines if "RMW_IMPLEMENTATION" in line] == [
        "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"]
    assert "CYCLONEDDS_URI=file:///etc/studica/cyclonedds.xml" in lines
    xml = (tmp_path / "etc/studica/cyclonedds.xml").read_text()
    assert peers(xml) == ["127.0.0.1", "172.22.11.1", "192.168.2.10"]
    assert "AddLocalhost" not in xml  # rejected by Humble's Cyclone DDS 0.10
    assert "studica_connect 21" in result.stdout


def test_robot_setup_can_list_only_itself(tmp_path):
    result = run("studica_network.py", "--root", str(tmp_path), "--robot", "5",
                 "--no-cable-laptop")
    assert result.returncode == 0, result.stderr
    assert peers((tmp_path / "etc/studica/cyclonedds.xml").read_text()) == ["127.0.0.1"]


@pytest.mark.parametrize("args", [["--robot", "0"], ["--robot", "101"],
                                  ["--robot", "3", "--peer", "127.0.0.1"],
                                  ["--robot", "3", "--peer", "not-an-ip"]])
def test_robot_setup_rejects_unsafe_values(tmp_path, args):
    result = run("studica_network.py", "--root", str(tmp_path), *args)
    assert result.returncode == 2
    assert not (tmp_path / "etc/studica/cyclonedds.xml").exists()


def test_robot_setup_needs_root_for_the_real_system():
    if NETWORK.os.geteuid() == 0:
        pytest.skip("running as root")
    result = run("studica_network.py", "--robot", "3")
    assert result.returncode == 2
    assert "sudo" in result.stderr


def test_classroom_file_gives_subnet_rule_and_overrides(tmp_path):
    config = tmp_path / "classroom.conf"
    config.write_text("# classroom\nsubnet = 192.168.2   # robot N = .N\n21 = 192.168.2.173\n")
    subnet, robots = CONNECT.read_classroom(config)
    assert CONNECT.robot_address(21, subnet, robots) == "192.168.2.173"
    assert CONNECT.robot_address(22, subnet, robots) == "192.168.2.22"
    with pytest.raises(CONNECT.ConnectError):
        CONNECT.robot_address(22, None, {})
    config.write_text("subnet = 192.168\n")
    with pytest.raises(CONNECT.ConnectError):
        CONNECT.read_classroom(config)


def test_connect_prints_standard_exports_and_writes_robot_profile(tmp_path):
    config = tmp_path / "classroom.conf"
    config.write_text("subnet = 192.168.2\n")
    result = run("studica_connect.py", "21", "--config", str(config),
                 "--profile-dir", str(tmp_path / "robots"), "--local-ip", "192.168.2.10")
    assert result.returncode == 0, result.stderr
    assert "export ROS_DOMAIN_ID=21\n" in result.stdout
    assert "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n" in result.stdout
    profile = tmp_path / "robots" / "robot21.xml"
    assert f"export CYCLONEDDS_URI={profile.as_uri()}" in result.stdout
    xml = profile.read_text()
    assert peers(xml) == ["127.0.0.1", "192.168.2.21"]
    assert 'address="192.168.2.10"' in xml


def test_connect_cable_uses_studica_service_address(tmp_path):
    result = run("studica_connect.py", "7", "--cable", "--config", str(tmp_path / "none"),
                 "--profile-dir", str(tmp_path), "--local-ip", "172.22.11.1")
    assert result.returncode == 0, result.stderr
    assert peers((tmp_path / "robot7.xml").read_text())[-1] == "172.22.11.2"


def test_connect_without_an_address_explains_the_fix(tmp_path):
    result = run("studica_connect.py", "7", "--config", str(tmp_path / "none"),
                 "--profile-dir", str(tmp_path), "--local-ip", "10.0.0.5")
    assert result.returncode == 2
    assert result.stdout == ""
    assert "subnet" in result.stderr


def test_shell_function_has_valid_syntax_and_never_evals_help():
    script = ROOT / "scripts" / "studica_connect.bash"
    subprocess.run(["bash", "-n", str(script)], check=True)
    result = subprocess.run(
        ["bash", "-c", f"source {script}; studica_connect --help >/dev/null; "
                       "echo domain=${ROS_DOMAIN_ID:-unset}"],
        capture_output=True, text=True, check=False, timeout=20,
        env={"PATH": "/usr/bin:/bin", "HOME": "/tmp"})
    assert "domain=unset" in result.stdout


def test_shipped_robot_dds_template_has_no_attributes_humble_rejects():
    text = (ROOT / "deployment/config/cyclonedds.xml").read_text(encoding="utf-8")
    assert "AddLocalhost" not in text
    assert "127.0.0.1" in peers(text)
