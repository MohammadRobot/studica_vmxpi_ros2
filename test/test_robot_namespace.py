#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Optional standard ROS 2 robot namespace and TF frame prefix."""

from pathlib import Path
import re
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
LAUNCH_DIR = ROOT / "bringup" / "launch"
sys.path.insert(0, str(LAUNCH_DIR))
sys.path.insert(0, str(ROOT))

from _launch_helpers import (  # noqa: E402
    frame_prefix_for,
    namespace_parameter_file,
    normalize_namespace,
)

PROFILES = sorted((ROOT / "bringup/config/profiles").glob("*/robot_controllers.yaml"))


@pytest.mark.parametrize("value,expected", [
    ("", ""), ("  ", ""), ("robot1", "robot1"), ("/robot1/", "robot1"),
    ("class_a/robot2", "class_a/robot2"),
])
def test_normalize_namespace(value, expected):
    assert normalize_namespace(value) == expected
    assert frame_prefix_for(value) == (f"{expected}/" if expected else "")


@pytest.mark.parametrize("value", ["1robot", "robot-1", "robot 1", "robot1//x", "r'1"])
def test_invalid_namespace_rejected(value):
    with pytest.raises(ValueError):
        normalize_namespace(value)


@pytest.mark.parametrize("controllers", PROFILES, ids=lambda path: path.parent.name)
def test_no_namespace_keeps_every_profile_unchanged(controllers):
    data = yaml.safe_load(controllers.read_text(encoding="utf-8"))
    original = yaml.safe_dump(data)
    assert yaml.safe_dump(namespace_parameter_file(data, "")) == original


@pytest.mark.parametrize("controllers", PROFILES, ids=lambda path: path.parent.name)
def test_namespace_scopes_every_profile(controllers):
    data = namespace_parameter_file(
        yaml.safe_load(controllers.read_text(encoding="utf-8")), "robot1")
    assert data and all(key.startswith("/robot1/") for key in data)
    assert "/robot1/controller_manager" in data
    for node in data.values():
        parameters = (node or {}).get("ros__parameters", {})
        for name in ("base_frame_id", "odom_frame_id", "frame_id"):
            if name in parameters:
                assert parameters[name].startswith("robot1/"), (name, parameters[name])
        if "odom_frame_id" in parameters:
            assert parameters["tf_frame_prefix_enable"] is False


def test_ekf_frames_and_inputs_follow_namespace():
    config = yaml.safe_load((ROOT / "bringup/config/hardware_imu_odometry.yaml").read_text())
    scoped = namespace_parameter_file(config, "robot1")
    parameters = scoped["/robot1/hardware_odometry_filter"]["ros__parameters"]
    assert parameters["odom_frame"] == "robot1/odom"
    assert parameters["base_link_frame"] == "robot1/base_footprint"
    assert parameters["world_frame"] == "robot1/odom"
    assert parameters["odom0"] == "wheel/odom"
    assert parameters["imu0"] == "imu"


def test_runtime_uses_relative_topics_except_shared_tf():
    allowed = {"/tf", "/imu", "/controller_manager", "/share", "/lib", "/diagnostics"}
    for name in ("_robot_runtime.launch.py", "bringup.launch.py", "robot.launch.py"):
        text = (LAUNCH_DIR / name).read_text(encoding="utf-8")
        absolute = set(re.findall(r'"(/[a-z_]+(?:/[a-z_~]+)*)"', text))
        # /imu and /controller_manager remain only as Gazebo-only defaults,
        # where a namespace is rejected.
        assert absolute <= allowed, (name, sorted(absolute - allowed))


def test_namespace_rejected_in_gazebo_and_wrapped_in_group():
    bringup = (LAUNCH_DIR / "bringup.launch.py").read_text(encoding="utf-8")
    assert "PushRosNamespace(namespace)" in bringup
    assert 'namespace and mode == "gz_sim"' in bringup
    runtime = (LAUNCH_DIR / "_robot_runtime.launch.py").read_text(encoding="utf-8")
    assert 'frame_prefix=ParameterValue(LaunchConfiguration("frame_prefix")' in runtime
