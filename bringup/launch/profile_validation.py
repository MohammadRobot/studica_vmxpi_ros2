#!/usr/bin/env python3
# Copyright (c) 2026 studica_vmxpi_ros2 contributors
# SPDX-License-Identifier: Apache-2.0
"""Shared robot-profile validation helpers used by launch and scripts."""

from __future__ import annotations

import math
import os
import re
from numbers import Real
from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError as exc:  # pragma: no cover
    raise RuntimeError(
        "Missing PyYAML. Install it with 'sudo apt install python3-yaml' "
        "or 'pip install pyyaml'."
    ) from exc


PROFILE_NAME_RE = re.compile(r"^[A-Za-z0-9_-]+$")
CHASSIS_MESH_URI_RE = re.compile(r"package://([A-Za-z][A-Za-z0-9_]*)/([^\\?#\x00-\x1f]+)")

REQUIRED_XACRO_KEYS = (
    "base_mass",
    "base_width",
    "base_length",
    "base_height",
    "wheel_mass",
    "wheel_len",
    "caster_wheel_mass",
    "caster_wheel_radius",
    "laser_pos_z",
    "laser_frame_z",
)

POSITIVE_XACRO_KEYS = (
    "base_mass",
    "base_width",
    "base_length",
    "base_height",
    "wheel_mass",
    "wheel_len",
    "caster_wheel_mass",
    "caster_wheel_radius",
)

PHYSICAL_GEOMETRY_KEYS = (
    "robot_mass",
    "ground_clearance",
    "wheelbase",
    "wheel_track",
    "overall_length",
    "overall_width",
    "use_chassis_mesh",
)

MEASURED_SENSOR_POSE_KEYS = (
    "laser_pos_x",
    "laser_pos_y",
    "laser_pos_z",
    "laser_roll",
    "laser_pitch",
    "laser_yaw",
    "cam_pos_x",
    "cam_pos_y",
    "cam_pos_z",
    "cam_roll",
    "cam_pitch",
    "cam_yaw",
    "imu_pos_x",
    "imu_pos_y",
    "imu_pos_z",
    "imu_roll",
    "imu_pitch",
    "imu_yaw",
)

REQUIRED_HW_KEYS = (
    "can_id",
    "motor_freq",
    "ticks_per_rotation",
    "speed_scale",
    "max_wheel_angular_velocity_rad_s",
    "left_front_motor",
    "left_rear_motor",
    "right_front_motor",
    "right_rear_motor",
    "invert_left_front_motor",
    "invert_left_rear_motor",
    "invert_right_front_motor",
    "invert_right_rear_motor",
    "invert_left_front_encoder",
    "invert_left_rear_encoder",
    "invert_right_front_encoder",
    "invert_right_rear_encoder",
)

NUMERIC_HW_KEYS = (
    "can_id",
    "motor_freq",
    "ticks_per_rotation",
    "speed_scale",
    "max_wheel_angular_velocity_rad_s",
    "left_front_motor",
    "left_rear_motor",
    "right_front_motor",
    "right_rear_motor",
)

BOOL_HW_KEYS = tuple(k for k in REQUIRED_HW_KEYS if k.startswith("invert_"))

REQUIRED_SAFETY_GATE_KEYS = (
    "estop_ok_dio_channel",
    "start_button_dio_channel",
    "reset_button_dio_channel",
    "stop_ok_dio_channel",
    "start_led_dio_channel",
    "stop_led_dio_channel",
    "button_debounce_ms",
    "safe_release_ms",
)

SUPPORTED_WHEEL_LAYOUTS = ("diff", "diff_4wd", "mecanum", "omni")
SUPPORTED_DRIVE_CONTROLLER_TYPES = (
    "diff_drive_controller/DiffDriveController",
    "mecanum_drive_controller/MecanumDriveController",
)

DEFAULT_DRIVE_CONTROLLER_NAME = "robot_base_controller"
DEFAULT_DRIVE_CONTROLLER_TYPE = "diff_drive_controller/DiffDriveController"
DEFAULT_WHEEL_LAYOUT = "diff"


def _is_number(value: Any) -> bool:
    return (
        isinstance(value, Real)
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def load_yaml(path: Path | str) -> dict[str, Any]:
    yaml_path = Path(path)
    with yaml_path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError("YAML root must be a mapping")
    return data


def drive_topics(controller_name: str, controller_type: str) -> tuple[str, str]:
    if controller_type == "mecanum_drive_controller/MecanumDriveController":
        return f"/{controller_name}/reference", f"/{controller_name}/odometry"
    return f"/{controller_name}/cmd_vel", f"/{controller_name}/odom"


def _read_drive_config(
    profile_name: str,
    profile_file: Path,
    profile: dict[str, Any],
    errors: list[str],
) -> tuple[str, str, str]:
    drive_cfg_raw = profile.get("drive")
    drive_cfg = drive_cfg_raw if isinstance(drive_cfg_raw, dict) else {}

    if drive_cfg_raw is not None and not isinstance(drive_cfg_raw, dict):
        errors.append(f"{profile_name}: {profile_file} 'drive' must be a mapping")

    wheel_layout = str(drive_cfg.get("wheel_layout", DEFAULT_WHEEL_LAYOUT)).strip().lower()
    controller_name = str(
        drive_cfg.get("controller_name", DEFAULT_DRIVE_CONTROLLER_NAME)
    ).strip()
    controller_type = str(
        drive_cfg.get("controller_type", DEFAULT_DRIVE_CONTROLLER_TYPE)
    ).strip()

    if wheel_layout not in SUPPORTED_WHEEL_LAYOUTS:
        errors.append(
            f"{profile_name}: {profile_file} drive.wheel_layout must be one of "
            f"{SUPPORTED_WHEEL_LAYOUTS}"
        )
    if not controller_name:
        errors.append(f"{profile_name}: {profile_file} drive.controller_name cannot be empty")
    if controller_type not in SUPPORTED_DRIVE_CONTROLLER_TYPES:
        errors.append(
            f"{profile_name}: {profile_file} drive.controller_type must be one of "
            f"{SUPPORTED_DRIVE_CONTROLLER_TYPES}"
        )

    if wheel_layout in ("diff", "diff_4wd") and (
        controller_type != "diff_drive_controller/DiffDriveController"
    ):
        errors.append(
            f"{profile_name}: {profile_file} {wheel_layout} layout requires "
            "diff_drive_controller"
        )
    if wheel_layout in ("mecanum", "omni") and (
        controller_type != "mecanum_drive_controller/MecanumDriveController"
    ):
        errors.append(
            f"{profile_name}: {profile_file} {wheel_layout} layout requires "
            "mecanum_drive_controller"
        )

    return controller_name, controller_type, wheel_layout


def validate_profile_files(
    profile_name: str,
    profile_file: Path | str,
    controllers_file: Path | str,
    *,
    check_mesh_file: bool = False,
    use_hardware: bool = False,
) -> tuple[list[str], str, str, str]:
    profile_path = Path(profile_file)
    controllers_path = Path(controllers_file)
    errors: list[str] = []

    drive_controller_name = DEFAULT_DRIVE_CONTROLLER_NAME
    drive_controller_type = DEFAULT_DRIVE_CONTROLLER_TYPE
    drive_wheel_layout = DEFAULT_WHEEL_LAYOUT

    if not PROFILE_NAME_RE.fullmatch(profile_name):
        errors.append(
            f"{profile_name}: invalid directory name "
            "(allowed: letters, numbers, '_' and '-')"
        )

    if not profile_path.exists():
        errors.append(f"{profile_name}: missing file {profile_path}")
    if not controllers_path.exists():
        errors.append(f"{profile_name}: missing file {controllers_path}")
    if errors:
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    try:
        profile = load_yaml(profile_path)
    except Exception as exc:  # pylint: disable=broad-except
        errors.append(f"{profile_name}: failed to parse {profile_path}: {exc}")
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    try:
        controllers = load_yaml(controllers_path)
    except Exception as exc:  # pylint: disable=broad-except
        errors.append(f"{profile_name}: failed to parse {controllers_path}: {exc}")
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    simulation_only = profile.get("simulation_only", False)
    if not isinstance(simulation_only, bool):
        errors.append(f"{profile_name}: simulation_only must be a boolean")
    elif simulation_only and use_hardware:
        errors.append(f"{profile_name}: simulation-only profile cannot use hardware")

    hardware_only = profile.get("hardware_only", False)
    if not isinstance(hardware_only, bool) or (hardware_only and simulation_only):
        errors.append(f"{profile_name}: invalid hardware_only or conflicting simulation_only")
    if profile_name == "studica_x_drive_hw" and hardware_only is not True:
        errors.append(f"{profile_name}: hardware_only must be true")

    xacro_cfg = profile.get("xacro")
    hw_cfg = profile.get("hardware")

    if not isinstance(xacro_cfg, dict):
        errors.append(f"{profile_name}: {profile_path} missing 'xacro' mapping")
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout
    if not isinstance(hw_cfg, dict):
        errors.append(f"{profile_name}: {profile_path} missing 'hardware' mapping")
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    (
        drive_controller_name,
        drive_controller_type,
        drive_wheel_layout,
    ) = _read_drive_config(profile_name, profile_path, profile, errors)
    drive_cfg = profile.get("drive", {})
    wheel_radius_value = drive_cfg.get("wheel_radius_m")
    if not _is_number(wheel_radius_value) or float(wheel_radius_value) <= 0.0:
        errors.append(
            f"{profile_name}: {profile_path} drive.wheel_radius_m must be > 0"
        )

    for key in REQUIRED_XACRO_KEYS:
        if key not in xacro_cfg:
            errors.append(f"{profile_name}: {profile_path} missing xacro key '{key}'")
            continue
        if not _is_number(xacro_cfg[key]):
            errors.append(
                f"{profile_name}: {profile_path} xacro key '{key}' must be numeric"
            )

    for key in REQUIRED_HW_KEYS:
        if key not in hw_cfg:
            errors.append(f"{profile_name}: {profile_path} missing hardware key '{key}'")

    safety_cfg = hw_cfg.get("safety_gate")
    if not isinstance(safety_cfg, dict):
        errors.append(
            f"{profile_name}: {profile_path} hardware.safety_gate must be a mapping"
        )
    else:
        for key in REQUIRED_SAFETY_GATE_KEYS:
            if key not in safety_cfg:
                errors.append(
                    f"{profile_name}: {profile_path} missing "
                    f"hardware.safety_gate.{key}"
                )
        for channel_key in (
            "estop_ok_dio_channel",
            "start_button_dio_channel",
            "reset_button_dio_channel",
            "stop_ok_dio_channel",
            "start_led_dio_channel",
            "stop_led_dio_channel",
        ):
            channel = safety_cfg.get(channel_key)
            if not isinstance(channel, int) or isinstance(channel, bool):
                errors.append(
                    f"{profile_name}: {profile_path} "
                    f"hardware.safety_gate.{channel_key} must be an integer"
                )
        for timing_key in ("button_debounce_ms", "safe_release_ms"):
            if not _is_number(safety_cfg.get(timing_key)):
                errors.append(
                    f"{profile_name}: {profile_path} "
                    f"hardware.safety_gate.{timing_key} must be numeric"
                )

    uses_physical_geometry = any(
        key in xacro_cfg for key in PHYSICAL_GEOMETRY_KEYS if key != "use_chassis_mesh"
    )
    if uses_physical_geometry:
        for key in PHYSICAL_GEOMETRY_KEYS:
            if key not in xacro_cfg:
                errors.append(
                    f"{profile_name}: {profile_path} measured geometry requires "
                    f"xacro key '{key}'"
                )
        for key in MEASURED_SENSOR_POSE_KEYS:
            if key not in xacro_cfg:
                errors.append(
                    f"{profile_name}: {profile_path} measured geometry requires "
                    f"sensor pose key '{key}'"
                )

    if errors:
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    for key in POSITIVE_XACRO_KEYS:
        if float(xacro_cfg[key]) <= 0.0:
            errors.append(
                f"{profile_name}: {profile_path} xacro key '{key}' must be > 0"
            )

    if not _is_number(xacro_cfg.get("chassis_mesh_offset_z", 0.0)):
        errors.append(f"{profile_name}: xacro.chassis_mesh_offset_z must be finite and numeric")

    if "chassis_mesh_scale" in xacro_cfg:
        mesh_scale = xacro_cfg["chassis_mesh_scale"]
        if not _is_number(mesh_scale) or float(mesh_scale) <= 0.0:
            errors.append(
                f"{profile_name}: {profile_path} xacro key "
                "'chassis_mesh_scale' must be numeric and > 0"
            )

    use_chassis_mesh = xacro_cfg.get("use_chassis_mesh", True)
    if not isinstance(use_chassis_mesh, bool):
        errors.append(f"{profile_name}: {profile_path} xacro key 'use_chassis_mesh' must be bool")

    if "chassis_mesh" in xacro_cfg:
        uri = xacro_cfg["chassis_mesh"]
        match = CHASSIS_MESH_URI_RE.fullmatch(uri) if isinstance(uri, str) else None
        mesh_error = None
        if match is None or any(part in ("", ".", "..") for part in match[2].split("/")):
            mesh_error = "must be a package://<package>/<mesh-path> URI"
        elif check_mesh_file and use_chassis_mesh:
            from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

            package, relative_path = match.groups()
            try:
                package_share = Path(get_package_share_directory(package))
            except PackageNotFoundError:
                mesh_error = f"package '{package}' was not found in the sourced ROS workspace"
            else:
                if not (package_share / relative_path).is_file():
                    mesh_error = f"file '{uri}' was not found in the installed package"
        if mesh_error is not None:
            errors.append(f"{profile_name}: {profile_path} xacro.chassis_mesh {mesh_error}")

    if uses_physical_geometry:
        for key in PHYSICAL_GEOMETRY_KEYS:
            if key != "use_chassis_mesh" and not _is_number(xacro_cfg[key]):
                errors.append(
                    f"{profile_name}: {profile_path} xacro key '{key}' must be numeric"
                )
        for key in MEASURED_SENSOR_POSE_KEYS:
            if not _is_number(xacro_cfg[key]):
                errors.append(
                    f"{profile_name}: {profile_path} sensor pose key '{key}' must be numeric"
                )

    for key in NUMERIC_HW_KEYS:
        if not _is_number(hw_cfg[key]):
            errors.append(
                f"{profile_name}: {profile_path} hardware key '{key}' must be numeric"
            )
    for key in BOOL_HW_KEYS:
        if not isinstance(hw_cfg[key], bool):
            errors.append(
                f"{profile_name}: {profile_path} hardware key '{key}' must be bool"
            )
    if "lidar_type" in hw_cfg:
        lidar_type = hw_cfg["lidar_type"]
        if not isinstance(lidar_type, str) or not lidar_type.strip():
            errors.append(
                f"{profile_name}: {profile_path} hardware key 'lidar_type' must be a non-empty string"
            )

    if errors:
        return errors, drive_controller_name, drive_controller_type, drive_wheel_layout

    can_id = int(hw_cfg["can_id"])
    motor_freq = int(hw_cfg["motor_freq"])
    ticks_per_rotation = int(hw_cfg["ticks_per_rotation"])
    wheel_radius = float(wheel_radius_value)
    speed_scale = float(hw_cfg["speed_scale"])
    max_wheel_rad_s = float(hw_cfg["max_wheel_angular_velocity_rad_s"])
    estop_channel = int(safety_cfg["estop_ok_dio_channel"])
    start_channel = int(safety_cfg["start_button_dio_channel"])
    reset_channel = int(safety_cfg["reset_button_dio_channel"])
    stop_channel = int(safety_cfg["stop_ok_dio_channel"])
    start_led_channel = int(safety_cfg["start_led_dio_channel"])
    stop_led_channel = int(safety_cfg["stop_led_dio_channel"])
    button_debounce_ms = float(safety_cfg["button_debounce_ms"])
    safe_release_ms = float(safety_cfg["safe_release_ms"])

    if uses_physical_geometry:
        robot_mass = float(xacro_cfg["robot_mass"])
        base_mass = float(xacro_cfg["base_mass"])
        base_length = float(xacro_cfg["base_length"])
        base_width = float(xacro_cfg["base_width"])
        ground_clearance = float(xacro_cfg["ground_clearance"])
        wheelbase = float(xacro_cfg["wheelbase"])
        wheel_track = float(xacro_cfg["wheel_track"])
        wheel_width = float(xacro_cfg["wheel_len"])
        overall_length = float(xacro_cfg["overall_length"])
        overall_width = float(xacro_cfg["overall_width"])

        for key, value in (
            ("robot_mass", robot_mass),
            ("wheelbase", wheelbase),
            ("wheel_track", wheel_track),
            ("overall_length", overall_length),
            ("overall_width", overall_width),
        ):
            if value <= 0.0:
                errors.append(
                    f"{profile_name}: {profile_path} xacro key '{key}' must be > 0"
                )
        if ground_clearance < 0.0:
            errors.append(
                f"{profile_name}: {profile_path} xacro.ground_clearance must be >= 0"
            )
        if base_length > overall_length:
            errors.append(
                f"{profile_name}: {profile_path} base_length exceeds overall_length"
            )
        if base_width > overall_width:
            errors.append(
                f"{profile_name}: {profile_path} base_width exceeds overall_width"
            )
        if wheelbase + 2.0 * wheel_radius > overall_length + 1.0e-6:
            errors.append(
                f"{profile_name}: {profile_path} wheelbase plus wheel diameter "
                "exceeds overall_length"
            )
        if wheel_track + wheel_width > overall_width + 1.0e-6:
            errors.append(
                f"{profile_name}: {profile_path} wheel_track plus wheel width "
                "exceeds overall_width"
            )
        if base_mass + 4.0 * float(xacro_cfg["wheel_mass"]) > robot_mass:
            errors.append(
                f"{profile_name}: {profile_path} modeled base and wheel masses "
                "exceed robot_mass"
            )

    left_front_motor = int(hw_cfg["left_front_motor"])
    left_rear_motor = int(hw_cfg["left_rear_motor"])
    right_front_motor = int(hw_cfg["right_front_motor"])
    right_rear_motor = int(hw_cfg["right_rear_motor"])

    if can_id < 0 or can_id > 255:
        errors.append(f"{profile_name}: {profile_path} can_id must be in [0, 255]")
    if motor_freq <= 0 or motor_freq > 65535:
        errors.append(f"{profile_name}: {profile_path} motor_freq must be in [1, 65535]")
    if ticks_per_rotation <= 0:
        errors.append(f"{profile_name}: {profile_path} ticks_per_rotation must be > 0")
    if wheel_radius <= 0.0:
        errors.append(f"{profile_name}: {profile_path} wheel_radius must be > 0")
    if speed_scale < 0.0:
        errors.append(f"{profile_name}: {profile_path} speed_scale must be >= 0")
    if max_wheel_rad_s <= 0.0:
        errors.append(
            f"{profile_name}: {profile_path} max_wheel_angular_velocity_rad_s must be > 0"
        )
    titan_encoder_cpr = hw_cfg.get("titan_encoder_cpr", 0)
    if (
        not isinstance(titan_encoder_cpr, int)
        or isinstance(titan_encoder_cpr, bool)
        or titan_encoder_cpr < 0
        or titan_encoder_cpr > 65535
    ):
        errors.append(
            f"{profile_name}: {profile_path} hardware.titan_encoder_cpr "
            "must be an int in [0, 65535]"
        )
    for channel_name, channel in (
        ("estop_ok_dio_channel", estop_channel),
        ("start_button_dio_channel", start_channel),
        ("reset_button_dio_channel", reset_channel),
        ("stop_ok_dio_channel", stop_channel),
        ("start_led_dio_channel", start_led_channel),
        ("stop_led_dio_channel", stop_led_channel),
    ):
        if channel < -1 or channel > 29:
            errors.append(
                f"{profile_name}: {profile_path} "
                f"hardware.safety_gate.{channel_name} must be -1 or in [0, 29]"
            )
    safety_channels = (
        estop_channel,
        start_channel,
        reset_channel,
        stop_channel,
        start_led_channel,
        stop_led_channel,
    )
    # E-stop and Start are mandatory on a physical panel. Reset, Stop and the
    # LEDs are optional (-1 = not wired). A profile without a panel sets all -1.
    configured_channels = [channel for channel in safety_channels if channel >= 0]
    if (estop_channel >= 0) != (start_channel >= 0) or (
        estop_channel < 0 and configured_channels
    ):
        errors.append(
            f"{profile_name}: {profile_path} safety DIO channels: the E-stop and "
            "Start channels must both be configured, or all channels must be -1"
        )
    if len(set(configured_channels)) != len(configured_channels):
        errors.append(
            f"{profile_name}: {profile_path} safety DIO channels must be different"
        )
    if button_debounce_ms < 0.0:
        errors.append(
            f"{profile_name}: {profile_path} "
            "hardware.safety_gate.button_debounce_ms must be >= 0"
        )
    if safe_release_ms <= 0.0:
        errors.append(
            f"{profile_name}: {profile_path} "
            "hardware.safety_gate.safe_release_ms must be > 0"
        )

    control_mode = hw_cfg.get("control_mode", "open_loop")
    if profile_name == "studica_x_drive_hw":
        for key in ("wheel_radius_calibrated", "independent_stop_verified"):
            if type(hw_cfg.get(key)) is not bool:
                errors.append(f"{profile_name}: hardware.{key} must be explicitly true or false")
        if (control_mode != "velocity_pid" or not isinstance(hw_cfg.get("pid"), dict)
                or hw_cfg["pid"].get("require_supported") is not True):
            errors.append(f"{profile_name}: requires velocity_pid with confirmed MCV2 support")
        if drive_wheel_layout != "omni":
            errors.append(f"{profile_name}: requires omni wheel layout")
    if control_mode not in ("open_loop", "velocity_pid"):
        errors.append(
            f"{profile_name}: {profile_path} hardware.control_mode must be "
            "'open_loop' or 'velocity_pid'"
        )
    if "wheel_radius_calibrated" in hw_cfg and not isinstance(
        hw_cfg["wheel_radius_calibrated"], bool
    ):
        errors.append(
            f"{profile_name}: {profile_path} hardware.wheel_radius_calibrated must be bool"
        )
    if "controller_temperature_safety_enabled" in hw_cfg and not isinstance(
        hw_cfg["controller_temperature_safety_enabled"], bool
    ):
        errors.append(
            f"{profile_name}: {profile_path} "
            "hardware.controller_temperature_safety_enabled must be bool"
        )
    if control_mode == "velocity_pid":
        if titan_encoder_cpr == 0:
            errors.append(
                f"{profile_name}: {profile_path} velocity_pid mode requires "
                "hardware.titan_encoder_cpr > 0"
            )
        pid_cfg = hw_cfg.get("pid")
        if not isinstance(pid_cfg, dict):
            errors.append(f"{profile_name}: {profile_path} hardware.pid must be a mapping")
        else:
            if pid_cfg.get("type") != "mcv2":
                errors.append(
                    f"{profile_name}: {profile_path} hardware.pid.type must be 'mcv2'"
                )
            sensitivity = pid_cfg.get("sensitivity")
            if not isinstance(sensitivity, int) or isinstance(sensitivity, bool) or not 0 <= sensitivity <= 10:
                errors.append(
                    f"{profile_name}: {profile_path} hardware.pid.sensitivity must be an int in [0, 10]"
                )
            if not isinstance(pid_cfg.get("require_supported"), bool):
                errors.append(
                    f"{profile_name}: {profile_path} hardware.pid.require_supported must be bool"
                )
        for timeout_key in (
            "feedback_warn_timeout_ms",
            "feedback_error_timeout_ms",
            "controller_temp_error_timeout_ms",
        ):
            if not _is_number(hw_cfg.get(timeout_key)) or float(hw_cfg[timeout_key]) <= 0.0:
                errors.append(
                    f"{profile_name}: {profile_path} hardware.{timeout_key} must be > 0"
                )
        if (
            _is_number(hw_cfg.get("feedback_warn_timeout_ms"))
            and _is_number(hw_cfg.get("feedback_error_timeout_ms"))
            and float(hw_cfg["feedback_warn_timeout_ms"])
            >= float(hw_cfg["feedback_error_timeout_ms"])
        ):
            errors.append(
                f"{profile_name}: {profile_path} feedback warn timeout must be below error timeout"
            )

    for motor in (
        left_front_motor,
        left_rear_motor,
        right_front_motor,
        right_rear_motor,
    ):
        if motor < -1 or motor > 3:
            errors.append(
                f"{profile_name}: {profile_path} motor indices must be -1 or in [0, 3]"
            )

    if left_front_motor < 0 and left_rear_motor < 0:
        errors.append(
            f"{profile_name}: {profile_path} at least one left motor index must be >= 0"
        )
    if right_front_motor < 0 and right_rear_motor < 0:
        errors.append(
            f"{profile_name}: {profile_path} at least one right motor index must be >= 0"
        )
    if drive_wheel_layout in ("diff_4wd", "mecanum", "omni"):
        for motor_name, motor_index in (
            ("left_front_motor", left_front_motor),
            ("left_rear_motor", left_rear_motor),
            ("right_front_motor", right_front_motor),
            ("right_rear_motor", right_rear_motor),
        ):
            if motor_index < 0:
                errors.append(
                    f"{profile_name}: {profile_path} {motor_name} must be >= 0 for "
                    f"{drive_wheel_layout} layout"
                )

    cm = controllers.get("controller_manager")
    drive_controller = controllers.get(drive_controller_name)
    if not isinstance(cm, dict):
        errors.append(f"{profile_name}: {controllers_path} missing 'controller_manager'")
    if not isinstance(drive_controller, dict):
        errors.append(
            f"{profile_name}: {controllers_path} missing '{drive_controller_name}'"
        )

    cm_params = cm.get("ros__parameters") if isinstance(cm, dict) else None
    drive_params = (
        drive_controller.get("ros__parameters")
        if isinstance(drive_controller, dict)
        else None
    )
    if not isinstance(cm_params, dict):
        errors.append(
            f"{profile_name}: {controllers_path} controller_manager missing 'ros__parameters'"
        )
    if not isinstance(drive_params, dict):
        errors.append(
            f"{profile_name}: {controllers_path} {drive_controller_name} missing 'ros__parameters'"
        )

    if isinstance(cm_params, dict):
        cm_drive_cfg = cm_params.get(drive_controller_name)
        if not isinstance(cm_drive_cfg, dict):
            errors.append(
                f"{profile_name}: {controllers_path} controller_manager must declare "
                f"{drive_controller_name}.type"
            )
        else:
            cm_drive_type = cm_drive_cfg.get("type")
            if cm_drive_type != drive_controller_type:
                errors.append(
                    f"{profile_name}: {controllers_path} {drive_controller_name}.type="
                    f"'{cm_drive_type}' does not match profile drive.controller_type="
                    f"'{drive_controller_type}'"
                )

    if isinstance(drive_params, dict) and (
        drive_controller_type == "diff_drive_controller/DiffDriveController"
    ):
        if "wheel_radius" in drive_params:
            errors.append(
                f"{profile_name}: {controllers_path} must not define "
                f"{drive_controller_name}.wheel_radius; use drive.wheel_radius_m"
            )
        wheel_separation = drive_params.get("wheel_separation")
        if not _is_number(wheel_separation) or float(wheel_separation) <= 0.0:
            errors.append(
                f"{profile_name}: {controllers_path} {drive_controller_name}.wheel_separation "
                "must be > 0"
            )

    if isinstance(drive_params, dict) and (
        drive_controller_type == "mecanum_drive_controller/MecanumDriveController"
    ):
        if profile_name == "studica_x_drive_hw":
            timeout = drive_params.get("reference_timeout")
            if not _is_number(timeout) or not 0 < timeout <= 0.36:
                errors.append(f"{profile_name}: reference_timeout must be in (0, 0.36]")
        if "kinematics.wheels_radius" in drive_params:
            errors.append(
                f"{profile_name}: {controllers_path} must not define "
                f"{drive_controller_name}.kinematics.wheels_radius; use drive.wheel_radius_m"
            )
        required_joint_params = (
            "front_left_wheel_command_joint_name",
            "front_right_wheel_command_joint_name",
            "rear_right_wheel_command_joint_name",
            "rear_left_wheel_command_joint_name",
        )
        for key in required_joint_params:
            value = drive_params.get(key)
            if not isinstance(value, str) or not value.strip():
                errors.append(
                    f"{profile_name}: {controllers_path} {drive_controller_name}.{key} "
                    "must be a non-empty string"
                )

        proj_cfg = drive_params.get(
            "kinematics.sum_of_robot_center_projection_on_X_Y_axis"
        )
        if not _is_number(proj_cfg):
            errors.append(
                f"{profile_name}: {controllers_path} {drive_controller_name}."
                "kinematics.sum_of_robot_center_projection_on_X_Y_axis must be numeric"
            )

    return errors, drive_controller_name, drive_controller_type, drive_wheel_layout


def validate_profile_directory(
    profile_dir: Path | str,
    *,
    use_hardware: bool = False,
) -> tuple[list[str], str, str, str]:
    path = Path(profile_dir)
    return validate_profile_files(
        profile_name=path.name,
        profile_file=path / "robot_profile.yaml",
        controllers_file=path / "robot_controllers.yaml",
        use_hardware=use_hardware,
    )


def launch_profile_directory(package_share_dir: str, profile_name: str) -> Path:
    from studica_robot_platform.profile_names import resolve_profile_directory

    root = os.environ.get(
        "STUDICA_PROFILE_ROOT", str(Path(package_share_dir) / "config" / "profiles")
    )
    return resolve_profile_directory(root, profile_name)


def validate_profile_for_launch(
    package_share_dir: str,
    profile_name: str,
    *,
    use_hardware: bool = False,
) -> tuple[str, str, str, str, str]:
    profile_dir = launch_profile_directory(package_share_dir, profile_name)
    profile_file = profile_dir / "robot_profile.yaml"
    controllers_file = profile_dir / "robot_controllers.yaml"
    errors, controller_name, controller_type, wheel_layout = validate_profile_files(
        profile_name=profile_name,
        profile_file=profile_file,
        controllers_file=controllers_file,
        check_mesh_file=True,
        use_hardware=use_hardware,
    )
    if not errors and profile_dir.name == "studica_x_drive_hw":
        hardware = load_yaml(profile_file)["hardware"]
        if not use_hardware:
            errors.append("use studica_x_drive for simulation")
        for field in ("wheel_radius_calibrated", "independent_stop_verified"):
            if hardware.get(field) is not True:
                errors.append(f"physical X-drive commissioning pending: {field}")
    if errors:
        joined_errors = "\n  - ".join(errors)
        raise RuntimeError(
            f"Profile validation failed for '{profile_name}':\n  - {joined_errors}"
        )
    return (
        str(profile_file),
        str(controllers_file),
        controller_name,
        controller_type,
        wheel_layout,
    )
