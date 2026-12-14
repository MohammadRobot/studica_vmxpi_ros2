"""Offline checks: no camera, ROS processes, system manager or devices started."""
import importlib.util
import hashlib
import json
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "deployment/camera-only"


def test_fixed_camera_launch(monkeypatch):
    pytest.importorskip("launch_ros")
    spec = importlib.util.spec_from_file_location("camera_candidate", SOURCE / "rgb_camera.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Instantiate the real Humble launch description without executing it.
    assert len(module.generate_launch_description().entities) == 2
    captured = {}
    original = module.ComposableNode

    def record(**kwargs):
        captured.update(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, "ComposableNode", record)
    module.generate_launch_description()
    assert captured["package"] == "orbbec_camera"
    assert captured["plugin"] == "orbbec_camera::OBCameraNodeDriver"
    assert captured["namespace"] == "/camera"
    [params] = captured["parameters"]
    assert params["enable_color"] is True
    assert (params["color_width"], params["color_height"], params["color_fps"]) == (640, 480, 5)
    for name in ("enable_depth", "enable_ir", "enable_point_cloud",
                 "enable_colored_point_cloud", "depth_registration", "enable_ldp",
                 "publish_tf", "enable_publish_extrinsic", "use_sim_time"):
        assert params[name] is False


def test_unit_has_no_activation_or_device_allowance():
    unit = (SOURCE / "studica-training-camera.service").read_text()
    assert "ConditionPathExists=!/etc/studica-factory-uncommissioned" in unit
    assert "ConditionPathExists=!/var/lib/studica/network-maintenance-in-progress" in unit
    for directive in ("[Install]", "WantedBy=", "Requires=", "Wants=", "Conflicts=", "DeviceAllow="):
        assert directive not in unit
    for directive in ("DevicePolicy=closed", "User=vmx", "NoNewPrivileges=yes",
                      "RuntimeMaxSec=60", "Restart=no", "ProtectHome=yes"):
        assert directive in unit
    runner = (SOURCE / "run-camera").read_text()
    assert "/etc/studica-factory-uncommissioned" in runner
    assert "/home/vmx/" not in runner
    assert "ros2 launch /usr/share/studica-camera-only-candidate/rgb_camera.launch.py" in runner


def test_inactive_package_and_detached_signature(tmp_path):
    key = tmp_path / "development-key.pem"
    subprocess.run(["openssl", "genpkey", "-algorithm", "ED25519", "-out", str(key)], check=True)
    out = tmp_path / "release"
    subprocess.run([str(ROOT / "scripts/build_camera_only_candidate.sh"), str(out), str(key)],
                   check=True, umask=0o077)
    artifact = next(out.glob("*.deb"))
    control = tmp_path / "control"
    payload = tmp_path / "payload"
    subprocess.run(["dpkg-deb", "-e", str(artifact), str(control)], check=True)
    subprocess.run(["dpkg-deb", "-x", str(artifact), str(payload)], check=True)
    assert {p.name for p in control.iterdir()} == {"control"}
    files = [p for p in payload.rglob("*") if p.is_file()]
    assert {p.name for p in files} == {
        "README.md", "LICENSE", "run-camera", "rgb_camera.launch.py",
        "studica-training-camera.service", "provenance.json",
    }
    assert all(p.parent.relative_to(payload).as_posix() ==
               "usr/share/studica-camera-only-candidate" for p in files)
    assert all(not p.stat().st_mode & 0o111 for p in files)
    provenance = json.loads((files[0].parent / "provenance.json").read_text())
    assert provenance["activation_authorized"] is False
    assert provenance["physical_qualification"] == "unqualified"
    assert provenance["target_declared"]["domain_id"] == 78
    for file in files:
        if file.name != "provenance.json":
            assert provenance["payload_sha256"][file.name] == hashlib.sha256(file.read_bytes()).hexdigest()
    verify = ["openssl", "pkeyutl", "-verify", "-rawin", "-pubin",
              "-inkey", str(out / "development-public.pem"), "-in", str(artifact),
              "-sigfile", str(artifact) + ".sig"]
    subprocess.run(verify, check=True)
    with artifact.open("ab") as stream:
        stream.write(b"tampered")
    assert subprocess.run(verify, check=False).returncode != 0
