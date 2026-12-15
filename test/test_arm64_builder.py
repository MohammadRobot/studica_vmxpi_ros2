#!/usr/bin/env python3
"""Contracts for the isolated, development-only ARM64 release builder."""

from copy import deepcopy
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml


ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).parents[1]


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


VALIDATOR = load_module(
    "validate_arm64_builder",
    ROOT / "scripts/validate_arm64_builder.py",
)
CHECKOUT = load_module(
    "verify_hardware_checkout",
    ROOT / "scripts/verify_hardware_checkout.py",
)
MANIFEST_PATH = ROOT / "deployment/arm64-builder-v1.json"


def git(repository, *arguments):
    result = subprocess.run(
        ["git", *arguments],
        cwd=repository,
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise AssertionError(result.stdout + result.stderr)
    return result.stdout.strip()


class Arm64BuilderTest(unittest.TestCase):

    def setUp(self):
        self.manifest = VALIDATOR.read_json(MANIFEST_PATH)

    def test_checked_in_builder_contract_passes(self):
        self.assertEqual(VALIDATOR.validate_builder(ROOT, self.manifest), [])

    def test_floating_base_or_activation_is_rejected(self):
        changed = deepcopy(self.manifest)
        changed["base_image"]["reference"] = "ubuntu:22.04"
        changed["artifact_policy"]["activation_authorized"] = True
        failures = VALIDATOR.validate_builder(ROOT, changed)
        self.assertTrue(any("immutable digest" in failure for failure in failures))
        self.assertTrue(any("non-activatable" in failure for failure in failures))

    def test_host_builder_help_does_not_access_docker(self):
        result = subprocess.run(
            [str(ROOT / "scripts/build_arm64_release.sh"), "--help"],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--allow-emulation", result.stdout)
        self.assertIn("--build-workers N", result.stdout)
        self.assertIn("never connects to the robot", result.stdout)

    def test_host_builder_rejects_invalid_worker_limit_before_docker(self):
        result = subprocess.run(
            [
                str(ROOT / "scripts/build_arm64_release.sh"),
                "--sdk-root",
                "/does/not/exist",
                "--output-dir",
                "/tmp/studica-invalid-worker-test",
                "--build-workers",
                "0",
            ],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("positive integer", result.stderr)

    def test_vmxpi_workflow_uses_single_worker_low_power_build(self):
        workflow = (
            ROOT / ".github/workflows/arm64-development-release.yml"
        ).read_text(encoding="utf-8")
        self.assertEqual(workflow.count("--build-workers 1"), 2)

        host_script = (ROOT / "scripts/build_arm64_release.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('--cpus "${build_workers}"', host_script)
        self.assertIn("STUDICA_BUILD_WORKERS=${build_workers}", host_script)

        container_script = (
            ROOT / "deployment/build_arm64_release_in_container.sh"
        ).read_text(encoding="utf-8")
        self.assertIn(
            'export CMAKE_BUILD_PARALLEL_LEVEL="${build_workers}"',
            container_script,
        )
        self.assertIn('export MAKEFLAGS="-j${build_workers}"', container_script)
        self.assertEqual(container_script.count("--executor sequential"), 2)

    def test_rosdep_update_does_not_target_the_portable_cache_directly(self):
        dockerfile = (ROOT / "deployment/arm64-builder.Dockerfile").read_text(
            encoding="utf-8"
        )
        broken = dockerfile.replace(
            "rosdep update --rosdistro humble",
            "rosdep --sources-cache-dir /opt/studica/rosdep-cache "
            "update --rosdistro humble",
        )
        with tempfile.TemporaryDirectory() as temporary:
            fixture = Path(temporary) / "fixture"
            fixture.mkdir()
            for source in ROOT.iterdir():
                target = fixture / source.name
                if source.is_dir():
                    target.symlink_to(source, target_is_directory=True)
                else:
                    target.symlink_to(source)
            (fixture / "deployment").unlink()
            (fixture / "deployment").mkdir()
            for source in (ROOT / "deployment").iterdir():
                target = fixture / "deployment" / source.name
                if source.name == "arm64-builder.Dockerfile":
                    target.write_text(broken, encoding="utf-8")
                elif source.is_dir():
                    target.symlink_to(source, target_is_directory=True)
                else:
                    target.symlink_to(source)
            failures = VALIDATOR.validate_builder(fixture, self.manifest)
        self.assertTrue(any("portable rosdep cache" in item for item in failures))

    def test_isolated_ydlidar_prefix_is_available_to_the_linker(self):
        container_script = (
            ROOT / "deployment/build_arm64_release_in_container.sh"
        ).read_text(encoding="utf-8")
        broken = container_script.replace(
            'export LIBRARY_PATH="${ydlidar_prefix}/lib'
            '${LIBRARY_PATH:+:${LIBRARY_PATH}}"',
            "",
        )
        with tempfile.TemporaryDirectory() as temporary:
            fixture = Path(temporary) / "fixture"
            fixture.mkdir()
            for source in ROOT.iterdir():
                target = fixture / source.name
                if source.is_dir():
                    target.symlink_to(source, target_is_directory=True)
                else:
                    target.symlink_to(source)
            (fixture / "deployment").unlink()
            (fixture / "deployment").mkdir()
            for source in (ROOT / "deployment").iterdir():
                target = fixture / "deployment" / source.name
                if source.name == "build_arm64_release_in_container.sh":
                    target.write_text(broken, encoding="utf-8")
                elif source.is_dir():
                    target.symlink_to(source, target_is_directory=True)
                else:
                    target.symlink_to(source)
            failures = VALIDATOR.validate_builder(fixture, self.manifest)
        self.assertTrue(any("LIBRARY_PATH" in item for item in failures))

    def test_colcon_test_reuses_the_merged_install_layout(self):
        container_script = (
            ROOT / "deployment/build_arm64_release_in_container.sh"
        ).read_text(encoding="utf-8")
        self.assertEqual(container_script.count("--merge-install"), 2)
        self.assertEqual(
            container_script.count('colcon --log-base "${workspace}/log"'),
            3,
        )

    def test_offline_tests_have_writable_state_and_pinned_ros_schema(self):
        container_script = (
            ROOT / "deployment/build_arm64_release_in_container.sh"
        ).read_text(encoding="utf-8")
        for variable in (
            "XDG_CACHE_HOME",
            "XDG_CONFIG_HOME",
            "PYTHONPYCACHEPREFIX",
            "ROS_LOG_DIR",
            "ROS_LOCALHOST_ONLY",
            "XML_CATALOG_FILES",
        ):
            self.assertIn(f"export {variable}=", container_script)
        self.assertIn(
            'find "${workspace}/install" -xdev -depth',
            container_script,
        )
        self.assertIn("-type d -name '__pycache__'", container_script)
        self.assertIn("-name '*.pyc'", container_script)
        self.assertIn("-name '*.pyo'", container_script)
        dependencies = (
            ROOT / "dependencies/apt/development-core.txt"
        ).read_text(encoding="utf-8")
        self.assertIn("ros-humble-ros2launch", dependencies.splitlines())
        self.assertIn("ros-humble-ros2topic", dependencies.splitlines())
        dockerfile = (ROOT / "deployment/arm64-builder.Dockerfile").read_text(
            encoding="utf-8"
        )
        self.assertIn("ADD --checksum=sha256:f096a197", dockerfile)
        self.assertIn("ADD --checksum=sha256:941ea864", dockerfile)
        self.assertIn("chmod 0644", dockerfile)
        cmake = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("--robot-profile studica_stack_4wd", cmake)

    def test_imported_hardware_checkout_must_match_commit_origin_and_cleanliness(self):
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary) / "workspace"
            repository = workspace / "src/example_driver"
            repository.mkdir(parents=True)
            git(repository, "init", "--initial-branch=main")
            git(repository, "config", "user.name", "Studica Test")
            git(repository, "config", "user.email", "test@example.com")
            repository.joinpath("README.md").write_text(
                "fixture\n", encoding="utf-8"
            )
            git(repository, "add", "README.md")
            git(repository, "commit", "-m", "fixture")
            git(repository, "remote", "add", "origin", "https://example.com/example.git")
            commit = git(repository, "rev-parse", "HEAD")
            manifest = Path(temporary) / "hardware.repos"
            manifest.write_text(
                yaml.safe_dump(
                    {
                        "repositories": {
                            "example_driver": {
                                "type": "git",
                                "url": "https://example.com/example.git",
                                "version": commit,
                            }
                        }
                    },
                    sort_keys=True,
                ),
                encoding="utf-8",
            )
            self.assertEqual(
                CHECKOUT.verify_checkout(workspace, manifest),
                ["example_driver"],
            )

            repository.joinpath("README.md").write_text(
                "dirty fixture\n", encoding="utf-8"
            )
            with self.assertRaisesRegex(CHECKOUT.CheckoutError, "local or generated"):
                CHECKOUT.verify_checkout(workspace, manifest)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
