#!/usr/bin/env python3
"""Contracts for the deterministic VMXPi ARM64 application release bundle."""

import importlib.util
import json
from pathlib import Path
import struct
import subprocess
import sys
import tarfile
import tempfile
import unittest


ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).parents[1]
BUILDER_PATH = ROOT / "scripts" / "build_release_bundle.py"
SPEC = importlib.util.spec_from_file_location("build_release_bundle", BUILDER_PATH)
assert SPEC is not None and SPEC.loader is not None
BUILDER = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = BUILDER
SPEC.loader.exec_module(BUILDER)
COMMIT = "a" * 40
EPOCH = 1_788_000_000
RELEASE_VERSION = "0.1.0-dev.fixture"
BUILDER_IMAGE_ID = "sha256:" + "b" * 64


def write_fake_aarch64_elf(path):
    header = bytearray(64)
    header[:4] = b"\x7fELF"
    header[4] = 2
    header[5] = 1
    struct.pack_into("<H", header, 18, BUILDER.AARCH64_ELF_MACHINE)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(header + b"studica-fixture\n")
    path.chmod(0o755)


def package_xml(name, version="1.0.0"):
    return (
        '<?xml version="1.0"?>\n'
        '<package format="3">\n'
        f"  <name>{name}</name>\n"
        f"  <version>{version}</version>\n"
        "  <description>Release fixture</description>\n"
        "  <maintainer email=\"test@example.com\">Test</maintainer>\n"
        "  <license>Apache-2.0</license>\n"
        "</package>\n"
    )


class ReleaseFixture:

    def __init__(self, root):
        self.root = Path(root)
        self.install = self.root / "install"
        self.sdk_root = self.root / "vmxpi-sdk"
        self.output = self.root / "output"
        self.inventory = self.root / "dpkg-inventory.tsv"
        self.profile = BUILDER.read_json(
            ROOT / "deployment" / "vmxpi-runtime-packages-v1.json"
        )
        self._write_install()
        self._write_sdk()
        self._write_inventory()

    def _write_install(self):
        self.install.mkdir()
        self.install.joinpath("setup.bash").write_text(
            "# production fixture\n", encoding="utf-8"
        )
        marker_source = ROOT / "deployment" / "vmxpi-production-install-v1.json.in"
        marker_target = self.install / (
            "share/studica_vmxpi_ros2/deployment/vmxpi-production-install-v1.json"
        )
        marker_target.parent.mkdir(parents=True)
        marker_target.write_text(marker_source.read_text(encoding="utf-8"), encoding="utf-8")

        for name in self.profile["overlay_ros_packages"]:
            marker = self.install / "share" / name / "package.xml"
            marker.parent.mkdir(parents=True, exist_ok=True)
            version = "0.1.0" if name == "studica_vmxpi_ros2" else "1.0.0"
            marker.write_text(package_xml(name, version), encoding="utf-8")

        for relative_path in BUILDER.REQUIRED_ARM64_FILES:
            write_fake_aarch64_elf(self.install / relative_path)
        for relative_path in BUILDER.REQUIRED_RECOVERY_FILES:
            path = self.install / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("# recovery layout fixture\n", encoding="utf-8")
        header = self.install / "include/vendor/example.hpp"
        header.parent.mkdir(parents=True)
        header.write_text("// build-only fixture\n", encoding="utf-8")
        self.install.joinpath("lib/libfixture.a").write_bytes(b"!<arch>\n")
        cmake_file = self.install / (
            "share/studica_vmxpi_ros2/cmake/fixture.cmake"
        )
        cmake_file.parent.mkdir()
        cmake_file.write_text("# build-only fixture\n", encoding="utf-8")

    def _write_sdk(self):
        header = self.sdk_root / BUILDER.VMXPI_SDK_HEADER
        header.parent.mkdir(parents=True)
        header.write_text("// VMXPi SDK fixture\n", encoding="utf-8")
        write_fake_aarch64_elf(
            self.sdk_root / BUILDER.VMXPI_SDK_LIBRARY
        )

    def _write_inventory(self):
        package_names = (
            BUILDER.enabled_apt_packages(self.profile)
            | set(self.profile["documented_transitive_build_tools"])
            | {"base-files"}
        )
        lines = [f"{name}\t1.0-1\tarm64" for name in sorted(package_names)]
        self.inventory.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def build(self, output=None, builder_image_id=BUILDER_IMAGE_ID, native=False):
        return BUILDER.build_release_bundle(
            source_root=ROOT,
            install_prefix=self.install,
            vmxpi_sdk_root=self.sdk_root,
            dpkg_inventory_path=self.inventory,
            output_dir=output or self.output,
            commit=COMMIT,
            epoch=EPOCH,
            builder_image_id=builder_image_id,
            release_version=RELEASE_VERSION,
            native=native,
        )


class ReleaseBundleTest(unittest.TestCase):

    def test_bundle_contains_release_metadata_sbom_and_valid_checksums(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            archive, checksum = fixture.build()
            self.assertTrue(archive.is_file())
            self.assertTrue(checksum.is_file())
            self.assertIn(BUILDER.sha256_file(archive), checksum.read_text())

            extracted = Path(temporary) / "extracted"
            with tarfile.open(archive, "r:gz") as bundle:
                bundle.extractall(extracted, filter="data")
            release_root = (
                extracted / "opt" / "studica" / "releases" / RELEASE_VERSION
            )
            metadata = json.loads(
                release_root.joinpath("metadata/release.json").read_text()
            )
            self.assertEqual(metadata["channel"], "development")
            self.assertFalse(metadata["activation_authorized"])
            self.assertEqual(metadata["source"]["commit"], COMMIT)
            self.assertEqual(metadata["builder"]["image_id"], BUILDER_IMAGE_ID)
            self.assertEqual(
                metadata["builder"]["profile"],
                BUILDER.BUILDER_PROFILE_NAME,
            )
            self.assertIn("arm64_builder_profile_sha256", metadata["inputs"])
            self.assertIn("vmxpi_sdk_inventory_sha256", metadata["inputs"])
            self.assertEqual(
                metadata["install"]["ros_packages"],
                fixture.profile["overlay_ros_packages"],
            )
            self.assertIn(
                "include",
                metadata["install"]["pruned_build_artifacts"],
            )
            self.assertFalse(release_root.joinpath("install/include").exists())
            self.assertFalse(
                release_root.joinpath("install/lib/libfixture.a").exists()
            )
            self.assertFalse(
                release_root.joinpath(
                    "install/share/studica_vmxpi_ros2/cmake"
                ).exists()
            )
            sbom = json.loads(
                release_root.joinpath("metadata/sbom.spdx.json").read_text()
            )
            self.assertEqual(sbom["spdxVersion"], "SPDX-2.3")
            sdk_inventory = json.loads(
                release_root.joinpath(
                    "metadata/vmxpi-sdk-inventory.json"
                ).read_text()
            )
            self.assertEqual(
                sdk_inventory["profile"],
                BUILDER.VMXPI_SDK_PROFILE,
            )
            self.assertTrue(
                sdk_inventory["content_identity"].startswith("sha256:")
            )
            self.assertTrue(
                any(
                    package["name"] == "studica-vmxpi-hal-cpp"
                    for package in sbom["packages"]
                )
            )
            self.assertTrue(release_root.joinpath("metadata/DO_NOT_ACTIVATE").is_file())

            for line in release_root.joinpath("SHA256SUMS").read_text().splitlines():
                expected, relative = line.split("  ", maxsplit=1)
                self.assertEqual(BUILDER.sha256_file(release_root / relative), expected)

    def test_same_inputs_produce_identical_archive(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            first, _ = fixture.build(Path(temporary) / "output-a")
            second, _ = fixture.build(Path(temporary) / "output-b")
            self.assertEqual(first.read_bytes(), second.read_bytes())

    def test_archive_removes_inherited_group_write_permissions(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "payload"
            root.mkdir(mode=0o775)
            root.chmod(0o775)
            executable = root / "maintenance.py"
            executable.write_text("#!/usr/bin/python3\n")
            executable.chmod(0o775)
            artifact = Path(temporary) / "payload.tar.gz"
            BUILDER.create_deterministic_archive(root, artifact, EPOCH)
            with tarfile.open(artifact) as archive:
                self.assertEqual(archive.getmember(".").mode, 0o755)
                self.assertEqual(archive.getmember("maintenance.py").mode, 0o755)

    def test_prohibited_target_package_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            lines = fixture.inventory.read_text(encoding="utf-8").splitlines()
            lines.append("git\t1:2.34.1\tarm64")
            fixture.inventory.write_text(
                "\n".join(sorted(lines)) + "\n", encoding="utf-8"
            )
            with self.assertRaisesRegex(BUILDER.BundleError, "non-production packages"):
                fixture.build()

    def test_missing_documented_ros_transitive_tool_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            lines = fixture.inventory.read_text(encoding="utf-8").splitlines()
            fixture.inventory.write_text(
                "\n".join(line for line in lines if not line.startswith("cmake\t"))
                + "\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(
                BUILDER.BundleError,
                "missing documented ROS transitive build tools",
            ):
                fixture.build()

    def test_unpinned_builder_image_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            with self.assertRaisesRegex(BUILDER.BundleError, "builder image ID"):
                fixture.build(builder_image_id="studica-arm64-builder:latest")

    def test_normal_developer_install_without_production_marker_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            fixture.install.joinpath(
                "share/studica_vmxpi_ros2/deployment/vmxpi-production-install-v1.json"
            ).unlink()
            with self.assertRaisesRegex(
                BUILDER.BundleError,
                "STUDICA_PRODUCTION_INSTALL=ON",
            ):
                fixture.build()

    def test_output_inside_source_tree_is_rejected_before_creation(self):
        output = ROOT / "release-artifacts-test"
        self.assertFalse(output.exists())
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            with self.assertRaisesRegex(BUILDER.BundleError, "outside the Git source"):
                fixture.build(output)
        self.assertFalse(output.exists())

    def test_output_and_vmxpi_sdk_root_cannot_overlap(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            with self.assertRaisesRegex(BUILDER.BundleError, "must not overlap"):
                fixture.build(fixture.sdk_root)

    def test_missing_detached_recovery_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            (fixture.install / BUILDER.REQUIRED_RECOVERY_FILES[0]).unlink()
            with self.assertRaisesRegex(BUILDER.BundleError, "required detached recovery file"):
                fixture.build()

    def test_non_aarch64_binary_and_escaping_symlink_are_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            binary = fixture.install / BUILDER.REQUIRED_ARM64_FILES[0]
            image = bytearray(binary.read_bytes())
            struct.pack_into("<H", image, 18, 62)
            binary.write_bytes(image)
            with self.assertRaisesRegex(BUILDER.BundleError, "not AArch64"):
                fixture.build()

        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            fixture.install.joinpath("escaping-link").symlink_to("/tmp")
            with self.assertRaisesRegex(BUILDER.BundleError, "symlink escapes"):
                fixture.build()

    def test_missing_or_non_aarch64_vmxpi_sdk_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            fixture.sdk_root.joinpath(BUILDER.VMXPI_SDK_LIBRARY).unlink()
            with self.assertRaisesRegex(BUILDER.BundleError, "runtime library is missing"):
                fixture.build()

        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            library = fixture.sdk_root / BUILDER.VMXPI_SDK_LIBRARY
            image = bytearray(library.read_bytes())
            struct.pack_into("<H", image, 18, 62)
            library.write_bytes(image)
            with self.assertRaisesRegex(BUILDER.BundleError, "not AArch64"):
                fixture.build()

        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            outside = fixture.root / "outside-sdk-header.h"
            outside.write_text("// outside SDK root\n", encoding="utf-8")
            fixture.sdk_root.joinpath(
                "include/vmxpi/escaping.h"
            ).symlink_to(outside)
            with self.assertRaisesRegex(BUILDER.BundleError, "path escapes its root"):
                fixture.build()

    def test_unexpected_non_aarch64_elf_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            fixture = ReleaseFixture(temporary)
            binary = fixture.install / "lib/unexpected_plugin.so"
            write_fake_aarch64_elf(binary)
            image = bytearray(binary.read_bytes())
            struct.pack_into("<H", image, 18, 62)
            binary.write_bytes(image)
            with self.assertRaisesRegex(BUILDER.BundleError, "non-AArch64 ELF"):
                fixture.build()

    def test_builder_help_and_production_cmake_gate_are_present(self):
        help_result = subprocess.run(
            [sys.executable, str(BUILDER_PATH), "--help"],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(help_result.returncode, 0, help_result.stderr)
        self.assertIn("--dpkg-inventory", help_result.stdout)
        self.assertIn("--vmxpi-sdk-root", help_result.stdout)
        self.assertIn("--builder-image-id", help_result.stdout)
        cmake = ROOT.joinpath("CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn("STUDICA_PRODUCTION_INSTALL", cmake)
        self.assertIn("requires the VMXPi hardware interface", cmake)
        production_install = cmake.split("# INSTALL", maxsplit=1)[1].split(
            "else()", maxsplit=1
        )[0]
        self.assertNotIn("docs/", production_install)
        target = ROOT.joinpath(
            "deployment/systemd/studica-robot.target"
        ).read_text(encoding="utf-8")
        self.assertNotIn("/docs/", target)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
