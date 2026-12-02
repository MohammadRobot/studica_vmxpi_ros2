# ARM64 build preflight — 2026-12-02

**Development evidence only.** The build host is x86_64, with no native ARM64
worker available. No robot was accessed and no hardware code was executed.
No complete release bundle or factory image was produced.

## Verified inputs and components

| Component | Source and result |
| --- | --- |
| Platform baseline | Clean checkout of `f0a37044b0c9c45245410f9d5a7f56bfc21e6adc`; six hardware dependency pins verified. Current local factory/catalog edits are not part of that checkout. |
| Toolchain | Ubuntu Jammy GCC 11.4 AArch64 cross compiler, 23 packages extracted locally and checked against signed APT metadata. |
| VMX HAL | Cached licensed AArch64 SDK from 2026-09-29; SHA-256 of HAL library: `681fcdc82367e2c78b4b9f1526c0e387457519daca9d234a6489a2a3cbdcad4c`. This does not verify current robot SDK parity. |
| Studica driver | Pinned `c74b1faf7482d6fc28c2dcd45530306b95928f69`; cross-built with Colcon/ament and the cached VMX library, strict undefined-symbol linking and no RPATH. Actual ARM64 ELF, seven artifacts in static dependency inventory. |
| YDLidar SDK | Pinned `01cdda4f2b36dff2a706d0535c64228d863c7411`; static archive with 21 ARM64 objects; existing SDK license and linkage staging checks passed. |
| Orbbec SDK | Pinned ROS wrapper repository `5ba0c040190142baacd615eb93b7edcea9c2180a`; inspected the bundled ARM64 vendor libraries, including depthengine. Extracted 31 ARM64 dependency packages from signed Ubuntu ports metadata; static inventory passed for 14 ELF artifacts. |

The camera depthengine library directly requires `libEGL.so.1`. The runtime
manifest now explicitly includes `libegl1` for the camera feature, with a
validator and regression test. This does not install the desktop or enable
GPU-dependent processing. Actual dependency installation size and runtime
behavior remain to be measured for the target image.

## Evidence

Local files under `~/studica_ws/log/arm64-cross-20261202/`:

- `package-uris.txt`, `cross-toolchain.cmake`: pinned toolchain inputs and settings.
- `driver-build.log`, `driver-elf-closure.json`: driver build and static inventory.
- `ydlidar-build.log`, `ydlidar-install/lib/libydlidar_sdk.a`: static SDK build.
- `camera-apt/package-uris.txt`, `camera-apt/camera-elf-closure.json`: camera inventory.
- `release-contract-tests.log`: scoped local software verification.

The verified source checkouts are in `~/studica_ws/log/native-inputs-20261202/src/`.
The driver library SHA-256 is
`63f3b147650e8f3b381c8b315b52dea1eb2e9067a5105ef450fa27f1437cb644`.
The LiDAR archive SHA-256 is
`3e164a5fdaeb0c9b9d13bac0c68a9c483967071f26bd3385342ccce2f8fd5919`.

## Remaining build gate

Cross-compiling low-level libraries with host Humble ament metadata is not
native ROS ABI qualification. The Titan/VMX hardware interface, ROS sensor
wrappers, monitor and complete application/maintenance installs have not
been built and tested natively in this preflight. The Orbbec wrapper selects
its library directory using the running host architecture, so its full native
build remains necessary. Static inventories do not establish loader behavior,
plugin discovery, dynamically loaded EGL implementations or hardware behavior.

After reviewing the local source and recording exact commits, use the
[native build](NATIVE_BUILD.md) or [ARM64 worker](ARM64_RELEASE_WORKER.md) on
an isolated native ARM64 host. Build and verify actual application and
independent maintenance artifacts before preparing the disposable factory
test image. Do not substitute these partial cross-build outputs for release
artifacts. The [uncommissioned boot fixture](FACTORY_BOOT_VM.md) is separate
evidence, not acceptance of the full runtime or storage recovery.
