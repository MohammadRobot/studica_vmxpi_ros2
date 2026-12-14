# RGB camera-only service candidate — 10 December 2026

Target declaration: classroom-01, Stack 4WD, 192.168.2.27, ARM64,
ROS 2 Humble, Cyclone DDS domain 78. This is a development review
artifact, not an approved installation or activation.

## Implemented

- Dedicated fixed Humble composable Orbbec RGB launch, using the component
  and parameters declared by the pinned [Orbbec dependency](https://github.com/MohammadRobot/OrbbecSDK_ROS2/blob/5ba0c040190142baacd615eb93b7edcea9c2180a/orbbec_camera/launch/gemini_e.launch.py).
  640x480 at 5 Hz, depth/IR/point clouds/LDP disabled; no robot bringup or
  motion component, no uncalibrated base TF.
- Standalone on-demand systemd review unit with no install target, no
  automatic restart, 60-second runtime bound, unprivileged user, closed
  device policy, factory and maintenance guard conditions. No conflicting
  systemd units are stopped. Device access is intentionally denied until
  a target-specific allowlist is reviewed. The runner requires a separate
  reviewed driver overlay and approved DDS profile.
- Data-only architecture-independent Debian review package: no systemd
  registration, executable installation, device rules or maintainer scripts.
  Its signed contents include a source baseline, dirty-tree indicator, hashes,
  target declaration and explicit activation denial. The package has no
  ARM64 binaries; it is not the Studica production updater envelope.
- Ed25519 detached development signature made with a newly generated
  ephemeral key; private key was not retained. This is not an existing
  production trust-anchor signature. No production keys were read.

Changes: deployment/camera-only/, scripts/build_camera_only_candidate.sh,
test/test_camera_only_candidate.py and CMakeLists.txt test registration.
Prior uncommitted changes were preserved. Baseline f8c4d1b, dirty source.
No commit, deployment, robot access, or service activation.

## Tested

- 13 candidate and legacy sensor runtime tests passed under explicit Humble
  in an isolated network namespace (launch description instantiated, never
  executed). Packaging extraction verified all files were non-executable,
  data-only, under /usr/share; tampering was rejected.
- ShellCheck passed for new runner and builder. Project static checks passed
  (profile schemas, classroom contracts, docs, release and production manifest).
- First artifact attempt failed at dpkg-deb because the restrictive umask
  produced a 0700 control directory. The builder now sets its staging
  directory and control-file modes explicitly; second build succeeded.
- Final package checksum and detached signature verified.
- Independent isolated actual Humble/Cyclone synthetic RGB check on domain 78:
  the existing RoboHiTec RGB observer returned a JPEG for a generated
  640x480 red RGB8 frame and returned no JPEG after the publisher was
  removed. No physical camera, driver component or motion node was launched.
  This validates the PC sensor data path, not camera acquisition.

Review output:
`~/studica_ws/release-artifacts/studica-camera-only-review-20261210-r2/`.
Includes Debian file, detached signature, development public key, SHA256SUMS,
project-check.log and synthetic-ros-result.txt.

## Qualification gates remaining

The target was previously observed UNCOMMISSIONED with factory guard
present and no camera service. No approved camera release or independent
motor isolation evidence for this target has been demonstrated. The
existing user-owned Orbbec overlay is inventory, not provenance.
The service is not registered and is intentionally not runnable from the
review package. Before promotion, the Studica release owner must review
the exact native ARM64 Orbbec dependency and camera-device mapping,
commission the target using the normal factory procedure without bypassing
guards, review exclusive runtime ownership and discovery policy, and
qualify real RGB topic/encoding, timing, resource use, stop and recovery
under the operator's independently verified motor-power isolation.
Then sign the approved release with the established release authority.
The existing production release process remains unchanged.
