# Studica production handoff — 2026-12-09

This record consolidates the engineering work through commit [`76c7b85`](https://github.com/MohammadRobot/studica_vmxpi_ros2/commit/76c7b85) and the authorized staging work on the Raspberry Pi spare card. The [production checklist](PRODUCTION_CHECKLIST.md) tracks the outstanding acceptance gates. The [production progress log](PRODUCTION_PROGRESS.md) preserves the earlier implementation history.

## Current position

| Item | Recorded result |
|---|---|
| Source repository | `main`, commit `76c7b856069b2ebd9986091f15da5cf42b05195a` |
| GitHub Actions | Both ROS CI jobs passed, including concurrent simulation, SLAM and navigation |
| Reviewed target | Raspberry Pi 4 Model B Rev 1.5, 4 GB, ARM64, VMXPi, 64 GB spare SD card |
| Operating system | Ubuntu 22.04, ROS 2 Humble, vendor RT kernel `5.15.92-rt57-rt+` |
| Device and profile | `classroom-01`, `stack_4wd`, ROS domain 78 |
| Staged application | `0.1.0-local-first-install.14c9520f2421`, signed development review release |
| Last verified physical state | `UNCOMMISSIONED`, factory guard present, selected release absent, motion authorization false |
| Normal and qualification services | Both inactive at the last SSH verification |
| Stationary qualification launcher | Signed source-only kit staged at `/opt/studica/stationary-qualification` |
| Permit trust | Dedicated Ed25519 public key provisioned and verified on the spare |
| Run permit and physical result | No permit issued; launcher never started; isolation evidence pending |

The physical observations date from the December 9 SSH staging and key verification. The later CI run exercised software and simulation only. The original SD card was retained and RoboHiTec OS was outside the staging and CI changes.

The published source revision, staged application archive, separately installed launcher and persistent robot configuration have distinct identities. The staged RT archive was prepared from an earlier frozen ARM64 review build. Source publication and green CI do not establish native runtime parity or production activation approval for that archive.

## Engineering delivered

| Area | Work completed and evidence |
|---|---|
| ROS 2 architecture | Lightweight hardware runtime on the Pi; PC applications, simulation, RViz, SLAM and Nav2. Shared ROS interfaces and domain-separated classroom sessions. [Architecture](PRODUCTION_ARCHITECTURE.md), [beginner commands](BEGINNER_MANUAL.md) |
| Model library | Versioned ground robot catalog, persistent configuration/calibration composition and offline model selection. Per-model physical compatibility and exact geometry remain to be qualified. [Catalog](ROBOT_CATALOG.md), [model preparation](ROBOT_MODEL_PREPARATION.md) |
| Networking | Offline Ethernet, Wi-Fi and hotspot candidates, reviewed NetworkManager profiles, checkpoint recovery, persistent maintenance hold and instructor authentication boundary. Isolated dummy-link and loopback tests passed. [Networking](NETWORK_CONFIGURATION.md), [backend](NETWORK_BACKEND.md), [reboot recovery](NETWORK_SWITCH_RECOVERY.md) |
| Factory images | Bootable ARM64 VM and Raspberry Pi images; adopted the working Studica v2.2.0 RT vendor image after the earlier physical Ubuntu-based candidate failed to boot. Added headless boot, login/SSH and guarded status startup. Kept the vendor boot region and detached maintenance copy. [Factory image history](FACTORY_IMAGE.md), [guest boot evidence](FACTORY_BOOT_VM.md) |
| Releases and updates | Immutable application/maintenance inventories, local review signatures, trusted-CA HTTPS staging, production activation gates, failed-health rollback and power-interruption recovery in disposable ARM64 guests. [Release process](RELEASE_PROCESS.md), [OTA updates](OTA_UPDATES.md) |
| Status integration | Versioned read-only robot status contract, declared identity and release metadata. Local RoboHiTec consumer integration and isolated browser/guest tests are recorded separately from physical integration. [Status interface](ROBOT_STATUS_INTERFACE.md), [RoboHiTec handoff](ROBOHITEC_HANDOFF.md) |
| First installation | Guarded offline review, bytecode fix, in-place spare-card staging and reversible SSH commissioning. Synthetic readiness and rollback passed in disposable RT guests. [Spare-card commissioning](SPARE_CARD_COMMISSIONING.md) |
| Stationary qualification | Single-use signed test authorization bound to the device, exact artifact, configuration, startup policy, current boot and reviewed motor-power isolation. Time-limited test service uses a private network and retains the factory guard. [Qualification runbook](NATIVE_QUALIFICATION.md) |

Earlier hardware trials, including individual wheel, joystick and navigation observations, are preserved in the historical manuals and acceptance records. They concern the earlier installations and do not qualify the current RT candidate.

## Release and physical spare-card history

- **December 4–5.** Built and signed local RT review derivatives, corrected systemd startup and recovery, and added the signed HTTPS update transport. Disposable guests exercised normal boot, synthetic readiness, failed health and interrupted activation.
- **December 6.** Built the signed read-only status image. Its local ARM64 guest status and PC consumer tests passed. The physical spare subsequently booted the vendor RT-based image; Ethernet and SSH became available after NetworkManager was started and enabled.
- **December 7–8.** Prepared the signed first-install successor, including immutable-inventory and Humble readiness fixes. In-place staging verified the 789-file application inventory and the separate 789-file maintenance inventory. The target stayed guarded. On a disposable RT guest, SSH commissioning rejected missing production approval and recovered from failed readiness and interruption.
- **December 8.** Built the stationary qualification launcher locally. The Humble PC build, installed CLI help and 349 platform tests passed. A disposable ARM64 RT guest with a synthetic worker passed signature and permit refusal, deadline enforcement, replay refusal, interruption cleanup and reboot recovery. Hardware was absent from the guest.
- **December 9.** Assembled a source-only qualification kit with the existing signed RT archive. The kit was signed locally with a dedicated kit signing key and verified again on the Pi. Guard, boot identity, staged application/maintenance inventories and service states were checked before and after installation. The separate root-owned launcher directory was published over SSH without reflashing or selecting an active release. The existing detached maintenance files were preserved.
- **December 9.** Created a separate local Ed25519 permit key and provisioned its public key on the guarded spare. The installed fingerprint and absence of conflicts with candidate and production trust were checked. The private key is held in an owner-only PC directory as an unencrypted, owner-readable file. This development key is distinct from production signing trust. Independent reviewer custody and production key custody are still open acceptance items.

## Exact artifact and evidence references

| Artifact or digest | Recorded value |
|---|---|
| Staged RT application archive SHA-256 | `3b9530ca024d27a1d8bd6a0cec057af3caf8faaac707b759e82c2e6116aa8351` |
| Application and maintenance inventory SHA-256 (each) | `d432779955426b79c045a857b712c84546dc548ff837325c07d1e29cf1bd8565` |
| Persistent configuration SHA-256 | `54ea971724cef7a85969c5c5c066eebb2a61e5d355c803bc4148822d22ccc2d4` |
| Reviewed startup policy SHA-256 | `4b5286e122fcfbc01d308957a1f4634b78de8689af512e98752c87c501c3a704` |
| Signed stationary kit archive SHA-256 | `70a686eb2e441d7bec8e5d37ff37a84f29581c1c4bc8e5949a24b22aebd5f8c7` |

Local retained artifacts and evidence on the engineering PC:

- `~/studica_ws/release-artifacts/studica-rt-first-install-review-20261207.n0m04wlm/` — first-install signed manifest, application archive, factory receipt and review evidence.
- `~/studica_ws/release-artifacts/stationary-qualification-review-20261209.c8i4w_7r/` — qualification kit, kit checksum, signature and public key, `spare-staging-evidence.txt` and `reviewer-key-provisioning.json`.
- `/mnt/storage/studica-image-work/image-ksdt3zav/retry/integration.log` — passing isolated ARM64 RT qualification launcher result.

Relevant files on the spare:

- `/etc/studica-factory-uncommissioned` — factory guard.
- `/opt/studica/.spare-staging/receipt.json` — staging receipt for the signed successor.
- `/opt/studica/releases/0.1.0-local-first-install.14c9520f2421/` — staged application.
- `/opt/studica/maintenance/` — detached maintenance.
- `/opt/studica/stationary-qualification/` — separate launcher, candidate archive, manifest and staging receipt.
- `/etc/studica/qualification-release-review.pem` and `/etc/studica/qualification-public.pem` — distinct public keys for candidate review and stationary permits.

Keep private keys, passwords, raw image files, build artifacts and installation-specific receipts in the appropriate local protected storage.

## Published source and CI

| Commit | Results |
|---|---|
| [`88275cf`](https://github.com/MohammadRobot/studica_vmxpi_ros2/commit/88275cf) | Published the guarded commissioning, qualification, OTA, networking and status work. [Initial CI run](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/48216207325) failed on Flake8/Pep257 and a headless developer-example test. Both builds otherwise completed. |
| [`76c7b85`](https://github.com/MohammadRobot/studica_vmxpi_ros2/commit/76c7b85) | Corrected the reported lint findings and gave every developer-example test case a fresh DDS domain within the existing isolated network namespace. Both example implementations retained their command-publisher checks. Local testing used the CI lint plugin versions, Cyclone DDS and Fast DDS. |

[Follow-up ROS CI run 48346257732](https://github.com/MohammadRobot/studica_vmxpi_ros2/actions/runs/48346257732) completed successfully. Both the normal build/test job and the headless Harmonic job reported 39 of 39 CTest checks passing within the Studica package. The concurrent simulation, SLAM and navigation acceptance step also passed both fixtures.

## Next acceptance gate

The remaining immediate activity is an independently reviewed, technician-signed motor-power isolation record for the actual robot, with VMXPi logic still powered. The existing DIO8-only E-stop and shared Titan/VMXPi power arrangement remain unresolved hardware acceptance issues. The operator and reviewer need distinct identities. The stationary permit must bind to that genuine evidence and the current boot.

Follow [supervised native qualification](NATIVE_QUALIFICATION.md) after those conditions have been established. The guarded stationary trial provides loader, startup and recovery observations. Production readiness and actual powered stopping require separate physical evidence, including the independent stop and watchdog behavior, cold boots with zero motion, command/network-loss tests, resource acceptance and exact-artifact production signing.

The remaining engineering and rollout items are maintained in the [production checklist](PRODUCTION_CHECKLIST.md).
