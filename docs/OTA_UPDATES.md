# Signed HTTPS updates (local qualification)

The Pi receives a prebuilt ARM64 application archive, not source, Docker or a
whole SD image. The PC publishes files over HTTPS; it cannot arm the robot or
approve an installation. The existing signed update agent owns verification,
staging and the release transaction. Configuration and calibration stay outside
the release directory. The detached maintenance install remains independent.

## Trust and release requirements

- Offline Ed25519 release-signing key: never copy this private key to the robot,
  web server or repository. Provision its public key through reviewed commissioning.
- HTTPS server certificate and TLS private key: separate from the release key.
  Use a certificate whose SAN matches the selected server name/IP. Install only
  the trusted CA certificate on clients, or use a publicly trusted certificate.
- The local publisher serves one signed manifest and one immutable, versioned
  application archive. It verifies their signature, size and SHA-256 before
  accepting requests. There is no upload, remote execution, directory listing,
  activation endpoint or automatic installation.
- The existing exact-artifact qualification and activation gates are unchanged.
  A locally signed development/factory review image is not a production release.
  Never reuse fixture keys or synthetic acceptance evidence on an actual robot.

## PC: publish a reviewed artifact

From the Studica source directory, with the explicit Humble development
environment, prepare the immutable ARM64 bundle using the
[release process](RELEASE_PROCESS.md). The artifact URL must have the exact
versioned path and must match the host in the certificate. Example commands
for a **local review server**, after obtaining a suitable certificate and a
reviewed release:

```bash
export PYTHONPATH="$PWD"
VERSION="REPLACE_WITH_REVIEWED_VERSION"
ARTIFACT=/path/to/reviewed-arm64-release.tar.gz
MANIFEST=/path/to/manifest.json

# Run this on the signing workstation, not on the web server.
python3 scripts/sign_release_manifest.py "$ARTIFACT" \
  --version "$VERSION" \
  --artifact-url "https://127.0.0.1:8443/releases/$VERSION.tar.gz" \
  --private-key /secure/offline/signing-private.pem \
  --output "$MANIFEST"

# Run this on the PC publishing the signed files.
python3 scripts/studica_ota_server.py \
  --certificate /path/to/https-certificate.pem \
  --tls-key /path/to/https-private-key.pem \
  --manifest "$MANIFEST" --artifact "$ARTIFACT" \
  --public-key /path/to/signing-public.pem
```

The server binds to loopback by default. For later classroom deployment use an
explicit trusted LAN interface, a matching signed HTTPS URL, an appropriate
certificate, a firewall and instructor-managed access. Do not expose the local
review server publicly. Stop the publisher before replacing its manifest/archive;
publish every new release under a new version.

## Client workflow

The update agent's `check` operation downloads and stages the signed artifact,
validating TLS, Ed25519 signature, platform, byte count and SHA-256. HTTPS
redirects are rejected. The optional `--ca-file` supplies a distinct trusted CA
for both manifest and artifact; omitting it uses the OS trust store. In a future
commissioned image, these options are supplied to the installed updater using
the reviewed local configuration/CA. A staging operation must report
`VERIFIED_PENDING_APPROVAL` and must not switch the active release. Inspect
`status` before any separately authorized activation. The local server does not
push commands or start activation. To test download-only on the PC while the
local server is running, use a private temporary state directory:

```bash
STATE="$(mktemp -d)"
printf '%s\n' 'https://127.0.0.1:8443/manifest.json' > "$STATE/manifest-url"
PYTHONPATH="$PWD" python3 scripts/studica_update_agent.py \
  --state-root "$STATE" --public-key /path/to/signing-public.pem \
  --manifest-url-file "$STATE/manifest-url" --ca-file /path/to/trusted-ca.pem check
PYTHONPATH="$PWD" python3 scripts/studica_update_agent.py \
  --state-root "$STATE" status
```

Use the signing public key and CA from your reviewed local server. These
commands stage into the PC's temporary directory only.

When eligible, instructor-approved activation uses the existing minimal
runtime service transaction: disarmed evidence, maintenance exclusion, stopped
runtime, atomic selection and health verification. If the new version fails,
restore the prior known-good version and verify it before clearing inhibition.
If recovery cannot prove the transaction's state, retain the journal and
inhibit. A reboot or update must not restore old motion commands.

## Local tests

```bash
PYTHONPATH="$PWD" python3 -m pytest -q \
  test/test_ota_https.py test/test_signed_updates.py test/test_update_activation.py
```

The disposable RT guest harness is
`test/fixtures/run_rt_ota.py`. It accepts the sealed base image and checksum,
QEMU executable, generic kernel/initrd, vendor RT kernel/initrd/DTB and an
output directory. It verifies the base checksum, provisions a QCOW2 overlay
using a read-only seed, and boots with the vendor RT kernel. No NIC, hardware
passthrough or card device is attached. The guest uses a real loopback HTTPS
server, ephemeral certificate and ephemeral release verification key; a separate
non-actuating systemd probe represents readiness. The actual updater's staging
CLI and activation transaction operate only on private fixture paths. The
factory guard remains in place; the real runtime is masked and production
`/opt/studica/current` stays absent. The harness rechecks the sealed image
checksum after the run.

This is software acceptance, not qualification of an independently safe
physical robot. The existing signed factory image is not updated by this test.
A new reviewed build, production signing/CA provisioning, independent stopping
hardware, and exact-device qualification remain required before deployment.

### 2026-12-04 local acceptance result

- The host regression suite (HTTPS, signed updates, activation, commissioning,
  offline installation and network transaction tests) passed: **143 tests**.
- The RT ARM64 overlay derived from the sealed commissioning image
  (`5db9f0afd503d37f890235353ab615174f41825f59d52ddf58e510bf09cf074c`)
  reached factory `UNCOMMISSIONED` with the hardware runtime inhibited.
- Real HTTPS staging reported `VERIFIED_PENDING_APPROVAL` for both ephemeral
  signed archive versions. It did not select either version automatically.
- The synthetic healthy runtime activated with `ACTIVE_HEALTHY`; the
  intentionally unhealthy replacement returned `ROLLED_BACK_FAILED`.
  The previously healthy fixture remained selected. The journal and
  maintenance lock cleared only after synthetic health was restored.
- The untrusted TLS certificate and the tampered signature were rejected in
  the guest. Host HTTPS tests additionally rejected corrupted archive bytes
  and HTTP/HTTPS redirects.
- The source regression includes process-exit recovery boundaries; this RT
  OTA experiment tested a failed health check, not a whole-VM power cut
  during OTA. The sealed base checksum was unchanged before and after.

Local evidence is in the workspace's `log/ota-rt-acceptance-20261204/` directory.
No SD card, physical robot, production signing trust or RoboHiTec OS changes
were made. Rebuild the reviewed image to include the new transport code before
any future target qualification.

## Rebuilt RT image and reboot-recovery qualification

For an exact locally signed OTA-capable candidate, run the same harness with
`--signed-candidate <release-directory> --scenario all`. The host verifies
the signed factory receipt, raw image digest, archive and signed OTA overlay
record. The guest imports the updater and update primitives from the image's
detached maintenance install (not from the source checkout) and reports the
executed file digests. The host compares those digests with the signed overlay.

The three scenarios use independent QCOW2 children of the read-only factory
image. The normal scenario tests verified staging, healthy activation and
failed-health rollback. The two interrupted scenarios use real filesystem
transactions with a synthetic systemd probe only:

- `switched`: interrupt after the atomic selected-release switch, before
  candidate health acceptance; the recovery boot must restore the old release.
- `unlocked`: interrupt after durable healthy completion and maintenance-lock
  removal but before terminal journal deletion; the recovery boot must retain
  the accepted release and finish cleanup, not roll it back.

Each interruption reports its transaction ID and boot ID to private persistent
state, calls `sync`, and waits for the host to terminate the disposable VM.
The host uses direct-sync SD emulation for the cut boot. A new boot runs a
dedicated fixture recovery service before admission of the synthetic runtime.
The test requires the expected terminal status, the correct selected pointer,
no remaining journal or lock, idempotent recovery and a fresh synthetic
READY_DISARMED observation. Neither the real runtime nor actual robot hardware
is started. This is an emulated power interruption, not proof of physical SD
controller durability or qualification of the physical stopping system.


### 2026-12-05 OTA factory image acceptance

Local review image:
`~/studica_ws/release-artifacts/studica-rt-ota-review-20261205.J4NAPU/studica-v2.2.0-rt-factory-ota-local-review.img`.

- Version: `0.1.0-local-ota.14e852ef5a14`.
- SHA-256: `c6a08a0f1ade5564f773c7cc69f9ab2d7b607d442b1771182ba76c2a306c9849`.
- Signed application archive SHA-256:
  `b5999dd094a5a11b1b4dda53b68166aec8cfe82b569a3b8ded993f8205717248`.
- Signed Ed25519 review receipt and manifest verified; archive activation
  remains explicitly denied. The inherited RT boot partition is unchanged.
- Both embedded copies passed exact inventory verification (783 files each).
  All 81 frozen ARM64 ELF files retained their hashes. Only the two OTA
  Python source files and release metadata were overlaid; the PC publisher
  is not installed on the robot.
- The source regression suite passed (143 tests).
- Normal OTA guest: `ACTIVE_HEALTHY` for the good candidate,
  `ROLLED_BACK_FAILED` for the unhealthy candidate, with the previously
  healthy fixture still selected.
- Switched-pointer interruption: new boot, `ROLLED_BACK_INTERRUPTED`,
  previous release restored, recovery repeated without change.
- Terminal-before-journal-cleanup interruption: new boot, `ACTIVE_HEALTHY`,
  accepted release retained, pending completion cleaned up, recovery
  repeated without change.
- Both recovery boots used the exact signed maintenance-agent and update
  module source digests, recovered before starting the synthetic probe,
  and reported fresh synthetic `READY_DISARMED`. All real hardware units
  stayed inhibited and factory production activation remained unauthorized.

Evidence: `~/studica_ws/log/ota-rt-recovery-20261205/result.json` and
the corresponding serial logs. This does not qualify physical SD durability,
independent motor stopping, Titan watchdog behavior, native runtime
performance or production signing/CA custody.
