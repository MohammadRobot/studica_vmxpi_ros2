# Studica network backend and instructor management candidate

Ubuntu 22.04 / ROS 2 Humble. This local candidate implements a bounded
NetworkManager D-Bus adapter, private credential preparation, and an mTLS
instructor request boundary. The minimal runtime and systemd recovery candidate
share a persistent maintenance interlock. Live transport and target commissioning
remain separate gates.

## 1. Prepare reviewed profiles

Use the existing [offline network plan](NETWORK_CONFIGURATION.md) and the
matching device record. After the Humble workspace build, an instructor
may prepare a private local credential bundle on the PC. Do not use a
shared folder, Git working tree, cloud synchronization directory, or actual
system connection directory. The following command prompts without echo;
no credentials are command-line arguments or ROS messages.

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
ros2 run studica_vmxpi_ros2 studica_network_credentials.py \
  --network contracts/network-configuration-v1/network.example.json \
  --device contracts/robot-configuration-v1/device.example.json \
  --output /var/tmp/studica-private-network-review
```

Use a new private directory outside Git and live system configuration.
The example uses /var/tmp for review only; choose a separately protected
non-Git location for any retained credentials. In particular, this PC has
a home-directory Git worktree, so the tool refuses outputs within it.
The output contains **sensitive WPA2 keys**,
not publicly shareable release artifacts. The Wi-Fi password is converted
using the standard WPA2 passphrase-to-PSK derivation; the hotspot requires
a distinct credential of at least 16 printable ASCII characters or a
256-bit hex PSK. All candidates are still `autoconnect=false`. The output
directory and files start with private permissions. No credential or
credential hash appears in the receipt; no key is sent to a daemon.
The tool does not promise memory erasure, secret-store integration, or
disk encryption. Preserve credentials through a separately approved local
custody and backup procedure.

The optional PC-side review uses Ubuntu's `python3-gi` and
`gir1.2-nm-1.0` packages and does not connect to a running daemon:

```bash
ros2 run studica_vmxpi_ros2 studica_network_credentials.py --review \
  --network contracts/network-configuration-v1/network.example.json \
  --device contracts/robot-configuration-v1/device.example.json \
  --output /var/tmp/studica-private-network-review
```

It verifies private file modes, the exact expected candidate policy, input
digests, the presence of distinct keys, and libnm connection validation.
The returned profile fingerprints omit secrets entirely. Changing only a
wireless key does not alter its public fingerprint; credential integrity
and custody are separate commissioning responsibilities. A profile review
is not a signature or activation authority.

## 2. NetworkManager backend

`studica_robot_platform/networkmanager_backend.py` takes an explicitly
supplied Gio D-Bus connection, reviewed profiles, credential-independent
fingerprints, a trusted instructor authority and an exclusive maintenance
guard. There is no automatic system-bus connection or executable for applying
profiles. The intended production constructor is `for_reviewed_plan`;
it binds the reviewed settings to the validated device and network inputs.

- Only three reviewed profile UUIDs and their explicit interfaces may be
  selected. An unreviewed active connection on those interfaces blocks
  mutation. No general-purpose command execution, connection editing,
  firewall changes, or secret retrieval is implemented.
- The adapter compares approved persistent and applied non-secret settings,
  active state, exact device and IPv4 addresses. It permits only equivalent
  deprecated IPv4 address readback, empty legacy routes/IPv6 addresses,
  and known volatile or empty compatibility metadata when normalizing
  NetworkManager 1.36 settings for comparison.
- A nonzero checkpoint covers all managed interfaces before activation.
  Calls target the unique D-Bus daemon owner and are individually time-bounded.
  Leave at least ten seconds of checkpoint lifetime before initiating a
  change or commit. Use a 60-second or longer trial for normal commissioning;
  real link acquisition time must be measured.
- An atomic private receipt binds the checkpoint path, creation timestamp,
  scope, timeout, bus/daemon identity and transaction ID. A missed receipt
  or an unrelated checkpoint blocks recovery mutations until resolved.
  The adapter never destroys or rolls back an unknown checkpoint.
- Persistent selection stays in the transaction journal. Startup recovery
  must reconcile the confirmed mode. Profiles are intentionally disabled
  for automatic connection until a reviewed boot integration owns them.

The existing transaction coordinator handles the commit/rollback transition.
The new durable generation prevents stale or replayed stage requests after
a trial has ended. See [network switch recovery](NETWORK_SWITCH_RECOVERY.md).

## 3. Instructor management boundary

`network_management.py` provides an internal request dispatcher over a
genuine server-side mutual-TLS socket. It requires a client certificate
trusted by the configured CA and a locally approved certificate SHA-256
fingerprint mapped to a stable instructor principal. It never trusts
client-supplied roles, credentials, disarmed state, interface, or checkpoint
paths. The future server must preserve the real socket and use a listener
bound to the reviewed interface and address; confirmation checks the kernel
socket's interface binding and local address against the actual candidate.
A generic listener or proxy-supplied header is not sufficient.

The versioned request shape is deliberately small:

| Action | Common fields | Additional fields |
| --- | --- | --- |
| status | action, device_id, network_sha256 | none |
| stage | action, device_id, network_sha256 | mode, timeout_seconds, generation |
| confirm | action, device_id, network_sha256 | transaction_id |
| cancel | action, device_id, network_sha256 | transaction_id |

The service response includes confirmed mode, pending mode/transaction/phase,
remaining deadline and generation. It excludes credentials, instructor
principal and checkpoint provenance. A client that loses its original
connection must reconnect, authenticate, obtain status and confirm the
exact pending transaction. A status response or certificate provides no
motion authority. RoboHiTec integration will require the separately agreed
mTLS trust provisioning and API transport contract. No HTTP endpoint or
browser session is added at this stage.

## 4. Reproduce local validation

Run as an ordinary PC user with the optional review dependencies present:

```bash
cd ~/studica_ws/src/studica_vmxpi_ros2
./scripts/test_networkmanager_checkpoint.sh \
  ~/studica_ws/log/nm-backend-review --backend
```

This starts a private isolated NetworkManager 1.36 daemon using two dummy
links; it loads only synthetic credential-bearing profiles into private
mounts and validates their actual non-secret readback without activating
wireless hardware. It tests reviewed dummy-profile switching, independent
timeout rollback, previous confirmed selection recovery, foreign checkpoint
preservation and an interruption between daemon checkpoint creation and
durable receipt. Existing one-link fixture usage remains supported.
The unit tests separately exercise actual loopback mTLS handshakes with
ephemeral test certificates and kernel-bound ingress, private credentials
and stale generation rejection. The dummy-link backend fixture uses stub
authentication and a non-actuating guard.

## Systemd integration

The production composition in `network_runtime.py` binds the management
coordinator and D-Bus backend to one interlock. It reads `device.json`,
`network-review/network.json` and the public `network-profile-review.json`
under `/etc/studica`. The selected profile state and checkpoint receipt are
private under `/var/lib/studica/network`. The independent maintenance
environment runs recovery when a durable network hold is present. This
candidate uses the minimal systemd service as the sole hardware owner.
See [runtime admission and reboot recovery](NETWORK_SWITCH_RECOVERY.md#runtime-admission-and-reboot-recovery).

## Remaining commissioning gates

- Qualify the hardware runtime owner, independent motor-power stop and
  fresh local enable on a separately authorized target.
- Qualify a least-privilege D-Bus/credential installation and management
  service, certificate issuance/rotation/revocation, TLS server request size
  limits, rate limits and local recovery. Do not expose a generic privileged
  endpoint. Verify hardware start ordering, recovery and confirmed boot
  selection in a disposable complete ARM64 image.
- Test actual Ethernet, Wi-Fi, AP credentials, IP/address conflict handling,
  DHCP delays, NetworkManager restart/reboot, AP forwarding and firewall on
  separately approved targets. Reconnection cannot resume old motion.
- Agree on RoboHiTec-side transport and UI in that separate project.

References: [NetworkManager D-Bus API 1.36](https://networkmanager.dev/docs/api/1.36.0/gdbus-org.freedesktop.NetworkManager.html),
[connection settings API](https://networkmanager.dev/docs/api/1.36.0/gdbus-org.freedesktop.NetworkManager.Settings.html),
[IPv4 settings](https://networkmanager.dev/docs/api/1.36.0/settings-ipv4.html).
