# Offline robot network configuration

Development candidate, Ubuntu 22.04 / ROS 2 Humble. The same robot identity
and ROS domain are retained across Ethernet, infrastructure Wi-Fi and its own
hotspot. This tool prepares **offline candidates only**. It does not connect
to NetworkManager, change interfaces, install profiles, start an AP, open a
firewall, or authorize motion.

## 1. Choose settings once

| Connection | Robot's proposed IP policy | PC connection |
| --- | --- | --- |
| Ethernet | DHCP, preferably router reservation | Same LAN, Ethernet or Wi-Fi |
| Wi-Fi | DHCP on the classroom router/AP | Same LAN |
| Hotspot | Robot private IPv4 /24 with NetworkManager shared addressing/DHCP | Robot's own Wi-Fi SSID |

Use unique device IDs, hostnames and ROS domains (1–100). The same topic names
and root namespace are reused in each domain. Never use discovery or a domain
as authentication. The AP SSID and subnet must be different for every robot
in the classroom inventory. Select non-overlapping subnets with the site LAN
and PC connections; the offline inventory cannot inspect those networks.
This first candidate is IPv4 only, WPA2-Personal for wireless, and assumes
one Ethernet interface and one radio (client or AP, not both simultaneously).
Enterprise Wi-Fi, static Ethernet and IPv6 are outside this initial contract.

Edit a copy of the [network example](../contracts/network-configuration-v1/network.example.json)
and the matching [device example](../contracts/robot-configuration-v1/device.example.json).
The identity/domain must match the device record. Keep passwords out of both.
The chosen preferred mode is a proposal, not the active network.

## 2. Validate and export on the PC

After the regular Humble workspace build:

```bash
source /opt/ros/humble/setup.bash
source ~/studica_ws/install/setup.bash
cd ~/studica_ws/src/studica_vmxpi_ros2
DEVICE=contracts/robot-configuration-v1/device.example.json
NETWORK=contracts/network-configuration-v1/network.example.json

ros2 run studica_vmxpi_ros2 studica_network_config.py validate \
  --device "$DEVICE" --network "$NETWORK"

ros2 run studica_vmxpi_ros2 studica_network_config.py export \
  --device "$DEVICE" --network "$NETWORK" \
  --output /tmp/studica-network-review

ros2 run studica_vmxpi_ros2 studica_network_config.py verify \
  --device "$DEVICE" --network "$NETWORK" \
  --output /tmp/studica-network-review
```

Use a fresh output directory. The tool refuses an existing one. It emits
three standard NetworkManager candidate keyfiles under `candidates/`, the
network input and a digest-bound receipt. Directory/file modes are 0700/0600.
Verification reconstructs expected bytes, inventory and permissions from the
original input records. All candidates have `autoconnect=false`.
Radio power saving is disabled in both wireless candidates. There is no
wireless secret: a separately authorized credential provisioning step must
supply it through a protected local mechanism before any real connection.
No default or open AP password is provided.

NetworkManager's `shared` IPv4 mode also supports forwarding/NAT to an uplink
when present; it does **not** guarantee an isolated AP. Before enabling it,
qualify gateway/forwarding and firewall behavior on the intended target.
The candidates must not be copied into the live system connections directory
as part of this development procedure.

## 3. Check a classroom roster

For multiple robots, create one device/network pair per physical unit,
validate each pair, then check their proposed network records as a roster.
Reserve simulation domains in the same inventory:

```bash
ros2 run studica_vmxpi_ros2 studica_network_config.py classroom \
  --network /path/to/robot-01.network.json /path/to/robot-02.network.json \
  --simulation-domain 20 --simulation-domain 21
```

This rejects duplicate robot IDs, hostnames, domains, AP SSIDs/subnets, and
conflicts with reserved simulation domains or classroom router SSIDs.
It does not discover live robots, check DHCP leases or allocate IPs.
For actual student terminal setup use the [beginner manual](BEGINNER_MANUAL.md).
On multi-NIC PCs select the intended interface and current address using
the existing explicit DDS peer generator; regenerate when DHCP changes an
address. A proposed network mode is not evidence of a functioning ROS link.

## 4. Factory overlay

The offline policy preparer and development factory assembler now accept
an optional `--network /path/to/network.json` argument alongside the device
and model choices. The review is saved under `etc/studica/network-review`
inside the output tree, never under `etc/NetworkManager/system-connections`.
The offline policy and factory receipts bind the network plan to the device.
No status/startup/activation guard is changed. See [factory overlay](FACTORY_IMAGE.md).

## 5. Network switching and recovery

The [network transaction and recovery contract](NETWORK_SWITCH_RECOVERY.md)
now includes an internal coordinator, serialized durable state, confirmation
and rollback handling, and an isolated dummy-link NetworkManager fixture.
The [guarded backend and instructor boundary](NETWORK_BACKEND.md) provides
private credential preparation, D-Bus and mTLS candidates. Actual wireless
tests, service/guard integration and live provisioning remain unqualified.
No motion authority follows from network recovery.

References: [NetworkManager 1.34 settings](https://www.networkmanager.dev/docs/api/1.34/nm-settings-nmcli.html),
[NetworkManager keyfile format](https://www.networkmanager.dev/docs/api/1.44/nm-settings-keyfile.html),
[ROS 2 Humble domain IDs](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Domain-ID.html).
