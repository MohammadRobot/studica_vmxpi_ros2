#!/usr/bin/env bash
# Disposable private daemon and dummy link only. Never attach to host NM.
set -euo pipefail
if [[ $# -lt 1 || $# -gt 2 || $EUID -eq 0 || (${2:-} != "" && ${2:-} != "--backend") ]]; then
    echo "Usage as ordinary user: $0 NEW_EVIDENCE_DIRECTORY [--backend]" >&2
    exit 2
fi
for cmd in unshare mount timeout ip dbus-daemon nmcli gdbus python3 realpath; do
    command -v "$cmd" >/dev/null || exit 2
done
variant="${2:-}"
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
output="$(realpath -m -- "$1")"
mkdir -m 700 -- "$output"
# All mutable daemon paths, the bus, PID namespace, sysfs and netlink view are
# isolated before starting the daemon. A failed mount aborts the fixture.
timeout --kill-after=5s 100s unshare --user --map-root-user --mount --net \
    --pid --fork --kill-child --mount-proc bash -s -- "$root" "$output" "$variant" \
    >"$output/fixture.log" 2>&1 <<'INNER'
set -euo pipefail
root=$1
output=$2
variant=$3
mount --make-rprivate /
mount -t sysfs -o ro sysfs /sys
mount -t tmpfs -o mode=0755 tmpfs /run
mount -t tmpfs -o mode=0755 tmpfs /etc/NetworkManager
mount -t tmpfs -o mode=0700 tmpfs /var/lib/NetworkManager
[[ "$(ls /sys/class/net)" == lo ]]
[[ "$(ip -o link show | wc -l)" -eq 1 ]]
ip link set lo up
ip link add fixture0 type dummy
ip link set fixture0 up
[[ -e /sys/class/net/fixture0 ]]
if [[ "$variant" == "--backend" ]]; then
    ip link add fixture1 type dummy
    ip link set fixture1 up
    [[ -e /sys/class/net/fixture1 ]]
fi
mkdir -p /run/dbus /run/NetworkManager /etc/NetworkManager/system-connections /etc/NetworkManager/conf.d
# Neutralize distribution/site daemon snippets inside the private mounts.
for conf in /usr/lib/NetworkManager/conf.d/*.conf; do
    if [[ -f "$conf" ]]; then touch "/etc/NetworkManager/conf.d/${conf##*/}"; fi
done
cat >/run/dbus/fixture.conf <<'XML'
<!DOCTYPE busconfig PUBLIC "-//freedesktop//DTD D-Bus Bus Configuration 1.0//EN" "http://www.freedesktop.org/standards/dbus/1.0/busconfig.dtd">
<busconfig>
 <type>system</type>
 <listen>unix:path=/run/dbus/system_bus_socket</listen>
 <auth>EXTERNAL</auth>
 <policy context="default"><allow send_destination="*"/><allow receive_sender="*"/><allow own="*"/></policy>
</busconfig>
XML
cat >/etc/NetworkManager/NetworkManager.conf <<'CONF'
[main]
plugins=keyfile
dns=none
rc-manager=unmanaged
auth-polkit=false
[connectivity]
enabled=false
[keyfile]
unmanaged-devices=none
[device-fixture]
match-device=interface-name:fixture0
managed=1
[device-fixture2]
match-device=interface-name:fixture1
managed=1
CONF
export DBUS_SYSTEM_BUS_ADDRESS=unix:path=/run/dbus/system_bus_socket
dbus-daemon --config-file=/run/dbus/fixture.conf --nofork --nopidfile >"$output/dbus.log" 2>&1 &
dbus_pid=$!
nm_pid=
cleanup() {
    if [[ -n "$nm_pid" ]]; then kill "$nm_pid" 2>/dev/null || true; fi
    kill "$dbus_pid" 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
for ((n=0; n<30; n++)); do
    [[ -S /run/dbus/system_bus_socket ]] && break
    sleep .1
done
[[ -S /run/dbus/system_bus_socket ]]
/usr/sbin/NetworkManager --no-daemon --config=/etc/NetworkManager/NetworkManager.conf \
    --pid-file=/run/NetworkManager/fixture.pid --state-file=/var/lib/NetworkManager/fixture.state \
    >"$output/nm.log" 2>&1 &
nm_pid=$!
for ((n=0; n<40; n++)); do
    if nmcli -t general status 2>/dev/null; then break; fi
    sleep .25
done
[[ "$(nmcli -g GENERAL.NM-MANAGED device show fixture0)" == yes ]]
nmcli --version
for mode in ethernet wifi hotspot; do
    case "$mode" in
        ethernet) address=192.0.2.1/24;;
        wifi) address=192.0.2.2/24;;
        hotspot) address=192.0.2.3/24;;
    esac
    interface=fixture0
    if [[ "$variant" == "--backend" && "$mode" != ethernet ]]; then interface=fixture1; fi
    nmcli connection add type dummy ifname "$interface" con-name "fixture-$mode" \
        ipv4.method manual ipv4.addresses "$address" ipv6.method disabled connection.autoconnect no
done
nmcli --wait 5 connection up fixture-ethernet ifname fixture0
if [[ "$variant" == "--backend" ]]; then
    PYTHONPATH="$root" /usr/bin/python3 "$root/test/fixtures/networkmanager_backend.py" "$output"
else
    PYTHONPATH="$root" /usr/bin/python3 "$root/test/fixtures/networkmanager_checkpoint.py" "$output"
fi
INNER
cat "$output/fixture.log"
