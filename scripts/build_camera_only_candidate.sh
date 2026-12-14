#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Build a data-only review package and detached Ed25519 signature; never install.
set -euo pipefail
[[ $# -eq 2 ]] || { echo "usage: $0 NEW_OUTPUT_DIRECTORY DEVELOPMENT_ED25519_KEY" >&2; exit 64; }
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="$1"
key="$2"
[[ -f "$key" ]] || exit 66
mkdir -m 700 "$out"
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
pkg="$work/package"
payload="$pkg/usr/share/studica-camera-only-candidate"
mkdir -p "$pkg/DEBIAN" "$payload"
chmod 755 "$pkg" "$pkg/DEBIAN" "$pkg/usr" "$pkg/usr/share" "$payload"
cat > "$pkg/DEBIAN/control" <<'CONTROL'
Package: studica-camera-only-candidate
Version: 0.1.0~review1
Architecture: all
Maintainer: Studica development
Section: misc
Priority: optional
Description: Inactive Studica RGB camera-only service review payload
 Contains source and review unit only; does not register or activate services.
CONTROL
chmod 644 "$pkg/DEBIAN/control"
for file in rgb_camera.launch.py studica-training-camera.service README.md; do
  install -m 644 "$root/deployment/camera-only/$file" "$payload/$file"
done
# Store the runner as a non-executable review file, not an installed command.
install -m 644 "$root/deployment/camera-only/run-camera" "$payload/run-camera"
install -m 644 "$root/LICENSE" "$payload/LICENSE"
python3 - "$root" "$payload" <<'PYPROVENANCE'
import hashlib
import json
from pathlib import Path
import subprocess
import sys

root, payload = map(Path, sys.argv[1:])
provenance = {
    "schema": "studica.camera-only-candidate/1",
    "baseline_commit": subprocess.check_output(
        ["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip(),
    "source_dirty": bool(subprocess.check_output(
        ["git", "-C", str(root), "status", "--porcelain"])),
    "orbbec_source_pin": "5ba0c040190142baacd615eb93b7edcea9c2180a",
    "target_declared": {"architecture": "arm64", "device_id": "classroom-01",
                        "ip": "192.168.2.27", "domain_id": 78},
    "activation_authorized": False,
    "physical_qualification": "unqualified",
    "payload_sha256": {
        file.name: hashlib.sha256(file.read_bytes()).hexdigest()
        for file in sorted(payload.iterdir())
    },
}
(payload / "provenance.json").write_text(
    json.dumps(provenance, indent=2, sort_keys=True) + "\n")
PYPROVENANCE
chmod 644 "$payload/provenance.json"
artifact="$out/studica-camera-only-candidate_0.1.0~review1_all.deb"
dpkg-deb --root-owner-group --build "$pkg" "$artifact"
openssl pkey -in "$key" -pubout -out "$out/development-public.pem"
openssl pkeyutl -sign -rawin -inkey "$key" -in "$artifact" -out "$artifact.sig"
openssl pkeyutl -verify -rawin -pubin -inkey "$out/development-public.pem" \
  -in "$artifact" -sigfile "$artifact.sig"
(cd "$out" && sha256sum "$(basename "$artifact")" "$(basename "$artifact").sig" development-public.pem > SHA256SUMS)
