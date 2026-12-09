"""Compose the guarded manager from reviewed local inputs and recover on boot."""
import json
from pathlib import Path
import sys

from studica_robot_platform.network_interlock import MaintenanceInterlock, STATE_ROOT, require_runtime_stopped
from studica_robot_platform.network_transaction import NetworkTransaction
from studica_robot_platform.networkmanager_backend import NMDBus, NetworkManagerBackend


CONFIG_ROOT = Path('/etc/studica')


def build_manager(control, authority, *, config_root=CONFIG_ROOT, state_root=STATE_ROOT):
    config_root = Path(config_root)
    state_root = Path(state_root)
    device = json.loads((config_root / 'device.json').read_text())
    network = json.loads((config_root / 'network-review/network.json').read_text())
    review = json.loads((config_root / 'network-profile-review.json').read_text())
    guard = MaintenanceInterlock(state_root, stopped=require_runtime_stopped)
    journal = state_root / 'network'
    backend = NetworkManagerBackend.for_reviewed_plan(
        control, network, device, review, journal / 'checkpoint.json', authority, guard)
    return NetworkTransaction(journal, network, device, backend, interlock=guard)


def main():
    try:
        if not MaintenanceInterlock().pending():
            return 0
        from gi.repository import Gio
        control = NMDBus(Gio.bus_get_sync(Gio.BusType.SYSTEM, None))
        manager = build_manager(control, None)
        state = manager.recover()
        print(f"Network maintenance recovered confirmed mode {state['current_mode']}")
        return 0
    except Exception as error:
        # D-Bus and configuration exceptions can carry private details.
        print(f'Network maintenance recovery blocked ({type(error).__name__})', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
