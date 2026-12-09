"""
Guarded NetworkManager backend candidate, with no implicit system-bus access.

Callers must supply a reviewed profile inventory, verified management authority
and exclusive disarmed-maintenance guard. No runtime service uses this module.
"""
from dataclasses import dataclass
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import stat
import tempfile
import time
import uuid

from studica_robot_platform.configuration import digest, exact
from studica_robot_platform.network_config import MODES, render, validate
from studica_robot_platform.network_transaction import TransactionError, private_regular


BASE = 'org.freedesktop.NetworkManager'
ROOT = '/org/freedesktop/NetworkManager'
BUS = 'org.freedesktop.DBus'
BUS_PATH = '/org/freedesktop/DBus'


def public_digest(settings):
    """Fingerprint reviewed non-secret settings; ignore volatile NM metadata."""
    clean = {section: dict(values) for section, values in settings.items()}
    for key in ('timestamp', 'read-only'):
        clean.get('connection', {}).pop(key, None)
    clean.get('802-11-wireless', {}).pop('seen-bssids', None)
    # NM 1.36 readback emits deprecated arrays too. These are never sent
    # back to NM. For this IPv4 DHCP/private-AP contract accept only empty
    # legacy routes/IPv6 addresses and exactly equivalent IPv4 addresses.
    # Legacy arrays can override modern settings on input, so do not discard
    # inconsistent data or perform a generic normalization.
    for section in ('ipv4', 'ipv6'):
        values = clean.get(section, {})
        if 'routes' in values and values.pop('routes'):
            raise TransactionError('legacy routes outside reviewed network policy')
        if 'addresses' in values:
            legacy = values.pop('addresses')
            if section == 'ipv6':
                if legacy:
                    raise TransactionError('legacy IPv6 addresses outside reviewed policy')
            else:
                gateway = socket.htonl(int(ipaddress.IPv4Address(values.get('gateway', '0.0.0.0'))))
                expected = [[socket.htonl(int(ipaddress.IPv4Address(item['address']))),
                             item['prefix'], gateway if index == 0 else 0]
                            for index, item in enumerate(values.get('address-data', []))]
                if legacy != expected:
                    raise TransactionError('legacy IPv4 address data differs')
    if clean.get('proxy') == {}:
        clean.pop('proxy')
    # GetSettings does not return secrets. Refuse unexpected secret material.
    security = clean.get('802-11-wireless-security', {})
    if any(k in security for k in ('psk', 'leap-password', 'wep-key0', 'wep-key1', 'wep-key2', 'wep-key3')):
        raise TransactionError('unexpected secret in public profile settings')
    return digest(clean)


@dataclass(frozen=True)
class Profile:
    """Locally reviewed profile identity, not supplied by remote requests."""

    uuid: str
    interface: str
    connection_type: str
    settings_sha256: str
    address: str = ''


def reviewed_profiles(network, fingerprints):
    """Bind an explicitly reviewed non-secret settings inventory to the plan."""
    validate(network)
    exact(fingerprints, MODES, 'reviewed profile fingerprints')
    result = {}
    for mode in MODES:
        name = f"studica-{network['device_id']}-{mode}"
        value = fingerprints[mode]
        if not isinstance(value, str) or not re.fullmatch(r'[0-9a-f]{64}', value):
            raise ValueError('invalid reviewed settings fingerprint')
        result[mode] = Profile(str(uuid.uuid5(uuid.NAMESPACE_URL, 'studica-network-v1/' + name)),
                               network[mode]['interface'],
                               '802-3-ethernet' if mode == 'ethernet' else '802-11-wireless',
                               value, network['hotspot']['address'] if mode == 'hotspot' else '')
    return result


class NMDBus:
    """Bounded synchronous D-Bus calls using an explicitly supplied connection."""

    def __init__(self, connection):
        from gi.repository import Gio, GLib
        self.connection = connection
        self.Gio, self.GLib = Gio, GLib

    def call(self, destination, path, interface, method, signature='()', args=()):
        result = self.connection.call_sync(
            destination, path, interface, method, self.GLib.Variant(signature, args),
            None, self.Gio.DBusCallFlags.NO_AUTO_START, 3000, None)
        values = result.unpack()
        return values[0] if len(values) == 1 else values

    def identity(self):
        bus = self.call(BUS, BUS_PATH, BUS, 'GetId')
        owner = self.call(BUS, BUS_PATH, BUS, 'GetNameOwner', '(s)', (BASE,))
        return [bus, owner]

    def method(self, identity, name, signature='()', args=(), path=ROOT, suffix=''):
        # Target the unique owner rather than a possibly restarted service name.
        if self.identity() != identity:
            raise TransactionError('NetworkManager daemon identity changed')
        return self.call(identity[1], path, BASE + suffix, name, signature, args)

    def props(self, identity, path, suffix=''):
        if self.identity() != identity:
            raise TransactionError('NetworkManager daemon identity changed')
        return self.call(identity[1], path, 'org.freedesktop.DBus.Properties',
                         'GetAll', '(s)', (BASE + suffix,))

    def checkpoints(self, identity):
        return self.props(identity, ROOT)['Checkpoints']

    def device(self, identity, interface):
        path = self.method(identity, 'GetDeviceByIpIface', '(s)', (interface,))
        props = self.props(identity, path, '.Device')
        if props['Interface'] != interface or props['Managed'] is not True:
            raise TransactionError('approved interface is not managed')
        return path

    def settings(self, identity, profile):
        path = self.method(identity, 'GetConnectionByUuid', '(s)', (profile.uuid,),
                           ROOT + '/Settings', '.Settings')
        values = self.method(identity, 'GetSettings', path=path, suffix='.Settings.Connection')
        connection = values['connection']
        if (connection.get('uuid') != profile.uuid
                or connection.get('interface-name') != profile.interface
                or connection.get('type') != profile.connection_type
                or connection.get('autoconnect', True) is not False
                or public_digest(values) != profile.settings_sha256):
            raise TransactionError('approved connection settings do not match')
        return path

    def active(self, identity, device):
        props = self.props(identity, device, '.Device')
        path = props['ActiveConnection']
        if path == '/':
            return None
        info = self.props(identity, path, '.Connection.Active')
        if info['Devices'] != [device]:
            raise TransactionError('unexpected multi-device active connection')
        addresses = []
        if info['Ip4Config'] != '/':
            addresses = self.props(identity, info['Ip4Config'], '.IP4Config')['AddressData']
        return {'path': path, 'uuid': info['Uuid'], 'state': info['State'], 'addresses': addresses}

    def applied(self, identity, device):
        settings, _ = self.method(identity, 'GetAppliedConnection', '(u)', (0,), device, '.Device')
        return public_digest(settings)


class NetworkManagerBackend:
    """Only preprovisioned, locally reviewed profiles; no generic NM mutations."""

    def __init__(self, control, profiles, receipt_path, authority, guard):
        exact(profiles, MODES, 'approved profiles')
        if len({profile.uuid for profile in profiles.values()}) != len(MODES):
            raise ValueError('duplicate profile UUID')
        self.control = control
        self.profiles = dict(profiles)
        self.receipt = Path(receipt_path).absolute()
        self.authority = authority
        self.guard = guard

    @classmethod
    def for_reviewed_plan(cls, control, network, device, review, receipt_path, authority, guard):
        _, receipt = render(network, device)
        exact(review, ['schema', 'network_sha256', 'device_sha256', 'fingerprints',
                       'activation_authorized'], 'profile review')
        if (review['schema'] != 'studica.network-profile-review/1'
                or review['activation_authorized'] is not False
                or any(review[key] != receipt[key] for key in ('network_sha256', 'device_sha256'))):
            raise ValueError('profile review does not bind the supplied network/device')
        backend = cls(control, reviewed_profiles(network, review['fingerprints']),
                      receipt_path, authority, guard)
        backend.binding = {key: receipt[key] for key in
                           ('device_id', 'domain_id', 'network_sha256', 'device_sha256')}
        return backend

    def require_disarmed(self):
        # The supplied guard must enforce a persistent exclusive hold, not a
        # status boolean asserted by the client. No default or bypass exists.
        self.guard.require_hold()

    def _view(self):
        identity = self.control.identity()
        devices = {name: self.control.device(identity, name) for name in
                   sorted({spec.interface for spec in self.profiles.values()})}
        paths = {mode: self.control.settings(identity, spec) for mode, spec in self.profiles.items()}
        active = {name: self.control.active(identity, path) for name, path in devices.items()}
        for name, link in active.items():
            if link is not None and not any(spec.uuid == link['uuid'] and spec.interface == name
                                            for spec in self.profiles.values()):
                raise TransactionError('unreviewed connection on managed interface')
        return identity, devices, paths, active

    def _addresses(self, mode, view):
        identity, devices, _, active = view
        spec = self.profiles[mode]
        link = active[spec.interface]
        if (link is None or link['uuid'] != spec.uuid or link['state'] != 2
                or any(other is not None for name, other in active.items() if name != spec.interface)):
            return set()
        if self.control.applied(identity, devices[spec.interface]) != spec.settings_sha256:
            raise TransactionError('applied profile differs from reviewed settings')
        addresses = set()
        for item in link['addresses']:
            address = ipaddress.IPv4Address(item['address'])
            if not (address.is_unspecified or address.is_loopback or address.is_link_local
                    or address.is_multicast or address.is_reserved):
                if not spec.address or str(ipaddress.IPv4Interface(
                        f"{address}/{item['prefix']}")) == spec.address:
                    addresses.add(str(address))
        return addresses

    def matches(self, mode):
        return bool(self._addresses(mode, self._view()))

    def authorize(self, session, action, mode, transaction_id):
        principal = self.authority.instructor(session, action, transaction_id)
        if action == 'confirm':
            addresses = self._addresses(mode, self._view())
            if not self.authority.candidate_ingress(session, self.profiles[mode].interface, addresses):
                raise PermissionError('candidate connection ingress not verified')
        return principal

    def _write_receipt(self, record):
        parent = self.receipt.parent
        if parent.resolve() != parent or stat.S_IMODE(parent.stat().st_mode) != 0o700:
            raise TransactionError('checkpoint journal directory must be private')
        if self.receipt.exists() or self.receipt.is_symlink():
            private_regular(self.receipt)
        with tempfile.NamedTemporaryFile(dir=parent, delete=False) as stream:
            temporary = Path(stream.name)
            try:
                os.fchmod(stream.fileno(), 0o600)
                stream.write((json.dumps(record, sort_keys=True) + '\n').encode())
                stream.flush()
                os.fsync(stream.fileno())
                os.replace(temporary, self.receipt)
                fd = os.open(parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
            finally:
                temporary.unlink(missing_ok=True)

    def _owned(self, trial, identity, devices):
        checkpoints = self.control.checkpoints(identity)
        if not checkpoints:
            return None
        if trial is None or not self.receipt.exists():
            raise TransactionError('unowned checkpoint; wait for independent rollback')
        private_regular(self.receipt)
        record = json.loads(self.receipt.read_text())
        exact(record, ['trial', 'identity', 'path', 'created', 'devices', 'timeout'], 'checkpoint receipt')
        path = record['path']
        if (record['trial'] != trial['id'] or record['identity'] != identity
                or checkpoints != [path] or sorted(devices.values()) != record['devices']):
            raise TransactionError('checkpoint ownership uncertain')
        observed = self.control.props(identity, path, '.Checkpoint')
        if (observed['Created'] != record['created'] or sorted(observed['Devices']) != record['devices']
                or observed['RollbackTimeout'] != record['timeout'] or record['timeout'] <= 0):
            raise TransactionError('checkpoint provenance changed')
        return path

    def _require_checkpoint(self, trial, identity, devices):
        if trial is None:
            return
        path = self._owned(trial, identity, devices)
        if path is None:
            raise TransactionError('checkpoint no longer live')
        props = self.control.props(identity, path, '.Checkpoint')
        # Leave margin for the bounded D-Bus operation; never issue a change
        # after the daemon's independent rollback deadline is near.
        remaining_ms = props['Created'] + props['RollbackTimeout'] * 1000 - (
            time.clock_gettime_ns(time.CLOCK_BOOTTIME) // 1_000_000)
        if remaining_ms <= 10000:
            raise TransactionError('insufficient checkpoint time remaining')

    def _select(self, mode, view, trial=None):
        self.require_disarmed()
        identity, devices, paths, active = view
        target = self.profiles[mode]
        # Only deactivate known approved active connection objects. Never touch
        # another interface, change firewall rules or edit profile settings.
        if not active[target.interface] or active[target.interface]['uuid'] != target.uuid:
            self._require_checkpoint(trial, identity, devices)
            self.control.method(identity, 'ActivateConnection', '(ooo)',
                                (paths[mode], devices[target.interface], '/'))
        for name, link in active.items():
            if name != target.interface and link is not None:
                self._require_checkpoint(trial, identity, devices)
                self.control.method(identity, 'DeactivateConnection', '(o)', (link['path'],))
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            current = self._view()
            if current[0] != identity:
                raise TransactionError('daemon restarted during activation')
            if self._addresses(mode, current):
                return
            time.sleep(.2)
        raise TransactionError('selected connection not observed')

    def start_trial(self, trial):
        self.require_disarmed()
        view = self._view()
        identity, devices, _, _ = view
        if not self._addresses(trial['from_mode'], view) or self.control.checkpoints(identity):
            raise TransactionError('baseline or checkpoint ownership not clear')
        scope = sorted(devices.values())
        timeout = trial['timeout_seconds']
        if type(timeout) is not int or not 15 <= timeout <= 120 or not scope:
            raise TransactionError('invalid checkpoint scope or timeout')
        path = self.control.method(identity, 'CheckpointCreate', '(aouu)', (scope, timeout, 0))
        props = self.control.props(identity, path, '.Checkpoint')
        if sorted(props['Devices']) != scope or props['RollbackTimeout'] != timeout:
            raise TransactionError('daemon checkpoint scope or deadline differs')
        # A crash before this receipt exists is intentionally unresolved until
        # the daemon timeout removes the unowned checkpoint. Never guess.
        self._write_receipt({'trial': trial['id'], 'identity': identity, 'path': path,
                             'created': props['Created'], 'devices': scope, 'timeout': timeout})
        if self._owned(trial, identity, devices) != path:
            raise TransactionError('checkpoint disappeared before activation')
        self._select(trial['to_mode'], view, trial)

    def trial_matches(self, trial):
        view = self._view()
        return bool(self._owned(trial, view[0], view[1]) and self._addresses(trial['to_mode'], view))

    def commit_trial(self, trial):
        self.require_disarmed()
        view = self._view()
        path = self._owned(trial, view[0], view[1])
        if path is None or not self._addresses(trial['to_mode'], view):
            raise TransactionError('checkpoint or candidate connection lost')
        self._require_checkpoint(trial, view[0], view[1])
        self.control.method(view[0], 'CheckpointDestroy', '(o)', (path,))
        if self.control.checkpoints(view[0]):
            raise TransactionError('checkpoint finalization uncertain')

    def restore(self, mode, trial):
        self.require_disarmed()
        view = self._view()
        path = self._owned(trial, view[0], view[1])
        if path is not None:
            results = self.control.method(view[0], 'CheckpointRollback', '(o)', (path,))
            if set(results) != set(view[1].values()) or any(value != 0 for value in results.values()):
                raise TransactionError('checkpoint rollback results incomplete')
        view = self._view()
        if self.control.checkpoints(view[0]):
            raise TransactionError('checkpoint recovery incomplete')
        if not self._addresses(mode, view):
            self._select(mode, view)
