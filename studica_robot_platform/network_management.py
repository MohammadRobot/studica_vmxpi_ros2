"""Studica-side mTLS management boundary candidate; no listening service."""
import hashlib
import re
import socket
import ssl

from studica_robot_platform.configuration import exact
from studica_robot_platform.network_transaction import TransactionError


def server_context(certificate, private_key, instructor_ca):
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(certificate, private_key)
    context.load_verify_locations(cafile=instructor_ca)
    context.verify_mode = ssl.CERT_REQUIRED
    return context


class InstructorAuthority:
    """Allowlist individually approved instructor certificates, not role claims."""

    def __init__(self, fingerprints):
        if not isinstance(fingerprints, dict) or not fingerprints:
            raise ValueError('instructor certificate allowlist required')
        for fingerprint, principal in fingerprints.items():
            if (not isinstance(fingerprint, str) or not re.fullmatch(r'[0-9a-f]{64}', fingerprint)
                    or not isinstance(principal, str)
                    or not re.fullmatch(r'[A-Za-z0-9_.:@-]{1,128}', principal)):
                raise ValueError('invalid instructor allowlist entry')
        self.fingerprints = dict(fingerprints)

    def instructor(self, session, action, transaction_id):
        # The transport hands over a genuine, server-side TLS socket.
        # No forwarded certificate headers or client-supplied role.
        if (not isinstance(session, ssl.SSLSocket) or not session.server_side
                or session.context.verify_mode != ssl.CERT_REQUIRED):
            raise PermissionError('verified instructor TLS connection required')
        try:
            certificate = session.getpeercert(binary_form=True)
        except (OSError, ValueError) as error:
            raise PermissionError('verified instructor certificate required') from error
        if not certificate:
            raise PermissionError('verified instructor certificate required')
        principal = self.fingerprints.get(hashlib.sha256(certificate).hexdigest())
        if principal is None:
            raise PermissionError('instructor certificate not approved')
        return principal

    def candidate_ingress(self, session, interface, addresses):
        self.instructor(session, 'confirm', None)
        try:
            local = session.getsockname()
            bound = session.getsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, 16)
            return (session.family == socket.AF_INET and local[0] in addresses
                    and bound.rstrip(b'\x00').decode('ascii') == interface)
        except (OSError, UnicodeError, TypeError):
            return False


class NetworkManagement:
    """Bounded transport-independent request dispatcher; mTLS only, no cookies."""

    def __init__(self, manager, authority):
        self.manager = manager
        self.authority = authority

    def _response(self, state):
        pending = state['pending']
        trial = None if pending is None else {
            'id': pending['id'], 'mode': pending['to_mode'], 'phase': pending['phase'],
            'remaining_seconds': (max(0, (pending['deadline_ns'] - self.manager.clock()) // 1_000_000_000)
                                  if pending['boot_id'] == self.manager.boot() else 0),
        }
        return {'schema': 'studica.network-management/1',
                'device_id': state['device_id'], 'domain_id': state['domain_id'],
                'network_sha256': state['network_sha256'], 'generation': state['generation'],
                'confirmed_mode': state['current_mode'], 'pending': trial,
                'motion_authorized': False}

    def dispatch(self, session, request):
        if not isinstance(request, dict):
            raise ValueError('invalid request')
        action = request.get('action')
        if action not in ('status', 'stage', 'confirm', 'cancel'):
            raise ValueError('unknown management operation')
        base = ['action', 'device_id', 'network_sha256']
        extra = {'status': [], 'stage': ['mode', 'timeout_seconds', 'generation'],
                 'confirm': ['transaction_id'], 'cancel': ['transaction_id']}
        exact(request, base + extra[action], 'management request')
        self.authority.instructor(session, action, request.get('transaction_id'))
        binding = self.manager.binding
        if (request['device_id'] != binding['device_id']
                or request['network_sha256'] != binding['network_sha256']):
            raise TransactionError('request targets another reviewed device/network')
        if action == 'status':
            state = self.manager.status()
        elif action == 'stage':
            if type(request['generation']) is not int or request['generation'] < 0:
                raise ValueError('invalid request generation')
            state = self.manager.stage(session, request['mode'], request['timeout_seconds'],
                                       expected_generation=request['generation'])
        else:
            trial = request['transaction_id']
            if not isinstance(trial, str) or not re.fullmatch(r'[0-9a-f]{32}', trial):
                raise ValueError('invalid transaction identity')
            state = (self.manager.confirm(session, trial) if action == 'confirm'
                     else self.manager.cancel(session, trial))
        return self._response(state)
