"""Guard the VMX plugin's safe-stop paths."""
# The VMX hardware plugin only compiles on the ARM64 runner, so x86 CI cannot
# exercise it. These source checks keep every lifecycle exit routed through the
# shared stop-and-disable helper.
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
HEADER = (ROOT / 'hardware/include/studica_vmxpi_ros2/vmx_system.hpp').read_text(encoding='utf-8')
SOURCE = (ROOT / 'hardware/vmx_system.cpp').read_text(encoding='utf-8')


def _body(signature: str) -> str:
    start = SOURCE.index(signature)
    brace = SOURCE.index('{', start)
    depth = 0
    for index in range(brace, len(SOURCE)):
        depth += {'{': 1, '}': -1}.get(SOURCE[index], 0)
        if depth == 0:
            return SOURCE[brace:index + 1]
    raise AssertionError(f'unterminated body for {signature}')


def test_lifecycle_exits_are_overridden():
    for name in ('on_deactivate', 'on_shutdown', 'on_error'):
        assert re.search(rf'CallbackReturn {name}\(\s*const rclcpp_lifecycle::State &[^;]*\)\s*override;',
                         HEADER), name
    assert '~VmxSystemHardware() override;' in HEADER


def test_every_exit_stops_and_disables_the_titan():
    for signature in ('VmxSystemHardware::on_deactivate(', 'VmxSystemHardware::on_shutdown(',
                      'VmxSystemHardware::on_error(', 'VmxSystemHardware::~VmxSystemHardware()'):
        assert 'establish_safe_stop(' in _body(signature), signature


def test_safe_stop_zeroes_motors_before_disabling():
    body = _body('bool VmxSystemHardware::establish_safe_stop(')
    assert body.index('stop_all_motors()') < body.index('TryEnable(false)')
    assert 'titan_output_enabled_ = false' in body


def test_deactivation_requires_successful_zero_and_disable():
    stop = _body('bool VmxSystemHardware::establish_safe_stop(')
    assert 'safe = stopped && disabled;' in stop
    body = _body('VmxSystemHardware::on_deactivate(')
    guard = re.search(
        r'if\s*\(!establish_safe_stop\("on_deactivate"\)\)\s*\{\s*'
        r'return hardware_interface::CallbackReturn::ERROR;\s*\}', body)
    assert guard
    assert guard.end() < body.index('Titan Successfully deactivated!')
    assert guard.end() < body.index('CallbackReturn::SUCCESS')


def test_failed_shutdown_or_error_is_not_reported_as_success():
    assert 'CallbackReturn::ERROR' in _body('VmxSystemHardware::on_shutdown(')
    error_body = _body('VmxSystemHardware::on_error(')
    assert 'CallbackReturn::FAILURE' in error_body
    assert 'fault_latched_ = true' in error_body
