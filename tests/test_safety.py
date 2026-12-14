from helm_pi.motor import diff_drive_mix
from helm_pi.safety import SafetyConfig, SafetyGate


def test_boot_zero_velocity():
    gate = SafetyGate()
    lin, ang, state = gate.evaluate(1.0)
    assert lin == 0.0 and ang == 0.0
    assert state["watchdog_ok"] is False


def test_deadman_timeout_stops():
    gate = SafetyGate(SafetyConfig(deadman_timeout_s=0.30))
    gate.receive_cmd(0.5, 0.2, hold=True, brake=False, now_s=10.0)
    lin, ang, _ = gate.evaluate(10.10)
    assert lin == 0.5 and ang == 0.2

    lin, ang, state = gate.evaluate(10.35)
    assert lin == 0.0 and ang == 0.0
    assert state["watchdog_ok"] is False
    assert state["fault"] == "watchdog_timeout"


def test_brake_and_physical_estop_override():
    gate = SafetyGate()
    gate.receive_cmd(0.6, 0.3, hold=True, brake=True, now_s=2.0)
    assert gate.evaluate(2.05)[:2] == (0.0, 0.0)

    gate.set_physical_estop(True)
    gate.receive_cmd(0.6, 0.0, hold=True, brake=False, now_s=2.10)
    lin, ang, state = gate.evaluate(2.12)
    assert lin == 0.0 and ang == 0.0
    assert state["physical_estop"] is True


def test_diff_drive_mix_clamps_to_unit_range():
    left, right = diff_drive_mix(0.8, 1.2, wheel_separation_m=0.40, max_wheel_mps=0.80)
    assert -1.0 <= left <= 1.0
    assert -1.0 <= right <= 1.0
    assert right > left
