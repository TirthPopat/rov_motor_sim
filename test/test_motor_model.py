import pytest

from rov_motor_sim.motor_model import Motor, mix, velocity_to_rpm


def test_surge_drives_horizontal_only():
    assert mix(0.5, 0, 0, 0, 0) == [0.5] * 4 + [0, 0]


def test_yaw_is_differential():
    assert mix(0, 0, 0, 0, 1)[:4] == [-1, 1, -1, 1]


def test_sway_and_roll():
    assert mix(0, 1, 0, 0, 0)[:4] == [-1, 1, 1, -1]
    assert mix(0, 0, 0, 1, 0)[4:] == [1, -1]


def test_combined_command_is_desaturated():
    rpm = velocity_to_rpm(1, 0, 0, 0, 1.5, 1.0, 1.5, 3000)
    assert max(map(abs, rpm)) == 3000
    assert rpm[:4] == [0, 3000, 0, 3000]


def test_motor_lags_then_settles():
    motor = Motor()
    first = motor.update(1500, 0.02)
    assert 0 < first <= 6000 * 0.02
    for _ in range(200):
        motor.update(1500, 0.02)
    assert motor.rpm == pytest.approx(1500, abs=1)


def test_deadband_and_saturation():
    assert Motor().update(50, 1.0) == 0
    motor = Motor()
    for _ in range(300):
        motor.update(9999, 0.02)
    assert motor.rpm == pytest.approx(3000, abs=1)
