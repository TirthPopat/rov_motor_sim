"""Hardware-independent motor "firmware": thruster mixing and motor response.

Frame (REP-103): x forward, y left, z up. No ROS imports, so it is unit-testable.
"""
import math

THRUSTERS = ('front_left', 'front_right', 'rear_left', 'rear_right',
             'vertical_left', 'vertical_right')


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _desaturate(values):
    """Scale a group together so the direction of motion is preserved."""
    peak = max(1.0, *(abs(v) for v in values))
    return [v / peak for v in values]


def mix(surge, sway, heave, roll, yaw):
    """Map normalised body commands [-1, 1] to six thruster efforts [-1, 1].

    Four horizontal thrusters in a 45 degree vectored layout, two vertical.
    """
    horizontal = _desaturate([
        surge - sway - yaw,   # front_left
        surge + sway + yaw,   # front_right
        surge + sway - yaw,   # rear_left
        surge - sway + yaw,   # rear_right
    ])
    vertical = _desaturate([heave + roll, heave - roll])
    return horizontal + vertical


def velocity_to_rpm(vx, vy, vz, wx, wz, max_linear, max_angular, max_rpm):
    """Convert a velocity command to target RPM (linear open-loop mapping)."""
    efforts = mix(
        _clamp(vx / max_linear, 1.0),
        _clamp(vy / max_linear, 1.0),
        _clamp(vz / max_linear, 1.0),
        _clamp(wx / max_angular, 1.0),
        _clamp(wz / max_angular, 1.0),
    )
    return [e * max_rpm for e in efforts]


class Motor:
    """First-order lag with slew-rate limit, deadband and saturation."""

    def __init__(self, max_rpm=3000.0, time_constant=0.25,
                 max_accel=6000.0, deadband_rpm=100.0):
        if min(max_rpm, time_constant, max_accel) <= 0 or deadband_rpm < 0:
            raise ValueError('invalid motor parameters')
        self.max_rpm = max_rpm
        self.time_constant = time_constant
        self.max_accel = max_accel          # RPM per second
        self.deadband_rpm = deadband_rpm
        self.rpm = 0.0

    def update(self, target, dt):
        target = _clamp(target, self.max_rpm)
        if abs(target) < self.deadband_rpm:
            target = 0.0
        alpha = 1.0 - math.exp(-max(dt, 0.0) / self.time_constant)
        step = (target - self.rpm) * alpha
        self.rpm += _clamp(step, self.max_accel * max(dt, 0.0))
        if target == 0.0 and abs(self.rpm) < 1.0:
            self.rpm = 0.0
        return self.rpm
