"""ROS 2 bridge: cmd_vel in, simulated motor RPM telemetry out."""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray

from .motor_model import THRUSTERS, Motor, velocity_to_rpm


class MotorSimNode(Node):

    def __init__(self):
        super().__init__('motor_sim')
        defaults = {
            'max_linear_velocity': 1.0,    # m/s
            'max_angular_velocity': 1.5,   # rad/s
            'max_rpm': 3000.0,
            'time_constant': 0.25,         # s
            'max_accel': 6000.0,           # RPM/s
            'deadband_rpm': 100.0,
            'update_rate': 50.0,           # Hz
            'command_timeout': 0.5,        # s
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {n: self.get_parameter(n).value for n in defaults}
        for name, value in self.p.items():
            if name != 'deadband_rpm' and value <= 0:
                raise ValueError(f'{name} must be positive')

        self.motors = [
            Motor(self.p['max_rpm'], self.p['time_constant'],
                  self.p['max_accel'], self.p['deadband_rpm'])
            for _ in THRUSTERS
        ]
        self.targets = [0.0] * len(THRUSTERS)
        self.last_cmd = None
        self.last_update = time.monotonic()

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.target_pub = self.create_publisher(
            Float64MultiArray, 'motor/target_rpm', 10)
        self.rpm_pub = self.create_publisher(Float64MultiArray, 'motor/rpm', 10)
        self.state_pub = self.create_publisher(JointState, 'motor/state', 10)
        self.failsafe_pub = self.create_publisher(Bool, 'motor/failsafe', 10)
        self.create_timer(1.0 / self.p['update_rate'], self.update)

    def on_cmd_vel(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warning('Ignoring non-finite cmd_vel')
            return
        self.targets = velocity_to_rpm(
            *values, self.p['max_linear_velocity'],
            self.p['max_angular_velocity'], self.p['max_rpm'])
        self.last_cmd = time.monotonic()

    def update(self):
        now = time.monotonic()
        dt, self.last_update = now - self.last_update, now

        # Watchdog: stop the motors if commands stop arriving.
        failsafe = (self.last_cmd is None
                    or now - self.last_cmd > self.p['command_timeout'])
        targets = [0.0] * len(THRUSTERS) if failsafe else self.targets
        rpm = [m.update(t, dt) for m, t in zip(self.motors, targets)]

        self.target_pub.publish(Float64MultiArray(data=targets))
        self.rpm_pub.publish(Float64MultiArray(data=rpm))
        state = JointState(name=list(THRUSTERS),
                           velocity=[r * 2.0 * math.pi / 60.0 for r in rpm])
        state.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(state)
        self.failsafe_pub.publish(Bool(data=failsafe))


def main(args=None):
    rclpy.init(args=args)
    node = MotorSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
