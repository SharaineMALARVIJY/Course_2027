"""Contrôler le recul Nav2 avec le sonar arrière."""

from math import isfinite
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


MAX_BACKUP_SPEED = 0.10
BACKUP_COMMAND_TIMEOUT_S = 0.25


class SonarBackupGuard(Node):
    def __init__(self):
        super().__init__('sonar_backup_guard')
        self.clearance = self.declare_parameter('rear_clearance_m', 0.30).value
        self.timeout = self.declare_parameter('sonar_timeout_s', 0.25).value
        self.frame = self.declare_parameter('sonar_frame', 'sonar_link').value
        if not (isfinite(self.clearance) and self.clearance > 0
                and isfinite(self.timeout) and self.timeout > 0 and self.frame):
            raise ValueError('Les paramètres du sonar arrière sont invalides.')

        self.sonar = None
        self.backup = None
        self.output = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(Twist, 'cmd_vel_collision_checked', self.forward, 1)
        self.create_subscription(Twist, 'cmd_vel_backup', self.reverse, 1)
        self.create_subscription(Range, 'range', self.receive_range, qos_profile_sensor_data)
        self.create_timer(0.05, self.check_backup, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def forward(self, message):
        if self.backup is None:
            self.output.publish(message if message.linear.x >= 0.0 else Twist())

    def reverse(self, message):
        if isfinite(message.linear.x) and message.linear.x < 0.0:
            self.backup = (max(message.linear.x, -MAX_BACKUP_SPEED), monotonic())
            self.check_backup()
        else:
            self.backup = None
            self.output.publish(Twist())

    def receive_range(self, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        value = message.range
        self.sonar = None
        if (stamp_ns > 0 and message.header.frame_id == self.frame
                and message.radiation_type == Range.ULTRASOUND
                and isfinite(value) and self.clearance < value
                and 0 < message.min_range <= value <= message.max_range):
            self.sonar = (stamp_ns, monotonic())
        self.check_backup()

    def check_backup(self):
        if self.backup is None:
            return

        now = monotonic()
        speed, command_received = self.backup
        command = Twist()
        if now - command_received >= BACKUP_COMMAND_TIMEOUT_S:
            self.backup = None
        elif self.sonar is not None:
            stamp_ns, range_received = self.sonar
            age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if 0 <= age < self.timeout and now - range_received < self.timeout:
                command.linear.x = speed

        self.output.publish(command)


def main():
    rclpy.init()
    node = None
    try:
        node = SonarBackupGuard()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
