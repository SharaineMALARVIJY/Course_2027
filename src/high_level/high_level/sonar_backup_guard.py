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


MAX_REVERSE_SPEED = 0.10
REVERSE_COMMAND_TIMEOUT_S = 0.25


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
        self.pending_reverse = None
        self.recovery_active = False
        self.output = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(Twist, 'cmd_vel_collision_checked', self.navigation, 1)
        self.create_subscription(Twist, 'cmd_vel_backup', self.recovery, 1)
        self.create_subscription(Range, 'range', self.receive_range, qos_profile_sensor_data)
        self.create_timer(0.05, self.check_reverse, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def navigation(self, message):
        if self.recovery_active:
            return

        speed = message.linear.x
        rotation = message.angular.z
        if isfinite(speed) and speed < 0.0 and isfinite(rotation):
            self.request_reverse(speed, rotation)
        else:
            self.pending_reverse = None
            self.output.publish(message if isfinite(speed) and speed >= 0.0 else Twist())

    def recovery(self, message):
        speed = message.linear.x
        self.recovery_active = isfinite(speed) and speed < 0.0
        if self.recovery_active:
            self.request_reverse(speed, 0.0)
        else:
            self.pending_reverse = None
            self.output.publish(Twist())

    def request_reverse(self, speed, rotation):
        command = Twist()
        command.linear.x = max(speed, -MAX_REVERSE_SPEED)
        # Préserver le rayon de braquage si la vitesse est plafonnée.
        command.angular.z = rotation * (command.linear.x / speed)
        self.pending_reverse = (command, monotonic())
        self.check_reverse()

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
        self.check_reverse()

    def check_reverse(self):
        if self.pending_reverse is None:
            return

        now = monotonic()
        requested, command_received = self.pending_reverse
        command = Twist()
        if now - command_received >= REVERSE_COMMAND_TIMEOUT_S:
            self.pending_reverse = None
            self.recovery_active = False
        elif self.sonar is not None:
            stamp_ns, range_received = self.sonar
            age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if 0 <= age < self.timeout and now - range_received < self.timeout:
                command = requested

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
