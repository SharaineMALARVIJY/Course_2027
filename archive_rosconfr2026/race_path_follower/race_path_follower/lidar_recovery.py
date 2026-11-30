import math
import time as t

import rclpy
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDrive
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from nav2_simple_commander.robot_navigator import BasicNavigator


class LidarRecovery:
    """
    Recovery LiDAR simple pour voiture Ackermann.

    Important : ici l'avant réel de la voiture est à 180 deg dans le scan brut.
    RViz peut afficher correctement grâce aux TF, mais ce code lit directement /scan.

    Topics:
      - scan: /scan
      - cmd recovery: /cmd_ackermann_recovery
      - enable recovery: /recovery_enable
      - activité Nav2: /cmd_vel_nav
    """

    def __init__(self, navigator: BasicNavigator):
        self.node = navigator
        self.logger = navigator.get_logger()

        self.node.declare_parameter("recovery_scan_topic", "/scan")
        self.node.declare_parameter("recovery_cmd_topic", "/cmd_ackermann_recovery")
        self.node.declare_parameter("recovery_enable_topic", "/recovery_enable")

        self.node.declare_parameter("recovery_duration", 1.5)
        self.node.declare_parameter("recovery_rate", 10.0)
        self.node.declare_parameter("recovery_forward_speed", 1.2)
        self.node.declare_parameter("recovery_reverse_speed", -1.2)
        self.node.declare_parameter("recovery_forward_clear_distance", 0.40)
        self.node.declare_parameter("recovery_min_valid_range", 0.08)
        self.node.declare_parameter("recovery_max_valid_range", 6.0)

        self.node.declare_parameter("recovery_max_steering_angle", 0.15)
        self.node.declare_parameter("recovery_steering_gain", 0.4)
        self.node.declare_parameter("recovery_invert_steering", False)

        # Chez toi, le test debug montre que l'avant réel correspond à 180 deg.
        self.node.declare_parameter("recovery_front_angle_deg", 180.0)
        self.node.declare_parameter("recovery_front_half_angle_deg", 10.0)
        self.node.declare_parameter("recovery_side_angle_deg", 90.0)

        self.node.declare_parameter("nav_cmd_topic", "/cmd_vel_nav")
        self.node.declare_parameter("nav_cmd_timeout", 0.30)
        self.node.declare_parameter("nav_cmd_min_linear", 0.01)
        self.node.declare_parameter("nav_cmd_min_angular", 0.01)

        self.scan_topic = str(self.node.get_parameter("recovery_scan_topic").value)
        self.cmd_topic = str(self.node.get_parameter("recovery_cmd_topic").value)
        self.enable_topic = str(self.node.get_parameter("recovery_enable_topic").value)

        self.duration = float(self.node.get_parameter("recovery_duration").value)
        self.rate = float(self.node.get_parameter("recovery_rate").value)
        self.forward_speed = float(self.node.get_parameter("recovery_forward_speed").value)
        self.reverse_speed = float(self.node.get_parameter("recovery_reverse_speed").value)
        self.forward_clear_distance = float(
            self.node.get_parameter("recovery_forward_clear_distance").value
        )
        self.min_valid_range = float(self.node.get_parameter("recovery_min_valid_range").value)
        self.max_valid_range = float(self.node.get_parameter("recovery_max_valid_range").value)

        self.max_steering = float(
            self.node.get_parameter("recovery_max_steering_angle").value
        )
        self.steering_gain = float(self.node.get_parameter("recovery_steering_gain").value)
        self.invert_steering = bool(self.node.get_parameter("recovery_invert_steering").value)

        self.front_angle = math.radians(
            float(self.node.get_parameter("recovery_front_angle_deg").value)
        )
        self.front_half_angle = math.radians(
            float(self.node.get_parameter("recovery_front_half_angle_deg").value)
        )
        self.side_angle = math.radians(
            float(self.node.get_parameter("recovery_side_angle_deg").value)
        )

        self.nav_cmd_topic = str(self.node.get_parameter("nav_cmd_topic").value)
        self.nav_cmd_timeout = float(self.node.get_parameter("nav_cmd_timeout").value)
        self.nav_cmd_min_linear = float(self.node.get_parameter("nav_cmd_min_linear").value)
        self.nav_cmd_min_angular = float(self.node.get_parameter("nav_cmd_min_angular").value)
        self.last_nav_cmd_time = None

        self.scan_points = None

        self.cmd_pub = self.node.create_publisher(AckermannDrive, self.cmd_topic, 10)
        self.enable_pub = self.node.create_publisher(Bool, self.enable_topic, 10)

        self.scan_sub = self.node.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10,
        )

        self.nav_cmd_sub = self.node.create_subscription(
            Twist,
            self.nav_cmd_topic,
            self.nav_cmd_callback,
            10,
        )

        self.logger.info(
            f"Lidar recovery ready: scan={self.scan_topic}, "
            f"cmd={self.cmd_topic}, enable={self.enable_topic}, "
            f"front_angle={math.degrees(self.front_angle):.1f}deg, "
            f"front=±{math.degrees(self.front_half_angle):.1f}deg, "
            f"sides=±{math.degrees(self.side_angle):.1f}deg"
        )

    def reset_nav_cmd_watch(self) -> None:
        self.last_nav_cmd_time = None

    def nav_cmd_callback(self, msg: Twist) -> None:
        moving_cmd = (
            abs(float(msg.linear.x)) > self.nav_cmd_min_linear
            or abs(float(msg.angular.z)) > self.nav_cmd_min_angular
        )
        if moving_cmd:
            self.last_nav_cmd_time = t.monotonic()

    def nav2_has_fresh_cmd(self) -> bool:
        if self.last_nav_cmd_time is None:
            return False
        return (t.monotonic() - self.last_nav_cmd_time) <= self.nav_cmd_timeout

    def normalize_angle(self, angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def angle_diff(self, a: float, b: float) -> float:
        return self.normalize_angle(a - b)

    def clean_range(self, r: float) -> float:
        if math.isnan(r) or math.isinf(r):
            return self.max_valid_range

        r = float(r)

        # Important : ton LiDAR annonce range_min ~= 0.15.
        # Les valeurs 0.02 sont donc rejetées.
        if r < self.min_valid_range:
            return self.max_valid_range

        return min(r, self.max_valid_range)

    def scan_callback(self, msg: LaserScan) -> None:
        points = []

        for i, raw_r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            distance = self.clean_range(raw_r)
            points.append((self.normalize_angle(angle), distance))

        self.scan_points = points if points else None

    def publish_enable(self, enabled: bool) -> None:
        msg = Bool()
        msg.data = bool(enabled)
        self.enable_pub.publish(msg)

    def publish_cmd(self, speed: float, steering: float) -> None:
        msg = AckermannDrive()
        msg.speed = float(speed)
        msg.steering_angle = float(steering)
        self.cmd_pub.publish(msg)

    def stop(self) -> None:
        self.publish_cmd(0.0, 0.0)
        self.publish_enable(False)

    def zone_mean(self, values):
        valid = [v for v in values if v < self.max_valid_range]
        if not valid:
            return self.max_valid_range
        return sum(valid) / len(valid)

    def zone_min(self, values):
        valid = [v for v in values if v < self.max_valid_range]
        if not valid:
            return self.max_valid_range
        return min(valid)

    def extract_zones(self):
        left = []
        front = []
        right = []

        for angle, distance in self.scan_points:
            # rel = angle par rapport à l'avant réel de la voiture.
            # Ici l'avant réel vaut recovery_front_angle_deg, donc 180 deg.
            rel = self.angle_diff(angle, self.front_angle)

            if abs(rel) <= self.front_half_angle:
                front.append(distance)
            elif self.front_half_angle < rel <= self.side_angle:
                left.append(distance)
            elif -self.side_angle <= rel < -self.front_half_angle:
                right.append(distance)

        return left, front, right

    def compute_cmd(self):
        if self.scan_points is None or len(self.scan_points) < 9:
            return 0.0, 0.0, self.max_valid_range, "NO_SCAN"

        left, front, right = self.extract_zones()

        left_m = self.zone_mean(left)
        right_m = self.zone_mean(right)
        front_min = self.zone_min(front)

        # Si right_m > left_m, la droite est plus libre => steering négatif.
        steering = -self.steering_gain * (right_m - left_m) / max(0.20, front_min)
        steering = max(-1.0, min(1.0, steering)) * self.max_steering

        if self.invert_steering:
            steering = -steering

        if front_min >= self.forward_clear_distance:
            return self.forward_speed, steering, front_min, "FORWARD"

        # Devant bloqué : on recule.
        # En marche arrière, on inverse le braquage.
        return self.reverse_speed, -steering, front_min, "REVERSE"

    def run(self, stop_on_nav_cmd: bool = True) -> str:
        self.logger.warn("Recovery: lidar forward-or-reverse")
        self.publish_enable(True)

        start_wait = t.monotonic()
        while self.scan_points is None and (t.monotonic() - start_wait) < 1.0:
            rclpy.spin_once(self.node, timeout_sec=0.05)

        if self.scan_points is None:
            self.logger.error("Recovery impossible: aucun LaserScan reçu")
            self.stop()
            return "NO_SCAN"

        dt = 1.0 / max(1.0, self.rate)
        start = t.monotonic()

        while (t.monotonic() - start) < self.duration:
            rclpy.spin_once(self.node, timeout_sec=0.0)

            if stop_on_nav_cmd and self.nav2_has_fresh_cmd():
                self.logger.info("Recovery arrêtée: /cmd_vel_nav actif")
                self.stop()
                return "NAV_CMD_ACTIVE"

            speed, steering, front_min, mode = self.compute_cmd()
            self.publish_cmd(speed, steering)

            left, front, right = self.extract_zones()
            self.logger.info(
                f"RECOVERY {mode} front={front_min:.2f} "
                f"speed={speed:.2f} steering={steering:.2f} "
                f"n_left={len(left)} n_front={len(front)} n_right={len(right)}",
                throttle_duration_sec=0.5,
            )

            t.sleep(dt)

        self.stop()
        return "TIMEOUT"
