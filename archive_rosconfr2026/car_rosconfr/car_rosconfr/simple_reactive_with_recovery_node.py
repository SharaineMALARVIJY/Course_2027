#!/usr/bin/env python3

import math
from statistics import mean, median

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDrive


class SimpleReactiveWithRecovery(Node):
    """
    Controller ROS 2 reactif simple avec recovery marche arriere.

    Version adaptee pour ton vrai LiDAR :
      - l'avant reel de la voiture est a 180 deg dans le scan brut ;
      - toutes les fenetres d'angle sont maintenant relatives a cet avant ;
      - les mesures invalides/trop proches sont ignorees correctement ;
      - min_lidar_range par defaut = 0.08 m pour ton LiDAR.

    Angles relatifs :
      - 0 deg  = avant reel de la voiture
      - + deg  = gauche relative
      - - deg  = droite relative
    """

    def __init__(self):
        super().__init__("simple_reactive_with_recovery_node")

        # Topics: valeurs par defaut pour la vraie voiture.
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("cmd_topic", "/cmd_ackermann_reactive")
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.cmd_topic = str(self.get_parameter("cmd_topic").value)

        # Calibration / sens du lidar.
        # Ton debug a montre que l'avant reel correspond a 180 deg dans /scan.
        self.declare_parameter("front_angle_deg", 180.0)
        self.declare_parameter("use_angle_windows", True)
        self.declare_parameter("invert_steering", False)
        self.declare_parameter("invert_error", True)

        self.front_angle = math.radians(float(self.get_parameter("front_angle_deg").value))
        self.use_angle_windows = bool(self.get_parameter("use_angle_windows").value)
        self.invert_steering = bool(self.get_parameter("invert_steering").value)
        self.invert_error = bool(self.get_parameter("invert_error").value)

        # Fenetres gauche/droite relatives a l'avant reel.
        self.declare_parameter("left_angle_min_deg", 40.0)
        self.declare_parameter("left_angle_max_deg", 70.0)
        self.declare_parameter("right_angle_min_deg", -70.0)
        self.declare_parameter("right_angle_max_deg", -40.0)

        self.left_angle_min = math.radians(float(self.get_parameter("left_angle_min_deg").value))
        self.left_angle_max = math.radians(float(self.get_parameter("left_angle_max_deg").value))
        self.right_angle_min = math.radians(float(self.get_parameter("right_angle_min_deg").value))
        self.right_angle_max = math.radians(float(self.get_parameter("right_angle_max_deg").value))

        # Fallback par indices si besoin.
        self.declare_parameter("left_index_min", 110)
        self.declare_parameter("left_index_max", 130)
        self.declare_parameter("right_index_min", 230)
        self.declare_parameter("right_index_max", 250)

        self.left_index_min = int(self.get_parameter("left_index_min").value)
        self.left_index_max = int(self.get_parameter("left_index_max").value)
        self.right_index_min = int(self.get_parameter("right_index_min").value)
        self.right_index_max = int(self.get_parameter("right_index_max").value)

        # Controle normal. Valeurs plus prudentes pour la vraie voiture.
        self.declare_parameter("speed", 1.5)
        self.declare_parameter("kp_steer", 0.6) #0.55)
        self.declare_parameter("max_steering_angle", 0.40)
        self.declare_parameter("feature", "mean")  # mean ou median
        self.declare_parameter("min_lidar_range", 0.08)
        self.declare_parameter("max_lidar_range", 6.0)

        self.speed = float(self.get_parameter("speed").value)
        self.kp_steer = float(self.get_parameter("kp_steer").value)
        self.max_steering_angle = float(self.get_parameter("max_steering_angle").value)
        self.feature = str(self.get_parameter("feature").value)
        self.min_lidar_range = float(self.get_parameter("min_lidar_range").value)
        self.max_lidar_range = float(self.get_parameter("max_lidar_range").value)

        # Pondération de vitesse par un cone avant relatif.
        self.declare_parameter("enable_front_speed_weight", True)
        self.declare_parameter("front_speed_angle_deg", 10.0)
        self.declare_parameter("front_slow_distance", 0.35)
        self.declare_parameter("front_full_speed_distance", 1.20)
        self.declare_parameter("min_speed_ratio", 0.30)
        self.declare_parameter("front_speed_feature", "median")  # min, mean ou median

        self.enable_front_speed_weight = bool(self.get_parameter("enable_front_speed_weight").value)
        self.front_speed_angle = math.radians(float(self.get_parameter("front_speed_angle_deg").value))
        self.front_slow_distance = float(self.get_parameter("front_slow_distance").value)
        self.front_full_speed_distance = float(self.get_parameter("front_full_speed_distance").value)
        self.min_speed_ratio = float(self.get_parameter("min_speed_ratio").value)
        self.front_speed_feature = str(self.get_parameter("front_speed_feature").value)

        # Filtrage leger: 1.0 = aucun filtrage.
        self.declare_parameter("alpha_steering", 0.85)
        self.alpha_steering = float(self.get_parameter("alpha_steering").value)
        self.last_steering = 0.0
        self.last_speed = 0.0

        # Recovery marche arriere.
        self.declare_parameter("enable_reverse", True)
        self.declare_parameter("emergency_distance", 0.35)
        self.declare_parameter("reverse_release_distance", 0.55)
        self.declare_parameter("reverse_speed", -0.20)
        self.declare_parameter("reverse_steps", 10)
        self.declare_parameter("min_reverse_steps", 8)
        self.declare_parameter("reverse_stop_steps", 3)
        self.declare_parameter("reverse_cooldown_steps", 8)
        self.declare_parameter("reverse_steering_mode", "auto")  # auto, last_opposite, straight
        self.declare_parameter("reverse_steering_gain", 0.8)
        self.declare_parameter("front_emergency_angle_deg", 12.0)

        self.enable_reverse = bool(self.get_parameter("enable_reverse").value)
        self.emergency_distance = float(self.get_parameter("emergency_distance").value)
        self.reverse_release_distance = float(self.get_parameter("reverse_release_distance").value)
        self.reverse_speed = float(self.get_parameter("reverse_speed").value)
        self.reverse_steps = int(self.get_parameter("reverse_steps").value)
        self.min_reverse_steps = int(self.get_parameter("min_reverse_steps").value)
        self.reverse_stop_steps = int(self.get_parameter("reverse_stop_steps").value)
        self.reverse_cooldown_steps = int(self.get_parameter("reverse_cooldown_steps").value)
        self.reverse_steering_mode = str(self.get_parameter("reverse_steering_mode").value)
        self.reverse_steering_gain = float(self.get_parameter("reverse_steering_gain").value)
        self.front_emergency_angle = math.radians(float(self.get_parameter("front_emergency_angle_deg").value))

        self.reverse_remaining = 0
        self.reverse_done_steps = 0
        self.reverse_steering = 0.0
        self.reverse_stop_remaining = 0
        self.reverse_cooldown_remaining = 0

        self.cmd_pub = self.create_publisher(AckermannDrive, self.cmd_topic, 10)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)

        self.get_logger().info("Simple reactive with recovery demarre")
        self.get_logger().info(
            f"scan_topic={self.scan_topic}, cmd_topic={self.cmd_topic}, "
            f"front_angle={math.degrees(self.front_angle):.1f} deg"
        )
        self.get_logger().info(
            "angles relatifs: 0=avant, +=gauche, -=droite | "
            f"speed={self.speed:.2f}, reverse_speed={self.reverse_speed:.2f}, "
            f"min_range={self.min_lidar_range:.2f}"
        )

    def crop(self, value, vmin, vmax):
        return max(vmin, min(vmax, value))

    def normalize_angle(self, angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def angle_diff(self, angle, reference):
        return self.normalize_angle(angle - reference)

    def angle_of_index(self, msg, i):
        return msg.angle_min + i * msg.angle_increment

    def relative_angle_of_index(self, msg, i):
        return self.angle_diff(self.angle_of_index(msg, i), self.front_angle)

    def valid_range(self, r):
        if math.isnan(r) or math.isinf(r):
            return False
        r = float(r)
        return self.min_lidar_range <= r <= self.max_lidar_range

    def clean_range(self, r):
        if not self.valid_range(r):
            return self.max_lidar_range
        return min(float(r), self.max_lidar_range)

    def feature_value(self, values, default=None):
        valid = [self.clean_range(v) for v in values if self.valid_range(v)]
        if not valid:
            return default
        if self.feature == "median":
            return float(median(valid))
        return float(mean(valid))

    def values_in_angle_window(self, msg, amin, amax):
        """Fenetre en angle relatif a l'avant reel."""
        lo = min(amin, amax)
        hi = max(amin, amax)
        out = []
        for i, r in enumerate(msg.ranges):
            rel = self.relative_angle_of_index(msg, i)
            if lo <= rel <= hi:
                out.append(r)
        return out

    def values_in_index_window(self, msg, imin, imax):
        n = len(msg.ranges)
        imin = max(0, min(n - 1, int(imin)))
        imax = max(0, min(n - 1, int(imax)))
        if imax < imin:
            imin, imax = imax, imin
        return list(msg.ranges[imin:imax + 1])

    def front_distances(self, msg):
        """Distance minimale devant + devant gauche/droite pour choisir le recul."""
        front = []
        front_left = []
        front_right = []

        for i, r in enumerate(msg.ranges):
            if not self.valid_range(r):
                continue

            rel = self.relative_angle_of_index(msg, i)
            if abs(rel) <= self.front_emergency_angle:
                cr = self.clean_range(r)
                front.append(cr)
                if rel >= 0.0:
                    front_left.append(cr)
                else:
                    front_right.append(cr)

        def safe_min(vals):
            return min(vals) if vals else self.max_lidar_range

        return {
            "front": safe_min(front),
            "front_left": safe_min(front_left),
            "front_right": safe_min(front_right),
            "n_front": len(front),
        }

    def front_speed_distance(self, msg):
        """Distance avant utilisee uniquement pour ponderer la vitesse."""
        values = []
        for i, r in enumerate(msg.ranges):
            if not self.valid_range(r):
                continue
            rel = self.relative_angle_of_index(msg, i)
            if abs(rel) <= self.front_speed_angle:
                values.append(self.clean_range(r))

        if not values:
            return self.max_lidar_range

        if self.front_speed_feature == "mean":
            return float(mean(values))
        if self.front_speed_feature == "median":
            return float(median(values))
        return float(min(values))

    def compute_weighted_speed(self, msg):
        if not self.enable_front_speed_weight:
            return self.speed, self.max_lidar_range, 1.0

        front_dist = self.front_speed_distance(msg)
        denom = max(0.001, self.front_full_speed_distance - self.front_slow_distance)
        ratio = (front_dist - self.front_slow_distance) / denom
        ratio = self.crop(ratio, self.min_speed_ratio, 1.0)
        return self.speed * ratio, front_dist, ratio

    def publish_raw_cmd(self, speed, steering):
        msg = AckermannDrive()
        msg.speed = float(speed)
        msg.steering_angle = float(steering)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.last_speed = 0.0
        self.last_steering = 0.0
        self.publish_raw_cmd(0.0, 0.0)

    def choose_reverse_steering(self, distances):
        if self.reverse_steering_mode == "straight":
            steering = 0.0
        elif self.reverse_steering_mode == "last_opposite":
            steering = -self.last_steering
        else:
            # Si l'avant droit est plus libre, on braque dans le sens oppose en marche arriere.
            direction = 1.0 if distances["front_right"] >= distances["front_left"] else -1.0
            steering = direction * self.reverse_steering_gain * self.max_steering_angle

        steering = self.crop(steering, -self.max_steering_angle, self.max_steering_angle)
        if self.invert_steering:
            steering = -steering
        return steering

    def reverse_step(self):
        self.last_speed = self.reverse_speed
        self.last_steering = self.reverse_steering
        self.publish_raw_cmd(self.reverse_speed, self.reverse_steering)

    def start_reverse(self, distances):
        self.reverse_remaining = self.reverse_steps
        self.reverse_done_steps = 0
        self.reverse_steering = self.choose_reverse_steering(distances)
        self.get_logger().warn(
            f"Obstacle avant {distances['front']:.2f} m -> reverse "
            f"steer={self.reverse_steering:.2f} "
            f"FL={distances['front_left']:.2f} FR={distances['front_right']:.2f} "
            f"n_front={distances['n_front']}"
        )
        self.reverse_step()

    def finish_reverse(self):
        self.reverse_remaining = 0
        self.reverse_done_steps = 0
        self.reverse_steering = 0.0
        self.reverse_stop_remaining = self.reverse_stop_steps
        self.reverse_cooldown_remaining = self.reverse_cooldown_steps
        self.stop()

    def normal_control(self, msg):
        if self.use_angle_windows:
            left_values = self.values_in_angle_window(msg, self.left_angle_min, self.left_angle_max)
            right_values = self.values_in_angle_window(msg, self.right_angle_min, self.right_angle_max)
        else:
            left_values = self.values_in_index_window(msg, self.left_index_min, self.left_index_max)
            right_values = self.values_in_index_window(msg, self.right_index_min, self.right_index_max)

        left_dist = self.feature_value(left_values, default=None)
        right_dist = self.feature_value(right_values, default=None)

        if left_dist is None or right_dist is None:
            steering = 0.8 * self.last_steering
            self.get_logger().warn(
                f"Fenetre lidar invalide -> steering amorti "
                f"nL={len(left_values)} nR={len(right_values)}"
            )
        else:
            error = right_dist - left_dist
            if self.invert_error:
                error = -error
            steering = self.kp_steer * error
            self.get_logger().info(
                f"L={left_dist:.2f} R={right_dist:.2f} "
                f"err={error:.2f} steer_raw={steering:.2f}"
            )

        steering = self.crop(steering, -self.max_steering_angle, self.max_steering_angle)
        if self.invert_steering:
            steering = -steering

        steering = (1.0 - self.alpha_steering) * self.last_steering + self.alpha_steering * steering
        steering = self.crop(steering, -self.max_steering_angle, self.max_steering_angle)

        speed_cmd, front_speed_dist, speed_ratio = self.compute_weighted_speed(msg)
        self.get_logger().info(
            f"front_speed={front_speed_dist:.2f} ratio={speed_ratio:.2f} "
            f"speed={speed_cmd:.2f} steer={steering:.2f}"
        )

        self.last_speed = speed_cmd
        self.last_steering = steering
        self.publish_raw_cmd(speed_cmd, steering)

    def scan_callback(self, msg):
        if len(msg.ranges) == 0:
            self.stop()
            return

        distances = self.front_distances(msg)
        min_front = distances["front"]

        if self.enable_reverse and self.reverse_stop_remaining > 0:
            self.reverse_stop_remaining -= 1
            self.stop()
            return

        if self.reverse_cooldown_remaining > 0:
            self.reverse_cooldown_remaining -= 1

        if self.enable_reverse and self.reverse_remaining > 0:
            self.reverse_remaining -= 1
            self.reverse_done_steps += 1

            reverse_can_stop = self.reverse_done_steps >= self.min_reverse_steps
            front_is_clear = min_front > self.reverse_release_distance

            if reverse_can_stop and front_is_clear:
                self.get_logger().warn(
                    f"Fin reverse: front={min_front:.2f} m apres {self.reverse_done_steps} steps"
                )
                self.finish_reverse()
                return

            self.reverse_step()
            return

        can_start_reverse = self.reverse_cooldown_remaining == 0
        if self.enable_reverse and can_start_reverse and min_front < self.emergency_distance:
            self.start_reverse(distances)
            return

        if self.enable_reverse and min_front < self.emergency_distance:
            self.stop()
            return

        self.normal_control(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleReactiveWithRecovery()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
