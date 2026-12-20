#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class DebugLidarFront(Node):
    def __init__(self):
        super().__init__("debug_lidar_front")

        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("front_angle_deg", 0.0)
        self.declare_parameter("front_half_angle_deg", 10.0)
        self.declare_parameter("print_every", 5)

        self.scan_topic = self.get_parameter("scan_topic").value
        self.front_angle = math.radians(float(self.get_parameter("front_angle_deg").value))
        self.front_half_angle = math.radians(float(self.get_parameter("front_half_angle_deg").value))
        self.print_every = int(self.get_parameter("print_every").value)

        self.count = 0

        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10,
        )

        self.get_logger().info(
            f"Debug LiDAR front lancé sur {self.scan_topic}, "
            f"front_angle={math.degrees(self.front_angle):.1f} deg, "
            f"zone=±{math.degrees(self.front_half_angle):.1f} deg"
        )

    def angle_diff(self, a, b):
        return (a - b + math.pi) % (2.0 * math.pi) - math.pi

    def valid_range(self, r, msg):
        if math.isnan(r) or math.isinf(r):
            return False
        return msg.range_min <= r <= msg.range_max

    def scan_callback(self, msg: LaserScan):
        self.count += 1
        if self.count % self.print_every != 0:
            return

        front_values = []
        samples = []

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            rel = self.angle_diff(angle, self.front_angle)

            if abs(rel) <= self.front_half_angle:
                if self.valid_range(r, msg):
                    front_values.append(float(r))

                # Quelques points pour debug autour de l'avant
                if abs(math.degrees(rel)) in range(0, 11):
                    samples.append((i, math.degrees(angle), float(r)))

        if front_values:
            front_min = min(front_values)
            front_mean = sum(front_values) / len(front_values)
        else:
            front_min = None
            front_mean = None

        self.get_logger().info("------ FRONT DEBUG ------")
        self.get_logger().info(
            f"angle_min={math.degrees(msg.angle_min):.1f} deg, "
            f"angle_max={math.degrees(msg.angle_max):.1f} deg, "
            f"range_min={msg.range_min:.2f}, range_max={msg.range_max:.2f}"
        )
        self.get_logger().info(
            f"front_angle={math.degrees(self.front_angle):.1f} deg, "
            f"front_half={math.degrees(self.front_half_angle):.1f} deg, "
            f"nb_front_points={len(front_values)}"
        )

        if front_min is None:
            self.get_logger().warn("Aucune mesure valide dans la zone avant")
        else:
            self.get_logger().info(
                f"FRONT min={front_min:.3f} m, mean={front_mean:.3f} m"
            )

        # Affiche 9 points autour de l'index correspondant à l'avant
        front_index = round((self.front_angle - msg.angle_min) / msg.angle_increment)
        self.get_logger().info(f"front_index théorique = {front_index}")

        for offset in [-20, -10, -5, 0, 5, 10, 20]:
            i = front_index + offset
            if 0 <= i < len(msg.ranges):
                angle = msg.angle_min + i * msg.angle_increment
                r = msg.ranges[i]
                self.get_logger().info(
                    f"i={i:3d}, angle={math.degrees(angle):7.2f} deg, "
                    f"rel={math.degrees(self.angle_diff(angle, self.front_angle)):7.2f} deg, "
                    f"range={r:.3f}"
                )


def main():
    rclpy.init()
    node = DebugLidarFront()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
