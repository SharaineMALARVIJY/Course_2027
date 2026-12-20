#!/usr/bin/env python3
"""Intégrer la vitesse de la fourche dans le repère odom avec le cap IMU."""

import math

from geometry_msgs.msg import TransformStamped
from low_level.msg import Stm32Telemetry
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class NoeudOdom(Node):
    def __init__(self):
        super().__init__('odom_node')

        self.x = 0.0
        self.y = 0.0
        self.dernier_stamp_ns = None
        self.derniere_vitesse = 0.0
        self.dernier_yaw = 0.0
        self.create_subscription(Stm32Telemetry, 'stm32', self._stm32_callback, 10)

        self.publisher_odom = self.create_publisher(Odometry, 'odom', 10)
        self.odom_frame = 'odom'
        self.base_frame = 'base_footprint'
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info('Nœud Odométrie')

    def _stm32_callback(self, msg):
        if not msg.imu_valid:
            # La prochaine mesure valide établira une nouvelle référence temporelle.
            self.dernier_stamp_ns = None
            return

        # Garder l'horodatage entier pour calculer le pas sans créer d'objets ROS Time.
        ros_stamp = msg.header.stamp
        stamp_ns = ros_stamp.sec * 1_000_000_000 + ros_stamp.nanosec
        vitesse = msg.speed_m_s
        yaw_rate = msg.yaw_rate_rad_s
        # Le quaternion donne le cap plan. Le gyro Z donne la vitesse angulaire.
        q = msg.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        if self.dernier_stamp_ns is not None:
            dt = (stamp_ns - self.dernier_stamp_ns) / 1e9
            if 0.0 < dt <= 0.5:
                vitesse_moyenne = (self.derniere_vitesse + vitesse) / 2.0
                # Moyenne angulaire sur l’arc court, y compris au passage de ±pi.
                diff_yaw = yaw - self.dernier_yaw
                yaw_moyen = self.dernier_yaw + math.atan2(math.sin(diff_yaw), math.cos(diff_yaw)) / 2.0
                self.x += vitesse_moyenne * math.cos(yaw_moyen) * dt
                self.y += vitesse_moyenne * math.sin(yaw_moyen) * dt

        # Mettre à jour la référence même lorsque le pas a été ignoré.
        self.dernier_stamp_ns = stamp_ns
        self.derniere_vitesse = vitesse
        self.dernier_yaw = yaw

        # Partager la même orientation et le même horodatage entre /odom et /tf.
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        msg_odom = Odometry()
        msg_odom.header.stamp = ros_stamp
        msg_odom.header.frame_id = self.odom_frame
        msg_odom.child_frame_id = self.base_frame

        msg_odom.pose.pose.position.x = self.x
        msg_odom.pose.pose.position.y = self.y
        msg_odom.pose.pose.position.z = 0.0

        msg_odom.pose.pose.orientation.x = 0.0
        msg_odom.pose.pose.orientation.y = 0.0
        msg_odom.pose.pose.orientation.z = qz
        msg_odom.pose.pose.orientation.w = qw

        msg_odom.twist.twist.linear.x = vitesse
        msg_odom.twist.twist.linear.y = 0.0
        msg_odom.twist.twist.angular.z = yaw_rate

        self.publisher_odom.publish(msg_odom)

        tf = TransformStamped()
        tf.header.stamp = ros_stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame

        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0

        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    noeud = NoeudOdom()
    try:
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
