"""Estimer la distance longitudinale devant une caméra RGB-D."""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_sensor_msgs import transform_points


def camera_points(cloud, tf_buffer):
    """Exprimer les points XYZ valides dans camera_link, axe X vers l'avant."""
    points = point_cloud2.read_points_numpy(cloud, field_names=['x', 'y', 'z'])
    points = points[::8]
    points = points[np.isfinite(points).all(axis=1)]

    if cloud.header.frame_id != 'camera_link' and len(points):
        transform = tf_buffer.lookup_transform(
            'camera_link', cloud.header.frame_id, Time.from_msg(cloud.header.stamp)
        )
        points = transform_points(points, transform.transform)
    return points


class PointCloudTest(Node):
    """Afficher une estimation à 1 Hz à partir des nuages Webots ou RealSense."""

    def __init__(self):
        """Écouter le topic choisi et les transformations du pilote."""
        super().__init__('pointcloud_test')
        topic = self.declare_parameter(
            'cloud_topic', '/yellow_car/camera/colored_points'
        ).value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.subscription = self.create_subscription(
            PointCloud2, topic, self.callback, qos_profile_sensor_data
        )
        self.last_print = 0.0
        self.get_logger().info(f'Listening to: {topic}')

    def callback(self, msg):
        """Estimer la distance frontale avec le dixième percentile des mesures."""
        now = time.monotonic()
        if now - self.last_print < 1.0:
            return
        self.last_print = now

        try:
            points = camera_points(msg, self.tf_buffer)
        except TransformException as error:
            self.get_logger().warning(f'TF: {error}')
            return

        if not len(points):
            self.get_logger().info('No valid points')
            return

        x, y, z = points.T
        mask = (
            (x > 0.2) & (x < 4.0)
            & (np.abs(y) < 0.25)
            & (z > -0.03) & (z < 0.30)
        )
        distances = x[mask]
        if not len(distances):
            self.get_logger().info('No obstacle detected')
            return

        distance = np.percentile(distances, 10)
        self.get_logger().info(f'Distance: {distance:.2f} m | Points: {len(distances)}')


def main():
    """Lancer le diagnostic de distance."""
    rclpy.init()
    node = PointCloudTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
