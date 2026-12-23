"""Attendre la transformation du robot sur la carte avant de démarrer Nav2."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_localization')
    try:
        global_frame = node.declare_parameter('global_frame', 'map').value
        robot_base_frame = node.declare_parameter('robot_base_frame', 'base_link').value
        buffer = Buffer(node=node)
        listener = TransformListener(buffer, node)
        try:
            node.get_logger().info(
                f'En attente de la transformation {global_frame} → {robot_base_frame}. '
                'Avec AMCL, utiliser 2D Pose Estimate dans RViz.'
            )
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.25)
                if buffer.can_transform(global_frame, robot_base_frame, Time()):
                    node.get_logger().info('Localisation disponible. Démarrage de Nav2.')
                    return 0
        finally:
            listener.unregister()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 1
