#!/usr/bin/env python3
"""Adapter la télémétrie STM32 aux messages ROS de capteurs."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from low_level.msg import Stm32Telemetry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
import yaml


class Stm32Sensors(Node):
    def __init__(self, *, cli_args=None):
        super().__init__('stm32_sensors', cli_args=cli_args)
        self.sonar = self.imu = None
        if self.declare_parameter('publier_range', False).value:
            fichier = Path(get_package_share_directory('low_level')) / 'config' / 'covariances_capteurs.yaml'
            capteur = yaml.safe_load(fichier.read_text())['fiches_constructeurs']['devantech_srf10']
            self.plage = capteur['plage_m']
            self.variance = capteur['variance_distance'] or 0.0
            self.ouverture = math.radians(capteur['ouverture_nominale_deg'])
            self.repere_sonar = self.declare_parameter('sonar_frame_id', 'sonar_link').value
            self.sonar = self.create_publisher(Range, 'range', qos_profile_sensor_data)
        if self.declare_parameter('publier_imu', False).value:
            self.imu = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.create_subscription(Stm32Telemetry, 'stm32', self.convertir, qos_profile_sensor_data)

    def convertir(self, mesure):
        if self.sonar and mesure.range_valid and self.plage[0] <= mesure.range_m <= self.plage[1]:
            distance = Range()
            distance.header.stamp = mesure.header.stamp
            distance.header.frame_id = self.repere_sonar
            distance.radiation_type = Range.ULTRASOUND
            distance.field_of_view = self.ouverture
            distance.min_range, distance.max_range = self.plage
            distance.range = mesure.range_m
            distance.variance = self.variance
            self.sonar.publish(distance)

        if self.imu and mesure.imu_valid:
            imu = Imu()
            imu.header = mesure.header
            imu.orientation = mesure.orientation
            # Le STM32 ne fournit pas les vecteurs gyro et accélération complets.
            imu.angular_velocity_covariance[0] = -1.0
            imu.linear_acceleration_covariance[0] = -1.0
            self.imu.publish(imu)


def main():
    rclpy.init()
    noeud = None
    try:
        noeud = Stm32Sensors()
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None:
            noeud.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
