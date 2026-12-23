#!/usr/bin/env python3
"""Convertir les consignes Twist de Nav2 en consignes Ackermann."""

import math

from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from modules.low_level_configuration import empattement


class TwistToAckermann(Node):
    def __init__(self):
        super().__init__('twist_to_ackermann')
        valeur = self.declare_parameter('empattement_m', 0.257).value
        self.empattement = empattement({'empattement_m': valeur})
        self.sortie = self.create_publisher(AckermannDrive, 'cmd_ackermann', 1)
        self.create_subscription(Twist, 'cmd_vel', self.convertir, 1)

    def convertir(self, twist):
        vitesse, rotation = twist.linear.x, twist.angular.z
        commande = AckermannDrive()
        if math.isfinite(vitesse) and math.isfinite(rotation) and vitesse != 0.0:
            commande.speed = vitesse
            commande.steering_angle = math.atan(self.empattement * rotation / vitesse)
        self.sortie.publish(commande)


def main():
    rclpy.init()
    noeud = None
    try:
        noeud = TwistToAckermann()
        rclpy.spin(noeud)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if noeud is not None:
            noeud.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
