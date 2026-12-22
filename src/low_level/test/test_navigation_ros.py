"""Conversions ROS et régression odométrique à partir de trames synthétiques."""

import math
from pathlib import Path
import sys
import time
import unittest

import yaml

from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
from low_level.msg import Stm32Telemetry
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'low_level'))
from modules.profil import yaml_avec_parametre
from odom import NoeudOdom
from stm32_sensors import Stm32Sensors
from twist_to_ackermann import TwistToAckermann


class TestNavigationRos(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=['--ros-args', '-r', '__ns:=/test_low_level_navigation'])
        self.exec = SingleThreadedExecutor()
        self.noeuds = []
        self.sonde = self.ajouter(rclpy.create_node('sonde'))

    def tearDown(self):
        self.exec.shutdown()
        for noeud in self.noeuds:
            noeud.destroy_node()
        rclpy.shutdown()

    def ajouter(self, noeud):
        self.noeuds.append(noeud)
        self.exec.add_node(noeud)
        return noeud

    def attendre(self, condition, delai=3):
        fin = time.monotonic() + delai
        while not condition() and time.monotonic() < fin:
            self.exec.spin_once(timeout_sec=0.025)
        return condition()

    def test_twist(self):
        self.ajouter(TwistToAckermann())
        recus = []
        self.sonde.create_subscription(AckermannDrive, 'cmd_ackermann', recus.append, 10)
        entree = self.sonde.create_publisher(Twist, 'cmd_vel', 10)
        self.assertTrue(self.attendre(lambda: entree.get_subscription_count() == 1
                                     and self.sonde.count_publishers('cmd_ackermann') == 1))
        for vitesse, rotation in ((0.4, 0.), (0.4, 0.2), (0.4, -0.2), (-0.4, 0.2), (0., 0.5)):
            with self.subTest(vitesse=vitesse, rotation=rotation):
                twist = Twist()
                twist.linear.x, twist.angular.z = vitesse, rotation
                recus.clear()
                entree.publish(twist)
                self.assertTrue(self.attendre(lambda: bool(recus)))
                angle = math.atan(0.257 * rotation / vitesse) if vitesse else 0.
                self.assertAlmostEqual(recus[-1].speed, vitesse)
                self.assertAlmostEqual(recus[-1].steering_angle, angle)

    def test_range_et_imu(self):
        # Simuler les paramètres transmis par le launch via les arguments ROS du contexte.
        rclpy_args = ['--ros-args', '-r', '__ns:=/test_low_level_navigation',
                      '-p', 'publier_range:=true', '-p', 'publier_imu:=true']
        noeud = self.ajouter(Stm32Sensors(cli_args=rclpy_args))
        ranges, imus = [], []
        self.sonde.create_subscription(Range, 'range', ranges.append, qos_profile_sensor_data)
        self.sonde.create_subscription(Imu, 'imu', imus.append, qos_profile_sensor_data)
        entree = self.sonde.create_publisher(Stm32Telemetry, 'stm32', 10)
        self.assertTrue(self.attendre(lambda: entree.get_subscription_count() == 1
                                     and noeud.sonar.get_subscription_count() == 1
                                     and noeud.imu.get_subscription_count() == 1))
        mesure = Stm32Telemetry()
        mesure.header.frame_id = 'base_link'
        mesure.header.stamp.sec = 123
        mesure.range_valid = True
        mesure.range_m = 0.54
        mesure.imu_valid = True
        mesure.orientation.w = 1.
        entree.publish(mesure)
        self.assertTrue(self.attendre(lambda: bool(ranges and imus)))
        distance, imu = ranges[0], imus[0]
        self.assertEqual(distance.header.stamp, mesure.header.stamp)
        self.assertEqual(distance.header.frame_id, 'sonar_link')
        self.assertEqual(distance.radiation_type, Range.ULTRASOUND)
        self.assertAlmostEqual(distance.range, 0.54)
        self.assertAlmostEqual(distance.min_range, 0.03)
        self.assertEqual(distance.max_range, 6.)
        self.assertEqual(distance.variance, 0.)
        self.assertAlmostEqual(distance.field_of_view, math.radians(72.))
        self.assertEqual(imu.header, mesure.header)
        self.assertEqual(imu.orientation.w, 1.)
        self.assertEqual(imu.angular_velocity_covariance[0], -1.)
        self.assertEqual(imu.linear_acceleration_covariance[0], -1.)
        for validite, valeur in ((False, 0.54), (True, 7.), (True, math.nan)):
            mesure.range_valid, mesure.range_m = validite, valeur
            mesure.imu_valid = False
            entree.publish(mesure)
        self.assertFalse(self.attendre(lambda: len(ranges) > 1 or len(imus) > 1, 0.2))

    def test_calibration_preserve_la_configuration_locale(self):
        chemin = Path(__file__).resolve().parents[1] / 'config' / 'sorbonne1.yaml'
        texte = chemin.read_text()
        avant = yaml.safe_load(texte)
        apres = yaml.safe_load(yaml_avec_parametre(texte, 'direction_offset_avant_deg', -3.2))
        self.assertEqual({cle: bloc for cle, bloc in apres.items() if cle != 'bridge_stm32'},
                         {cle: bloc for cle, bloc in avant.items() if cle != 'bridge_stm32'})

    def test_imu_desactive_par_defaut(self):
        noeud = self.ajouter(Stm32Sensors())
        self.assertIsNone(noeud.imu)

    def test_odom_ignore_le_signe_non_confirme(self):
        odom = self.ajouter(NoeudOdom())
        recus = []
        self.sonde.create_subscription(Odometry, 'odom', recus.append, 10)
        entree = self.sonde.create_publisher(Stm32Telemetry, 'stm32', 10)
        self.assertTrue(self.attendre(lambda: entree.get_subscription_count() == 1
                                     and odom.publisher_odom.get_subscription_count() == 1))
        mesure = Stm32Telemetry()
        mesure.orientation.w = 1.0
        mesure.speed_m_s = -0.5
        mesure.speed_sign_confirmed = False
        mesure.imu_valid = True
        mesure.header.stamp.sec = 1
        entree.publish(mesure)
        self.assertTrue(self.attendre(lambda: len(recus) == 1))
        mesure.header.stamp.nanosec = 200_000_000
        entree.publish(mesure)
        self.assertTrue(self.attendre(lambda: len(recus) == 2))
        self.assertEqual(recus[-1].twist.twist.linear.x, -0.5)
        self.assertAlmostEqual(recus[-1].pose.pose.position.x, -0.1)
