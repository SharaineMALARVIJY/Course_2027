"""Contrat du profil matériel."""

import math
from pathlib import Path
import sys
import unittest

import yaml

PAQUET = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PAQUET / 'low_level'))
from low_level_configuration import configuration_materiel, empattement, empattement_profil, option


class TestConfigurationRobot(unittest.TestCase):
    def test_sorbonne1(self):
        profil = yaml.safe_load((PAQUET / 'config' / 'sorbonne1.yaml').read_text())
        self.assertEqual(empattement_profil(profil), 0.257)
        self.assertTrue(option(profil['odom'], 'enabled', True))
        self.assertTrue(option(profil['lidar'], 'enabled'))
        self.assertFalse(option(profil['twist_to_ackermann'], 'enabled'))
        self.assertFalse(option(profil['sonar'], 'publish_range'))
        self.assertFalse(option(profil['imu'], 'publish_imu'))
        self.assertFalse(option(profil['camera_pi'], 'enabled'))
        self.assertFalse(option(profil['realsense'], 'enabled'))

    def test_defauts_et_valeurs_invalides(self):
        self.assertEqual(empattement_profil({}), 0.257)
        for valeur in (0, -1, math.nan, math.inf, '0.257', True):
            with self.subTest(valeur=valeur), self.assertRaises(ValueError):
                empattement({'empattement_m': valeur})
        with self.assertRaises(ValueError):
            option({'odom': 'false'}, 'odom')

    def test_ancien_profil_materiel(self):
        ancien = {
            'navigation': {'empattement_m': 0.27, 'cmd_vel_topic': '/ancien_cmd_vel'},
            'launch': {'odom': False, 'nav2': True, 'rviz2': True, 'imu': True,
                       'lidar': {'enabled': True}, 'sonar': {'frame_id': 'sonar_test'}},
        }
        profil = configuration_materiel(ancien)
        self.assertEqual(empattement_profil(profil), 0.27)
        self.assertFalse(option(profil['odom'], 'enabled', True))
        self.assertEqual(profil['twist_to_ackermann'],
                         {'enabled': True, 'input_topic': '/ancien_cmd_vel'})
        self.assertEqual(profil['sonar'], {'frame_id': 'sonar_test', 'publish_range': True})
        self.assertTrue(option(profil['imu'], 'publish_imu'))
        self.assertTrue(option(profil['lidar'], 'enabled'))
        self.assertEqual(configuration_materiel(ancien | {'odom': {'enabled': True}})['odom'],
                         {'enabled': True})
