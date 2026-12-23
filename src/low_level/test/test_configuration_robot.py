"""Contrat du profil matériel."""

import math
from pathlib import Path
import sys
import unittest

import yaml

PAQUET = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PAQUET / 'low_level'))
from modules.low_level_configuration import empattement, empattement_profil, option


class TestConfigurationRobot(unittest.TestCase):
    def test_sorbonne1(self):
        profil = yaml.safe_load((PAQUET / 'config' / 'sorbonne1.yaml').read_text())
        self.assertEqual(empattement_profil(profil), 0.2615)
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
