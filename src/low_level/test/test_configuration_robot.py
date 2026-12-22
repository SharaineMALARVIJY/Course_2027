"""Contrat du profil et prérequis locaux ou externes de la navigation."""

import math
from pathlib import Path
import sys
import unittest

import yaml

PAQUET = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PAQUET / 'low_level'))
from low_level_configuration import empattement, option, section, verifier_sources_navigation


class TestConfigurationRobot(unittest.TestCase):
    def test_sorbonne1(self):
        profil = yaml.safe_load((PAQUET / 'config' / 'sorbonne1.yaml').read_text())
        self.assertEqual(empattement(profil['navigation']), 0.257)
        self.assertFalse(option(profil['launch'], 'imu'))
        self.assertTrue(option(profil['launch'], 'odom', True))
        self.assertFalse(option(profil['launch'], 'nav2'))
        self.assertTrue(option(profil['launch'], 'slam'))

    def test_ancien_profil_et_valeurs_invalides(self):
        self.assertEqual(empattement(section({}, 'navigation')), 0.257)
        for valeur in (0, -1, math.nan, math.inf, '0.257', True):
            with self.subTest(valeur=valeur), self.assertRaises(ValueError):
                empattement({'empattement_m': valeur})
        with self.assertRaises(ValueError):
            option({'odom': 'false'}, 'odom')

    def test_sources_navigation(self):
        verifier_sources_navigation({}, odom=True, lidar=True)
        for option_invalide, odom, lidar in (
            ('launch.odom', False, True),
            ('launch.lidar.enabled', True, False),
        ):
            with self.subTest(option=option_invalide), self.assertRaisesRegex(ValueError, option_invalide):
                verifier_sources_navigation({}, odom=odom, lidar=lidar)
        externe = {'odom_source': 'external', 'scan_source': 'external'}
        verifier_sources_navigation(externe, odom=False, lidar=False)
        with self.assertRaisesRegex(ValueError, 'désactiver launch.odom'):
            verifier_sources_navigation(externe, odom=True, lidar=False)
