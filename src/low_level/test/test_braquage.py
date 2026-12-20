"""Tests hors ROS de la recherche des positions de braquage."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'low_level'))
from modules.braquage import Balayage, Trajectoire, angle_equivalent


class TestBraquage(unittest.TestCase):
    def test_retour_meme_braquage(self):
        for signe in (-1, 1):
            pose = Trajectoire()
            for sens in (1, -1):
                for _ in range(70):
                    pose.avancer(sens * 0.01, signe * sens * 0.02)
            self.assertAlmostEqual(pose.x, 0)
            self.assertAlmostEqual(pose.y, 0)
            self.assertAlmostEqual(pose.cap, 0)
            self.assertFalse(pose.derive(0.15, 10))

    def test_derive_cumulee_et_cap(self):
        pose = Trajectoire()
        for _ in range(2):
            pose.avancer(0.65, 0)
            pose.avancer(-0.57, 0)
        self.assertTrue(pose.derive(0.15, 10))
        pose = Trajectoire()
        pose.avancer(0.5, 0.4)
        pose.avancer(-0.5, -0.2)
        self.assertFalse(pose.derive(0.15, 15))
        self.assertTrue(pose.derive(0.15, 10))

    def test_angles_signes(self):
        for deg in (-21.4, 0, 25.3):
            rotation = 0.4 * math.tan(math.radians(deg)) / 0.257
            self.assertAlmostEqual(angle_equivalent(0.257, rotation, 0.4), deg)

    def test_plateau_symetrique(self):
        for signe in (-1, 1):
            essai = Balayage(0, signe * 30, 0.3)
            positions = []
            for angle in (1, 2, 3, 3.1, 3.05):
                positions.append(essai.position)
                essai.mesurer(angle * signe)
            self.assertEqual(positions, [signe * i for i in (1, 2, 3, 4, 4)])
            self.assertEqual(essai.resultat, (3 * signe, 3.0 * signe))
            self.assertFalse(essai.plafonne)

    def test_depart_profil_et_retour(self):
        for signe in (-1, 1):
            essai = Balayage(0, signe * 30, 0.3, butee=signe * 28)
            for position in (25, 26, 26, 24, 23):
                self.assertEqual(essai.position, signe * position)
                essai.mesurer(signe * min(position, 24))
            self.assertEqual(essai.resultat, (24 * signe, 24.0 * signe))

    def test_marge_bornee(self):
        self.assertEqual(Balayage(0, -30, 0.3, -21).position, -18)
        self.assertEqual(Balayage(2, 20, 0.3, 28, 2).position, 18)
        self.assertEqual(Balayage(2, -20, 0.3, -1, 8).position, 1)
        with self.assertRaises(ValueError):
            Balayage(0, 30, 0.3, 28, 0)

    def test_plafond(self):
        essai = Balayage(1, -2, 0.3)
        for angle in (0.5, -0.5, -1.5, -1.5):
            essai.mesurer(angle)
        self.assertEqual(essai.resultat, (-2, -1.5))
        self.assertTrue(essai.plafonne)

    def test_rejeu_gauche(self):
        essai = Balayage(0, 30, 0.3, 28)
        for angle in (18.31, 18.89, 19.20, 19.19, 19.19):
            essai.mesurer(angle)
        self.assertEqual(essai.resultat, (27, 19.2))

    def test_rejeu_droite(self):
        essai = Balayage(0, -30, 0.3, -27)
        essai.mesurer(-13.69)
        essai.mesurer(-13.99)
        self.assertEqual(essai.position, -25)
        essai.mesurer(-14.06)
        self.assertEqual(essai.position, -26)
        self.assertAlmostEqual(essai.precedent, -14.025)
        self.assertIsNone(essai.resultat)

    def test_rejeu_droite_moins_19(self):
        essai = Balayage(0, -30, 0.3, -21)
        essai.mesurer(-10.0)  # Référence synthétique au pas précédent.
        for angle in (-10.04, -10.80, -11.14):
            self.assertEqual(essai.position, -19)
            essai.mesurer(angle)
        self.assertAlmostEqual(essai.precedent, -10.80)
        self.assertEqual(essai.position, -20)
        self.assertFalse(essai.mesures)

    def test_tolerance_independante_du_plateau(self):
        for tolerance in (0.3, 0.6):
            essai = Balayage(0, 30, 0.3, tolerance_mesures_deg=tolerance)
            for valeur in (1, 2, 2.2, 2.8):
                essai.mesurer(valeur)
            if tolerance == 0.3:
                self.assertEqual(len(essai.mesures), 2)
                self.assertEqual(essai.position, 3)
            else:
                self.assertEqual(essai.precedent, 2.5)
                self.assertEqual(essai.position, 4)

    def test_tolerance_invalide(self):
        for valeur in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                Balayage(0, 30, 0.3, tolerance_mesures_deg=valeur)

    def test_mediane_et_limite(self):
        for signe in (-1, 1):
            essai = Balayage(0, signe * 3, 0.3)
            for valeur in (1, 2, 2.1, 3.2):
                essai.mesurer(signe * valeur)
            self.assertEqual(essai.position, signe * 3)
            essai.mesurer(signe * 3.1)
            self.assertEqual(essai.resultat, (signe * 3, signe * 3.1))
            self.assertTrue(essai.plafonne)

    def test_mediane_plateau(self):
        essai = Balayage(0, 30, 0.3)
        for valeur in (1, 2, 2.1, 3.2, 2.2):
            essai.mesurer(valeur)
        self.assertEqual(essai.resultat, (2, 2.0))

    def test_recul_confirme(self):
        essai = Balayage(0, 30, 0.3)
        for valeur in (1, 2, 1.4):
            essai.mesurer(valeur)
        with self.assertRaises(ValueError):
            essai.mesurer(1.5)
        essai.recommencer()
        self.assertEqual(essai.position, essai.depart)
        self.assertFalse(essai.mesures)
        self.assertIsNone(essai.precedent)

    def test_interruption_si_incoherent(self):
        essai = Balayage(0, 30, 0.3)
        essai.mesurer(2.0)
        essai.mesurer(2.1)
        essai.mesurer(3.1)
        self.assertEqual(len(essai.mesures), 2)
        with self.assertRaises(ValueError):
            essai.mesurer(4.1)
        self.assertEqual(essai.position, 2)
        self.assertIsNone(essai.resultat)


if __name__ == '__main__':
    unittest.main()
