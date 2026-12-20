"""Recherche des offsets sans ROS ni véhicule."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'low_level'))
from modules.offsets import SerieDirection


def serie(raffinements=0, repetitions=1):
    return SerieDirection('avant', -3.5, dict(
        variations_deg=[-1, 0, 1], repetitions=repetitions,
        pas_fin_deg=0.2, tolerance_deg_par_m=3.0, raffinements=raffinements))


class TestOffsets(unittest.TestCase):
    def test_candidats_arriere_explicites(self):
        candidats = [-4.7, -4.3, -3.9]
        s = SerieDirection('arriere', -8.1, dict(
            repetitions=2, pas_fin_deg=0.2, tolerance_deg_par_m=3.0, raffinements=5),
            candidats=candidats)
        self.assertEqual(list(s.passages), candidats * 2)
        for score in (3.0, 0.1, -1.0, 3.2, 0.3, -1.1):
            s.ajouter(score, 2)
        self.assertEqual(s.phase, 'verification')
        self.assertEqual(list(s.passages), [-4.3, -4.3])

    def test_reference_en_premier(self):
        self.assertEqual(list(serie().passages), [-3.5, -4.5, -2.5])

    def test_cap_ecarte_toutes_les_repetitions(self):
        s = serie(repetitions=2)
        s.ajouter(None, 2, rejet=True)
        self.assertEqual(list(s.passages), [-4.5, -2.5] * 2)
        self.assertIsNone(s.meilleur())

    def test_borne_de_signe_non_eligible(self):
        s = serie(raffinements=1)
        s.ajouter(1., 2)
        s.ajouter(-0.2, 2, rejet=True)
        suivant = s.ajouter(2., 2)
        self.assertTrue(-4.5 < suivant < -3.5)
        self.assertEqual(s.meilleur(), -3.5)

    def test_rejeu_arriere_et_elargissement_borne(self):
        s = SerieDirection('arriere', -8.1, dict(
            variations_deg=[-1, 0, 1], repetitions=2, pas_fin_deg=0.2,
            tolerance_deg_par_m=3.0, raffinements=2))
        for score in (10.95, 14.00, 6.38, 9.88):
            s.ajouter(score, 2)
        s.ajouter(12.56, 2, rejet=True)
        self.assertEqual(s.ajouter(6.10, 2), -6.1)
        s.ajouter(4., 2)
        self.assertEqual(s.ajouter(4., 2), -5.1)
        s.ajouter(3.1, 2)
        self.assertIsNone(s.ajouter(3.1, 2))
        self.assertEqual(s.phase, 'verification')
        self.assertEqual(s.meilleur(), -5.1)

    def test_rejet_apres_mesure_valide(self):
        s = serie(repetitions=2)
        for valeur in (0., 1., 2.):
            s.ajouter(valeur, 2)
        s.ajouter(8., 2, rejet=True)
        self.assertEqual(s.meilleur(), -4.5)
        self.assertNotIn(-3.5, s.passages)

    def test_aucun_candidat(self):
        s = serie(raffinements=3)
        for _ in range(3):
            s.ajouter(None, 2, rejet=True)
        self.assertEqual(s.phase, 'echec')
        self.assertIsNone(s.meilleur())
        self.assertFalse(s.passages)

    def test_verification_interrompue(self):
        s = serie()
        for valeur in (0., 1., 2., 0.1):
            s.ajouter(valeur, 2)
        s.ajouter(10., 2, rejet=True)
        self.assertEqual(list(s.passages), [-4.5, -4.5])
        self.assertEqual(s.verifications, [])
        s.ajouter(1., 2)
        s.ajouter(1., 2)
        self.assertEqual(s.phase, 'terminee')


if __name__ == '__main__':
    unittest.main()
