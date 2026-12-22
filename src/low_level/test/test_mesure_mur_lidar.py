import math
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'low_level'))
from mesure_mur_lidar import abscisse_camera, ajuster_mur


class TestMesureMur(unittest.TestCase):
    def test_mur_avant_et_arriere_avec_retours_parasites(self):
        rng = np.random.default_rng(42)
        for cote in (-1, 1):
            angle = math.radians(7)
            normale = cote * np.array([math.cos(angle), math.sin(angle)])
            tangente = np.array([-normale[1], normale[0]])
            mur = (0.9 + rng.normal(0, 0.006, (160, 1))) * normale
            mur += np.linspace(-0.65, 0.65, len(mur))[:, None] * tangente
            parasites = rng.uniform((-0.15, -0.5), (0.2, 0.5), (25, 2)) + [0.9 * cote, 0.]
            n, d, dispersion, support = ajuster_mur(np.vstack([mur, parasites]), cote)
            np.testing.assert_allclose(n, normale, atol=0.02)
            self.assertAlmostEqual(d, 0.9, delta=0.01)
            self.assertLess(dispersion, 0.02)
            self.assertGreaterEqual(support, len(mur))

    def test_camera_derriere_le_lidar(self):
        rotation = Rotation.from_euler('xyz', [-math.pi / 2, 0.08, -math.pi / 2]).as_matrix()
        origine_camera = np.array([0.04, 0.0, 0.13])
        centre_damier = np.array([0.9, -0.15, 0.26])
        cible_vue = rotation.T @ (centre_damier - origine_camera)
        normale = np.array([0.98, 0.2])
        distance = normale @ centre_damier[:2]
        x = abscisse_camera(normale, distance, cible_vue, rotation, origine_camera[1])
        self.assertAlmostEqual(x, 0.04)
