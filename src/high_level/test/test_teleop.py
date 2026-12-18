"""Arrêt clavier sans connexion à un véhicule."""
from threading import Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from high_level.teleop import Teleop


class TestArret(unittest.TestCase):
    def test_arret_et_republication(self):
        for vitesse in (-0.5, 0.5):
            for mesure in (None, -0.3, 0.3):
                with self.subTest(vitesse=vitesse, mesure=mesure):
                    noeud = SimpleNamespace(
                        verrou=Lock(), vitesse=vitesse, direction=12.0,
                        commande_definie=True, publier=Mock(), afficher_commande=Mock())
                    if mesure is not None:
                        Teleop.actualiser_vitesse(noeud, SimpleNamespace(speed_m_s=mesure))
                    Teleop.arreter(noeud)
                    noeud.publier.assert_called_once_with(0.0, 0.0)
                    noeud.publier.reset_mock()
                    Teleop.republier(noeud)
                    noeud.publier.assert_called_once_with(0.0, 0.0)
