#!/usr/bin/env python3
"""Vérifie les réglages candidats sans relancer leur recherche."""

from modules.essai_rectiligne import lancer_interactif
from modules.propulsion import CalibrationPropulsion


if __name__ == '__main__':
    lancer_interactif(lambda clavier=None: CalibrationPropulsion(clavier, etape='validation'))
