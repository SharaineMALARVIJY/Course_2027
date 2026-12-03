#!/usr/bin/env python3
"""Vérifie les réglages candidats sans relancer leur recherche."""

from calibration_propulsion import CalibrationPropulsion
from course_2027_mouvement import lancer_interactif


if __name__ == '__main__':
    lancer_interactif(lambda clavier=None: CalibrationPropulsion(clavier, etape='validation'))
