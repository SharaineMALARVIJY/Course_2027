#!/usr/bin/env python3
"""Compare les réglages d'anticipation et les bornes d'intégrale."""

from calibration_propulsion import CalibrationPropulsion
from course_2027_mouvement import lancer_interactif


if __name__ == '__main__':
    lancer_interactif(lambda clavier=None: CalibrationPropulsion(clavier, etape='auxiliaires'))
