#!/usr/bin/env python3
"""Compare les réglages d'anticipation et les bornes d'intégrale."""

from modules.essai_rectiligne import lancer_interactif
from modules.propulsion import CalibrationPropulsion


if __name__ == '__main__':
    lancer_interactif(lambda clavier=None: CalibrationPropulsion(clavier, etape='auxiliaires'))
