#!/usr/bin/env python3
"""Règle les gains PI avant et arrière."""

from modules.essai_rectiligne import lancer_interactif
from modules.propulsion import CalibrationPropulsion


if __name__ == '__main__':
    lancer_interactif(CalibrationPropulsion)
