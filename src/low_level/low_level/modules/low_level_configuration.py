"""Lecture des paramètres du véhicule utilisés sur la Pi."""

import math


def section(configuration, nom):
    valeur = configuration.get(nom, {})
    if not isinstance(valeur, dict):
        raise ValueError(f'{nom} doit être un bloc YAML')
    return valeur


def empattement(geometrie):
    valeur = geometrie.get('empattement_m', 0.257)
    if type(valeur) not in (int, float) or not math.isfinite(valeur) or valeur <= 0:
        raise ValueError('geometrie.empattement_m doit être une distance positive en mètres')
    return float(valeur)


def option(configuration, nom, defaut=False):
    valeur = configuration.get(nom, defaut)
    if type(valeur) is not bool:
        raise ValueError(f'{nom} doit être un booléen')
    return valeur


def empattement_profil(configuration):
    return empattement(section(configuration, 'geometrie'))
