"""Lecture des paramètres du véhicule utilisés sur la Pi."""

import math


def section(configuration, nom):
    valeur = configuration.get(nom, {})
    if not isinstance(valeur, dict):
        raise ValueError(f'{nom} doit être un bloc YAML')
    return valeur


def empattement(navigation):
    valeur = navigation.get('empattement_m', 0.257)
    if type(valeur) not in (int, float) or not math.isfinite(valeur) or valeur <= 0:
        raise ValueError('navigation.empattement_m doit être une distance positive en mètres')
    return float(valeur)


def option(configuration, nom, defaut=False):
    valeur = configuration.get(nom, defaut)
    if type(valeur) is not bool:
        raise ValueError(f'{nom} doit être un booléen')
    return valeur


def verifier_sources_navigation(navigation, odom, lidar):
    for cle, option_launch, actif in (
        ('odom_source', 'launch.odom', odom),
        ('scan_source', 'launch.lidar.enabled', lidar),
    ):
        source = navigation.get(cle, 'local')
        if source not in ('local', 'external'):
            raise ValueError(f'navigation.{cle} doit valoir local ou external')
        if (source == 'local') != actif:
            etat = 'activer' if source == 'local' else 'désactiver'
            raise ValueError(f'Navigation : {etat} {option_launch} avec navigation.{cle}: {source}')
