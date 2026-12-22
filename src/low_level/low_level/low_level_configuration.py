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
    cle = 'geometrie' if 'geometrie' in configuration else 'navigation'
    return empattement(section(configuration, cle))


def configuration_materiel(configuration):
    if 'launch' not in configuration:
        return configuration

    # Les anciens profils matériels restent lisibles. Un bloc au nouveau format
    # est prioritaire sur son équivalent dans l'ancien bloc launch.
    lancement = section(configuration, 'launch')
    navigation = section(configuration, 'navigation')
    return {
        'odom': {'enabled': lancement.get('odom', True)},
        'twist_to_ackermann': {'enabled': lancement.get('nav2', False),
                               'input_topic': navigation.get('cmd_vel_topic', '/cmd_vel')},
        'sonar': {**section(lancement, 'sonar'), 'publish_range': lancement.get('rviz2', False)},
        'imu': {'publish_imu': lancement.get('imu', False)},
        'lidar': section(lancement, 'lidar'),
        'camera_pi': section(lancement, 'camera_pi'),
        'realsense': section(lancement, 'realsense'),
    } | configuration
