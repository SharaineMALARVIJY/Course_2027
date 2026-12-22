#!/usr/bin/env python3

from math import pi
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from low_level_configuration import configuration_materiel, empattement_profil, option, section
import yaml


def inclure(paquet, fichier, parametres):
    chemin = Path(get_package_share_directory(paquet)) / 'launch' / fichier
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(chemin)),
        launch_arguments=[
            (cle, str(valeur).lower() if type(valeur) is bool else str(valeur))
            for cle, valeur in parametres.items()
        ],
    )


def transform(parent, enfant, pose):
    arguments = []
    for option_tf, valeur in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), pose, strict=True):
        arguments.extend((f'--{option_tf}', str(valeur)))
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=[*arguments, '--frame-id', parent, '--child-frame-id', enfant])


def demarrer(context):
    nom = LaunchConfiguration('profil').perform(context)
    if not nom or Path(nom).name != nom or nom in ('.', '..'):
        raise ValueError(f'Nom de profil invalide : {nom!r}')
    chemin = Path(get_package_share_directory('low_level')) / 'config' / f'{nom.lower()}.yaml'
    configuration = configuration_materiel(yaml.safe_load(chemin.read_text()))
    odom = section(configuration, 'odom')
    convertisseur = section(configuration, 'twist_to_ackermann')
    sonar = section(configuration, 'sonar')
    imu = section(configuration, 'imu')
    lidar = section(configuration, 'lidar')
    camera = section(configuration, 'camera_pi')
    realsense = section(configuration, 'realsense')
    publier_range = option(sonar, 'publish_range')
    publier_imu = option(imu, 'publish_imu')

    actions = [
        Node(package='low_level', executable='bridge_stm32.py', name='bridge_stm32',
             parameters=[{'profil': nom}], output='screen', emulate_tty=True),
        transform('base_footprint', 'base_link', (0., 0., 0., 0., 0., 0.)),
    ]
    if option(odom, 'enabled', True):
        actions.append(Node(package='low_level', executable='odom.py', output='screen'))
    if option(convertisseur, 'enabled'):
        actions.append(Node(
            package='low_level', executable='twist_to_ackermann.py', output='screen',
            parameters=[{'empattement_m': empattement_profil(configuration)}],
            remappings=[
                ('cmd_vel', convertisseur.get('input_topic', '/cmd_vel')),
                ('cmd_ackermann', convertisseur.get('output_topic', '/cmd_ackermann')),
            ],
        ))
    if publier_range or publier_imu:
        repere = sonar.get('frame_id', 'sonar_link')
        actions.append(Node(package='low_level', executable='stm32_sensors.py',
                            parameters=[{'publier_range': publier_range, 'publier_imu': publier_imu,
                                         'sonar_frame_id': repere}], output='screen'))
        if publier_range:
            if sonar.get('pose') is not None:
                actions.append(transform('base_link', repere, sonar['pose']))
            else:
                actions.append(LogInfo(msg=f'Sonar : fournir la TF base_link → {repere}.'))
            if not configuration['bridge_stm32']['ros__parameters'].get('sonar_actif', False):
                actions.append(LogInfo(msg='Sonar désactivé dans le profil STM32. /range reste vide.'))
    if option(lidar, 'enabled'):
        params = section(lidar, 'parameters')
        actions.extend([
            inclure('rplidar_ros', 'rplidar_c1_launch.py', params),
            transform('base_link', params.get('frame_id', 'laser'),
                      lidar.get('pose', (0.10, 0., 0.10, 0., 0., 3.14159))),
        ])
    if option(camera, 'enabled'):
        get_package_share_directory('camera_ros')
        params = section(camera, 'parameters')
        actions.append(Node(package='camera_ros', executable='camera_node',
                            namespace='camera_pi', parameters=[params], output='screen'))
        support = camera.get('mount_frame_id')
        pose = camera.get('pose')
        if support is not None:
            optique = params['frame_id']
            if not isinstance(support, str) or not support.strip() or support in ('base_link', optique):
                raise ValueError('camera_pi.mount_frame_id doit désigner un repère de support distinct')
            if pose is not None:
                actions.append(transform('base_link', support, pose))
            # REP 103 : X à droite, Y vers le bas et Z vers l'avant dans le repère optique.
            actions.append(transform(support, optique, (0., 0., 0., -pi / 2, 0., -pi / 2)))
        elif pose is not None:
            actions.append(transform('base_link', params['frame_id'], pose))
    if option(realsense, 'enabled'):
        params = section(realsense, 'parameters')
        actions.append(inclure('realsense2_camera', 'rs_launch.py', params))
        if realsense.get('pose') is not None:
            actions.append(transform('base_link', realsense.get('frame_id', 'camera_link'),
                                     realsense['pose']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profil', default_value='Sorbonne1',
                              description='Nom du profil dans low_level/config'),
        OpaqueFunction(function=demarrer),
    ])
