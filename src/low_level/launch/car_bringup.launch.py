#!/usr/bin/env python3

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from low_level_configuration import empattement, option, section, verifier_sources_navigation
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
    configuration = yaml.safe_load(chemin.read_text())
    navigation = section(configuration, 'navigation')
    lancement = section(configuration, 'launch')
    lidar = section(lancement, 'lidar')
    camera = section(lancement, 'camera_pi')
    realsense = section(lancement, 'realsense')
    odom = option(lancement, 'odom', True)
    nav2 = option(lancement, 'nav2')
    rviz2 = option(lancement, 'rviz2')
    imu = option(lancement, 'imu')
    lidar_actif = option(lidar, 'enabled')
    slam = option(lancement, 'slam')
    if nav2 or slam:
        verifier_sources_navigation(navigation, odom, lidar_actif)

    actions = [
        Node(package='low_level', executable='bridge_stm32.py', name='bridge_stm32',
             parameters=[{'profil': nom}], output='screen', emulate_tty=True),
        transform('base_footprint', 'base_link', (0., 0., 0., 0., 0., 0.)),
    ]
    if odom:
        actions.append(Node(package='low_level', executable='odom.py', output='screen'))
    if nav2:
        actions.append(Node(package='low_level', executable='twist_to_ackermann.py',
                            parameters=[{'empattement_m': empattement(navigation)}],
                            remappings=[('cmd_vel', navigation.get('cmd_vel_topic', 'cmd_vel'))],
                            output='screen'))
    if rviz2 or imu:
        sonar = section(lancement, 'sonar')
        repere = sonar.get('frame_id', 'sonar_link')
        actions.append(Node(package='low_level', executable='stm32_sensors.py',
                            parameters=[{'publier_range': rviz2, 'publier_imu': imu,
                                         'sonar_frame_id': repere}], output='screen'))
        if rviz2:
            if sonar.get('pose') is not None:
                actions.append(transform('base_link', repere, sonar['pose']))
            else:
                actions.append(LogInfo(msg=f'RViz2 : fournir la TF base_link → {repere}.'))
            if not configuration['bridge_stm32']['ros__parameters'].get('sonar_actif', False):
                actions.append(LogInfo(msg='Sonar désactivé dans le profil STM32. /range reste vide.'))
    if lidar_actif:
        params = section(lidar, 'parameters')
        actions.extend([
            inclure('rplidar_ros', 'rplidar_c1_launch.py', params),
            transform('base_link', params.get('frame_id', 'laser'),
                      lidar.get('pose', (0.10, 0., 0.10, 0., 0., 3.14159))),
        ])
    if slam:
        actions.append(inclure('slam_toolbox', 'online_async_launch.py', {
            'slam_params_file': chemin.with_name('slam_sorbonne1.yaml'),
            'use_sim_time': False,
        }))
    if option(camera, 'enabled'):
        get_package_share_directory('camera_ros')
        params = section(camera, 'parameters')
        actions.append(Node(package='camera_ros', executable='camera_node',
                            namespace='camera_pi', parameters=[params], output='screen'))
        if camera.get('pose') is not None:
            actions.append(transform('base_link', params['frame_id'], camera['pose']))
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
