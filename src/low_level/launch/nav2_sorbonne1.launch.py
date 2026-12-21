#!/usr/bin/env python3
"""Démarrer les serveurs Nav2 utilisés par Sorbonne1."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile


def localisation(context):
    carte = LaunchConfiguration('map').perform(context)
    if not carte:
        return []
    chemin = Path(get_package_share_directory('nav2_bringup')) / 'launch' / 'localization_launch.py'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(chemin)),
        launch_arguments={
            'map': carte,
            'params_file': LaunchConfiguration('params_file'),
            'use_composition': 'False',
        }.items(),
    )]


def generate_launch_description():
    fichier = Path(get_package_share_directory('low_level')) / 'config' / 'nav2_sorbonne1.yaml'
    parametres = ParameterFile(LaunchConfiguration('params_file'), allow_substs=True)
    serveurs = (
        ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', []),
        ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(fichier)),
        DeclareLaunchArgument('map', default_value='',
                              description='Carte AMCL, ou vide si /map et map → odom sont externes'),
        OpaqueFunction(function=localisation),
        *[Node(package=paquet, executable=serveur, name=serveur, parameters=[parametres],
               remappings=remappings, output='screen') for paquet, serveur, remappings in serveurs],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': [serveur for _, serveur, _ in serveurs]}]),
    ])
