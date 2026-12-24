#!/usr/bin/env python3
"""Démarrer Nav2 avec le localiseur sélectionné dans la mission."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

from high_level.mission_launch import load_mission, localization_actions
from high_level.mission_launch import localization_arguments, mission_argument


SERVEURS = (
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_backup')]),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', [('cmd_vel', 'cmd_vel_collision_checked')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
)


def demarrer(context):
    mission = load_mission(context)
    params = ParameterFile(mission.params_file(
        'nav2_ackermann.yaml', 'navigation',
        override=LaunchConfiguration('params_file').perform(context),
    ), allow_substs=True)
    clock = {'use_sim_time': mission.use_sim_time}
    attente = Node(package='high_level', executable='wait_for_localization',
                   parameters=[params, clock], output='screen')
    navigation = [
        Node(package='high_level', executable='sonar_backup_guard',
             parameters=[params, clock], output='screen'),
        *[Node(package=package, executable=serveur, name=serveur, parameters=[params, clock],
               remappings=remappings, output='screen') for package, serveur, remappings in SERVEURS],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[clock, {'autostart': True,
                                 'node_names': [serveur for _, serveur, _ in SERVEURS]}]),
    ]

    def localisation_prete(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            get_logger(__name__).error('Échec de la vérification de la localisation. Nav2 reste arrêté.')
            return []
        return navigation

    return [
        *localization_actions(context, mission),
        RegisterEventHandler(OnProcessExit(target_action=attente, on_exit=localisation_prete)),
        attente,
    ]


def generate_launch_description():
    return LaunchDescription([
        mission_argument(),
        *localization_arguments(),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Remplacer les paramètres Nav2 de la mission'),
        OpaqueFunction(function=demarrer),
    ])
