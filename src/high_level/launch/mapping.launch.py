#!/usr/bin/env python3
"""Construire une carte à partir du lidar et de l’odométrie."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from high_level.mission_launch import mapping_actions, mission_argument


def generate_launch_description():
    return LaunchDescription([
        mission_argument(),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Remplacer les paramètres de cartographie de la mission'),
        OpaqueFunction(function=mapping_actions),
    ])
