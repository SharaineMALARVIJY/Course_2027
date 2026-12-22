#!/usr/bin/env python3
"""Localiser la voiture sur une carte sans démarrer Nav2."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from high_level.mission_launch import load_mission, localization_actions
from high_level.mission_launch import localization_arguments, mission_argument


def demarrer(context):
    return localization_actions(context, load_mission(context))


def generate_launch_description():
    return LaunchDescription([
        mission_argument(),
        *localization_arguments(),
        OpaqueFunction(function=demarrer),
    ])
