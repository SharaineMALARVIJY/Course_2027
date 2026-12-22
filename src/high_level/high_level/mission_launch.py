"""Actions communes aux lancements de cartographie et de localisation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import LogInfo, RegisterEventHandler
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.descriptions import ParameterFile
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from high_level.mission import Mission, LOCALIZERS


def mission_argument():
    return DeclareLaunchArgument(
        'mission', default_value='', description='Chemin de mission_parameters.yaml',
    )


def localization_arguments():
    return [
        DeclareLaunchArgument('map', default_value='', description='Nom ou chemin de la carte'),
        DeclareLaunchArgument('localizer', default_value='', choices=['', *LOCALIZERS],
                              description='Source de /map et map → odom'),
    ]


def load_mission(context):
    return Mission(LaunchConfiguration('mission').perform(context))


def mapping_actions(context):
    mission = load_mission(context)
    params = mission.params_file(
        'slam_toolbox_mapping.yaml', 'mapping',
        override=LaunchConfiguration('params_file').perform(context),
    )
    launch_file = (
        Path(get_package_share_directory('slam_toolbox')) / 'launch' / 'online_async_launch.py'
    )
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments={
            'slam_params_file': params,
            'use_sim_time': str(mission.use_sim_time).lower(),
        }.items(),
    )]


def localization_actions(context, mission):
    map_override = LaunchConfiguration('map').perform(context)
    mode = mission.localizer(LaunchConfiguration('localizer').perform(context), map_override)
    if mode == 'external':
        return [LogInfo(msg='Localisation externe : /map et map → odom doivent être disponibles.')]

    map_path = mission.map_path(mode, map_override)
    clock = {'use_sim_time': mission.use_sim_time}
    if mode == 'amcl':
        params = ParameterFile(mission.params_file('amcl.yaml', 'localization', 'amcl'),
                               allow_substs=True)
        return [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[clock, {'yaml_filename': map_path}], output='screen'),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[params, clock], output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[clock, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]

    params = ParameterFile(mission.params_file('slam_toolbox_localization.yaml',
                                               'localization', 'slam_toolbox'), allow_substs=True)
    slam = LifecycleNode(package='slam_toolbox', executable='localization_slam_toolbox_node',
                         name='slam_toolbox', namespace='', output='screen',
                         parameters=[params, clock, {'map_file_name': map_path,
                                                     'mode': 'localization',
                                                     'use_lifecycle_manager': False}])
    configure = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                            transition_id=Transition.TRANSITION_CONFIGURE))
    activate = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                           transition_id=Transition.TRANSITION_ACTIVATE))
    return [
        RegisterEventHandler(OnStateTransition(target_lifecycle_node=slam,
                                              start_state='configuring', goal_state='inactive',
                                              entities=[activate])),
        slam,
        configure,
    ]
