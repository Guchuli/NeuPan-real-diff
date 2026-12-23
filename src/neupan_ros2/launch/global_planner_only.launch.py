"""Minimal Nav2 bringup for /compute_path_to_pose only.

This launch intentionally starts only the nodes required by
``nav2_global_path_bridge``: map_server, costmap_filter_info_server,
planner_server and their lifecycle manager. Nav2 controller, BT navigator,
velocity smoother, behavior server and smoother server are NOT started because
NeuPAN is the local controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _rewritten_params(source_file, namespace, use_sim_time, autostart):
    return ParameterFile(
        RewrittenYaml(
            source_file=source_file,
            root_key=namespace,
            param_rewrites={
                'use_sim_time': use_sim_time,
                'autostart': autostart,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    map_file = LaunchConfiguration('map')
    obstacle_source = LaunchConfiguration('obstacle_source').perform(context)

    package_dir = get_package_share_directory('longtan_nav2_bringup')
    overlay_file = os.path.join(
        package_dir, 'param', f'nav2_obstacle_{obstacle_source}.yaml'
    )
    if not os.path.isfile(overlay_file):
        raise RuntimeError(
            f'Nav2 obstacle overlay not found: {overlay_file}'
        )

    configured_params = _rewritten_params(
        params_file, namespace, use_sim_time, autostart
    )
    overlay_params = _rewritten_params(
        overlay_file, namespace, use_sim_time, autostart
    )
    node_params = [configured_params, overlay_params]

    remappings = [('/tf', '/tf'), ('/tf_static', '/tf_static')]
    lifecycle_nodes = [
        'map_server',
        'costmap_filter_info_server',
        'planner_server',
    ]

    planner_nodes = GroupAction(
        actions=[
            Node(
                package='nav2_map_server',
                executable='costmap_filter_info_server',
                name='costmap_filter_info_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=node_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=node_params + [{'yaml_filename': map_file}],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                namespace=namespace,
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=node_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                namespace=namespace,
                output='screen',
                parameters=[
                    {'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': lifecycle_nodes},
                ],
                arguments=['--ros-args', '--log-level', log_level],
            ),
        ],
    )

    return [
        LogInfo(
            msg=[
                'Minimal Nav2 planner-only stack; obstacle source: ',
                obstacle_source,
                '; managed nodes: map_server, ',
                'costmap_filter_info_server, planner_server',
            ]
        ),
        planner_nodes,
    ]


def generate_launch_description():
    package_dir = get_package_share_directory('longtan_nav2_bringup')

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_respawn', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument(
            'obstacle_source',
            default_value='lidar',
            description='Isolated obstacle source: lidar or vision.',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to the 2D occupancy map YAML.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                package_dir, 'param', 'nav2_params.yaml'
            ),
            description='Full path to the Nav2 parameter file.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
