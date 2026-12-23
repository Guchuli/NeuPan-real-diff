import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch parameters
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Launch RViz2 for visualization (disable on robot by default)'
    )
    start_localization_arg = DeclareLaunchArgument(
        'start_localization',
        default_value='false',
        description='Launch Cartographer localization using its default map'
    )
    start_global_planner_arg = DeclareLaunchArgument(
        'start_global_planner',
        default_value='false',
        description='Launch the minimal Nav2 global planner stack'
    )
    neupan_cpu_core_arg = DeclareLaunchArgument(
        'neupan_cpu_core',
        default_value='7',
        description=(
            'CPU core(s) for neupan_node, e.g. 7 or 3-7. '
            'On this robot core 7 is the 3.2GHz big core.'
        )
    )
    enable_neupan_cpu_affinity_arg = DeclareLaunchArgument(
        'enable_neupan_cpu_affinity',
        default_value='true',
        description='Bind neupan_node to neupan_cpu_core'
    )
    enable_neupan_visualization_arg = DeclareLaunchArgument(
        'enable_neupan_visualization',
        default_value='false',
        description='Publish NeuPAN RViz markers (costs CPU)'
    )
    enable_neupan_diagnostics_arg = DeclareLaunchArgument(
        'enable_neupan_diagnostics',
        default_value='false',
        description='Record yaw/cross-track diagnostics to a CSV file'
    )
    neupan_diagnostics_path_arg = DeclareLaunchArgument(
        'neupan_diagnostics_path',
        default_value='/tmp/neupan_yaw_diag.csv',
        description='Output CSV path for NeuPAN diagnostics'
    )
    enable_stall_watchdog_arg = DeclareLaunchArgument(
        'enable_stall_watchdog',
        default_value='true',
        description='Republish /goal_pose to trigger global replan on stall'
    )
    publish_aurora_static_tf_arg = DeclareLaunchArgument(
        'publish_aurora_static_tf',
        default_value='true',
        description=(
            'Publish the calibrated base_footprint to Aurora mount transform'
        )
    )

    # Configuration paths
    pkg_share = get_package_share_directory('neupan_ros2')
    robot_config_dir = os.path.join(
        pkg_share, 'config', 'robots', 'circle_diff_real'
    )
    robot_config = os.path.join(robot_config_dir, 'robot.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'neupan_sim.rviz')
    cartographer_share = get_package_share_directory('longtan_cartographer')
    localization_launch = os.path.join(
        cartographer_share, 'launch', 'localization_2d.launch.py'
    )
    nav2_launch = os.path.join(
        pkg_share, 'launch', 'global_planner_only.launch.py'
    )
    cartographer_map = os.path.join(
        cartographer_share, 'maps', 'default.pbstream.yaml'
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            'use_sim_time': 'false',
            'start_reloc_bridge': 'false',
            'occupancy_grid_topic': '/global_costmap/localization_map',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_localization')),
    )

    global_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'use_sim_time': 'false',
            'obstacle_source': 'lidar',
            'map': cartographer_map,
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_global_planner')),
    )

    tf_footprint_to_rgbd = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_footprint_to_rgbd',
        output='screen',
        condition=IfCondition(LaunchConfiguration('publish_aurora_static_tf')),
        arguments=[
            '--x', '0.060',
            '--y', '0.062',
            '--z', '0.848',
            '--qx', '-0.024',
            '--qy', '0.012',
            '--qz', '-0.032',
            '--qw', '0.999',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'rgbd_camera_link_3',
        ],
    )
    tf_rgbd_to_depth = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_rgbd_to_depth',
        output='screen',
        condition=IfCondition(LaunchConfiguration('publish_aurora_static_tf')),
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--qx', '-0.5',
            '--qy', '0.5',
            '--qz', '-0.5',
            '--qw', '0.5',
            '--frame-id', 'rgbd_camera_link_3',
            '--child-frame-id', 'depth_camera_link_3',
        ],
    )
    tf_depth_to_rgb = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_depth_to_rgb',
        output='screen',
        condition=IfCondition(LaunchConfiguration('publish_aurora_static_tf')),
        arguments=[
            '--x', '-0.010',
            '--y', '0.00034',
            '--z', '0.00040',
            '--qx', '-0.000925',
            '--qy', '0.000438',
            '--qz', '-0.006384',
            '--qw', '0.999979',
            '--frame-id', 'depth_camera_link_3',
            '--child-frame-id', 'rgb_camera_link_3',
        ],
    )

    # NeuPAN core node
    neupan_node = Node(
        package='neupan_ros2',
        executable='neupan_node',
        name='neupan_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            robot_config,
            {
                'robot_config_dir': robot_config_dir,
                'cmd_vel_topic': '/cmd_vel_neupan_safe',
                'scan_topic': '/scan_fused',   #scan
                'refresh_initial_path': True,
                'goal_generates_initial_path': False,
                'enable_visualization': (
                    LaunchConfiguration('enable_neupan_visualization')
                ),
                'enable_dune_markers': (
                    LaunchConfiguration('enable_neupan_visualization')
                ),
                'enable_nrmp_markers': (
                    LaunchConfiguration('enable_neupan_visualization')
                ),
                'enable_robot_marker': (
                    LaunchConfiguration('enable_neupan_visualization')
                ),
            }
        ],
        additional_env={
            'NEUPAN_CPU_CORE': LaunchConfiguration('neupan_cpu_core'),
            'NEUPAN_CPU_AFFINITY': (
                LaunchConfiguration('enable_neupan_cpu_affinity')
            ),
            'OMP_NUM_THREADS': '1',
            'MKL_NUM_THREADS': '1',
            'OPENBLAS_NUM_THREADS': '1',
            'NUMEXPR_NUM_THREADS': '1',
            'PYTHONUNBUFFERED': '1',
            'NEUPAN_DIAGNOSTICS': (
                LaunchConfiguration('enable_neupan_diagnostics')
            ),
            'NEUPAN_DIAGNOSTICS_PATH': (
                LaunchConfiguration('neupan_diagnostics_path')
            ),
        },
    )

    obstacle_scan_fusion = Node(
        package='neupan_ros2',
        executable='obstacle_scan_fusion',
        name='obstacle_scan_fusion',
        output='screen',
        parameters=[{
            'laser_topic': '/scan',
            'pointcloud_topic': '/aurora_3/points2',
            'output_topic': '/scan_fused',
            'target_frame': 'base_link',
            'min_height': 0.10,
            'max_height': 1.50,
            'range_min': 0.10,
            'range_max': 5.0,
            'pointcloud_stride': 2,
            'sync_slop': 0.15,
            'sensor_timeout': 0.30,
            'fusion_rate': 20.0,
            'enable_robot_body_filter': True,
            'robot_body_radius': 0.225,
            'robot_body_margin': 0.02,
        }],
    )

    path_bridge = Node(
        package='neupan_ros2',
        executable='nav2_global_path_bridge',
        name='nav2_global_path_bridge',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {
                'goal_topic': '/goal_pose',
                'path_topic': '/plan',
                'compute_path_action': '/compute_path_to_pose',
                'map_frame': 'map',
                'planner_id': 'GridBased',
                'auto_enable_after_path': True,
                'disable_other_sources_on_auto_enable': True,
            },
        ],
    )

    stall_watchdog = Node(
        package='neupan_ros2',
        executable='stall_replan_watchdog',
        name='stall_replan_watchdog',
        output='screen',
        parameters=[{
            'goal_topic': '/goal_pose',
            'odom_topic': '/odom',
            'enabled_topic': '/neupan/enabled',
            'stall_timeout': 4.0,
            'progress_radius': 0.10,
            'replan_cooldown': 6.0,
            'goal_distance_threshold': 0.55,
            'max_replans': 4,
        }],
        condition=IfCondition(LaunchConfiguration('enable_stall_watchdog')),
    )

    # RViz node (optional)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': False}],
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )

    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '15'),
        SetEnvironmentVariable(
            'CYCLONEDDS_URI',
            'file:///home/aidlux/Haier_robot_ws/install/share/'
            'robot_bringup/param/cyclonedds.xml',
        ),
        use_rviz_arg,
        start_localization_arg,
        start_global_planner_arg,
        neupan_cpu_core_arg,
        enable_neupan_cpu_affinity_arg,
        enable_neupan_visualization_arg,
        enable_neupan_diagnostics_arg,
        neupan_diagnostics_path_arg,
        enable_stall_watchdog_arg,
        publish_aurora_static_tf_arg,
        localization,
        global_planner,
        tf_footprint_to_rgbd,
        tf_rgbd_to_depth,
        tf_depth_to_rgb,
        obstacle_scan_fusion,
        neupan_node,
        path_bridge,
        stall_watchdog,
        rviz_node
    ])
