"""Run onsite T4 with one source of map -> odom at a time."""

from pathlib import Path
from math import isfinite
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def required_process_exited(event, context):
    if not context.is_shutdown:
        return [Shutdown(reason=f'Required process exited: {event.process_name}')]
    return []


def setup(context):
    share = Path(get_package_share_directory('go1_navigation'))
    offset = LaunchConfiguration('laser_offset').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    survey_route = LaunchConfiguration('survey_route').perform(context)
    if survey_route and mode != 'navigate':
        raise ValueError('survey_route requires mode:=navigate')
    odometry = Node(
        package='go1_navigation', executable='go1_odometry',
        ros_arguments=['-p', f'laser_offset:={offset}'],
        output='screen',
        on_exit=required_process_exited,
    )
    if mode == 'mapping':
        slam = Path(get_package_share_directory('slam_toolbox'))
        return [odometry, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / 'launch' / 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': str(share / 'config' / 'slam_params.yaml'),
            }.items(),
        )]

    map_path = Path(LaunchConfiguration('map').perform(context)).expanduser().resolve()
    if not map_path.is_file():
        raise ValueError('This mode requires map:=/path/to/occupancy_grid.yaml')
    actions = [
        odometry,
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': str(map_path), 'use_sim_time': False}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[str(share / 'config' / 'amcl.yaml')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ]
    if mode == 'navigate':
        radius = float(LaunchConfiguration('robot_radius').perform(context) or 'nan')
        if not isfinite(radius) or radius <= 0:
            raise ValueError('navigate mode requires the measured enclosing robot_radius in metres')
        actions.extend(navigation(share, radius, survey_route, context))
    return actions


def navigation(share, radius, survey_route, context):
    params = RewrittenYaml(
        source_file=str(share / 'config' / 'nav2.yaml'),
        param_rewrites={'robot_radius': str(radius)}, convert_types=True,
    )
    separator = '/' if os.environ.get('ROS_DISTRO') == 'humble' else '::'
    servers = [
        ('nav2_controller', 'controller_server', {}, True),
        ('nav2_planner', 'planner_server', {'GridBased.plugin': f'nav2_navfn_planner{separator}NavfnPlanner'}, False),
        ('nav2_behaviors', 'behavior_server', {}, True),
        ('nav2_bt_navigator', 'bt_navigator', {}, False),
    ]
    actions = [
        Node(
            package='go1_navigation', executable='cmd_vel_guard',
            output='screen',
            on_exit=required_process_exited,
        )
    ]
    if survey_route:
        route_path = Path(survey_route).expanduser().resolve()
        if not route_path.is_file():
            raise ValueError(f'Survey route does not exist: {route_path}')
        timeout = float(LaunchConfiguration('survey_leg_timeout').perform(context))
        actions.append(Node(
            package='go1_navigation', executable='wall_survey', output='screen',
            parameters=[{'route_file': str(route_path), 'leg_timeout': timeout}],
            on_exit=required_process_exited,
        ))
    for package, server, overrides, emits_velocity in servers:
        remappings = [('cmd_vel', '/cmd_vel_nav')] if emits_velocity else []
        if survey_route and server == 'bt_navigator':
            remappings.extend([
                ('navigate_to_pose', '/go1_navigation/navigate_leg'),
                ('goal_pose', '/go1_navigation/leg_goal_pose'),
            ])
            # Humble resolves the three action services and two topics separately.
            for endpoint in ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status'):
                remappings.append((f'navigate_to_pose/_action/{endpoint}',
                                   f'/go1_navigation/navigate_leg/_action/{endpoint}'))
        actions.append(Node(
            package=package, executable=server, name=server, output='screen',
            parameters=[params, overrides],
            remappings=remappings,
            on_exit=required_process_exited,
        ))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'autostart': True, 'node_names': [server[1] for server in servers]}],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['mapping', 'localization', 'navigate']),
        DeclareLaunchArgument('laser_offset', description='Measured lidar XYZ translation in trunk, in metres'),
        DeclareLaunchArgument('map', default_value='', description='Saved map YAML for localization or navigation'),
        DeclareLaunchArgument('robot_radius', default_value='', description='Measured robot radius for navigation'),
        DeclareLaunchArgument('survey_route', default_value='', description='Optional CSV of wall-view poses'),
        DeclareLaunchArgument('survey_leg_timeout', default_value='35.0', description='Seconds allowed per wall-view pose'),
        OpaqueFunction(function=setup),
    ])
