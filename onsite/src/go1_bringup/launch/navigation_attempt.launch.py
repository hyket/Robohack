"""Start the navigation and marker nodes for an onsite attempt."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def aruco_exited(_event, context):
    if not context.is_shutdown:
        return [Shutdown(reason='ArUco node exited')]
    return []


def generate_launch_description():
    navigation = Path(get_package_share_directory('go1_navigation')) / 'launch' / 'onsite_map.launch.py'
    required = [
        DeclareLaunchArgument('map', description='Saved map YAML'),
        DeclareLaunchArgument('laser_offset', description='Measured lidar XYZ translation in trunk, in metres'),
        DeclareLaunchArgument('robot_radius', description='Measured enclosing robot radius in metres'),
    ]
    navigation_args = {arg.name: LaunchConfiguration(arg.name) for arg in required}
    return LaunchDescription(required + [
        DeclareLaunchArgument('dictionary', default_value='DICT_4X4_50', description='Official ArUco dictionary'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation)),
            launch_arguments={'mode': 'navigate', **navigation_args}.items(),
        ),
        Node(
            package='go1_aruco', executable='go1_aruco', output='screen',
            parameters=[{'dictionary': ParameterValue(LaunchConfiguration('dictionary'), value_type=str)}],
            on_exit=aruco_exited,
        ),
    ])
