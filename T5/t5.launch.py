"""Launch T5 odometry, mapping, navigation and marker recognition."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    slam = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    return LaunchDescription([
        ExecuteProcess(cmd=['python3', '/opt/t4/node.py'], output='screen'),
        ExecuteProcess(cmd=['python3', '/opt/t5/aruco_node.py'], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(slam),
            launch_arguments={'use_sim_time': 'true', 'slam_params_file': '/opt/t5/slam_params.yaml'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav),
            launch_arguments={'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False',
                              'params_file': '/opt/t5/nav2_params.yaml'}.items()),
    ])
