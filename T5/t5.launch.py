"""Launch T5 odometry, mapping, navigation and marker recognition."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    slam = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
    return LaunchDescription([
        # Restarting odometry mid-run would reset its origin while SLAM holds a map.
        ExecuteProcess(cmd=['python3', '/opt/t4/node.py'], output='screen',
                       on_exit=[Shutdown(reason='T5 odometry exited')]),
        ExecuteProcess(cmd=['python3', '/opt/t5/cmd_vel_guard.py'], output='screen',
                       on_exit=[Shutdown(reason='T5 command guard exited')]),
        ExecuteProcess(cmd=['python3', '/opt/t5/aruco_node.py'], output='screen',
                       respawn=True, respawn_delay=1.0),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(slam),
            launch_arguments={'use_sim_time': 'true', 'slam_params_file': '/opt/t5/slam_params.yaml'}.items()),
        GroupAction([
            # Both path following and recoveries share one smoothed output.
            SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
            SetRemap(src='velocity_smoother:cmd_vel_smoothed', dst='/t5/cmd_vel_unchecked'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(nav),
                launch_arguments={'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False',
                                  'params_file': '/opt/t5/nav2_params.yaml'}.items()),
        ]),
    ])
