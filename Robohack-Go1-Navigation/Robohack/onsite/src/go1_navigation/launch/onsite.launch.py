"""Run the onsite stack with either physical sensors or the public Gazebo course."""
from copy import deepcopy
import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from nav2_common.launch import RewrittenYaml


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
    )


def survey_tree(template, route_csv):
    """Use the existing Nav2 behavior for every leg of an optional survey route."""
    tree = ElementTree.parse(template)
    main = tree.find('BehaviorTree')
    leg_template = main[0]
    main.remove(leg_template)
    route = ElementTree.SubElement(main, 'Sequence', {'name': 'SurveyThenFinish'})
    with Path(route_csv).open(newline='', encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != ['x', 'y', 'yaw']:
            raise ValueError('Survey route CSV header must be x,y,yaw')
        for row in reader:
            try:
                values = {key: float(row[key]) for key in ('x', 'y', 'yaw')}
                valid = None not in row and all(map(math.isfinite, values.values()))
            except (TypeError, ValueError):
                valid = False
            if not valid:
                raise ValueError(f'Invalid survey waypoint at CSV line {reader.line_num}')
            ElementTree.SubElement(route, 'SurveyPose', {
                **{key: str(value) for key, value in values.items()}, 'pose': '{survey_goal}',
            })
            ElementTree.SubElement(route, 'ResetNavigationPath', {'path': '{path}'})
            optional_leg = ElementTree.SubElement(route, 'ForceSuccess')
            survey_leg = ElementTree.SubElement(optional_leg, 'Sequence')
            leg = deepcopy(leg_template)
            for node in leg.iter():
                if node.get('goal') == '{goal}':
                    node.set('goal', '{survey_goal}')
            survey_leg.append(leg)
            ElementTree.SubElement(survey_leg, 'Wait', {'wait_duration': '2'})
    if not len(route):
        raise ValueError('Survey route CSV contains no waypoints')
    ElementTree.SubElement(route, 'ResetNavigationPath', {'path': '{path}'})
    route.append(leg_template)
    return tree


def setup(context):
    share = Path(get_package_share_directory('go1_navigation'))
    config = share / 'config'
    mode = LaunchConfiguration('mode').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    simulation = use_sim_time == 'true'
    laser_offset = LaunchConfiguration('laser_offset').perform(context)
    map_file = LaunchConfiguration('map').perform(context)
    survey_route = LaunchConfiguration('survey_route').perform(context)
    if mode == 'course' and not simulation:
        raise RuntimeError('Course mode requires use_sim_time:=true')
    if mode == 'navigate' and not Path(map_file).is_file():
        raise RuntimeError('Navigate mode requires map:=/absolute/path/to/map.yaml')
    if not laser_offset:
        if not simulation:
            raise RuntimeError('Physical Go1 requires its measured laser_offset:=[x,y,z]')
        laser_offset = '[0.22, 0.0, 0.11]'
    odometry = ExecuteProcess(
        cmd=[sys.executable, str(share / 'runtime' / 'node.py'), '--ros-args',
             '-p', f'use_sim_time:={use_sim_time}', '-p', f'laser_offset:={laser_offset}'],
        additional_env={'ROBOHACK_ONSITE': '1'},
        output='screen', on_exit=[Shutdown(reason='Go1 odometry exited')],
    )
    actions = [odometry]
    if mode in ('mapping', 'course'):
        slam_params = RewrittenYaml(
            source_file=str(config / 'slam_params.yaml'),
            param_rewrites={'use_sim_time': use_sim_time}, convert_types=True,
        )
        actions.append(GroupAction([
            include('slam_toolbox', 'online_async_launch.py',
                    use_sim_time=use_sim_time, slam_params_file=slam_params),
        ]))
    if mode == 'mapping':
        if survey_route:
            raise RuntimeError('survey_route is only supported in navigate and course modes')
        return actions

    if mode == 'navigate':
        localization_params = RewrittenYaml(
            source_file=str(config / 'localization.yaml'),
            param_rewrites={'use_sim_time': use_sim_time}, convert_types=True,
        )
        actions.append(GroupAction([
            include('nav2_bringup', 'localization_launch.py', map=map_file,
                    params_file=localization_params, use_sim_time=use_sim_time,
                    autostart='true', use_composition='False'),
        ]))
    if simulation:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(share / 'runtime' / 'aruco_node.py')],
            output='screen', respawn=True, respawn_delay=1.0,
        ))

    behavior_tree = config / 'navigate_to_pose.xml'
    if survey_route:
        survey = survey_tree(behavior_tree, survey_route)
        runtime = TemporaryDirectory(prefix='go1-navigation-')
        behavior_tree = Path(runtime.name) / 'survey.xml'
        survey.write(behavior_tree, encoding='utf-8')
        actions.insert(0, RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _context: runtime.cleanup()),
        ])))
    nav_params = RewrittenYaml(
        source_file=str(config / 'nav2_params.yaml'),
        param_rewrites={
            'use_sim_time': use_sim_time,
            'default_nav_to_pose_bt_xml': str(behavior_tree),
        },
        convert_types=True,
    )
    guard = ExecuteProcess(
        cmd=[sys.executable, str(share / 'runtime' / 'cmd_vel_guard.py'),
             '--ros-args', '-p', f'use_sim_time:={use_sim_time}'],
        additional_env={'ROBOHACK_ONSITE': '1'},
        output='screen', on_exit=[Shutdown(reason='Go1 command guard exited')],
    )
    return actions + [
        guard,
        GroupAction([
            SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
            SetRemap(src='velocity_smoother:cmd_vel_smoothed', dst='/t5/cmd_vel_unchecked'),
            include('nav2_bringup', 'navigation_launch.py', params_file=nav_params,
                    use_sim_time=use_sim_time, autostart='true', use_composition='False'),
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['mapping', 'navigate', 'course']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('laser_offset', default_value='',
                              description='Measured lidar XYZ in trunk, in metres'),
        DeclareLaunchArgument('map', default_value='', description='Saved occupancy map YAML'),
        DeclareLaunchArgument('survey_route', default_value='',
                              description='Optional CSV of wall-view poses in map: x,y,yaw'),
        OpaqueFunction(function=setup),
    ])
