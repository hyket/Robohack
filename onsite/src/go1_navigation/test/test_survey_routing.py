"""Inspect the actual Nav2 action graph before any sensor or operator input."""
import signal
import subprocess
import time

import rclpy
from rclpy.action.graph import get_action_server_names_and_types_by_node


def test_survey_owns_operator_goal(tmp_path):
    (tmp_path / 'map.pgm').write_bytes(b'P5\n20 20\n255\n' + bytes([254]) * 400)
    map_file = tmp_path / 'map.yaml'
    map_file.write_text('image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\n'
                        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    route = tmp_path / 'views.csv'
    route.write_text('x,y,yaw\n0.5,0.5,0\n')
    launch = subprocess.Popen([
        'ros2', 'launch', 'go1_navigation', 'onsite_map.launch.py', 'mode:=navigate',
        f'map:={map_file}', f'survey_route:={route}', 'robot_radius:=0.30',
        'laser_offset:=[0.18,-0.03,0.12]',
    ])
    rclpy.init()
    probe = rclpy.create_node('survey_graph_test')
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            assert launch.poll() is None, 'Navigation launch exited'
            owners = {}
            for name, namespace in probe.get_node_names_and_namespaces():
                if name in ('bt_navigator', 'go1_wall_survey'):
                    for action, _ in get_action_server_names_and_types_by_node(probe, name, namespace):
                        owners.setdefault(action, set()).add(name)
            listeners = {info.node_name for info in probe.get_subscriptions_info_by_topic('/goal_pose')}
            if (owners.get('/navigate_to_pose') == {'go1_wall_survey'}
                    and owners.get('/go1_navigation/navigate_leg') == {'bt_navigator'}
                    and listeners == {'go1_wall_survey'}):
                return
            rclpy.spin_once(probe, timeout_sec=0.1)
        raise AssertionError(f'Unexpected goal routing: {owners}, RViz subscribers: {listeners}')
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
        launch.wait(timeout=20)
