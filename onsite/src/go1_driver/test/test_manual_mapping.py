"""Exercise the ROS entry point against a loopback high-level controller."""

import os
import socket
import struct
import subprocess
import sys
import time

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('ucl.highCmd')
import rclpy
from geometry_msgs.msg import Twist
from ucl.common import genCrc


@pytest.mark.parametrize('loss', ['operator', 'feedback'])
def test_manual_mapping_loopback(loss, monkeypatch):
    from rclpy.context import Context
    from rclpy.node import Node

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    domain = 180 + os.getpid() % 30
    context = Context()
    context.init(domain_id=domain)
    pub_node = Node('mapping_test_operator', context=context)
    publisher = pub_node.create_publisher(Twist, '/cmd_vel', 1)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    response = bytearray(1087)
    response[:2] = bytes.fromhex('feef')
    response[885] = 1
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as controller:
        controller.bind(('127.0.0.1', 8082))
        controller.settimeout(0.01)
        proc = subprocess.Popen([
            sys.executable, '-c', 'from go1_driver.manual_mapping import main; raise SystemExit(main())',
            '--ros-args', '-p', 'enable_motion:=true', '-p', 'local_ip:=127.0.0.1',
            '-p', 'peer_ip:=127.0.0.1', '-p', 'local_port:=0',
        ], env=env)
        try:
            end = time.monotonic() + 15
            stand_at = first_walk = stopped = next_command = None
            modes = set()
            while time.monotonic() < end and proc.poll() is None:
                now = time.monotonic()
                if (not first_walk or loss == 'feedback') and (next_command is None or now >= next_command):
                    message = Twist()
                    if stand_at and now - stand_at > 3.2:
                        message.linear.x, message.angular.z = 0.18, -0.15
                    publisher.publish(message)
                    next_command = now + 0.04
                try:
                    wire, sender = controller.recvfrom(1024)
                except socket.timeout:
                    continue
                assert len(wire) == 129 and wire[-4:] == genCrc(wire[:-5])
                mode = wire[22]
                modes.add(mode)
                velocity = struct.unpack_from('<fff', wire, 53)
                if mode == 1 and stand_at is None:
                    stand_at = now
                if any(velocity):
                    assert mode == 2 and wire[23] == 1
                    assert velocity == pytest.approx((0.18, 0, -0.15))
                    assert stopped is None
                    first_walk = first_walk or now
                elif first_walk and mode == 2:
                    stopped = stopped or now
                if loss == 'operator' or first_walk is None:
                    controller.sendto(response, sender)
            # The final stop datagram can still be queued after the process exits.
            if first_walk and stopped is None:
                wire, _ = controller.recvfrom(1024)
                assert wire[22] == 2 and struct.unpack_from('<fff', wire, 53) == (0, 0, 0)
                stopped = time.monotonic()
            assert proc.poll() == 1 and modes == {0, 1, 2}
            assert first_walk and stopped and 0 < stopped - first_walk < 0.40
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()
            pub_node.destroy_node()
            context.shutdown()
