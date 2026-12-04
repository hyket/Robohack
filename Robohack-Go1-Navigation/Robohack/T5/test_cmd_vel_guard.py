"""Exercise the guard with a slow simulation clock and a repeating smoother."""
from unittest.mock import Mock, patch

import rclpy
from geometry_msgs.msg import Twist

from cmd_vel_guard import CommandGuard


def main():
    rclpy.init()
    guard = CommandGuard()
    guard.now = Mock(return_value=1.0)
    guard.publisher = Mock()
    command = Twist()
    command.linear.x = 0.1
    try:
        with patch('cmd_vel_guard.time.monotonic') as wall:
            def tick(sim_time, wall_time, correction=None):
                guard.now.return_value = sim_time
                wall.return_value = wall_time
                guard.scan_stamp = guard.odom_stamp = sim_time
                guard.correction_stamp = sim_time if correction is None else correction
                guard.on_command(command)
                guard.tick()
                return guard.publisher.publish.call_args.args[0].linear.x

            wall.return_value = 10.0
            guard.on_source(command)
            assert tick(1.0, 10.0) == 0.1
            for i in range(1, 21):
                result = tick(1.0 + i * 0.01, 10.0 + i * 0.1)
                if i > 5:
                    assert result == 0.0, 'Smoother repetitions must not extend source freshness'

            guard.now.return_value = 1.21
            guard.on_source(command)
            assert tick(1.21, 12.1) == 0.1
            assert tick(1.21, 12.7) == 0
            guard.on_source(command)  # Publishes while the clock is still paused.
            assert tick(1.22, 12.8) == 0
            guard.now.return_value = 1.23
            guard.on_source(command)
            assert tick(1.23, 12.9) == 0.1
            assert tick(1.24, 13.0, correction=0.90) == 0, 'Raw scans alone cannot keep odometry fresh'
            guard.now.return_value = 1.25
            guard.on_source(command)
            assert tick(1.25, 13.1) == 0.1
            assert tick(0.99, 13.2) == 0
            assert tick(1.25, 13.3) == 0, 'Rollback must clear the old command even when /clock catches up'
    finally:
        guard.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
