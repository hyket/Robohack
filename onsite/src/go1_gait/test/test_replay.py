import math
import unittest

from go1_gait.core import Gait
from go1_gait.replay import receive_event, replay


MS = 1_000_000
START = 1_990 * MS
JOINT_NAMES = tuple(
    f"{leg}_{joint}_joint"
    for leg in ("FR", "FL", "RR", "RL")
    for joint in ("hip", "thigh", "calf")
)
POSITIONS = tuple(-0.5 + index * 0.125 for index in range(12))
VELOCITIES = tuple(-2.0 + index * 0.25 for index in range(12))
ORIENTATION = {"x": -0.5, "y": math.sqrt(0.375), "z": -math.sqrt(0.125), "w": 0.5}


def stamp(time_ns):
    seconds, nanoseconds = divmod(time_ns, 1_000_000_000)
    return {"sec": seconds, "nanosec": nanoseconds}


def event(receive_ms, topic, message):
    return {"time_ns": START + receive_ms * MS, "topic": topic, "message": message}


def joints(receive_ms, stamp_ms, *, positions=POSITIONS, names=JOINT_NAMES):
    return event(
        receive_ms,
        "/joint_states",
        {
            "header": {"stamp": stamp(START + stamp_ms * MS), "frame_id": ""},
            "name": list(names),
            "position": list(positions),
            "velocity": list(VELOCITIES),
            "effort": [],
        },
    )


def imu(receive_ms, stamp_ms, *, orientation=ORIENTATION, covariance_start=0):
    return event(
        receive_ms,
        "/imu/data",
        {
            "header": {"stamp": stamp(START + stamp_ms * MS), "frame_id": "imu_link"},
            "orientation": dict(orientation),
            "orientation_covariance": [covariance_start] + [0.0] * 8,
        },
    )


def twist(receive_ms, *, forward=0.25, yaw=-0.5):
    return event(
        receive_ms,
        "/cmd_vel",
        {
            "linear": {"x": forward, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": yaw},
        },
    )


class StatefulPolicy:
    def __init__(self):
        self.calls = []
        self.steps_since_reset = 0

    def step(self, quaternion_wxyz, q, dq, velocity):
        self.steps_since_reset += 1
        self.calls.append(tuple(tuple(value) for value in (quaternion_wxyz, q, dq, velocity)))
        return [position + self.steps_since_reset / 16 for position in q]

    def reset(self):
        self.steps_since_reset = 0


class ReplayTest(unittest.TestCase):
    def assert_target_times(self, targets, expected_ms):
        self.assertEqual(
            [target["time_ns"] for target in targets],
            [START + offset * MS for offset in expected_ms],
        )

    def positions(self, target):
        return target["message"]["points"][0]["positions"]

    def test_decodes_inputs_and_stamps_trajectory_at_each_tick(self):
        policy = StatefulPolicy()
        targets = list(replay([imu(0, 0), twist(0), joints(0, 0), twist(21)], policy))

        self.assert_target_times(targets, (0, 20))
        self.assertEqual(len(policy.calls), 2)
        for target, call in zip(targets, policy.calls):
            quaternion, positions, velocities, velocity = call
            self.assertEqual(len(quaternion), 4)
            for value, component in zip(quaternion, ("w", "x", "y", "z")):
                self.assertAlmostEqual(value, ORIENTATION[component])
            self.assertEqual(positions, POSITIONS)
            self.assertEqual(velocities, VELOCITIES)
            self.assertEqual(velocity, (0.25, 0.0, -0.5))

            self.assertEqual(target["topic"], "/go1/joint_targets")
            message = target["message"]
            self.assertEqual(message["header"], {"stamp": stamp(target["time_ns"]), "frame_id": ""})
            self.assertEqual(message["joint_names"], list(JOINT_NAMES))
            self.assertEqual(len(message["points"]), 1)
            point = message["points"][0]
            self.assertEqual(point["time_from_start"], stamp(0))
            for field in ("velocities", "accelerations", "effort"):
                self.assertEqual(point[field], [])
        self.assertEqual(self.positions(targets[0]), [position + 0.0625 for position in POSITIONS])
        self.assertEqual(self.positions(targets[1]), [position + 0.125 for position in POSITIONS])

    def test_pairs_interleaved_telemetry_by_exact_stamp(self):
        newer_positions = tuple(position + 1.0 for position in POSITIONS)
        older_positions = tuple(position - 1.0 for position in POSITIONS)
        newer_orientation = {**ORIENTATION, "x": 0.5}
        policy = StatefulPolicy()
        events = [
            twist(0),
            joints(0, 0),
            joints(10, 10, positions=newer_positions),
            imu(15, 0),
            imu(30, 10, orientation=newer_orientation),
            imu(40, 0),
            joints(40, 0, positions=older_positions),
            joints(60, 60, positions=older_positions),
        ]

        targets = list(replay(events, policy))

        self.assert_target_times(targets, (20, 40, 60))
        self.assertEqual([call[0][1] for call in policy.calls], [-0.5, 0.5, 0.5])
        self.assertEqual(
            [call[1] for call in policy.calls], [POSITIONS, newer_positions, newer_positions]
        )

    def test_drops_invalid_telemetry_before_using_a_valid_pair(self):
        invalid_imu = imu(0, 0)
        invalid_imu['message']['angular_velocity'] = {'x': math.nan, 'y': 0.0, 'z': 0.0}
        invalid_joints = joints(0, 0)
        invalid_joints['message']['effort'] = [0.0] * 12
        invalid_pairs = {
            "reordered joints": [joints(0, 0, names=JOINT_NAMES[::-1]), imu(0, 0)],
            "short position array": [joints(0, 0, positions=POSITIONS[:-1]), imu(0, 0)],
            "nonfinite position": [joints(0, 0, positions=(math.nan,) + POSITIONS[1:]), imu(0, 0)],
            "missing orientation": [joints(0, 0), imu(0, 0, covariance_start=-1)],
            "nonfinite gyroscope": [joints(0, 0), invalid_imu],
            "unexpected effort": [invalid_joints, imu(0, 0)],
        }
        for scenario, pair in invalid_pairs.items():
            with self.subTest(scenario=scenario):
                policy = StatefulPolicy()
                events = [twist(0), *pair, joints(20, 20), imu(20, 20)]

                targets = list(replay(events, policy))

                self.assert_target_times(targets, (20,))
                self.assertEqual(len(policy.calls), 1)

    def test_telemetry_timeout_ignores_duplicates_and_requires_a_new_pair(self):
        policy = StatefulPolicy()
        events = [
            joints(0, 0),
            imu(0, 0),
            twist(0),
            twist(50),
            joints(80, 0),
            imu(80, 0),
            twist(100),
            joints(120, 120),
            imu(130, 120),
            twist(140),
        ]

        targets = list(replay(events, policy))

        self.assert_target_times(targets, (0, 20, 40, 60, 80, 140))
        self.assertEqual(self.positions(targets[-1]), self.positions(targets[0]))

    def test_twist_times_out_while_telemetry_stays_fresh(self):
        policy = StatefulPolicy()
        events = [joints(0, 0), imu(0, 0), twist(0), twist(10)]
        for receive_ms in range(20, 281, 20):
            events.extend([joints(receive_ms, receive_ms), imu(receive_ms, receive_ms)])
            if receive_ms == 240:
                events.append(twist(240, forward=1e100))
        events.append(twist(280))

        targets = list(replay(events, policy))

        self.assert_target_times(targets, (*range(0, 250, 20), 280))
        self.assertEqual(self.positions(targets[-1]), self.positions(targets[0]))

    def test_zero_twist_stops_targets_and_resets_policy_history(self):
        policy = StatefulPolicy()
        events = [joints(0, 0), imu(0, 0), twist(0), twist(40, forward=0.0, yaw=0.0), twist(60)]

        targets = list(replay(events, policy))

        self.assert_target_times(targets, (0, 20, 60))
        self.assertEqual(self.positions(targets[-1]), self.positions(targets[0]))


class GaitTimingTest(unittest.TestCase):
    def setUp(self):
        self.gait = Gait(StatefulPolicy())

    def receive(self, event, ros_ms, steady_ms):
        receive_event(self.gait, event, START + ros_ms * MS, steady_ms * MS)

    def test_monotonic_clock_expires_stale_half_pair_and_complete_observation(self):
        self.receive(twist(0), 0, 0)
        self.receive(joints(0, 0), 0, 0)
        self.receive(imu(0, 0), 0, 100)
        self.assertIsNone(self.gait.tick(START, 100 * MS))

        self.receive(joints(10, 10), 10, 110)
        self.receive(imu(10, 10), 10, 115)
        self.assertIsNotNone(self.gait.tick(START + 10 * MS, 209 * MS))
        self.assertIsNone(self.gait.tick(START + 10 * MS, 210 * MS))

    def test_monotonic_clock_expires_twist_while_ros_time_advances_slowly(self):
        self.receive(twist(0), 0, 0)
        self.receive(joints(10, 10), 10, 200)
        self.receive(imu(10, 10), 10, 200)
        self.assertIsNotNone(self.gait.tick(START + 10 * MS, 249 * MS))
        self.assertIsNone(self.gait.tick(START + 10 * MS, 250 * MS))

    def test_backward_ros_clock_requires_fresh_telemetry_and_twist(self):
        self.receive(twist(0), 0, 0)
        self.receive(joints(0, 0), 0, 0)
        self.receive(imu(0, 0), 0, 0)
        first = self.gait.tick(START, 0)
        self.assertIsNotNone(first)

        self.assertIsNone(self.gait.tick(START - 10 * MS, 20 * MS))
        self.receive(joints(-10, -10), -10, 20)
        self.receive(imu(-10, -10), -10, 20)
        self.assertIsNone(self.gait.tick(START - 10 * MS, 20 * MS))
        self.receive(twist(30), 0, 30)
        self.assertEqual(self.gait.tick(START, 30 * MS), first)

    def test_invalid_packet_cannot_hide_a_backward_clock_jump(self):
        self.receive(twist(0), 0, 0)
        self.receive(joints(0, 0), 0, 0)
        self.receive(imu(0, 0), 0, 0)
        self.assertIsNotNone(self.gait.tick(START, 0))

        self.receive(imu(-10, -10, covariance_start=-1), -10, 10)
        self.assertIsNone(self.gait.tick(START + 20 * MS, 20 * MS))


if __name__ == "__main__":
    unittest.main()
