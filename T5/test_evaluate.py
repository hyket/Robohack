from contextlib import redirect_stderr
from io import StringIO
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from T5.contact_journal import ContactJournal
from T5.evaluate import GazeboContacts, action_start_times
from T5.evaluation_metrics import (
    STEP_NS, ContactTracker, PoseTracker, contact_sample, detection_ids, marker_points, pose_error,
)


PAIR = ('course_cylinder_0::link::collision', 'go1::RR_foot::RR_foot_collision')


def contact(left, right, forces):
    wrench = ''.join(
        '  wrench {\n'
        f'    body_1_wrench {{\n      force {{\n        x: {x}\n        y: {y}\n        z: {z}\n      }}\n    }}\n'
        f'    body_2_wrench {{\n      force {{\n        x: {-x}\n        y: {-y}\n        z: {-z}\n      }}\n    }}\n'
        '  }\n'
        for x, y, z in forces
    )
    return f'contact {{\n  collision1: "{left}"\n  collision2: "{right}"\n{wrench}}}\n'


class ContactTest(unittest.TestCase):
    def test_force_sum_and_contact_pairs(self):
        cylinder, foot = PAIR
        floor = 'ground_plane::link::collision'
        calf = 'go1::RR_calf::RR_calf_collision'
        timestamp = 'time {\n  sec: 2\n  nsec: 1000000\n}\n'
        samples = (
            contact(cylinder, foot, [(3, 0, 0), (0, 4, 0)]),
            contact(foot, floor, [(100, 0, 0)]),
            contact(calf, foot, [(100, 0, 0)]),
            contact(floor, calf, [(0, 0, 6)]),
        )
        stamp, forces = contact_sample(''.join(samples) + timestamp)
        self.assertEqual(stamp, 2_001_000_000)
        self.assertEqual(forces, {PAIR: 7.0, tuple(sorted((floor, calf))): 6.0})
        self.assertEqual(contact_sample(timestamp)[1], {})

    def test_force_uses_robot_wrench_when_other_side_is_zero(self):
        message = contact(PAIR[0], PAIR[1], [(3, 4, 0)])
        message = message.replace('        x: 3\n        y: 4', '        x: 0\n        y: 0')
        self.assertEqual(contact_sample(message + 'time {\n  sec: 0\n  nsec: 0\n}\n')[1], {PAIR: 5.0})

    def test_continuous_force_and_subthreshold_reset(self):
        tracker = ContactTracker()
        tracker.started = STEP_NS
        tracker.observe(0, {})
        for step in range(1, 21):
            tracker.observe(step * STEP_NS, {PAIR: 4.99 if step == 19 else 5.0})
        self.assertEqual(tracker.report(20 * STEP_NS)['status'], 'clear')
        for step in range(21, 40):
            tracker.observe(step * STEP_NS, {PAIR: 5.0})
        report = tracker.report(39 * STEP_NS)
        self.assertEqual(report['status'], 'violation')
        self.assertEqual(report['violations'][0]['started_ns'], 19 * STEP_NS)

    def test_contact_duration_clips_both_ends_of_the_window(self):
        tracker = ContactTracker()
        tracker.started = STEP_NS
        for step in range(22):
            tracker.observe(step * STEP_NS, {PAIR: 5.0})
        self.assertEqual(tracker.report(20 * STEP_NS)['status'], 'clear')
        self.assertEqual(tracker.report(21 * STEP_NS)['status'], 'violation')
        self.assertEqual(tracker.report(21 * STEP_NS - 1)['status'], 'clear')

    def test_missing_step_leaves_safety_unverified(self):
        tracker = ContactTracker()
        tracker.started = STEP_NS
        for step in (*range(11), *range(12, 31)):
            tracker.observe(step * STEP_NS, {PAIR: 6.0})
        report = tracker.report(30 * STEP_NS)
        self.assertEqual(report['status'], 'unverified')
        self.assertEqual(report['first_missing_step_ns'], 11 * STEP_NS)

    def test_transport_detects_violations_without_confirming_clearance(self):
        with patch('T5.evaluate.subprocess.Popen', side_effect=OSError), redirect_stderr(StringIO()):
            contacts = GazeboContacts('course_w10')
        contacts.start(STEP_NS)
        for step in range(25):
            message = contact('ground_plane::link::collision', 'other_robot::calf::collision', [(6, 0, 0)])
            contacts.record(message + f'time {{\n  sec: 0\n  nsec: {step * STEP_NS}\n}}\n')
        report = contacts.report(24 * STEP_NS)
        self.assertEqual(report['status'], 'unverified')
        self.assertFalse(report['complete'])
        self.assertEqual(report['parse_errors'], 0)
        self.assertIsNone(report['first_missing_step_ns'])

        for step in range(25, 45):
            message = contact(*PAIR, [(6, 0, 0)])
            contacts.record(message + f'time {{\n  sec: 0\n  nsec: {step * STEP_NS}\n}}\n')
        report = contacts.report(44 * STEP_NS)
        self.assertEqual(report['status'], 'violation')
        self.assertEqual(report['violations'][0]['qualified_ns'], 44 * STEP_NS)


class JournalTest(unittest.TestCase):
    def report(self, samples, first, last):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, 'contacts.tsv')
            path.write_text('t5-contacts-v1\tcourse_w10\t1000000\n' + ''.join(
                f'{step * STEP_NS}\t{data}\n' for step, data in samples))
            journal = ContactJournal(path, 'course_w10')
            self.assertTrue(journal.received_sample())
            journal.start(first * STEP_NS)
            return journal.report(last * STEP_NS)

    def test_goal_and_later_terminal_windows(self):
        loaded_pair = '1\t' + '\t'.join(PAIR) + '\t5'
        samples = [(step, '2' if step < 3 else loaded_pair) for step in range(25)]
        goal = self.report(samples, 0, 21)
        self.assertEqual((goal['status'], goal['frames'], goal['missing_frames']), ('clear', 22, 0))
        end = self.report(samples, 0, 24)
        self.assertEqual(end['violations'][0]['qualified_ns'], 22 * STEP_NS)
        self.assertTrue(end['complete'])

    def test_only_exact_valid_samples_cover_a_window(self):
        for bad in (None, '-1', '1\tleft\tright\tnan'):
            samples = [(step, '1' if step != 12 else bad) for step in range(25)]
            report = self.report([(s, d) for s, d in samples if d is not None], 1, 24)
            self.assertEqual(report['status'], 'unverified')
            self.assertEqual((report['missing_frames'], report['first_missing_step_ns']), (1, 12 * STEP_NS))
        self.assertEqual(self.report([(s, '0') for s in range(25)], 1, 24)['status'], 'unverified')
        # A dropped step before action acceptance has no bearing on the action window.
        self.assertEqual(self.report([(s, '1') for s in range(9, 25)], 10, 24)['status'], 'clear')


class CriterionTest(unittest.TestCase):
    def test_action_start_preserves_source_stamp_when_clock_lags(self):
        accepted_ns, observed_ns = 50 * STEP_NS, 10 * STEP_NS
        times = action_start_times(accepted_ns, observed_ns)
        self.assertEqual(times, {
            'sim_ns': accepted_ns, 'accepted_sim_ns': accepted_ns, 'observed_sim_ns': observed_ns,
        })
        self.assertEqual(action_start_times(0, observed_ns)['sim_ns'], observed_ns)

        tracker = ContactTracker()
        tracker.started = times['sim_ns']
        for step in range(81):
            tracker.observe(step * STEP_NS, {PAIR: 6.0} if 10 <= step < 30 else {})
        self.assertEqual(tracker.report(80 * STEP_NS)['status'], 'clear')

    def test_pose_report_uses_window_and_source_stamp_order(self):
        tracker = PoseTracker((0.0, 0.0, 0.0))
        tracker.observe(0, 100 * STEP_NS, (0.0, 0.0, 0.0))
        tracker.observe(0, 50 * STEP_NS, (1.0, 0.0, 0.0))
        report = tracker.report(75 * STEP_NS, 0)
        self.assertTrue(report['pose_coverage'])
        self.assertEqual(report['goal_points'], 0)
        self.assertEqual(report['final_pose']['sim_ns'], 50 * STEP_NS)
        self.assertEqual(tracker.report(100 * STEP_NS, 0)['goal_points'], 15)

    def test_yaw_wraparound(self):
        distance, yaw = pose_error((0.3, 0.4, math.radians(175)), (0, 0, math.radians(-175)))
        self.assertAlmostEqual(distance, 0.5)
        self.assertAlmostEqual(math.degrees(yaw), 10)

    def test_marker_thresholds_and_duplicate_ids(self):
        for total, half, eighty_percent in ((19, 10, 16), (21, 11, 17)):
            with self.subTest(total=total):
                self.assertEqual(marker_points(half - 1, total), 0)
                self.assertEqual(marker_points(half, total), 5)
                self.assertEqual(marker_points(eighty_percent - 1, total), 5)
                self.assertEqual(marker_points(eighty_percent, total), 12)
        self.assertEqual(detection_ids('{"ids": [3, 7, 3]}'), {3, 7})
        for data in ('{}', '{"ids": [true]}', '{"ids": [50]}', '{"ids": ["3"]}'):
            with self.subTest(data=data), self.assertRaises(ValueError):
                detection_ids(data)


if __name__ == '__main__':
    unittest.main()
