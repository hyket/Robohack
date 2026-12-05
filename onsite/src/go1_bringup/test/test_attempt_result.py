import unittest

from attempt_result import completed_attempt


def snapshot(active, ids=(), number=1):
    return {'attempt': number, 'active': active, 'ids': list(ids)}


class TestAttemptResult(unittest.TestCase):
    def test_existing_format_and_retained_previous_result(self):
        events = [snapshot(False, [5], 3), snapshot(True, number=4),
                  snapshot(True, [7], 4), snapshot(False, [7], 4)]
        self.assertEqual(completed_attempt(events), (4, [7]))

    def test_empty_attempt(self):
        self.assertEqual(completed_attempt([snapshot(True), snapshot(False)]), (1, []))

    def test_rejects_incomplete_and_mixed_attempts(self):
        for events in (
            [], [snapshot(False)], [snapshot(True)],
            [snapshot(True, [5]), snapshot(False, [5])],
            [snapshot(True), snapshot(True, [5]), snapshot(False)],
            [snapshot(True), snapshot(False, number=2)],
            [snapshot(True), snapshot(False), snapshot(True), snapshot(False)],
            [snapshot(True), snapshot(True), snapshot(False)],
        ):
            with self.subTest(events=events), self.assertRaises(ValueError):
                completed_attempt(events)
