import unittest

from attempt_bag import REQUIRED, check_topics


class TestRecordedTopics(unittest.TestCase):
    def setUp(self):
        self.entries = [
            {'topic_metadata': {'name': name, 'type': msg_type}, 'message_count': 1}
            for name, msg_type in REQUIRED.items()
        ]

    def test_complete_metadata(self):
        self.assertEqual(check_topics(self.entries), dict.fromkeys(REQUIRED, 1))

    def test_missing_empty_or_wrong_type(self):
        with self.assertRaises(ValueError):
            check_topics(self.entries[1:])
        self.entries[0]['message_count'] = 0
        with self.assertRaises(ValueError):
            check_topics(self.entries)
        self.entries[0]['message_count'] = 1
        self.entries[0]['topic_metadata']['type'] = 'std_msgs/msg/String'
        with self.assertRaises(ValueError):
            check_topics(self.entries)
