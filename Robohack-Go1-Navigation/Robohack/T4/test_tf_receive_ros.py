"""Test TF filtering with ROS CDR messages. Run after sourcing ROS."""
import unittest
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from rclpy.serialization import serialize_message
from tf_receive import body_transforms


def transform(parent,child):
    t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child
    t.header.stamp.sec=123;t.header.stamp.nanosec=456
    t.transform.translation.x=1.234;t.transform.rotation.w=1.
    return t


class Tests(unittest.TestCase):
    def test_mixed_batch_preserves_pose_and_stamp(self):
        target=transform('odom','trunk')
        data=serialize_message(TFMessage(transforms=[transform('trunk','FL_hip'),target,transform('FL_hip','FL_thigh')]))
        self.assertEqual(body_transforms(data),(target,))

    def test_empty_and_joint_only(self):
        for transforms in [[],[transform('trunk','FL_hip')],[transform('some_odom','trunk')],[transform('odom','some_trunk')]]:
            self.assertEqual(body_transforms(serialize_message(TFMessage(transforms=transforms))),())

    def test_multiple_body_transforms_preserved(self):
        t=transform('odom','trunk')
        self.assertEqual(body_transforms(serialize_message(TFMessage(transforms=[t,t]))),(t,t))


if __name__=='__main__':
    unittest.main()
