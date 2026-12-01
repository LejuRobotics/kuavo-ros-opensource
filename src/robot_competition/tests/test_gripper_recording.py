"""Compatibility values must preserve closure, source timestamps and validation."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import rospy
from kuavo_msgs.msg import jointCmd
from robot_competition.common.gripper import gripper_message
from robot_competition.common.recording_data import validate_message
from robot_competition.tasks.torque_bridge import TorqueBridge


class GripperRecording(unittest.TestCase):
    def test_open_half_closed_and_left_right_order(self):
        stamp = rospy.Time(10, 123)
        for angles, expected in (([-.4, 0.], [0., 1.]), ([-.2, -.1], [.5, .75]),
                                 ([-.41, .001], [0., 1.])):
            for topic, scale in (('/gripper/state', .8), ('/gripper/command', 255.)):
                msg = gripper_message(stamp, angles, scale)
                np.testing.assert_allclose(np.array(msg.position) / scale, expected)
                self.assertEqual(msg.header.stamp, stamp)
                self.assertEqual(msg.velocity, [])
                self.assertEqual(msg.effort, [])
                validate_message(topic, msg)

    def test_invalid_feedback_is_rejected(self):
        for angles in ([0.], [0., float('nan')], [float('inf'), 0.]):
            with self.assertRaises(ValueError):
                gripper_message(rospy.Time(10), angles, .8)
        msg = gripper_message(rospy.Time(10), [0., 0.], .8)
        msg.position[0] = .81
        with self.assertRaises(ValueError):
            validate_message('/gripper/state', msg)

    def test_only_validated_command_publishes_actual_target(self):
        bridge = TorqueBridge.__new__(TorqueBridge)
        from robot_competition.tasks.conveyor import JOINT_NAMES
        bridge.names = JOINT_NAMES
        bridge.dexterous = False
        bridge.timing = Mock()
        bridge.scene = SimpleNamespace(torque_limits=np.ones(30))
        bridge.env = SimpleNamespace(error=None, stop=Mock())
        bridge.command_lock = threading.Lock()
        bridge.command_age_max = 0.
        bridge.gripper_command_pub = Mock()
        msg = jointCmd()
        msg.header.stamp = rospy.Time(10)
        msg.header.frame_id = 'competition_final_tau_v1'
        msg.joint_q = [0.] * 28 + [-.4, -.2]
        for name in ('joint_v', 'tau', 'joint_kp', 'joint_kd'):
            setattr(msg, name, [0.] * 30)
        msg.tau_max = msg.tau_ratio = [1.] * 30
        msg.control_modes = [2] * 30
        with patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
            bridge.command(msg)
            bridge.gripper_command_pub.publish.assert_called_once()
            encoded = bridge.gripper_command_pub.publish.call_args[0][0]
            self.assertEqual(encoded.header.stamp, msg.header.stamp)
            np.testing.assert_allclose(encoded.position, [0., 127.5])
            self.assertIsNone(bridge.env.error)
            msg.tau[0] = 2.
            bridge.command(msg)
            self.assertEqual(bridge.gripper_command_pub.publish.call_count, 1)
            self.assertIsNotNone(bridge.env.error)


if __name__ == '__main__':
    unittest.main()
