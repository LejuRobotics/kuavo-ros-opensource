"""Task3 declares SDK identity before handover; gripper tasks clear stale identity."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from robot_competition.tasks.task3 import Environment, BipedEnvironment


class Task3SdkIdentity(unittest.TestCase):
    def test_startup_publishes_identity_before_controller_and_clears_stale_type(self):
        import tempfile
        import numpy as np
        from robot_competition.tasks import torque_bridge
        params = {}
        class LaunchReached(Exception):
            pass
        def set_param(key, value):
            params[key] = value
        with tempfile.TemporaryDirectory() as directory:
            bridge = torque_bridge.TorqueBridge.__new__(torque_bridge.TorqueBridge)
            bridge.names = []
            bridge.scene = SimpleNamespace(head_first_moments=lambda: [],
                finger_ranges=np.ones(20), torque_limits=np.ones(48), version=100049)
            bridge.env = SimpleNamespace(run_dir=Path(directory), mode="eval", guard=Mock())
            with patch.object(torque_bridge.rospy, "set_param", side_effect=set_param), \
                 patch.object(torque_bridge.rospy, "get_param", side_effect=lambda k,d=None: params.get(k,d)), \
                 patch.object(torque_bridge.rospy, "has_param", side_effect=lambda k:k in params), \
                 patch.object(torque_bridge.rospy, "delete_param", side_effect=lambda k:params.pop(k)), \
                 patch.object(torque_bridge.subprocess, "Popen", side_effect=LaunchReached):
                for dexterous in (True, True, False, False):
                    bridge.dexterous = dexterous
                    with self.assertRaises(LaunchReached):
                        bridge.launch()
                    bridge.log.close()
                    self.assertEqual(params.get("/end_effector_type"), "qiangnao" if dexterous else None)

    def test_invalid_identity_never_hands_over_control(self):
        env = Environment.__new__(Environment)
        for value in (None, "", "lejuclaw"):
            env.rospy = SimpleNamespace(get_param=Mock(return_value=value))
            with patch.object(BipedEnvironment, "handover") as handover:
                with self.assertRaisesRegex(RuntimeError, "end_effector_type"):
                    env.handover()
                handover.assert_not_called()

    def test_valid_identity_uses_existing_handover(self):
        env = Environment.__new__(Environment)
        env.rospy = SimpleNamespace(get_param=Mock(return_value="qiangnao"))
        with patch.object(BipedEnvironment, "handover", return_value=True) as handover:
            self.assertIs(env.handover(), True)
            handover.assert_called_once_with()
        env.rospy.get_param.assert_called_once_with("/end_effector_type", None)


if __name__ == "__main__":
    unittest.main()
