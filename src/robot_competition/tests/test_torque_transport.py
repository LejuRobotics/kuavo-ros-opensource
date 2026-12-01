"""Command reception must not queue behind the physics/IK lock."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy
from kuavo_msgs.msg import jointCmd
from robot_competition.tasks.torque_bridge import TorqueBridge


class TorqueTransport(unittest.TestCase):
    def setUp(self):
        self.bridge = TorqueBridge.__new__(TorqueBridge)
        from robot_competition.tasks.conveyor import JOINT_NAMES
        self.bridge.names = JOINT_NAMES
        self.bridge.dexterous = False
        b = self.bridge
        b.timing = Mock()
        b.gripper_command_pub = Mock()
        from pathlib import Path
        b.env = SimpleNamespace(mode="eval", lock=threading.Lock(), stop=threading.Event(), error=None, run_dir=Path("/nonexistent-test-run"))
        b.scene = SimpleNamespace(torque_limits=np.full(30, 10.), command_torque=Mock())
        b.command_lock = threading.Lock()
        b.pending_command = None
        b.command_age_max = 0.
        b.started = False
        b.waiting_for_start = False
        b.feedback = Mock()
        self.clock = patch.object(rospy.Time, "now", return_value=rospy.Time(100))
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def message(self, seq=1, tau=1.):
        msg = jointCmd()
        msg.header.seq, msg.header.stamp = seq, rospy.Time(100)
        msg.header.frame_id = "competition_final_tau_v1"
        msg.joint_q = msg.joint_v = msg.joint_kp = msg.joint_kd = [0.] * 30
        msg.tau, msg.tau_max, msg.tau_ratio = [tau] * 30, [10.] * 30, [1.] * 30
        msg.control_modes = [2] * 30
        return msg

    def test_receiver_does_not_wait_for_scene_lock_and_step_consumes_latest(self):
        b = self.bridge
        with b.env.lock:
            thread = threading.Thread(target=b.command, args=(self.message(),))
            thread.start()
            thread.join(timeout=.5)
            completed = not thread.is_alive()
        thread.join(timeout=1)
        self.assertTrue(completed, "torque reception blocked behind physics")
        b.scene.command_torque.assert_not_called()
        b.command(self.message(seq=2, tau=2.))
        b.tick()
        np.testing.assert_array_equal(b.scene.command_torque.call_args.args[0], np.full(30, 2.))
        self.assertEqual(b.command_seq, 2)
        self.assertEqual(b.command_stamp, rospy.Time(100).to_nsec())
        self.assertIsNone(b.pending_command)
        b.tick()
        self.assertEqual(b.scene.command_torque.call_count, 1)

    def test_command_arriving_during_step_is_mapped_to_next_step(self):
        b = self.bridge
        b.started = b.policy_received = True
        b.steps = 1
        b.step_cost_total = b.step_cost_max = 0.
        b.applied_commands = []
        b.applied = Mock()
        b.scene.running = True
        b.scene.data = SimpleNamespace(time=1.)
        b.scene.step = Mock(side_effect=lambda: b.command(self.message(seq=2, tau=2.)))
        b.command(self.message(seq=1))
        b.tick()
        self.assertEqual(b.applied_commands[-1][0], 1)
        self.assertEqual(b.command_seq, 1)
        b.scene.step.side_effect = None
        b.tick()
        self.assertEqual(b.applied_commands[-1][0], 2)
        np.testing.assert_array_equal(b.scene.command_torque.call_args.args[0], np.full(30, 2.))

    def test_task3_does_not_catch_up_with_unbounded_reuse_of_old_torque(self):
        b = self.bridge
        b.started = b.policy_received = True
        b.steps = 1
        b.step_cost_total = b.step_cost_max = 0.
        b.applied_commands = []
        b.applied = Mock()
        b.scene.running = True
        b.scene.data = SimpleNamespace(time=1.)
        b.scene.step = Mock()
        b.scene.max_steps_per_command = 1
        b.command(self.message(seq=1))
        for _ in range(5):
            b.tick()
        self.assertEqual(b.scene.step.call_count, 1)
        self.assertEqual(len(b.applied_commands), 1)
        b.command(self.message(seq=2, tau=2.))
        b.tick()
        self.assertEqual(b.scene.step.call_count, 2)
        self.assertEqual(b.applied_commands[-1][0], 2)
        b.received -= .2
        with self.assertRaisesRegex(RuntimeError, "interrupted"):
            b.tick()

    def test_initialization_step_limit_and_task_runtime_policy(self):
        b = self.bridge
        b.started = b.policy_received = True
        b.steps = 1
        b.step_cost_total = b.step_cost_max = 0.
        b.applied_commands = []
        b.applied = Mock()
        b.scene.running = False
        b.scene.data = SimpleNamespace(time=1.)
        b.scene.step = Mock()
        for task_id, runtime_limit in ((1, 0), (2, 0), (3, 1)):
            with self.subTest(task_id=task_id):
                b.scene.max_steps_per_command = runtime_limit
                b.waiting_for_start = True
                b.scene.step.reset_mock()
                b.command(self.message())
                for _ in range(5):
                    b.tick()
                self.assertEqual(b.scene.step.call_count, 1)
                b.waiting_for_start = False
                for _ in range(3):
                    b.tick()
                self.assertEqual(b.scene.step.call_count, 1 if runtime_limit else 4)
                b.command(self.message(seq=2))
                b.tick()
                self.assertEqual(b.command_seq, 2)
        b.waiting_for_start = True
        b.received -= .2
        with self.assertRaisesRegex(RuntimeError, "interrupted"):
            b.tick()

    def test_invalid_torque_stops_without_queueing_or_clipping(self):
        for tau in (float("nan"), 11.):
            self.bridge.command(self.message(tau=tau))
            self.assertTrue(self.bridge.env.stop.is_set())
            self.assertIsNone(self.bridge.pending_command)
            self.bridge.scene.command_torque.assert_not_called()

    def test_nonfinite_target_and_limit_fields_are_still_rejected(self):
        for field in ("joint_q", "joint_v", "tau_max", "tau_ratio"):
            for value in (float("nan"), float("inf")):
                with self.subTest(field=field, value=value):
                    self.bridge.pending_command = None
                    self.bridge.env.error = None
                    self.bridge.env.stop.clear()
                    msg = self.message()
                    values = list(getattr(msg, field))
                    values[0] = value
                    setattr(msg, field, values)
                    self.bridge.command(msg)
                    self.assertTrue(self.bridge.env.stop.is_set())
                    self.assertIsNone(self.bridge.pending_command)

    def test_stale_command_stops_before_queueing(self):
        msg = self.message()
        msg.header.stamp = rospy.Time(99)
        self.bridge.command(msg)
        self.assertTrue(self.bridge.env.stop.is_set())
        self.assertIsNone(self.bridge.pending_command)


if __name__ == "__main__":
    unittest.main()
