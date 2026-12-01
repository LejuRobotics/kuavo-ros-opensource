"""Run inside the competition container with the workspace sourced."""
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from robot_competition.tasks.task1 import Environment
from robot_competition.tasks.conveyor import Scene
from robot_competition.common.evaluation import Evaluation
from robot_competition.common.errors import ScoreWriteError
from robot_competition.common.gripper import gripper_message


class EvalHandover(unittest.TestCase):
    def environment(self, mode="eval"):
        e = Environment.__new__(Environment)
        e.mode, e.external_control, e.accept = mode, True, True
        e.stop, e.lock, e.error = threading.Event(), threading.RLock(), None
        e.scene = SimpleNamespace(running=False, done=False,
            data=SimpleNamespace(qpos=np.array([0.]), qvel=np.array([0.]), time=0.))
        e.bridge = SimpleNamespace(state_stamp=rospy.Time(10))
        e.rospy = Mock()
        return e

    def test_start_after_handover_records_pose_without_requiring_ready_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            e = self.environment()
            e.run_dir = Path(directory)
            e.wait_ready = Mock(side_effect=AssertionError("must not recheck ready pose"))
            e.check = Mock()
            e.readiness = Mock(return_value=(False, {"head_error_deg": 25.}))
            e.before_start()
            self.assertEqual(json.loads((e.run_dir / "start.json").read_text())["readiness"],
                             {"head_error_deg": 25.})
            e.wait_ready.assert_not_called()
            for mode in ("action", "collect"):
                e.mode = mode
                e.wait_ready = Mock(return_value={"head_error_deg": 0.})
                e.before_start()
                e.wait_ready.assert_called_once()

    def test_eval_accepts_before_start_but_not_after_complete_or_fault(self):
        e = self.environment()
        self.assertTrue(e.accepts_commands())
        e.mode = "collect"
        self.assertFalse(e.accepts_commands())
        e.mode = "eval"
        e.scene.done = True
        self.assertFalse(e.accepts_commands())
        e.scene.done = False
        e.stop.set()
        self.assertFalse(e.accepts_commands())

    def test_both_arm_targets_only_when_requested(self):
        scene = Scene.__new__(Scene)
        scene.arm_act = np.arange(14)
        scene.arm_joints = np.arange(14)
        scene.model = SimpleNamespace(jnt_range=np.tile([-1., 1.], (14, 1)))
        scene.targets = np.zeros(14)
        scene.cartesian, scene.cartesian_rotation, scene.ik_targets = {}, {}, {}
        scene.command_arm(np.ones(14)*.2)
        np.testing.assert_allclose(scene.targets[:7], 0.)
        scene.command_arm(np.ones(14)*.3, both=True)
        np.testing.assert_allclose(scene.targets, .3)

    def test_gripper_recording_does_not_echo_and_external_command_converts(self):
        e = self.environment()
        e.hand_command = Mock()
        e.gripper_command(gripper_message(rospy.Time(1), [-.4, 0.], 255.))
        e.hand_command.assert_not_called()
        msg = JointState()
        msg.position = [0., 255.]
        e.gripper_command(msg)
        sent = e.hand_command.call_args[0][0]
        self.assertEqual(sent.left_hand_position, [0])
        self.assertEqual(sent.right_hand_position, [100])
        e.mode = "collect"
        e.hand_command.reset_mock()
        e.gripper_command(msg)
        e.hand_command.assert_not_called()

    def test_fault_rejects_start_but_accepts_reset(self):
        p = Evaluation.__new__(Evaluation)
        p.condition = threading.Condition(threading.RLock())
        p.closed, p.ready, p.reset_pending = False, False, False
        p.episode = SimpleNamespace(finished=True)
        p.fault = "WBC fault"
        p.publish_ready = Mock()
        result = p.start(None)
        self.assertFalse(result.success)
        self.assertIn("reset required", result.message)
        self.assertTrue(p.reset(None).success)
        self.assertTrue(p.reset_pending)

    def test_start_after_accepted_reset_waits_past_old_completion_or_fault(self):
        for fault in (None, "old controller fault"):
            with self.subTest(fault=fault):
                p = Evaluation.__new__(Evaluation)
                p.condition = threading.Condition(threading.RLock())
                p.closed, p.ready, p.reset_pending = False, False, True
                p.episode = SimpleNamespace(finished=True)
                p.fault = fault
                p.publish_ready = Mock()
                responses = []
                done = threading.Event()
                def request():
                    responses.append(p.start(None))
                    done.set()
                thread = threading.Thread(target=request)
                thread.start()
                premature = done.wait(.05)
                next_episode = SimpleNamespace(finished=False, start=Mock())
                with p.condition:
                    p.episode, p.fault = next_episode, None
                    p.ready, p.reset_pending = True, False
                    p.condition.notify_all()
                thread.join(2)
                self.assertFalse(thread.is_alive())
                self.assertFalse(premature)
                self.assertTrue(responses[0].success)
                next_episode.start.assert_called_once()

    def fault_protocol(self, started=True, finished=False):
        p = Evaluation.__new__(Evaluation)
        p.condition = threading.Condition(threading.RLock())
        p.closed, p.ready, p.reset_pending = False, True, False
        p.episode = SimpleNamespace(started_at=1. if started else None, finished=finished)
        p.fault = None
        p.publish_ready, p.success_pub = Mock(), Mock()
        return p

    def test_active_fault_notifies_once_and_requires_reset(self):
        p, env, store = self.fault_protocol(), Mock(), Mock()
        p.fail_round(env, store, RuntimeError("joint_cmd interrupted"))
        p.fail_round(env, store, RuntimeError("second worker failure"))
        p.success_pub.publish.assert_called_once_with(True)
        env.suspend.assert_called_once()
        store.invalidate.assert_called_once_with("control_fault: joint_cmd interrupted")
        self.assertFalse(p.ready)
        self.assertTrue(p.episode.finished)
        self.assertFalse(p.start(None).success)
        self.assertTrue(p.reset(None).success)
        # Replacing a round clears the fault, not the model subscriber state.
        p.episode = SimpleNamespace(started_at=2., finished=False)
        p.fault, p.reset_pending, p.ready = None, False, True
        p.fail_round(env, store, RuntimeError("next round fault"))
        self.assertEqual(p.success_pub.publish.call_count, 2)

    def test_fault_does_not_notify_unstarted_finished_resetting_or_closed_round(self):
        for state in ("unstarted", "finished", "resetting", "closed"):
            with self.subTest(state=state):
                p = self.fault_protocol(started=state != "unstarted", finished=state == "finished")
                p.reset_pending, p.closed = state == "resetting", state == "closed"
                p.fail_round(Mock(), Mock(), RuntimeError("fault"))
                p.success_pub.publish.assert_not_called()

    def test_secondary_fault_operations_do_not_block_notification(self):
        p, env, store = self.fault_protocol(), Mock(), Mock()
        env.suspend.side_effect = RuntimeError("ROS state publish failed")
        p.publish_ready.side_effect = RuntimeError("ready publish failed")
        with patch("builtins.print") as output:
            p.fail_round(env, store, RuntimeError("original fault"))
        p.success_pub.publish.assert_called_once_with(True)
        self.assertEqual(p.fault, "original fault")
        self.assertFalse(p.ready)
        self.assertTrue(p.episode.finished)
        self.assertIn("ready publish failed", str(output.call_args_list))

    def test_score_write_failure_exits_fault_handler_before_success_notification(self):
        p, env, store = self.fault_protocol(), Mock(), Mock()
        store.invalidate.side_effect = ScoreWriteError("score disk full")
        with self.assertRaises(ScoreWriteError):
            p.fail_round(env, store, RuntimeError("controller lost"))
        env.suspend.assert_called_once()
        p.success_pub.publish.assert_not_called()
        self.assertFalse(p.ready)

    def test_reset_waits_for_inflight_fault_notification(self):
        p = self.fault_protocol()
        publishing, release, reset_done = threading.Event(), threading.Event(), threading.Event()
        responses = []
        def publish(_value):
            publishing.set()
            self.assertTrue(release.wait(2))
        def reset():
            responses.append(p.reset(None))
            reset_done.set()
        p.success_pub.publish.side_effect = publish
        fault_thread = threading.Thread(target=p.fail_round, args=(Mock(), Mock(), RuntimeError("fault")))
        reset_thread = threading.Thread(target=reset)
        fault_thread.start()
        try:
            self.assertTrue(publishing.wait(2))
            reset_thread.start()
            self.assertFalse(reset_done.wait(.05))
        finally:
            release.set()
            fault_thread.join(2)
            if reset_thread.ident is not None:
                reset_thread.join(2)
        self.assertTrue(reset_done.is_set())
        self.assertTrue(responses[0].success)
        p.success_pub.publish.assert_called_once_with(True)

    def test_failed_notification_is_reported_and_not_repeated(self):
        p = self.fault_protocol()
        p.success_pub.publish.side_effect = RuntimeError("transport unavailable")
        with patch("builtins.print") as output:
            p.fail_round(Mock(), Mock(), RuntimeError("fault"))
            p.fail_round(Mock(), Mock(), RuntimeError("again"))
        p.success_pub.publish.assert_called_once_with(True)
        messages = str(output.call_args_list)
        self.assertIn("通知失败", messages)
        self.assertNotIn("已发送本轮结束信号", messages)
        self.assertTrue(p.reset(None).success)

    def test_completion_holds_current_arm_pose(self):
        e = self.environment()
        e.scene.arm_act = np.arange(14)
        e.scene.arm_q = np.arange(14)
        e.scene.targets = np.zeros(14)
        e.scene.data.qpos = np.full(14, .3)
        e.scene.cartesian = {"r": [1., 2., 3.]}
        e.send_arm = Mock()
        e.complete()
        self.assertFalse(e.accept)
        self.assertEqual(e.scene.cartesian, {})
        np.testing.assert_allclose(e.send_arm.call_args[0][0], .3)
        e.rospy.set_param.assert_called_once_with("/competition/eval_commands_blocked", True)


if __name__ == "__main__":
    unittest.main()
