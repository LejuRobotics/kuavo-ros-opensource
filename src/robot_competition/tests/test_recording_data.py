"""Regression checks for real-data readiness, TF mounts and file validation."""
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
import mujoco
import numpy as np
import rospy
import rosbag
from sensor_msgs.msg import JointState
from robot_competition.common.recording_data import audit_bag, validate_message, RecordingReadiness
from robot_competition.tasks.task1 import Environment
from robot_competition.tasks.conveyor import Scene


class RecordingData(unittest.TestCase):
    def test_closed_bag_rejects_late_missing_invalid_or_discontinuous_data(self):
        def check(times, sequences=None, invalid=False):
            with tempfile.TemporaryDirectory() as directory:
                path = str(Path(directory) / 'test.bag')
                with rosbag.Bag(path, 'w') as bag:
                    for i, t in enumerate(times):
                        msg = JointState()
                        msg.header.stamp = rospy.Time.from_sec(t)
                        msg.header.seq = sequences[i] if sequences else i
                        msg.name = ['joint' + str(n) for n in range(30)]
                        msg.position = [float('nan') if invalid else 0.] * 30
                        msg.velocity = msg.effort = [0.] * 30
                        bag.write('/joint_states', msg, msg.header.stamp)
                with rosbag.Bag(path) as bag:
                    return audit_bag(bag, ['/joint_states'], int(10.2e9), int(10.8e9))
        self.assertEqual(check([10., 10.2, 10.4, 10.6, 10.8])['status'], 'passed')
        for times, seq, invalid in (
                ([10.3, 10.5, 10.8], None, False),  # first data arrives after task start
                ([10., 10.1], None, False),         # stopped publishing during task
                ([10., 10.8], None, False),         # long interior gap
                ([10., 10.2, 10.4, 10.6, 10.8], [1, 3, 4, 5, 6], False),
                ([10., 10.2, 10.4, 10.6, 10.8], None, True)):
            with self.subTest(times=times, seq=seq, invalid=invalid), self.assertRaises((ValueError, RuntimeError)):
                check(times, seq, invalid)

    def test_waiting_publishes_current_hold_without_replacing_external_control(self):
        for running, expected in ((False, 1), (True, 0)):
            env = Environment.__new__(Environment)
            env.mode = "collect"
            env.lock = threading.RLock()
            env.stop = Mock()
            env.stop.is_set.side_effect = [False, True]
            env.scene = SimpleNamespace(cartesian={}, running=running,
                                        targets=np.arange(30.), arm_act=list(range(14)))
            env.send_arm = Mock()
            env.arm_targets()
            self.assertEqual(env.send_arm.call_count, expected)
            if expected:
                np.testing.assert_array_equal(env.send_arm.call_args[0][0], np.arange(14.))

    def test_readiness_requires_valid_fresh_data_after_recorder_connection(self):
        ready = RecordingReadiness.__new__(RecordingReadiness)
        ready.joints = 30
        ready.required = {'/joint_states'}
        ready.latest = {}
        ready.lock = threading.Lock()
        msg = JointState()
        msg.header.stamp = rospy.Time(10)
        msg.name = ['joint' + str(n) for n in range(30)]
        msg.position = msg.velocity = msg.effort = [0.] * 30
        connected = time.monotonic() - 1
        with patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
            with self.assertRaisesRegex(RuntimeError, 'no new message'):
                ready.wait(connected, time.monotonic() - 1, lambda: None)
            ready.receive(msg, '/joint_states')
            ready.wait(connected, time.monotonic() - 1, lambda: None)
            msg.header.stamp = rospy.Time(8)
            ready.receive(msg, '/joint_states')
            with self.assertRaisesRegex(RuntimeError, 'stale/future'):
                ready.wait(connected, time.monotonic() - 1, lambda: None)
            msg.header.stamp = rospy.Time(10)
            msg.position = [float('nan')] * 30
            ready.receive(msg, '/joint_states')
            with self.assertRaisesRegex(RuntimeError, 'nonfinite'):
                ready.wait(connected, time.monotonic() - 1, lambda: None)

    def test_optional_arm_fields_remain_optional(self):
        msg = JointState()
        msg.header.stamp = rospy.Time(10)
        msg.position = [0.] * 14
        validate_message('/kuavo_arm_traj', msg)
        self.assertEqual(msg.velocity, [])
        self.assertEqual(msg.effort, [])

    def test_mount_transforms_match_mujoco_camera_at_multiple_poses(self):
        scene = Scene(47)
        env = Environment.__new__(Environment)
        env.scene = scene
        env.rospy = SimpleNamespace(Time=SimpleNamespace(now=lambda: rospy.Time(10)))
        env.static_tf = Mock()
        env.publish_camera_mounts()
        mounts = env.static_tf.sendTransform.call_args[0][0]
        self.assertEqual({t.header.frame_id for t in mounts}, {'zhead_2_link', 'camera_l_base', 'camera_r_base'})
        for offset in (0., .1):
            scene.data.qpos[scene.arm_q] += offset
            mujoco.mj_forward(scene.model, scene.data)
            for transform in mounts:
                name = transform.child_frame_id[:-8]
                cid = scene.model.camera(name).id
                bid = scene.model.body(transform.header.frame_id).id
                rotation = scene.data.xmat[bid].reshape(3, 3)
                xyz, q = transform.transform.translation, transform.transform.rotation
                actual_pos = scene.data.xpos[bid] + rotation @ [xyz.x, xyz.y, xyz.z]
                local_rotation = np.zeros(9)
                mujoco.mju_quat2Mat(local_rotation, np.array([q.w, q.x, q.y, q.z]))
                np.testing.assert_allclose(actual_pos, scene.data.cam_xpos[cid], atol=1e-12)
                np.testing.assert_allclose(rotation @ local_rotation.reshape(3, 3),
                    scene.data.cam_xmat[cid].reshape(3, 3) @ np.diag([1., -1., -1.]), atol=1e-12)


if __name__ == '__main__':
    unittest.main()
