"""Independent physical references for units, head gravity and acquisition phase."""
import math
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import mujoco
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from robot_competition.tasks.conveyor import Scene
from robot_competition.tasks.task1 import Environment


class Observations(unittest.TestCase):
    def test_head_feedforward_matches_full_model_gravity(self):
        s = Scene(47)
        first, second = np.asarray(s.head_first_moments()).reshape(2, 3)
        for tilt in (-.15, 0., .15):
            s.data.qpos[2] = 2.
            s.data.qpos[3:7] = [math.cos(tilt/2), math.sin(tilt/2), 0, 0]
            for yaw in (-.5, 0., .5):
                for pitch in (-.3, 0., math.radians(25)):
                    s.data.qpos[s.joint_q[26:28]] = [yaw, pitch]
                    s.data.qvel[:] = 0
                    mujoco.mj_forward(s.model, s.data)
                    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
                    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
                    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
                    g = s.data.xmat[s.model.body('base_link').id].reshape(3, 3).T @ [0, 0, -9.81]
                    moment = rz @ ry @ second
                    tau = [-np.cross(rz @ first + moment, g)[2], -(rz[:, 1] @ np.cross(moment, g))]
                    np.testing.assert_allclose(tau, s.data.qfrc_bias[s.joint_v[26:28]], atol=1e-12)

    def test_post_step_imu_and_geometry_match_integrated_pose(self):
        s = Scene(47)
        s.data.qpos[2] = 2.
        s.data.qvel[3:6] = [.2, -.1, .3]
        s.command_torque(np.zeros(30))
        s.step()
        np.testing.assert_allclose(s.data.sensor('BodyQuat').data, s.data.qpos[3:7], atol=1e-12)
        for i in range(3):
            self.assertFalse(any(s.box_geoms[i] in (c.geom1, c.geom2)
                                 for c in s.data.contact[:s.data.ncon]))
        snapshot = mujoco.MjData(s.model)
        snapshot.qpos[:] = s.data.qpos
        snapshot.qvel[:] = s.data.qvel
        snapshot.ctrl[:] = s.data.ctrl
        snapshot.mocap_pos[:] = s.data.mocap_pos
        snapshot.mocap_quat[:] = s.data.mocap_quat
        mujoco.mj_forward(s.model, snapshot)
        np.testing.assert_allclose(s.data.qacc, snapshot.qacc, atol=1e-10)
        np.testing.assert_allclose(s.data.sensor('BodyGyro').data, snapshot.sensor('BodyGyro').data, atol=1e-12)

    def test_imu_physical_units_against_known_acceleration(self):
        # Independent rigid body: force/mass, rotated body axes, no contacts.
        m = mujoco.MjModel.from_xml_string('''<mujoco><option timestep=".001"/>
          <worldbody><body pos="0 0 2"><freejoint/><geom type="sphere" size=".1" mass="2"/>
          <site name="imu"/></body></worldbody><sensor>
          <accelerometer name="acc" site="imu"/><gyro name="gyro" site="imu"/>
          </sensor></mujoco>''')
        d = mujoco.MjData(m)
        angle = .3
        d.qpos[3:7] = [math.cos(angle/2), 0, math.sin(angle/2), 0]
        d.qvel[3:6] = [0, .2, 0]
        # Net world acceleration [1,0,0], while gravity remains enabled.
        d.xfrc_applied[1, :3] = [2, 0, 2*9.81]
        mujoco.mj_forward(m, d)
        rotation = d.site_xmat[0].reshape(3, 3)
        np.testing.assert_allclose(d.sensor('acc').data, rotation.T @ [1, 0, 9.81], atol=1e-10)
        np.testing.assert_allclose(d.sensor('gyro').data, [0, .2, 0], atol=1e-10)
        np.testing.assert_allclose(d.sensor('acc').data - rotation.T @ [0, 0, 9.81],
                                   rotation.T @ [1, 0, 0], atol=1e-10)

    def test_camera_projection_and_jpeg_color(self):
        from robot_competition.tasks.task1 import jpeg_image
        import cv2
        m = mujoco.MjModel.from_xml_string('''<mujoco><visual><global offwidth="640" offheight="480"/></visual>
        <worldbody><light pos="0 0 3"/><camera name="test" pos="0 0 2" fovy="85"/>
        <geom type="sphere" pos=".2 .15 0" size=".012" rgba="1 0 0 1"/></worldbody></mujoco>''')
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        renderer = mujoco.Renderer(m, height=480, width=640)
        try:
            renderer.update_scene(d, camera='test')
            decoded = cv2.imdecode(np.frombuffer(jpeg_image(renderer.render()), np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(decoded.shape, (480, 640, 3))
            b, g, red = decoded.astype(float).transpose(2, 0, 1)
            y, x = np.where((red > 80) & (red > 2*g) & (red > 2*b))
            self.assertGreater(len(x), 2)
            f = 480 / (2*math.tan(math.radians(85)/2))
            np.testing.assert_allclose([x.mean(), y.mean()], [320+f*.2/2, 240-f*.15/2], atol=1.)
        finally:
            renderer.close()

    def test_bag_audit_preserves_run_metadata(self):
        import json
        import tempfile
        from unittest.mock import patch
        from pathlib import Path
        from robot_competition.common.collection import Recorder
        with tempfile.TemporaryDirectory() as directory:
            guard = Mock()
            audit = Mock(returncode=0)
            audit.communicate.return_value = (json.dumps(dict(schema_version=1, audit={'status': 'passed'})).encode(), b'')
            guard.add.return_value = audit
            recorder = Recorder(directory, 1, ['/joint_states'], guard, None, seed=47)
            recorder.temporary.write_bytes(b'test-bag')
            recorder.process = Mock()
            recorder.process.poll.return_value = None
            recorder.process.wait.return_value = 0
            recorder.task_started_ns = 1
            payload = {'light': 'warm', 'start_state': {'qpos': [1., 2.]}}
            with patch('robot_competition.common.collection.subprocess.Popen', return_value=audit):
                self.assertTrue(recorder.finish(True, metadata=payload))
            saved = json.loads(Path(recorder.final).with_suffix('.json').read_text())
            self.assertEqual(saved['run'], payload)
            self.assertEqual(saved['schema_version'], 2)
            self.assertEqual(saved['seed'], 47)

    def test_eval_rejects_start_when_readiness_fails(self):
        from robot_competition.common.evaluation import Evaluation
        protocol = Evaluation.__new__(Evaluation)
        protocol.condition = threading.Condition(threading.RLock())
        protocol.closed, protocol.ready, protocol.reset_pending = False, True, False
        protocol.fault = None
        protocol.episode = Mock()
        protocol.episode.finished = False
        protocol.episode.start.side_effect = RuntimeError('pose unstable')
        protocol.publish_ready = Mock()
        result = protocol.start(None)
        self.assertFalse(result.success)
        self.assertIn('pose unstable', result.message)
        protocol.publish_ready.assert_called_once_with(False)

    def test_pose_rejection_logs_and_does_not_change_target(self):
        env = Environment.__new__(Environment)
        env.lock = threading.RLock()
        env.accept = True
        env.stop = threading.Event()
        env.scene = Scene(47)
        env.scene.running = True
        env.rospy = Mock()
        env.rospy.Time.now.return_value = rospy.Time.from_sec(10)
        for frame, value, stamp in [('odom', .4, 0), ('world', float('nan'), 0),
                                    ('world', 3., 0), ('world', .4, 8.)]:
            msg = PoseStamped()
            msg.header.frame_id = frame
            msg.header.stamp = rospy.Time.from_sec(stamp)
            msg.pose.position.x = value
            env.pose_command(msg)
            self.assertEqual(env.scene.cartesian, {})
        self.assertEqual(env.rospy.logwarn_throttle.call_count, 4)
        msg.header.stamp = rospy.Time.from_sec(10)
        env.pose_command(msg)
        self.assertIn('r', env.scene.cartesian)

if __name__ == '__main__':
    unittest.main()
