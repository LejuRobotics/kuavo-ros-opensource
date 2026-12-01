"""Physics equivalence, diagnostic aggregation, and unchanged clock/lag contracts."""
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import mujoco
import numpy as np
import rospy

from robot_competition.tasks.conveyor import Scene, BELT_Z, BELT_SPEED, BOX_HALF
from robot_competition.tasks.task1 import Environment
from robot_competition.tasks.torque_bridge import TorqueBridge
from robot_competition.tasks.runtime_timing import RuntimeTiming


class RuntimePerformance(unittest.TestCase):
    def test_native_cross_matches_original_contact_forces(self):
        scene = Scene(55, time_limit=None)
        scene.data.qpos[0] = -10.
        for i in range(3):
            scene.spawn(i)
        rng = np.random.RandomState(55)
        for count in (1, 2, 3):
            for angle in (0., .15, -.3):
                scene.data.qpos[scene.belt_q+3:scene.belt_q+7] = [np.cos(angle/2), 0., 0., np.sin(angle/2)]
                mujoco.mj_forward(scene.model, scene.data)
                for i in range(3):
                    scene.data.qpos[scene.box_q[i]:scene.box_q[i]+3] = (
                        scene.from_belt([.43, .25 - .2*i, BELT_Z + BOX_HALF - .0001])
                        if i < count else [i, 0, -10])
                    scene.data.qpos[scene.box_q[i]+3:scene.box_q[i]+7] = scene.data.xquat[scene.belt_body]
                scene.data.qvel[:] = rng.normal(0., .02, scene.model.nv)
                mujoco.mj_forward(scene.model, scene.data)
                touching = set()
                for c in scene.data.contact[:scene.data.ncon]:
                    if c.geom1 == scene.belt_id:
                        touching.add(c.geom2)
                    elif c.geom2 == scene.belt_id:
                        touching.add(c.geom1)
                self.assertEqual(sum(g in touching for g in scene.box_geoms), count)
                expected = np.zeros_like(scene.data.xfrc_applied)
                rotation = scene.data.xmat[scene.belt_body].reshape(3, 3)
                spatial = np.zeros(6)
                mujoco.mj_objectVelocity(scene.model, scene.data, mujoco.mjtObj.mjOBJ_BODY,
                                         scene.belt_body, spatial, 0)
                normal = rotation[:, 2]
                for i, geom in enumerate(scene.box_geoms):
                    if geom not in touching:
                        continue
                    point = scene.data.xpos[scene.box_bodies[i]] - normal * BOX_HALF
                    lever = point - scene.data.xipos[scene.belt_body]
                    surface = spatial[3:] + np.cross(spatial[:3], lever) + rotation @ [0., -BELT_SPEED, 0.]
                    relative = surface - scene.data.qvel[scene.box_v[i]:scene.box_v[i]+3]
                    relative -= normal * np.dot(normal, relative)
                    force = .06 * relative / .025
                    force *= min(1., .25*.06*9.81 / max(np.linalg.norm(force), 1e-9))
                    expected[scene.box_bodies[i], :3] += force
                    expected[scene.belt_body, :3] -= force
                    expected[scene.belt_body, 3:] -= np.cross(lever, force)
                scene.running = True
                with patch.object(mujoco, "mj_step"), patch.object(mujoco, "mj_forward"):
                    scene.step()
                np.testing.assert_allclose(scene.data.xfrc_applied, expected, atol=1e-14, rtol=1e-12)

    def test_feedback_clock_tracks_steps_not_callback_or_wall_interval(self):
        scene = Scene(55)
        scene.data.qpos[2] = 1.5
        mujoco.mj_forward(scene.model, scene.data)
        bridge = TorqueBridge.__new__(TorqueBridge)
        from robot_competition.tasks.conveyor import JOINT_NAMES
        bridge.names = JOINT_NAMES
        bridge.dexterous = False
        bridge.scene = scene
        bridge._init_feedback_messages()
        bridge.env = SimpleNamespace(joint_pub=Mock(), sensor_pub=Mock())
        bridge.gripper_state_pub = Mock()
        bridge._imu_rotation = np.zeros(9)
        bridge.acc, bridge.gyro, bridge.quat = [
            int(scene.model.sensor(name).adr[0]) for name in ("BodyAcc", "BodyGyro", "BodyQuat")]
        bridge.sensor_epoch = None
        bridge.steps = 0
        bridge.feedback(rospy.Time(100))
        bridge.steps = 5
        bridge.feedback(rospy.Time(103))  # Three real seconds, only five physics steps.
        sensor = bridge.env.sensor_pub.publish.call_args[0][0]
        joint = bridge.env.joint_pub.publish.call_args[0][0]
        self.assertEqual(sensor.sensor_time, rospy.Time(100, 5000000))
        self.assertEqual(sensor.header.stamp, rospy.Time(103))
        self.assertEqual(joint.header.stamp, sensor.header.stamp)
        np.testing.assert_allclose(joint.position, scene.data.qpos[scene.joint_q])
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, scene.data.sensordata[bridge.quat:bridge.quat+4])
        acc = scene.data.sensordata[bridge.acc:bridge.acc+3]
        expected = acc - rotation.reshape(3, 3).T @ [0., 0., 9.81]
        np.testing.assert_allclose([sensor.imu_data.free_acc.x, sensor.imu_data.free_acc.y,
                                   sensor.imu_data.free_acc.z], expected)

    def test_lag_policy_and_control_faults(self):
        for mode, fault in (("action", False), ("collect", False),
                            ("eval", False), ("eval", True)):
            with self.subTest(mode=mode, fault=fault):
                clock = [0.]
                env = Environment.__new__(Environment)
                env.mode = mode
                env.stop, env.lock = threading.Event(), threading.RLock()
                env.viewer = None
                env.rospy = rospy
                env.scene = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.001)),
                                            data=SimpleNamespace(time=0.), elapsed=0., spawned=[False]*3)
                bridge = SimpleNamespace(steps=0, sensor_epoch=rospy.Time(10), state_stamp=rospy.Time(10))
                env.bridge = bridge
                env.publish, env.diagnostics = Mock(), SimpleNamespace(tick=Mock())
                bridge.base_state = Mock()
                def tick():
                    clock[0] += .002  # Every 1ms physics step takes 2ms real time.
                    bridge.steps += 1
                    env.scene.data.time += .001
                    if bridge.steps == 2100:
                        if fault:
                            raise RuntimeError("final /joint_cmd interrupted for 100 ms; physics paused")
                        env.stop.set()
                bridge.tick = tick
                with tempfile.TemporaryDirectory() as directory:
                    env.timing = RuntimeTiming(directory, mode, 55)
                    with patch("robot_competition.tasks.task1.time.monotonic", side_effect=lambda: clock[0]), \
                            patch("robot_competition.tasks.runtime_timing.performance_cpus", side_effect=lambda cpus: cpus):
                        if fault:
                            with self.assertRaisesRegex(RuntimeError, "joint_cmd interrupted"):
                                env.physics()
                        elif mode == "eval":
                            env.physics()
                            self.assertEqual(bridge.steps, 2100)
                            self.assertAlmostEqual(env.timing.max_lag, 2.1)
                        else:
                            with self.assertRaisesRegex(RuntimeError, "落后超过 2 秒"):
                                env.physics()
                            self.assertGreater(env.timing.max_lag, 2.)
                            self.assertLess(env.timing.max_lag, 2.002)
                    self.assertAlmostEqual(env.scene.data.time, bridge.steps*.001)
                    self.assertAlmostEqual(clock[0], bridge.steps*.002)

    def test_eval_lag_warning_is_throttled_and_keeps_measurements(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch("robot_competition.tasks.runtime_timing.time.monotonic", return_value=0.):
                timing = RuntimeTiming(directory, "eval", 47)
            timing.observe_lag(3.5)
            timing.observe_lag(2.5)
            with patch("builtins.print") as output:
                for now in (4., 5., 6., 10.):
                    with patch("robot_competition.tasks.runtime_timing.time.monotonic", return_value=now):
                        timing.flush()
                self.assertEqual(output.call_count, 2)
                self.assertIn("[WARN][eval seed=47]", output.call_args[0][0])
                self.assertIn("继续运行", output.call_args[0][0])
            rows = [json.loads(line) for line in timing.path.read_text().splitlines()]
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[-1]["lag_s"], 2.5)
            self.assertEqual(rows[-1]["max_lag_s"], 3.5)

    def test_timing_is_per_round_and_writes_interval_and_total_means(self):
        with tempfile.TemporaryDirectory() as directory:
            timing = RuntimeTiming(directory, "eval", 55)
            timing.record("scene_step", .0004)
            timing.record("scene_step", .0006)
            timing.flush(force=True)
            timing.record("scene_step", .0003)
            timing.flush(force=True)
            rows = [json.loads(line) for line in (Path(directory)/"performance.jsonl").read_text().splitlines()]
            self.assertAlmostEqual(rows[0]["stages"]["scene_step"]["mean_ms"], .5)
            self.assertAlmostEqual(rows[1]["stages"]["scene_step"]["mean_ms"], .3)
            self.assertEqual(rows[1]["stages"]["scene_step"]["total_count"], 3)
            self.assertEqual(RuntimeTiming(directory, "eval", 56).metrics, {})


if __name__ == "__main__":
    unittest.main()
