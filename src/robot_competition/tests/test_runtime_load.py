"""Equivalence checks for per-step geometry, serialized feedback and CPU selection."""
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import mujoco
import numpy as np
import rospy
from kuavo_msgs.msg import sensorsData
from sensor_msgs.msg import JointState

from robot_competition.tasks.conveyor import Scene, BELT_X, BELT_Y, BELT_Z, BIN_LOW, BIN_HIGH
from robot_competition.tasks.torque_bridge import TorqueBridge
from robot_competition.tasks.runtime_timing import performance_cpus


def reference_score(scene):
    # Independent per-box edge check and explicit eight-corner containment oracle.
    for i in range(3):
        if not scene.spawned[i]:
            continue
        belt_low, belt_high = scene.bounds(i, belt=True)
        if (not scene.edge[i] and belt_high[0] >= BELT_X[1] - .005 - 1e-9
                and belt_low[0] <= BELT_X[1] + 1e-9 and scene.overlaps(
                i, np.array([BELT_X[1] - .005, BELT_Y[0], BELT_Z]),
                np.array([BELT_X[1], BELT_Y[1], BELT_Z + .04]), touch=True, belt=True)):
            scene.edge[i] = True
        import itertools
        center, rotation = scene.box_pose(i)
        corners = np.array(list(itertools.product((-.02, .02), (-.03, .03), (-.02, .02))))
        vertices = corners @ rotation.T + center
        if (not scene.inside[i] and np.all(vertices >= BIN_LOW - [0., 0., .001] - 1e-9)
                and np.all(vertices <= BIN_HIGH + 1e-9)):
            scene.inside[i] = True
    scene.done = (all(scene.edge) and all(scene.inside)) or (scene.time_limit is not None and scene.elapsed >= scene.time_limit)
    if scene.done:
        scene.running = False


class WirePublisher:
    def __init__(self):
        self.wire = []

    def publish(self, msg):
        buffer = io.BytesIO()
        msg.serialize(buffer)
        self.wire.append(buffer.getvalue())


class RuntimeLoad(unittest.TestCase):
    def test_cpu_selection_respects_allowed_mask_and_unknown_hardware(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for cpu, base in enumerate([3200000, 3200000, 2400000, 2400000]):
                p = root / ("cpu" + str(cpu)) / "cpufreq/base_frequency"
                p.parent.mkdir(parents=True)
                p.write_text(str(base))
            self.assertEqual(performance_cpus({0, 1, 2, 3}, root), {0, 1})
            self.assertEqual(performance_cpus({2, 3}, root), {2, 3})
            self.assertEqual(performance_cpus({0, 4}, root), {0, 4})
            (root/"cpu0/cpufreq/base_frequency").write_text("invalid")
            self.assertEqual(performance_cpus({0, 2}, root), {0, 2})

    def test_scoring_matches_reference_across_pose_changes_and_boundaries(self):
        scene = Scene(55)
        rng = np.random.RandomState(55)
        scene.data.qpos[0] = -10.
        for case in range(240):
            yaw = rng.uniform(-.5, .5)
            scene.data.qpos[scene.belt_q+3:scene.belt_q+7] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
            mujoco.mj_forward(scene.model, scene.data)
            for i in range(3):
                q = scene.box_q[i]
                if case % 3 == 0:
                    # Around the 5 mm edge threshold, including exact contact.
                    eps = [-1e-8, -1e-9, 0., 1e-9, 1e-8][case % 5]
                    scene.data.qpos[q:q+3] = scene.from_belt([BELT_X[1]-.005-.02+eps, .2-.2*i, BELT_Z+.02])
                    scene.data.qpos[q+3:q+7] = scene.data.xquat[scene.belt_body]
                elif case % 3 == 1:
                    scene.data.qpos[q:q+3] = (BIN_LOW+BIN_HIGH)/2 + rng.uniform(-.15, .15, 3)
                    quat = rng.normal(size=4)
                    scene.data.qpos[q+3:q+7] = quat / np.linalg.norm(quat)
                else:
                    scene.data.qpos[q:q+3] = scene.from_belt([rng.uniform(.3,.65), rng.uniform(-.6,.6), rng.uniform(.9,1.1)])
                    scene.data.qpos[q+3:q+7] = [1,0,0,0]
            mujoco.mj_forward(scene.model, scene.data)
            scene.spawned = [bool(x) for x in rng.randint(0,2,3)] if case % 7 == 0 else [True]*3
            before_edge = [bool(x) for x in rng.randint(0,2,3)]
            before_inside = [bool(x) for x in rng.randint(0,2,3)]
            scene.time_limit = None if case % 2 else 45.
            scene.elapsed = [0., 44.999, 45., 60.][case % 4]
            scene.edge, scene.inside = before_edge.copy(), before_inside.copy()
            scene.running, scene.done = True, False
            reference_score(scene)
            expected = (scene.edge.copy(), scene.inside.copy(), scene.done, scene.running, scene.result())
            scene.edge, scene.inside = before_edge.copy(), before_inside.copy()
            scene.running, scene.done = True, False
            scene.update_score()
            self.assertEqual((scene.edge, scene.inside, scene.done, scene.running, scene.result()), expected, case)

    def test_reused_messages_preserve_previous_wire_data_and_acquisition_time(self):
        scene = Scene(55)
        scene.data.qpos[2] = 1.5
        bridge = TorqueBridge.__new__(TorqueBridge)
        from robot_competition.tasks.conveyor import JOINT_NAMES
        bridge.names = JOINT_NAMES
        bridge.dexterous = False
        bridge.scene = scene
        bridge._init_feedback_messages()
        bridge._imu_rotation = np.zeros(9)
        bridge.acc, bridge.gyro, bridge.quat = [
            int(scene.model.sensor(n).adr[0]) for n in ("BodyAcc", "BodyGyro", "BodyQuat")]
        bridge.env = SimpleNamespace(joint_pub=WirePublisher(), sensor_pub=WirePublisher())
        bridge.gripper_state_pub = WirePublisher()
        bridge.sensor_epoch = None
        expected = []
        for i in range(3):
            scene.data.qpos[scene.joint_q[28:]] = [-.4 + .2*i, -.2 + .1*i]
            scene.data.qvel[scene.joint_v] = i * .01
            mujoco.mj_forward(scene.model, scene.data)
            bridge.steps = i
            stamp = rospy.Time(100+i)
            bridge.feedback(stamp)
            expected.append((stamp, scene.data.qpos[scene.joint_q].copy(),
                             scene.data.qvel[scene.joint_v].copy()))
        for i, (stamp, positions, velocities) in enumerate(expected):
            joint = JointState().deserialize(bridge.env.joint_pub.wire[i])
            sensor = sensorsData().deserialize(bridge.env.sensor_pub.wire[i])
            gripper = JointState().deserialize(bridge.gripper_state_pub.wire[i])
            self.assertEqual(joint.header.stamp, stamp)
            self.assertEqual(sensor.header.stamp, stamp)
            self.assertEqual(gripper.header.stamp, stamp)
            self.assertEqual(sensor.sensor_time, rospy.Time(100, i*1000000))
            self.assertEqual(sensor.header.frame_id, "world")
            np.testing.assert_allclose(joint.position, positions)
            np.testing.assert_allclose(joint.velocity, velocities)
            np.testing.assert_allclose(sensor.joint_data.joint_q, positions[:28])
            np.testing.assert_allclose(gripper.position, [.4*i, .4+.2*i])


if __name__ == "__main__":
    unittest.main()
