"""Task3 scene-only changes: native camera mounts and default lowered, unflexed thumbs."""
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import Mock, patch

import mujoco
import numpy as np

from robot_competition.tasks.parcels import Scene, NAMES, RIM, TABLE, BIN_Y, BINS, FLOOR
from robot_competition.tasks.conveyor import robot_xml
from robot_competition.tasks.task1 import Environment as BipedEnvironment
from robot_competition.tasks.task3 import Environment


class Task3SceneLayout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Scene(47)

    def test_native_camera_installation_and_plain_scanner(self):
        root = ET.fromstring(self.scene.xml)
        native = robot_xml(100049, NAMES)
        for side in "lr":
            for query in (".//camera[@name='"+side+"_wrist']",
                          ".//body[@name='camera_"+side+"_base']",
                          ".//geom[@mesh='camera_"+side+"_base']"):
                self.assertEqual(root.find(query).attrib, native.find(query).attrib)
            self.assertIsNone(root.find(".//geom[@name='"+side+"_camera_bracket']"))
        self.assertEqual(root.find(".//geom[@name='scanner']").get("material"), "scanner-surface_mat")
        self.assertIsNone(root.find(".//texture[@name='weight_surface_texture']"))
        self.assertAlmostEqual(RIM - TABLE, .120)
        self.assertAlmostEqual(BIN_Y, -.53)

    def test_low_compartment_holds_three_parcels_side_by_side(self):
        scene = Scene(47)
        for color, x in BINS.items():
            mujoco.mj_resetData(scene.model, scene.data)
            scene.events[:] = False
            scene.routes = [color] * 3
            scene.active = None
            for i, offset in enumerate((-.12, 0., .12)):
                q = scene.model.joint("parcel_free" + str(i)).qposadr[0]
                scene.data.qpos[q:q+7] = [x, BIN_Y + offset, FLOOR + .06, 1, 0, 0, 0]
            mujoco.mj_step(scene.model, scene.data, nstep=900)
            scene.events[:, :3] = True
            scene.update_score()
            self.assertTrue(scene.events[:, 4].all(), color)

    def test_initialization_sends_thumb_target_only_then_checks_actual_state(self):
        env = Environment.__new__(Environment)
        env.scene = self.scene
        env.hand_pub = Mock()
        env.ready_limits = {"gripper_error_rad": .005}
        stage = env.initialization_poses()
        next(stage)
        msg = env.hand_pub.publish.call_args[0][0]
        self.assertEqual(msg.left_hand_position, [0, 100, 0, 0, 0, 0])
        self.assertEqual(msg.right_hand_position, msg.left_hand_position)
        np.testing.assert_allclose(self.scene.hand_channels(self.scene.ready_hand_q),
                                   msg.left_hand_position + msg.right_hand_position)
        with patch.object(BipedEnvironment, "readiness", return_value=(False, {"gripper_error_rad": 9.})):
            self.scene.data.qpos[self.scene.joint_q[28:]] = 0
            self.assertFalse(env.readiness()[0])
            self.scene.data.qpos[self.scene.joint_q[28:]] = self.scene.ready_hand_q
            self.assertTrue(env.readiness()[0])
            joint = self.scene.model.joint("bin_free")
            q, v = joint.qposadr[0], joint.dofadr[0]
            self.scene.data.qpos[q] += .02
            self.assertFalse(env.readiness()[0])
            self.scene.data.qpos[q] -= .02
            self.scene.data.qvel[v] = .05
            self.assertFalse(env.readiness()[0])
            self.scene.data.qvel[v] = 0.
            self.assertTrue(env.readiness()[0])


if __name__ == "__main__":
    unittest.main()
