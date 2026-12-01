"""Actual fixture-frame geometry and contact tests; no robot action policy."""
import unittest
from unittest.mock import patch
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from robot_competition.tasks.parcels import Scene, SCAN, TABLE, BINS, BIN_Y, FLOOR


class MovableFixtures(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Scene(47)

    def setUp(self):
        self.s = self.scene
        mujoco.mj_resetData(self.s.model, self.s.data)
        self.s.events[:] = False
        self.s.took_from_table[:] = [False] * 3
        self.s.took_from_scanner[:] = [False] * 3
        self.s.active = None
        self.s.done = self.s.running = False
        self.s.routes = ["red", "green", "red"]
        mujoco.mj_forward(self.s.model, self.s.data)

    def move(self, joint, pos, rotation):
        q = self.s.model.joint(joint).qposadr[0]
        self.s.data.qpos[q:q+3] = pos
        quat = Rotation.from_matrix(rotation).as_quat()
        self.s.data.qpos[q+3:q+7] = quat[[3, 0, 1, 2]]
        mujoco.mj_forward(self.s.model, self.s.data)

    def parcel_at_geom(self, geom, local):
        g = self.s.model.geom(geom).id
        rotation = self.s.data.geom_xmat[g].reshape(3, 3)
        self.move("parcel_free0", self.s.data.geom_xpos[g] + rotation @ local, rotation)
        self.s.update_score()

    def test_mass_free_joints_and_explicit_table_friction(self):
        for body, joint, mass in (("scanner_assembly", "scanner_free", 6.), ("sorting_bin", "bin_free", 3.)):
            self.assertAlmostEqual(self.s.model.body(body).mass[0], mass)
            self.assertEqual(self.s.model.joint(joint).type[0], mujoco.mjtJoint.mjJNT_FREE)
        pairs = self.s.model.pair_friction
        np.testing.assert_allclose(pairs[:, :2], .6)
        # Verify actual generated contacts, not only the configured values.
        fixture_bodies = {self.s.model.body(n).id for n in ("scanner_assembly", "sorting_bin")}
        table = self.s.model.geom("table").id
        for name in ("scanner_free", "bin_free"):
            q = self.s.model.joint(name).qposadr[0]
            self.s.data.qpos[q+2] -= .0001
        mujoco.mj_forward(self.s.model, self.s.data)
        contacts = [c for c in self.s.data.contact if table in c.geom and
                    any(self.s.model.geom_bodyid[g] in fixture_bodies for g in c.geom)]
        self.assertTrue(contacts)
        for c in contacts:
            np.testing.assert_allclose(c.friction[:2], .6)

    def test_scanner_and_lamp_follow_translation_and_full_rotation(self):
        rotation = Rotation.from_euler("xyz", [8, -5, 35], degrees=True).as_matrix()
        self.move("scanner_free", [.65, -.10, .82], rotation)
        self.parcel_at_geom("scanner", [0, 0, .0263])
        self.assertEqual(self.s.active, 0)
        self.assertTrue(self.s.events[0, 1])
        lamp = self.s.model.body("lamp_red").mocapid[0]
        np.testing.assert_allclose(self.s.data.mocap_pos[lamp],
                                   [.65, -.10, .82] + rotation @ [-.147, 0, .604])
        np.testing.assert_allclose(self.s.data.mocap_quat[lamp],
                                   self.s.data.qpos[self.s.scanner_q+3:self.s.scanner_q+7])
        self.parcel_at_geom("scanner", [0, 0, .10])
        self.assertIsNone(self.s.active)
        # Repeat scanning remains the same colour and never grants extra points.
        self.parcel_at_geom("scanner", [0, 0, .0263])
        self.assertEqual(self.s.result()["total"], 5)
        self.assertEqual(self.s.state()["signal"], "red")

    def test_right_lift_uses_moved_scanner_support_plane(self):
        self.move("scanner_free", [.60, -.05, 1.0],
                  Rotation.from_euler("y", 12, degrees=True).as_matrix())
        self.s.took_from_scanner[0] = True
        fingers = {next(g for g, digit in self.s.hand_geoms.items() if digit == ("r", name))
                   for name in ("thumb", "index")}
        with patch.object(self.s, "observe_contacts", return_value=[fingers, set(), set()]):
            self.parcel_at_geom("scanner", [0, 0, .0263])
            self.assertFalse(self.s.events[0, 2])
            self.parcel_at_geom("scanner", [0, 0, .06])
            self.assertTrue(self.s.events[0, 2])

    def test_old_scanner_position_no_longer_scores(self):
        self.move("scanner_free", [.525, .55, TABLE], np.eye(3))
        self.move("parcel_free0", SCAN + [0, 0, .0213], np.eye(3))
        self.s.update_score()
        self.assertIsNone(self.s.active)
        self.assertFalse(self.s.events[0, 1])

    def test_bin_inside_and_correct_compartment_follow_pose(self):
        self.move("bin_free", [.58, -.40, .82],
                  Rotation.from_euler("xyz", [5, -4, 70], degrees=True).as_matrix())
        self.s.events[0, :3] = True
        self.parcel_at_geom("floor_green", [0, 0, .0258])
        self.assertTrue(self.s.events[0, 3])
        self.assertFalse(self.s.events[0, 4])
        self.parcel_at_geom("floor_red", [0, 0, .0258])
        self.assertTrue(self.s.events[0, 4])
        self.assertEqual(self.s.result()["total"], 31)
        self.s.update_score()
        self.assertEqual(self.s.result()["total"], 31)

    def test_old_bin_location_and_airborne_or_side_protruding_parcel_do_not_score(self):
        self.move("bin_free", [.46, -.80, TABLE], np.eye(3))
        self.s.events[0, :3] = True
        self.move("parcel_free0", [BINS["red"], BIN_Y, FLOOR+.022], np.eye(3))
        self.s.update_score()
        self.assertFalse(self.s.events[0, 3])
        self.parcel_at_geom("floor_red", [0, 0, .15])
        self.assertFalse(self.s.events[0, 3])
        self.parcel_at_geom("floor_red", [.10, 0, .0258])
        self.assertFalse(self.s.events[0, 3])

    def test_supported_tall_parcel_scores_but_airborne_parcels_do_not(self):
        rotation=Rotation.from_euler("xyz",[5,-4,70],degrees=True).as_matrix()
        self.move("bin_free",[.58,-.40,.82],rotation)
        self.s.events[0,:3]=True
        floor=self.s.model.geom("floor_red").id
        turn=Rotation.from_euler("y",90,degrees=True).as_matrix()
        height=self.s.model.geom_size[floor,2]-(self.s.hull@turn.T)[:,2].min()-.0002
        origin=self.s.data.geom_xpos[floor].copy()
        self.move("parcel_free0",origin+rotation@[0,0,height],rotation@turn)
        self.s.update_score()
        self.assertTrue(self.s.events[0,4])
        self.s.events[0,3:]=False
        contacts=self.s.observe_contacts()
        contacts[0].add(next(g for g,digit in self.s.hand_geoms.items() if digit==("r","thumb")))
        with patch.object(self.s,"observe_contacts",return_value=contacts):
            self.s.update_score()
        self.assertFalse(self.s.events[0,3])
        # Same pose floating above the floor has no support, even inside the box footprint.
        self.s.events[0,3:]=False
        self.move("parcel_free0",origin+rotation@[0,0,height+.03],rotation@turn)
        self.s.update_score()
        self.assertFalse(self.s.events[0,3])
        # Being below the rim alone is insufficient, too.
        self.parcel_at_geom("floor_red",[0,0,.075])
        self.assertFalse(self.s.events[0,3])
        # Two parcels touching in mid-air cannot support each other into a score.
        self.move("parcel_free1",origin+rotation@[0,0,.120],rotation)
        self.s.events[1,:3]=True
        self.s.update_score()
        self.assertFalse(self.s.events[:2,3:].any())

    def test_reset_restores_fixed_fixture_poses_and_zero_velocity(self):
        expected = self.s.data.qpos.copy()
        self.move("scanner_free", [.7, .2, .85], Rotation.from_euler("z", .6).as_matrix())
        self.move("bin_free", [.6, -.7, .85], Rotation.from_euler("x", .2).as_matrix())
        self.s.data.qvel[:] = .1
        mujoco.mj_resetData(self.s.model, self.s.data)
        np.testing.assert_array_equal(self.s.data.qpos, expected)
        np.testing.assert_array_equal(self.s.data.qvel, 0.)


if __name__ == "__main__":
    unittest.main()
