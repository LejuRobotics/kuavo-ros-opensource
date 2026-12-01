"""Appearance changes must leave physics/calibration and seeded positions intact."""
import unittest
from unittest.mock import patch
import numpy as np
import mujoco
from robot_competition.tasks.appearance import LIGHT_TINTS, switch_colors
from robot_competition.common.warehouse_scene import WORK_ZONE_X, WORK_ZONE_Y
from robot_competition.tasks.conveyor import Scene, scene_xml, BELT_X, BOX_HALF


class Appearance(unittest.TestCase):
    def test_same_seed_repeats_objects_but_light_is_independent(self):
        with patch("robot_competition.tasks.conveyor.choose_light", side_effect=["浅蓝", "暖白"]):
            a, b = Scene(47), Scene(47)
        self.assertEqual(a.colors, b.colors)
        self.assertNotEqual(a.light, b.light)
        np.testing.assert_array_equal(a.spawn_x, b.spawn_x)
        np.testing.assert_array_equal(a.spawn_x, np.random.RandomState(47).uniform(BELT_X[0] + .02 + BOX_HALF, BELT_X[1] - .02 - BOX_HALF, 3))
        combos = {switch_colors(seed) for seed in range(47, 167)}
        self.assertEqual(len(combos), 8)

    def test_one_draw_and_identical_models_for_all_renderers(self):
        with patch("robot_competition.tasks.appearance.random.SystemRandom") as random_source:
            random_source.return_value.choice.return_value = "浅紫"
            scene = Scene(80)
            models = [mujoco.MjModel.from_xml_string(scene.xml) for _ in range(2)]
            random_source.return_value.choice.assert_called_once()
        for model in models:
            for name in ("geom_rgba", "light_diffuse", "light_ambient", "light_specular", "cam_pos", "cam_quat", "cam_fovy"):
                np.testing.assert_array_equal(getattr(scene.model, name), getattr(model, name))
        self.assertEqual(scene.state()["light"], "浅紫")
        self.assertEqual(scene.state()["box_colors"], list(scene.colors))

    def test_all_tints_preserve_physics_cameras_and_neutral_lights(self):
        baseline = mujoco.MjModel.from_xml_string(scene_xml(200049))
        for light in LIGHT_TINTS:
            with self.subTest(light=light):
                model = mujoco.MjModel.from_xml_string(scene_xml(200049, ("black",)*3, light))
                for name in ("body_mass", "body_inertia", "geom_size", "geom_friction", "geom_contype",
                             "geom_conaffinity", "jnt_range", "actuator_gear", "cam_pos", "cam_quat",
                             "cam_fovy", "cam_bodyid", "light_pos", "light_dir", "light_ambient", "light_specular"):
                    np.testing.assert_array_equal(getattr(model, name), getattr(baseline, name))
                for name in ("ambient", "diffuse", "specular"):
                    np.testing.assert_array_equal(getattr(model.vis.headlight, name), getattr(baseline.vis.headlight, name))
                lid = model.light("workzone_color").id
                np.testing.assert_allclose(model.light_diffuse[lid], LIGHT_TINTS[light])
                other = [i for i in range(model.nlight) if i != lid]
                np.testing.assert_array_equal(model.light_diffuse[other], baseline.light_diffuse[other])
                self.assertEqual(model.opt.timestep, baseline.opt.timestep)
                for i in range(3):
                    np.testing.assert_allclose(model.geom_rgba[model.geom("box_geom"+str(i)).id],
                                               [.055,.06,.065,1], atol=1e-7)


    def test_light_aperture_matches_floor_frame_and_has_no_physics(self):
        model = mujoco.MjModel.from_xml_string(scene_xml(200049))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        lid = model.light("workzone_color").id
        self.assertTrue(model.light_directional[lid])
        self.assertTrue(model.light_castshadow[lid])
        np.testing.assert_array_equal(model.light_dir[lid], [0, 0, -1])
        masks = {model.geom("warehouse_light_baffle_" + str(i)).id for i in range(4)}
        for gid in masks:
            self.assertEqual(model.geom_bodyid[gid], 0)
            self.assertEqual(model.geom_contype[gid], 0)
            self.assertEqual(model.geom_conaffinity[gid], 0)
        x0, x1 = WORK_ZONE_X
        y0, y1 = WORK_ZONE_Y
        for x in (x0-.1, x0+.03, .3, x1-.03, x1+.1):
            for y in (y0-.1, y0+.03, -.05, y1-.03, y1+.1):
                hit = np.array([-1], dtype=np.int32)
                distance = mujoco.mj_ray(model, data, np.array([x, y, 2.3]),
                    np.array([0., 0., 1.]), np.array([0,0,1,0,0,0], dtype=np.uint8),
                    True, -1, hit)
                self.assertGreater(distance, 0)
                inside = x0 < x < x1 and y0 < y < y1
                self.assertEqual(hit[0] not in masks, inside, (x, y, hit[0]))


if __name__ == "__main__":
    unittest.main()
