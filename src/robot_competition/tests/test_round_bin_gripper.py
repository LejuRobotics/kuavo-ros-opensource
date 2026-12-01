"""Start-only round accounting, full bin entry, and physical hand sphere removal."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_competition.common.episode import Episode
from robot_competition.common.score_store import ScoreStore
from robot_competition.tasks.conveyor import Scene, BIN_LOW, BIN_HIGH, SWITCH_HALF


def result(points=0, done=False):
    return dict(total=points, components={}, success=points == 100, done=done)


class RoundAndBin(unittest.TestCase):
    def test_start_reset_completion_and_faults_in_all_modes(self):
        for mode in ("action", "collect", "eval"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                store = ScoreStore(directory, mode, 1)
                env = SimpleNamespace(before_start=Mock(), check=Mock(),
                                      sample=Mock(return_value=result()))
                for _ in range(3):
                    store.prepare(47)
                    Episode(env, store).finish("reset")
                self.assertEqual(store.round, 0)
                self.assertEqual(store.records, [])
                store.prepare(47)
                episode = Episode(env, store)
                with patch.object(env, "before_start", side_effect=RuntimeError("not ready")):
                    with self.assertRaisesRegex(RuntimeError, "not ready"):
                        episode.start()
                self.assertEqual(store.round, 0)
                self.assertIsNone(episode.started_at)
                episode.start()
                started = episode.started_at
                episode.start()
                self.assertEqual((store.round, episode.started_at), (1, started))
                episode.finish("reset")
                episode.finish("reset")
                self.assertEqual(store.average["valid_rounds"], 1)
                saved = (store.directory / "score.json").read_text()
                for _ in range(3):
                    store.prepare(48)
                    store.invalidate("initialization fault")
                    Episode(env, store).finish("reset")
                    self.assertEqual((store.directory / "score.json").read_text(), saved)
                store.prepare(48)
                episode = Episode(env, store)
                episode.start()
                self.assertEqual((store.round, store.current["seed"]), (2, 48))
                store.invalidate("controller fault")
                episode.finished = True
                episode.finish("reset")
                store.prepare(49)
                episode = Episode(env, store)
                episode.start()
                episode.finish("success", result(100, True))
                episode.finish("reset")
                self.assertEqual([r["round"] for r in store.records], [1, 3])
                self.assertEqual(store.average["average"], 50)
                saved = (store.directory / "score.json").read_text()
                store.prepare(50)
                self.assertEqual(store.round, 3)
                self.assertEqual((store.directory / "score.json").read_text(), saved)
                self.assertEqual(json.loads(saved)["status"], "completed")

    def test_failed_score_start_write_does_not_consume_round(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ScoreStore(directory, "eval", 1)
            store.prepare(47)
            episode = Episode(SimpleNamespace(), store)
            with patch.object(store, "write", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    episode.start()
            self.assertEqual(store.round, 0)
            self.assertIsNone(episode.started_at)
            episode.start()
            self.assertEqual(store.round, 1)

    def test_full_bin_entry_with_rotation_and_floor_contact(self):
        scene = Scene(47)
        center = (BIN_LOW + BIN_HIGH) / 2
        cases = [
            ("inside", center, 0., True),
            ("partial side", [BIN_LOW[0]-.019, center[1], center[2]], 0., False),
            ("center inside but housing outside", [BIN_LOW[0]+.005, center[1], center[2]], 0., False),
            ("rim", [center[0], center[1], BIN_HIGH[2]], 0., False),
            ("just below rim", [center[0], center[1], BIN_HIGH[2]-.02], 0., True),
            ("above rim", [center[0], center[1], BIN_HIGH[2]-.0199], 0., False),
            ("floor", [center[0], center[1], BIN_LOW[2]+.02-.0005], 0., True),
            ("below floor", [center[0], center[1], BIN_LOW[2]+.02-.0011], 0., False),
            ("rotated inside", center, np.pi/4, True),
            ("rotated corner outside", [BIN_LOW[0]+.025, center[1], center[2]], np.pi/4, False),
            ("side wall penetration", [BIN_LOW[0]+.0199, center[1], center[2]], 0., False),
        ]
        for name, pos, angle, expected in cases:
            with self.subTest(case=name):
                q = scene.box_q[0]
                scene.data.qpos[q:q+7] = [*pos, np.cos(angle/2), 0., 0., np.sin(angle/2)]
                mujoco.mj_forward(scene.model, scene.data)
                scene.spawned = [True, False, False]
                scene.inside, scene.edge = [False]*3, [False]*3
                scene.update_score()
                self.assertEqual(scene.inside[0], expected)
                scene.update_score()
                self.assertEqual(scene.result()["components"]["bin"], 10 if expected else 0)

    def test_only_hand_spheres_removed_without_changing_inertia(self):
        scene = Scene(47)
        root = ET.fromstring(scene.xml)
        for side in ("l", "r"):
            hand = root.find(".//body[@name='zarm_" + side + "7_link']")
            self.assertFalse(any(g.get("type", "sphere") == "sphere" for g in hand.findall("geom")))
            ET.SubElement(hand, "geom", size="0.005",
                          pos="0 {} -0.17".format(-.03 if side == "l" else .03))
        previous = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.assertEqual(previous.ngeom, scene.model.ngeom + 2)
        for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat",
                      "jnt_range", "dof_damping", "actuator_gear", "actuator_ctrlrange", "qpos0"):
            np.testing.assert_array_equal(getattr(previous, field), getattr(scene.model, field))
        for side in ("l", "r"):
            foot = scene.model.body("leg_" + side + "6_link").id
            sphere_ids = np.flatnonzero((scene.model.geom_bodyid == foot) &
                                       (scene.model.geom_type == mujoco.mjtGeom.mjGEOM_SPHERE))
            self.assertEqual(len(sphere_ids), 6)
            for suffix in ("_f_fingers", "_b_fingers"):
                finger = scene.model.body(side + suffix).id
                self.assertTrue(np.any((scene.model.geom_bodyid == finger) &
                                       (scene.model.geom_contype != 0)))


if __name__ == "__main__":
    unittest.main()
