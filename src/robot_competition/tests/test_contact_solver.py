"""Regression for elliptic belt contact with nearly zero sliding friction."""
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_competition.tasks.conveyor import scene_xml


class BeltContactSolver(unittest.TestCase):
    def test_spinning_box_contact_has_no_linesearch_warning(self):
        # Reuse production contact/solver settings, isolate the belt and one box.
        source = ET.fromstring(scene_xml(200049))
        root = ET.Element("mujoco")
        root.append(source.find("option"))
        defaults = ET.SubElement(root, "default")
        defaults.append(source.find("default/geom"))
        world = ET.SubElement(root, "worldbody")
        belt = source.find(".//geom[@name='belt']")
        world.append(belt)
        box = ET.SubElement(world, "body", pos="0 0 .15")
        ET.SubElement(box, "freejoint")
        box.append(source.find(".//geom[@name='box_geom0']"))
        contact = ET.SubElement(root, "contact")
        contact.append(source.find("contact/pair[@geom2='box_geom0']"))
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        messages = []
        previous = mujoco.get_mju_user_warning()
        mujoco.set_mju_user_warning(messages.append)
        try:
            for spin in (.01, 1.):
                with self.subTest(spin=spin):
                    data = mujoco.MjData(model)
                    data.qvel[5] = spin
                    messages.clear()
                    for _ in range(3000):
                        if data.ncon:
                            data.xfrc_applied[1, :2] = .06 * (
                                np.array([0., -.038]) - data.qvel[:2]) / .025
                        mujoco.mj_step(model, data)
                    self.assertEqual(messages, [])
                    self.assertTrue(np.all(np.isfinite(data.qacc)))
                    self.assertLess(abs(data.qvel[5]), .001)
                    # Small regularizing friction must not stop belt transport.
                    self.assertGreater(-data.qvel[1], .035)
                    self.assertLess(-data.qvel[1], .039)
        finally:
            mujoco.set_mju_user_warning(previous)


if __name__ == "__main__":
    unittest.main()
