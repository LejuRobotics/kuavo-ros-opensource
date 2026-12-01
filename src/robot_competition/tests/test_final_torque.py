"""Final-torque receiver invariants, independent of controller optimization."""
import unittest
import mujoco
import numpy as np
from robot_competition.tasks.conveyor import Scene, JOINT_NAMES

class FinalTorque(unittest.TestCase):
    def test_unity_motors_preserve_command_and_have_no_servo(self):
        s = Scene()
        self.assertEqual(s.model.nu, 30)
        self.assertEqual(int(s.model.jnt_type[0]), int(mujoco.mjtJoint.mjJNT_FREE))
        np.testing.assert_array_equal(s.model.body_gravcomp, 0)
        np.testing.assert_array_equal(s.model.actuator_biasprm, 0)
        np.testing.assert_array_equal(s.model.actuator_gainprm[:, 0], 1)
        np.testing.assert_array_equal(s.model.actuator_gear[:, 0], 1)
        # Lift the test robot to avoid initially overlapping the floor; no controller here.
        s.data.qpos[2] = 1.5
        tau = np.linspace(-.75, .75, 30)
        s.command_torque(tau)
        s.step()
        np.testing.assert_array_equal(s.data.ctrl[s.joint_act], tau)
        np.testing.assert_allclose(s.data.actuator_force[s.joint_act], tau, atol=1e-12)
        np.testing.assert_allclose(s.data.qfrc_actuator[s.joint_v], tau, atol=1e-12)
        self.assertEqual(JOINT_NAMES[-2:], ["l_f_bar_1_joint", "r_f_bar_1_joint"])

    def test_invalid_torque_is_rejected_not_clipped(self):
        s = Scene()
        s.command_torque(np.ones(30))
        for bad in (np.zeros(28), np.full(30, np.nan), s.torque_limits + .01):
            with self.assertRaises(ValueError):
                s.command_torque(bad)
            np.testing.assert_array_equal(s.last_tau, 1)

    def test_imu_changes_with_actual_body_orientation(self):
        s = Scene()
        s.data.qpos[2] = 1.5
        q = np.array([np.cos(.1), 0., np.sin(.1), 0.])
        s.data.qpos[3:7] = q
        mujoco.mj_forward(s.model, s.data)
        np.testing.assert_allclose(s.data.sensor("BodyQuat").data, q)
        self.assertGreater(abs(s.data.sensor("BodyQuat").data[2]), .09)

if __name__ == "__main__":
    unittest.main()
