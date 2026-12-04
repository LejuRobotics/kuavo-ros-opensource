#!/usr/bin/env python3
"""ik_backend 决定 Drake IK 还是全身速度 IK，以及对应的控制器 launch。"""
import os
import sys
import tempfile
import unittest

_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PKG_DIR not in sys.path:
    sys.path.insert(0, _PKG_DIR)

from utils.h12_vr_launch_config import (  # noqa: E402
    H12VrLaunchConfigError,
    apply_ik_backend_controller_launch,
    ensure_scheme_supports_ik_backend,
    load_config,
    resolve_vr_remote_launch_command,
)

DRAKE_CMD = "roslaunch noitom_hi5_hand_udp_python launch_quest3_ik.launch"
VIDEO_CMD = "roslaunch noitom_hi5_hand_udp_python launch_quest3_ik_videostream_orbbec.launch"
WHEEL_CMD = (
    "roslaunch humanoid_controllers load_kuavo_real_wheel.launch "
    "joystick_type:=h12 start_way:=auto"
)
HUMANOID_CMD = "roslaunch humanoid_controllers load_kuavo_real.launch joystick_type:=h12 start_way:=auto"


def _config(backend="drake", **overrides):
    config = {
        "ik_backend": backend,
        "ip_address": "",
        "use_cpp_incremental_ik": False,
        "use_incremental_hand_orientation": False,
        "control_torso": False,
        "enable_vr_stop_robot": True,
    }
    config.update(overrides)
    return config


class H12VrLaunchConfigTest(unittest.TestCase):
    def test_package_default_is_drake(self):
        config = load_config(user_path=os.path.join(tempfile.gettempdir(), "missing-h12-vr.yaml"))
        self.assertEqual(config["ik_backend"], "drake")
        self.assertEqual(config["teleop_mode"], "absolute")

    def test_user_velocity_overrides_package_default(self):
        with tempfile.TemporaryDirectory() as tmp:
            user = os.path.join(tmp, "h12_vr_launch.yaml")
            with open(user, "w") as f:
                f.write("ik_backend: velocity\n")
            config = load_config(user_path=user)
        self.assertEqual(config["ik_backend"], "velocity")
        self.assertIs(config["use_cpp_incremental_ik"], False)

    def test_invalid_backend_rejected(self):
        with self.assertRaises(H12VrLaunchConfigError):
            resolve_vr_remote_launch_command(DRAKE_CMD, "", _config("both"))

    def test_drake_keeps_quest3_and_absolute_flags(self):
        cmd = resolve_vr_remote_launch_command(DRAKE_CMD, "", _config())
        self.assertIn("launch_quest3_ik.launch", cmd)
        self.assertIn("use_cpp_incremental_ik:=false", cmd)
        self.assertNotIn("quest_velocity_ik.launch", cmd)
        self.assertNotIn("teleop_mode:=", cmd)

    def test_velocity_switches_vr_and_skips_incremental_flag(self):
        cmd = resolve_vr_remote_launch_command(
            DRAKE_CMD, "", _config("velocity", ip_address="192.168.5.24")
        )
        self.assertIn("roslaunch wheel_arm_abs_vel quest_velocity_ik.launch", cmd)
        self.assertIn("ip_address:=192.168.5.24", cmd)
        self.assertIn("control_torso:=false", cmd)
        self.assertIn("teleop_mode:=absolute", cmd)
        self.assertNotIn("use_cpp_incremental_ik", cmd)

    def test_velocity_incremental_passes_teleop_mode(self):
        cmd = resolve_vr_remote_launch_command(
            DRAKE_CMD, "", _config("velocity", teleop_mode="incremental")
        )
        self.assertIn("teleop_mode:=incremental", cmd)
        self.assertNotIn("use_cpp_incremental_ik", cmd)

    def test_invalid_teleop_mode_rejected(self):
        with self.assertRaises(H12VrLaunchConfigError):
            resolve_vr_remote_launch_command(
                DRAKE_CMD, "", _config("velocity", teleop_mode="delta")
            )

    def test_velocity_video_choice_enables_videostream(self):
        cmd = resolve_vr_remote_launch_command(
            "roslaunch wheel_arm_abs_vel quest_velocity_ik.launch enable_videostream:=true",
            "",
            _config("velocity"),
        )
        self.assertIn("enable_videostream:=true", cmd)
        self.assertNotIn("use_cpp_incremental_ik", cmd)

    def test_yaml_drake_overrides_velocity_env_command(self):
        cmd = resolve_vr_remote_launch_command(
            "roslaunch wheel_arm_abs_vel quest_velocity_ik.launch",
            "",
            _config("drake"),
        )
        self.assertIn("launch_quest3_ik.launch", cmd)
        self.assertNotIn("quest_velocity_ik.launch", cmd)

    def test_velocity_uses_platform_wrapper_when_present(self):
        with tempfile.TemporaryDirectory() as ws:
            script_dir = os.path.join(ws, "src", "wheel_arm_abs_vel", "scripts")
            os.makedirs(script_dir)
            script = os.path.join(script_dir, "platform_roslaunch.sh")
            with open(script, "w") as f:
                f.write("#!/bin/bash\n")
            cmd = resolve_vr_remote_launch_command(DRAKE_CMD, ws, _config("velocity"))
        self.assertTrue(cmd.startswith(f"bash {script} wheel_arm_abs_vel quest_velocity_ik.launch"))

    def test_velocity_replaces_wheel_controller(self):
        cmd = apply_ik_backend_controller_launch(
            WHEEL_CMD, real_robot=True, ws_path="", config=_config("velocity")
        )
        self.assertIn("load_kuavo_real_velocity_ik.launch", cmd)
        self.assertIn("use_joystick:=true", cmd)
        self.assertIn("joystick_type:=h12", cmd)
        self.assertIn("start_way:=auto", cmd)
        self.assertNotIn("load_kuavo_real_wheel.launch", cmd)

    def test_drake_keeps_wheel_controller(self):
        cmd = apply_ik_backend_controller_launch(
            WHEEL_CMD, real_robot=True, ws_path="", config=_config("drake")
        )
        self.assertEqual(cmd, WHEEL_CMD)

    def test_velocity_rejects_humanoid_and_sim(self):
        with self.assertRaises(H12VrLaunchConfigError):
            apply_ik_backend_controller_launch(
                HUMANOID_CMD, real_robot=True, ws_path="", config=_config("velocity")
            )
        with self.assertRaises(H12VrLaunchConfigError):
            apply_ik_backend_controller_launch(
                WHEEL_CMD, real_robot=False, ws_path="", config=_config("velocity")
            )

    def test_rl_rejects_velocity(self):
        with self.assertRaises(H12VrLaunchConfigError):
            ensure_scheme_supports_ik_backend("rl", _config("velocity"))
        ensure_scheme_supports_ik_backend("ocs2", _config("velocity"))
        ensure_scheme_supports_ik_backend("rl", _config("drake"))


if __name__ == "__main__":
    unittest.main()
