#!/usr/bin/env python3
"""Parse ROS launch contracts only; never start nodes or hardware."""
import os
from pathlib import Path
import unittest
from unittest.mock import patch
import roslaunch

PACKAGE = Path(__file__).resolve().parents[1]


class LaunchModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # ROS resolves resource suffixes through CMAKE_PREFIX_PATH before rospack.
        # Do not accidentally validate a same-named package in an older underlay.
        from roslaunch.substitution_args import resolve_args
        for name in ('load_kuavo_absolute_sim_base.launch', 'load_kuavo_real_velocity_ik.launch'):
            resolved = Path(resolve_args('$(find wheel_arm_abs_vel)/launch/' + name)).resolve()
            if resolved != (PACKAGE/'launch'/name).resolve():
                raise RuntimeError('Launch test resolved another checkout: %s; source the candidate overlay first' % resolved)

    def load(self, file, args):
        return roslaunch.config.load_config_default(
            [(str(PACKAGE / "launch" / file), args)], None, verbose=False)


    def test_glove_controller_gains_match_standard_wheel_and_allow_overrides(self):
        args = ['robot_version:=400062', 'ee_type:=heiman']
        for overrides, expected in (([], (0.1, 0.002)),
                                    (['sg100_kp:=2.0', 'sg100_kd:=0.04'], (2.0, 0.04))):
            with self.subTest(overrides=overrides):
                cfg = self.load('load_kuavo_real_velocity_ik.launch', args + overrides)
                self.assertEqual(float(cfg.params['/sg100_kp'].value), expected[0])
                self.assertEqual(float(cfg.params['/sg100_kd'].value), expected[1])
                self.assertEqual(float(cfg.params['/sg100_output_limit'].value), 0.6)
        cfg = self.load('quest_windows_udp.launch',
                        ['robot_version:=400062', 'ip_address:=192.0.2.20'])
        self.assertNotIn('/sg100_kp', cfg.params)
        self.assertNotIn('/sg100_kd', cfg.params)

    def test_explicit_hand_gains_reach_both_input_entries(self):
        for entry in ('quest_velocity_ik.launch', 'pico_velocity_ik.launch'):
            cfg = self.load(entry, ['robot_version:=400062', 'sg100_kp:=2.0',
                                   'sg100_kd:=0.04', 'sg100_output_limit:=0.35'])
            for field, expected in [('sg100_kp', 2.0), ('sg100_kd', 0.04), ('sg100_output_limit', 0.35)]:
                self.assertEqual(cfg.params['/'+field].value, expected)

    def test_shared_scripts_are_the_only_ros_node_candidates(self):
        from roslib.packages import find_node

        for name in ('ik_ros_velocity.py', 'absolute_end_effector.py'):
            with self.subTest(name=name):
                candidates = [Path(path).resolve()
                              for path in find_node('wheel_arm_abs_vel', name)]
                self.assertEqual(candidates, [PACKAGE / 'scripts' / name])

    def test_shared_model_contract_matches_both_entries(self):
        import json
        for version in (62, 63, 210062, 310062, 400062, 410062, 410063):
            real = self.load('load_kuavo_real_velocity_ik.launch', ['robot_version:=' + str(version)])
            quest = self.load('quest_velocity_ik.launch', ['robot_version:=' + str(version)])
            key = '/whole_body_velocity_ik/model_contract_json'
            self.assertEqual(json.loads(real.params[key].value), json.loads(quest.params[key].value))
            self.assertEqual(json.loads(real.params[key].value)['robot_version'], version)

    def test_v4_quest_velocity_profile_and_model(self):
        import json
        for version in (410062, 410063):
            with self.subTest(version=version):
                cfg = self.load('quest_velocity_ik.launch', ['robot_version:=' + str(version)])
                params = {key: value.value for key, value in cfg.params.items()}
                self.assertEqual(params['/vr_cmd_vel/linear_scale_x'], 0.4)
                self.assertEqual(params['/vr_cmd_vel/linear_scale_y'], 0.4)
                self.assertEqual(params['/vr_cmd_vel/angular_scale_z'], 0.45)
                self.assertEqual(params['/humanoid_quest_control_with_arm/robot_version'], version)
                contract = json.loads(params['/whole_body_velocity_ik/model_contract_json'])
                self.assertEqual(contract['robot_version'], version)
                self.assertEqual(contract['velocity_ik_urdf'],
                                 f'biped_s{version}/urdf/biped_s{version}.urdf')
                config = json.loads(Path(contract['config_path']).read_text())
                self.assertEqual(config['EndEffectorType'], ['heiman', 'heiman'])

    def test_v4_real_startup_keeps_existing_restart_policy(self):
        for version, restart in ((400062, True), (400063, False),
                                 (410062, True), (410063, False)):
            with self.subTest(version=version):
                cfg = self.load('load_kuavo_real_velocity_ik.launch',
                                ['robot_version:=' + str(version)])
                self.assertEqual(any(n.name == 'restart_urobot_service' for n in cfg.nodes),
                                 restart)

    def test_port_parameters_are_shared_and_explicit(self):
        for entry in ('quest_velocity_ik.launch', 'pico_velocity_ik.launch'):
            cfg = self.load(entry, ['robot_version:=400062', 'control_torso:=false'])
            self.assertNotIn('/sg100_kp', cfg.params)  # inherit controller
            self.assertEqual(cfg.params['/absolute_velocity_ik/hand_position_cutoff_hz'].value, 6.2)
            self.assertTrue(cfg.params['/absolute_velocity_ik/publish_absolute_bag_topics'].value)
            mapper = next(n for n in cfg.nodes if n.name == 'ik_ros_uni')
            self.assertIn('--control_torso=false', mapper.args)
            cfg = self.load(entry, ['robot_version:=400062', 'hand_position_cutoff_hz:=12', 'publish_absolute_bag_topics:=false',
                's6_motion_profile:=false'])
            self.assertEqual(cfg.params['/absolute_velocity_ik/hand_position_cutoff_hz'].value, 12.)
            self.assertFalse(cfg.params['/absolute_velocity_ik/publish_absolute_bag_topics'].value)
            self.assertFalse(cfg.params['/absolute_velocity_ik/s6_motion_profile/enabled'].value)

    def test_standard_quest_and_pico_use_test_control_defaults(self):
        expected = {
            'hand_position_cutoff_hz': 6.2, 'hand_orientation_cutoff_hz': 4.6, 'hand_position_filter_order': 3, 'hand_orientation_filter_order': 3,
            'hand_position_gain': 12., 'hand_position_weight': 12.,
            'hand_orientation_gain': 8., 'hand_orientation_weight': 6.,
            'elbow_position_weight': .6, 'elbow_reference_frequency': 8.0,
            'arm_boundary_execution_delay_wrist': .01,
            'forearm_roll_decoupling/enabled': True,
            's6_motion_profile/supersede_j3_overshoot_limits': True,
            's6_motion_profile/j3/velocity': 3.8,
            's6_motion_profile/j5/velocity': 7.5,
            'wrist_envelope/enabled': False,
            'torso_reference_frequency': 2.5,
            'acquisition/linear_speed': .4, 'acquisition/angular_speed': 1.2,
            'joint_jerk/limits/zarm_l4_joint': 25000.,
            'joint_jerk/limits/zarm_r4_joint': 25000.}
        for version in (62, 63, 400062, 400063, 410062, 410063):
            for entry in ('quest_velocity_ik.launch', 'pico_velocity_ik.launch'):
                config = self.load(entry, ['robot_version:=' + str(version)])
                for key, value in expected.items():
                    self.assertEqual(config.params['/absolute_velocity_ik/' + key].value,
                                     value, (version, entry, key))
                self.assertNotIn('/absolute_velocity_ik/hand_prediction_horizon', config.params)
                self.assertEqual(config.params['/ik_ros_uni/velocity_target_geometry_mode'].value,
                                 'LEGACY_PALM_6D')
                self.assertEqual(config.params['/ik_ros_uni/velocity_tcp_forearm_length'].value, .45)
                self.assertEqual(config.params['/ik_ros_uni/velocity_tcp_shoulder_width'].value, .195)
                self.assertIn('UNCALIBRATED',
                              config.params['/ik_ros_uni/velocity_tcp_geometry_id'].value)
                for key, value in {'position_sigma': .001, 'position_q': .63,
                                   'rotation_sigma': .003, 'chest_rotation_sigma': .012,
                                   'rotation_q': 1.8, 'hand_rotation_q': 1.42}.items():
                    self.assertEqual(config.params['/ik_ros_uni/vr_kalman_' + key].value, value)
                self.assertEqual(config.params['/ik_ros_uni/vr_trunk_sync_enabled'].value,
                                 entry == 'quest_velocity_ik.launch')
                self.assertEqual(config.params['/ik_ros_uni/vr_trunk_sync_window'].value, 4)
                self.assertEqual(config.params['/ik_ros_uni/vr_trunk_chest_max_rate_rad_s'].value, 3.5)
                self.assertEqual(config.params['/absolute_velocity_ik/continuity/hold_on_timeout'].value,
                                 entry == 'pico_velocity_ik.launch')
                override = self.load(entry, [
                    'robot_version:=' + str(version),
                    'velocity_target_geometry_mode:=MODEL_FOREARM_DIRECTION_6D'])
                self.assertEqual(override.params['/ik_ros_uni/velocity_target_geometry_mode'].value,
                                 'MODEL_FOREARM_DIRECTION_6D')
                import tempfile
                with tempfile.NamedTemporaryFile('w', suffix='.yaml') as tf:
                    tf.write('velocity_target_geometry_mode: MODEL_FOREARM_DIRECTION_6D\n'
                             'velocity_tcp_forearm_length: 0.412\n'
                             'velocity_tcp_geometry_id: CUSTOM_FILE_GEOMETRY_V1\n')
                    tf.flush()
                    file_cfg = self.load(entry, [
                        'robot_version:=' + str(version),
                        'velocity_tcp_geometry_file:=' + tf.name])
                    self.assertEqual(file_cfg.params['/ik_ros_uni/velocity_target_geometry_mode'].value,
                                     'MODEL_FOREARM_DIRECTION_6D')
                    self.assertEqual(file_cfg.params['/ik_ros_uni/velocity_tcp_forearm_length'].value, .412)
                    self.assertEqual(file_cfg.params['/ik_ros_uni/velocity_tcp_geometry_id'].value,
                                     'CUSTOM_FILE_GEOMETRY_V1')

    def test_quest_sample_hold_is_opt_in_and_pico_retains_original_updates(self):
        for entry, extra, expected in (
                ('quest_velocity_ik.launch', [], 0.),
                ('quest_velocity_ik.launch', ['vr_kalman_sample_hold_seconds:=0.05'], .05),
                ('pico_velocity_ik.launch', [], 0.)):
            cfg = self.load(entry, ['robot_version:=62']+extra)
            for channel in ('chest', 'position'):
                self.assertEqual(cfg.params['/ik_ros_uni/vr_kalman_'+channel+'_sample_hold_seconds'].value,
                                 expected)

    def test_ik_reset_uses_controller_startup_pose_with_explicit_rollback(self):
        for entry in ('quest_velocity_ik.launch', 'quest_direct_tcp_v9_46.launch'):
            for enabled in (True, False):
                cfg = self.load(entry, ['robot_version:=62', 'ee_type:=qibeng',
                                       'use_controller_startup_arm_pose:='+str(enabled).lower()])
                self.assertEqual(cfg.params['/absolute_velocity_ik/use_controller_startup_arm_pose'].value,
                                 enabled)

    def test_controller_end_effector_override_reaches_real_and_sim(self):
        import json
        for entry, real, extra in [('load_kuavo_real_velocity_ik.launch', True, []),
                                   ('load_kuavo_mujoco_velocity_ik.launch', False, []),
                                   ('control.launch', True, ['controller_type:=wheel_arm_abs_vel', 'real:=true']),
                                   ('control.launch', False, ['controller_type:=wheel_arm_abs_vel', 'real:=false'])]:
            for requested, expected in [('auto', 'heiman'), ('lejuclaw', 'lejuclaw')]:
                with self.subTest(entry=entry, requested=requested):
                    cfg = self.load(entry, extra + ['robot_version:=410062', 'ee_type:=' + requested])
                    contract = json.loads(cfg.params['/absolute_velocity_ik/end_effector_contract'].value)
                    self.assertEqual(contract['types'], [expected, expected])
                    self.assertEqual(contract['real'], real)

    def test_private_sim_motor_servo_and_rollback(self):
        cfg = self.load("load_kuavo_mujoco_velocity_ik.launch", ["robot_version:=62"])
        self.assertEqual(cfg.params["/dynamics_backend"].value, "rnea")
        self.assertTrue(cfg.params["/absolute_simulation/motor_servo"].value)
        self.assertEqual(len(cfg.params["/absolute_simulation/kp"].value), 20)
        cfg = self.load("load_kuavo_mujoco_velocity_ik.launch",
                        ["robot_version:=62", "simulation_motor_servo:=false", "dynamics_backend:=wbc"])
        self.assertFalse(cfg.params["/absolute_simulation/motor_servo"].value)
        real = self.load("load_kuavo_real_velocity_ik.launch", ["robot_version:=62"])
        self.assertNotIn("/absolute_simulation/motor_servo", real.params)

    def load_at(self, path, args):
        return roslaunch.config.load_config_default(
            [(str(path), list(args))], None, verbose=False)


    def test_automatic_end_effector_uses_config_resolver(self):
        import json
        import shlex
        import subprocess
        for version in (62, 63, 210062, 310062, 400062, 410062, 410063):
            config = PACKAGE.parent / "kuavo_assets" / "config" / ("kuavo_v%d" % version) / "kuavo.json"
            expected = json.loads(config.read_text())["EndEffectorType"][0]
            for entry in ("quest_velocity_ik.launch", "pico_velocity_ik.launch"):
                for kind in ("auto", "qiangnao", "heiman", "lejuclaw", "HEIMAN"):
                    with self.subTest(version=version, entry=entry, kind=kind):
                        args = ["robot_version:=" + str(version)]
                        if kind != "auto":
                            args.append("ee_type:=" + kind)
                        cfg = self.load(entry, args)
                        mapper = next(n for n in cfg.nodes if n.name == "ik_ros_uni")
                        self.assertIn("--ee_type=" + kind, mapper.args)
                        bridge = [n for n in cfg.nodes if n.name == "sg100_mapper_bridge"]
                        self.assertTrue(bridge)  # Always resolve before selecting the bridge.
                        if bridge:
                            self.assertEqual(bridge[0].type, "absolute_end_effector.py")
                            command = shlex.split(bridge[0].args)
                            command.remove("--bridge")  # Read-only resolver: never launch a bridge in a test.
                            self.assertIn('--machine-mode=auto', command)
                            result = subprocess.run(["/usr/bin/python3",
                                str(PACKAGE/"scripts/absolute_end_effector.py")] + command,
                                capture_output=True, text=True, check=True)
                            self.assertEqual(result.stdout.strip(), expected if kind == "auto" else kind.lower())

    def test_saved_model_without_version_argument(self):
        entries = (
            ("load_kuavo_real_velocity_ik.launch", []),
            ("load_kuavo_mujoco_velocity_ik.launch", []),
            ("quest_velocity_ik.launch", ["ip_address:=127.0.0.1"]),
            ("pico_velocity_ik.launch", []),
            ("control.launch", ["controller_type:=wheel_arm_abs_vel", "real:=true"]),
            ("control.launch", ["controller_type:=wheel_arm_abs_vel", "real:=false"]),
        )
        for version in (62, 63, 210062, 310062, 400062):
            for entry, args in entries:
                with self.subTest(version=version, entry=entry, args=args), \
                        patch.dict(os.environ, ROBOT_VERSION=str(version)):
                    cfg = self.load(entry, args)
                    versions = [int(p.value) for key, p in cfg.params.items()
                                if key.endswith("/robot_version")]
                    self.assertTrue(versions)
                    self.assertEqual(set(versions), {version})
        with patch.dict(os.environ):
            os.environ.pop("ROBOT_VERSION", None)
            with self.assertRaises(Exception):
                self.load("load_kuavo_real_velocity_ik.launch", [])

    def test_simulation_identity_and_assets_follow_environment_or_override(self):
        import json
        for version in (62, 63, 210062, 310062, 400062):
            for inherited in (str(version), None, 'invalid', '40'):
                for entry, extra in (
                    ('load_kuavo_mujoco_velocity_ik.launch', []),
                    ('load_kuavo_absolute_sim_base.launch', ['with_ik:=false']),
                    ('control.launch', ['controller_type:=wheel_arm_abs_vel', 'real:=false']),
                ):
                    with self.subTest(version=version, inherited=inherited, entry=entry), \
                            patch.dict(os.environ):
                        os.environ.pop('ROBOT_VERSION', None)
                        if inherited is not None:
                            os.environ['ROBOT_VERSION'] = inherited
                        args = extra if inherited == str(version) else extra + ['robot_version:=' + str(version)]
                        cfg = self.load(entry, args)
                        params = {k: p.value for k, p in cfg.params.items()}
                        self.assertEqual(int(params['/robot_version']), version)
                        self.assertTrue(params['/urdfFile'].endswith('/biped_s{0}/urdf/biped_s{0}.urdf'.format(version)))
                        self.assertTrue(params['/taskFile'].endswith('/kuavo_s%d/task.info' % version))
                        self.assertTrue(params['/legged_robot_scene_param'].endswith('/biped_s%d/xml/scene.xml' % version))
                        for key in ('/urdfFile', '/taskFile', '/legged_robot_scene_param'):
                            self.assertTrue(Path(params[key]).is_file(), params[key])
                        expected = json.loads((PACKAGE.parent / 'kuavo_assets/config' /
                                               ('kuavo_v%d' % version) / 'kuavo.json').read_text())
                        self.assertEqual(json.loads(params['/kuavo_configuration']), expected)
                        for name in ('nodelet_manager', 'absolute_mujoco'):
                            nodes = [n for n in cfg.nodes if n.name == name]
                            self.assertEqual(len(nodes), 1)
                            self.assertEqual(dict(nodes[0].env_args)['ROBOT_VERSION'], str(version))
                        if version == 63:
                            self.assertFalse(any(n.type == 'arms_ik_node' for n in cfg.nodes))
        with patch.dict(os.environ):
            os.environ.pop('ROBOT_VERSION', None)
            with self.assertRaises(Exception):
                self.load('load_kuavo_mujoco_velocity_ik.launch', [])

    def test_real_manager_version_overrides_missing_or_stale_environment(self):
        import json
        for version in (62, 63, 210062, 310062, 400062, 410062, 410063):
            for inherited in (None, "", "40", "invalid"):
                for entry, extra in (
                    ("load_kuavo_real_velocity_ik.launch", []),
                    ("control.launch", ["controller_type:=wheel_arm_abs_vel", "real:=true"]),
                ):
                    with self.subTest(version=version, inherited=inherited, entry=entry), \
                            patch.dict(os.environ):
                        os.environ.pop("ROBOT_VERSION", None)
                        if inherited is not None:
                            os.environ["ROBOT_VERSION"] = inherited
                        cfg = self.load(entry, extra + ["robot_version:=" + str(version)])
                        managers = [n for n in cfg.nodes if n.name == "nodelet_manager"]
                        self.assertEqual(len(managers), 1)
                        self.assertEqual(managers[0].args, "manager")
                        self.assertEqual(dict(managers[0].env_args)["ROBOT_VERSION"], str(version))
                        self.assertEqual(int(cfg.params["/robot_version"].value), version)
                        params = {key: value.value for key, value in cfg.params.items()}
                        self.assertTrue(params["/urdfFile"].endswith(
                            "/biped_s{0}/urdf/biped_s{0}.urdf".format(version)))
                        self.assertTrue(params["/taskFile"].endswith(
                            "/kuavo_s{0}/task.info".format(version)))
                        self.assertEqual(json.loads(params["/kuavo_configuration"]),
                                         json.loads((PACKAGE.parent / "kuavo_assets/config" /
                                                     ("kuavo_v%d" % version) / "kuavo.json").read_text()))

    def test_s62_and_s63_entries(self):
        for version in (62, 63, 210062, 310062, 400062):
            for file, extra in (
                ("load_kuavo_real_velocity_ik.launch", []),
                ("load_kuavo_mujoco_velocity_ik.launch", []),
                ("quest_velocity_ik.launch", ["ip_address:=127.0.0.1"]),
                ("pico_velocity_ik.launch", []),
                ("control.launch", ["controller_type:=wheel_arm_abs_vel"]),
                ("control.launch", ["controller_type:=wheel_arm_abs_vel", "real:=false"]),
            ):
                with self.subTest(version=version, file=file, extra=extra):
                    cfg = self.load(file, extra + ["robot_version:=" + str(version)])
                    params = {k: v.value for k, v in cfg.params.items()}
                    if version == 63:
                        self.assertFalse(any(n.type == "arms_ik_node" for n in cfg.nodes))
                        # The unchanged shared kuavo_configuration JSON also contains
                        # unused legacy model metadata; inspect actual path parameters.
                        self.assertFalse(any(isinstance(v, str) and v.endswith(".urdf")
                                             and "/urdf/drake/" in v for v in params.values()))
                    if "/urdfFile" in params:
                        self.assertTrue(params["/urdfFile"].endswith(
                            "/biped_s{0}/urdf/biped_s{0}.urdf".format(version)))
                        self.assertIn("/kuavo_s" + str(version) + "/", params["/taskFile"])
                    if file in ("quest_velocity_ik.launch", "pico_velocity_ik.launch"):
                        prefix = "/humanoid_quest_control_with_arm/"
                        self.assertEqual(params[prefix + "robot_version"], version)
                        self.assertEqual(params[prefix + "robot_type"], 1)
                        self.assertTrue(params[prefix + "referenceFile"].endswith(
                            "/config/kuavo_v%d/command/reference.info" % version))
                        self.assertTrue(params[prefix + "gaitCommandFile"].endswith(
                            "/config/kuavo_v%d/command/gait.info" % version))
                        fsm = next(n for n in cfg.nodes if n.name == "humanoid_quest_control_with_arm")
                        self.assertIn("bash -o pipefail", fsm.launch_prefix)
                        self.assertTrue(any(k.endswith("/robot_version") and v == version
                                            for k, v in params.items()))
                        self.assertTrue(any(k.endswith("/velocity_tcp_geometry_id")
                                            and v.startswith("V" + str(version) + "_")
                                            for k, v in params.items()))
                        for node in cfg.nodes:
                            if node.name == 'robot_state_server':
                                self.assertIn('/scripts/sidecar_runtime.py', node.launch_prefix)
                    if "/j3_overshoot_profile/enabled" in params:
                        # J3 overshoot calibration remains explicitly S62/S63-only.
                        self.assertEqual(params["/j3_overshoot_profile/enabled"], version in (62, 63))

    def test_strict_and_driver_settings_reach_nested_runtime_nodes(self):
        for file, extra in (
            ("control.launch", ["controller_type:=wheel_arm_abs_vel"]),
            ("pico_velocity_ik.launch", []),
            ("quest_velocity_ik.launch", [])):
            cfg = self.load(file, extra + ["robot_version:=63",
                "require_ik_hard_isolation:=true", "arm_driver_reserved_cpus:=5-7"])
            nodes = [node for node in cfg.nodes if node.launch_prefix
                     and "whole_body_ik_runtime.sh" in node.launch_prefix]
            self.assertTrue(nodes)
            for node in nodes:
                env = dict(node.env_args)
                self.assertEqual(env["KUAVO_REQUIRE_IK_HARD_ISOLATION"].lower(), "true")
                self.assertEqual(env["KUAVO_ARM_DRIVER_RESERVED_CPUS"], "5-7")

    def test_absolute_entries_do_not_write_shared_hardware_switches(self):
        for version in (62, 63, 210062, 310062, 400062):
            for entry in ("load_kuavo_real_velocity_ik.launch",
                          "quest_velocity_ik.launch", "pico_velocity_ik.launch"):
                cfg = self.load(entry, ["robot_version:=" + str(version)])
                params = {key: value.value for key, value in cfg.params.items()}
                # Existing shared startup readiness flags are part of dev's lifecycle.
                hardware_keys = {key for key in params if key.startswith("/hardware/")}
                self.assertLessEqual(hardware_keys, {"/hardware/is_ready", "/hardware/ready_to_start"})
        cfg = self.load("bypass_communication_profile.launch", ["full_rate_audit:=true"])
        params = {key: value.value for key, value in cfg.params.items()}
        self.assertFalse(any(key.startswith("/hardware/") for key in params))
        self.assertEqual(params["/absolute_velocity_ik/runtime_probe_detail_stride"], 1)

    def test_legacy_selector_matches_original_launch_without_absolute_environment(self):
        import rospkg
        old = Path(rospkg.RosPack().get_path("humanoid_controllers")) / "launch"
        for real, filename in ((True, "load_kuavo_real_wheel.launch"),
                               (False, "load_kuavo_mujoco_sim_wheel.launch")):
            args = ["robot_version:=62"]
            direct = roslaunch.config.load_config_default(
                [(str(old / filename), args)], None, verbose=False)
            selected = self.load("control.launch", args + [
                "controller_type:=legacy", "real:=" + str(real).lower()])
            self.assertEqual({k: v.value for k, v in direct.params.items()},
                             {k: v.value for k, v in selected.params.items()})
            fields = ("name", "namespace", "package", "type", "args",
                      "launch_prefix", "remap_args", "env_args", "required", "respawn")
            def nodes(cfg):
                return [tuple(getattr(n, field) for field in fields) for n in cfg.nodes]
            self.assertEqual(nodes(direct), nodes(selected))

    def test_filter_tuning_and_baseline_are_explicit(self):
        for tuned in (True, False):
            args = ["robot_version:=62", "filter_tuning_enabled:=" + str(tuned).lower()]
            dynamics = self.load("dynamics_backend.launch", args[1:])
            self.assertEqual(dynamics.params["/dynamics/rnea/velocity_cutoff_hz"].value, 12. if tuned else 30.)
            self.assertEqual(dynamics.params["/dynamics/rnea/jerk_limit_arm"].value, 500.)
            self.assertNotIn("/dynamics/rnea/jerk_limit", dynamics.params)
            for name in ("quest_velocity_ik.launch", "pico_velocity_ik.launch"):
                cfg_d4 = self.load(name, args + ["vr_kalman_flattening_enabled:=true"])
                self.assertFalse(cfg_d4.params["/absolute_velocity_ik/wrist_envelope/enabled"].value)
                self.assertEqual(cfg_d4.params["/ik_ros_uni/vr_kalman_flattening/enabled"].value, tuned)
                cfg = self.load(name, args + ["use_d4_profile:=false", "vr_kalman_flattening_enabled:=true"])
                self.assertEqual(cfg.params["/absolute_velocity_ik/wrist_envelope/enabled"].value, tuned)
                self.assertEqual(cfg.params["/absolute_velocity_ik/s6_motion_profile/j3/velocity"].value, 2.2)
                self.assertEqual(cfg.params["/absolute_velocity_ik/s6_motion_profile/j5/velocity"].value, 4.5)
                self.assertEqual(cfg.params["/absolute_velocity_ik/hand_orientation_cutoff_hz"].value, 4.)

    def test_prediction_config_overrides_wrist_profile_and_cli_wins(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as pred:
            pred.write("hand_orientation_cutoff_hz: 3.0\n")
            pred.flush()
            for entry in ("quest_velocity_ik.launch", "pico_velocity_ik.launch"):
                pred_cfg = self.load(entry, ["robot_version:=62", "hand_prediction_config:=" + pred.name])
                self.assertEqual(pred_cfg.params["/absolute_velocity_ik/hand_orientation_cutoff_hz"].value, 3.0)
                cli_cfg = self.load(entry, ["robot_version:=62", "hand_prediction_config:=" + pred.name, "hand_orientation_cutoff_hz:=3.6"])
                self.assertEqual(cli_cfg.params["/absolute_velocity_ik/hand_orientation_cutoff_hz"].value, 3.6)

    def test_quest3_launches_publish_ik_thread_cpus_only_from_partition(self):
        """绑核核列表只能来自分区策略，未经包装入口启动时不得凭空写参数。"""
        vr = (PACKAGE.parent / "manipulation_nodes/noitom_hi5_hand_udp_python"
              / "launch")
        entries = ["launch_quest3_ik.launch",
                   "launch_quest3_ik_videostream_orbbec.launch",
                   "launch_dual_quest3_ik.launch"]
        extra = ["left_ip_address:=127.0.0.1", "right_ip_address:=127.0.0.2"]
        for name in entries:
            with self.subTest(launch=name, env="unset"), patch.dict(os.environ):
                os.environ.pop("KUAVO_IK_CPUS", None)
                cfg = self.load_at(vr / name, extra)
                self.assertNotIn("/vr_ik/thread_cpus", cfg.params)
            for exported, expected in (("3", [3]), ("3,5", [3, 5])):
                with self.subTest(launch=name, env=exported), \
                        patch.dict(os.environ, KUAVO_IK_CPUS=exported):
                    cfg = self.load_at(vr / name, extra)
                    self.assertEqual(cfg.params["/vr_ik/thread_cpus"].value, expected)


    def test_unsupported_versions_and_modes_rejected(self):
        for version in (999999, 64):
            for file in ("load_kuavo_real_velocity_ik.launch",
                         "quest_velocity_ik.launch", "load_kuavo_mujoco_velocity_ik.launch"):
                with self.subTest(version=version, file=file), self.assertRaises(Exception):
                    self.load(file, ["robot_version:=" + str(version)])
        with self.assertRaises(Exception):
            self.load("load_kuavo_real_velocity_ik.launch",
                      ["robot_version:=63", "with_ik:=true"])
        for args in (["wheel_ik:=false"], ["use_cpp_incremental_ik:=true"],
                     ["enable_velocity_ik_takeover:=false"], ["use_arm_only_ik:=true"]):
            with self.subTest(args=args), self.assertRaises(Exception):
                self.load("quest_velocity_ik.launch", ["robot_version:=63"] + args)


    def test_legacy_mapping_shoulder_width_override_reaches_both_entries(self):
        import tempfile
        for entry in ('quest_velocity_ik.launch', 'pico_velocity_ik.launch'):
            for raw, expected in (('0.185', .185), ('0.0', 0.0)):
                with self.subTest(entry=entry, raw=raw):
                    cfg = self.load(entry, ['robot_version:=62',
                                            'velocity_tcp_shoulder_width:=' + raw])
                    self.assertEqual(
                        cfg.params['/ik_ros_uni/velocity_tcp_shoulder_width'].value,
                        expected)
            with tempfile.NamedTemporaryFile('w', suffix='.yaml') as tf:
                tf.write('velocity_target_geometry_mode: LEGACY_PALM_6D\n'
                         'velocity_tcp_forearm_length: 0.45\n'
                         'velocity_tcp_shoulder_width: 0.205\n'
                         'velocity_tcp_geometry_id: CUSTOM_SHOULDER_WIDTH_V1\n')
                tf.flush()
                file_cfg = self.load(entry, ['robot_version:=62',
                                             'velocity_tcp_geometry_file:=' + tf.name])
                self.assertEqual(
                    file_cfg.params['/ik_ros_uni/velocity_tcp_shoulder_width'].value,
                    .205)


if __name__ == "__main__":
    unittest.main()
