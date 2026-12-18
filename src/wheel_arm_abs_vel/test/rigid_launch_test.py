#!/usr/bin/env python3
"""Resolve the deployed launch tree with a fresh parameter dictionary for each profile."""
from pathlib import Path
import roslaunch.config
import sys
import yaml

package = Path(__file__).resolve().parents[1]
def resolve(name, *args):
    return roslaunch.config.load_config_default(
        [(str(package / "launch" / (name + ".launch")), list(args))], None, verbose=False)

models = (62, 63, 210062, 300062, 310062, 400062, 400063)
for i, model in enumerate(models):
    source = ("quest", "pico")[i % 2]
    config = resolve(source + "_rigid_controller", "robot_version:=" + str(model), "real:=false", "start_controller:=true")
    params = {k: p.value for k, p in config.params.items()}
    assert "/simulation_initial_lower_arm_joint_state" not in params
    assert params["/dynamics_backend"] == "rnea" and params["/dynamics/rnea_profile"] == "rigid"
    assert "/dynamics/rnea/acceleration_gain" not in params
    assert "/absolute_velocity_ik/hand_mapping_mode" not in params
    assert "/absolute_velocity_ik/wrist_envelope/j5/velocity" not in params
    assert params["/dynamics/rnea_rigid_controller/acceleration_cutoff_hz"] == 20.
    assert len(params["/dynamics/rnea_rigid_controller/ddq_feedforward_gains"]) == 18
    friction_scale = params["/dynamics/rnea_rigid_controller/friction_comp_scale"]
    assert len(friction_scale) == 18 and all(0. <= s <= 0.85 for s in friction_scale)
    assert all(0. <= s <= 0.65 for s in friction_scale[:3])
    assert not any([friction_scale[3]] + friction_scale[8:11] + friction_scale[15:])
    assert params["/j3_overshoot_profile/enabled"] is False
    assert params["/wbc_frequency"] == 500 and params["/rigid_velocity_ik/solver_rate_hz"] == 500
    assert params["/rigid_velocity_ik/enable_base_motion"] is True
    assert params["/rigid_controller_mapper/enable_reachability_base"] is True
    assert params["/vr_ik/use_whole_body_base_reference"] is True
    assert params["/base_locked"] is False
    nodes = {n.name: n for n in config.nodes}
    assert nodes["rigid_velocity_ik"].type == "pinocchio_velocity_ik_node"
    assert nodes["rigid_controller_mapper"].type == "rigid_controller_mapper_node"
    for name, role in (("rigid_controller_mapper", "rigid_mapper"), ("rigid_velocity_ik", "ik"),
                       (source + "_rigid_monitor", "background")):
        assert nodes[name].launch_prefix.endswith("/whole_body_ik_runtime.sh " + role)
    assert nodes[source + "_rigid_monitor"].type == ("quest_rigid_monitor_node" if source=="quest" else "monitor_pico.py")
    if source == "pico":
        assert nodes["pico_rigid_monitor"].args == "--rigid"
    assert not ({"ik_ros", "monitor_quest3", "monitor_quest3_cpp", "rigid_head_follow"} & nodes.keys())
    assert sum(n.name == "head_control_node" for n in config.nodes) == 1
    assert params["/head_control_node/head_control_mode"] == "track_hand"
    assert params["/head_control_node/head_track_target"] == "both_hands_midpoint"
    print("P1 resolved", source, model, "500/500 Hz family=True")
for source in ("quest", "pico"):
    config = resolve(source + "_rigid_controller", "robot_version:=62", "real:=true", "start_controller:=true", "peer_ip:=127.0.0.1",
                     "stiffness:=Stable", "dynamic_bandwidth_hz:=12")
    assert config.params["/rigid_velocity_ik/dynamic_bandwidth_hz"].value == 12.
    assert config.params["/rigid_controller_mapper/stiffness"].value == "Stable"
    assert config.params["/base_locked"].value is False

# Verify concise two-terminal real-robot defaults (zero extra flags on Term 1; only peer_ip on Term 2).
real_term1_default = resolve("load_kuavo_real_velocity_ik", "robot_version:=62")
assert real_term1_default.params["/dynamics_backend"].value == "rnea"
assert real_term1_default.params["/dynamics/rnea_profile"].value == "rigid"
assert real_term1_default.params["/dynamics/rnea_rigid_controller/acceleration_cutoff_hz"].value == 20.
assert real_term1_default.params["/base_locked"].value is False
assert real_term1_default.params["/vr_ik/use_whole_body_base_reference"].value is True
assert not ({"ik_ros", "arms_ik_node"} & {n.name for n in real_term1_default.nodes})
real_term2_default = resolve("quest_rigid_controller", "peer_ip:=192.168.5.6")
term2_nodes = {n.name for n in real_term2_default.nodes}
assert not ({"nodelet_controller", "absolute_mujoco"} & term2_nodes)
assert {"quest_rigid_monitor", "robot_state_server", "rigid_controller_mapper", "rigid_velocity_ik", "rigid_end_effector"} <= term2_nodes
assert real_term2_default.params["/quest_rigid_monitor/peer_ip"].value == "192.168.5.6"
assert real_term2_default.params["/rigid_controller_mapper/catchup_linear_speed"].value == 0.55
assert real_term2_default.params["/rigid_controller_mapper/hmd_to_shoulder_center"].value == [-0.155, 0.0, 0.10]
assert sum(n.name == "head_control_node" for n in real_term2_default.nodes) == 1
assert "rigid_head_follow" not in term2_nodes
assert real_term2_default.params["/head_control_node/head_control_mode"].value == "track_hand"
assert real_term2_default.params["/head_control_node/head_track_target"].value == "both_hands_midpoint"
assert real_term2_default.params["/absolute/head_control_mode"].value == "track_hand"
assert real_term2_default.params["/absolute/head_mode_service"].value == "/head_control_node/set_head_control_mode"
assert real_term2_default.params["/rigid_velocity_ik/publish_legacy_arm_traj"].value is True
assert real_term2_default.params["/rigid_velocity_ik/publish_absolute_bag_topics"].value is True
assert real_term2_default.params["/rigid_velocity_ik/output_prefix"].value == "/velocity_ik_shadow"
assert real_term2_default.params["/rigid_velocity_ik/base_state_allow_clock_offset"].value is True
assert real_term2_default.params["/vr_ik/teleop_mode"].value == "absolute"
assert real_term2_default.params["/rigid_controller_mapper/teleop_mode"].value == "absolute"
assert real_term2_default.params["/rigid_velocity_ik/teleop_mode"].value == "absolute"

for entry in ("load_kuavo_absolute_sim_base", "load_kuavo_real_velocity_ik"):
    config = resolve(entry, "robot_version:=62", "dynamics_backend:=rnea", "rnea_profile:=legacy", "with_ik:=false")
    assert config.params["/dynamics/rnea_profile"].value == "legacy"
    with (package / "config/rnea.yaml").open() as f:
        legacy = yaml.safe_load(f)
    for k,v in legacy.items():
        assert config.params["/dynamics/rnea/" + k].value == v
    assert not any(k.startswith("/dynamics/rnea_rigid_controller/") for k in config.params)
print("P1 new real trees and original A/B dynamics profiles resolved")

for source in ("quest","pico"):
    config = resolve(source+"_rigid_controller","start_controller:=false","robot_version:=62",
                     "position_scale:=1.12","wrist_to_tcp_position_ratio:=0.35",
                     "ee_type:=heiman","enable_vr_stop_robot:=false","head_control_mode:=track_hand")
    nodes = {n.name for n in config.nodes}
    assert "head_control_node" in nodes and not {"nodelet_controller","absolute_mujoco","rigid_head_follow"} & nodes
    assert config.params["/rigid_controller_mapper/position_scale"].value == 1.12
    assert config.params["/rigid_controller_mapper/enable_vr_stop_robot"].value is False
    assert config.params["/rigid_controller_mapper/quest_stick_confirm_frames"].value == 100
    assert config.params["/rigid_velocity_ik/wrist_to_tcp_position_ratio"].value == .35
    assert config.params["/rigid_end_effector/ee_type"].value == "heiman"
    assert config.params["/rigid_controller_mapper/tracking_correction_speed"].value == 0.
    assert config.params["/rigid_controller_mapper/enable_torso_follow"].value is False
    assert config.params["/rigid_controller_mapper/keymap_profile"].value == "dual_mode_grip"
    assert config.params["/rigid_velocity_ik/predicted_imu_weight"].value == 0.
    assert config.params["/rigid_velocity_ik/w_posture"].value == 0.002
    assert config.params["/rigid_velocity_ik/post_acquisition_feedback_clamp"].value is False
    assert config.params["/rigid_velocity_ik/dynamic_bandwidth_hz"].value == 10.
    assert config.params["/rigid_velocity_ik/imu_linear_speed_limit"].value == 3.5
    assert config.params["/rigid_velocity_ik/joint_jerk/limits/zarm_l1_joint"].value == 4600.
    assert config.params["/rigid_velocity_ik/joint_jerk/limits/waist_yaw_joint"].value == 1600.
    assert config.params["/rigid_velocity_ik/torso_reference_frequency"].value == 3.6
    assert config.params["/rigid_velocity_ik/coherent_filter_enabled"].value is True
    assert config.params["/rigid_velocity_ik/natural_elbow_swivel/nullspace_projection"].value is True
    assert config.params["/rigid_velocity_ik/lower_joint_velocity_cap"].value == [1.10, 1.15, 1.45, 3.60]
    assert config.params["/rigid_velocity_ik/decouple_waist_from_hands"].value is True
    assert config.params["/rigid_velocity_ik/rigid_torso_velocity_penalty_flexible"].value == [0.18, 0.16, 0.12, 0.03]
    assert config.params["/rigid_velocity_ik/clearance_barrier/enabled"].value is True
    if source == "quest":
        assert config.params["/rigid_controller_mapper/torso_se3_relative_angles"].value is True
        assert config.params["/rigid_controller_mapper/left_grip_to_tcp_rpy_deg"].value == [-15.0, -12.0, -10.0]
        assert config.params["/rigid_controller_mapper/right_grip_to_tcp_rpy_deg"].value == [15.0, -12.0, 10.0]
    sg100 = [n for n in config.nodes if n.name == "sg100_mapper_bridge"][0]
    assert "--machine-mode=auto" in sg100.args

torso_on = resolve("quest_rigid_controller", "start_controller:=false", "robot_version:=62", "enable_torso_follow:=true")
assert torso_on.params["/rigid_controller_mapper/enable_torso_follow"].value is True
assert torso_on.params["/rigid_controller_mapper/use_controller_midpoint_engage"].value is False
assert torso_on.params["/rigid_controller_mapper/catchup_on_grip_resume"].value is True

for launch_name in ("quest_rigid_controller", "quest_dds_rigid_controller", "pico_rigid_controller", "quest_webxr_rigid_controller"):
    inc_cfg = resolve(launch_name, "start_controller:=false", "robot_version:=62", "teleop_mode:=incremental")
    assert inc_cfg.params["/vr_ik/teleop_mode"].value == "incremental"
    assert inc_cfg.params["/rigid_controller_mapper/teleop_mode"].value == "incremental"
    assert inc_cfg.params["/rigid_velocity_ik/teleop_mode"].value == "incremental"

for mount in ("chest", "head"):
    default_mount = resolve("quest_rigid_controller", "start_controller:=false", "robot_version:=62", "hmd_mount_mode:=" + mount)
    assert sum(n.name == "head_control_node" for n in default_mount.nodes) == 1
    assert "rigid_head_follow" not in {n.name for n in default_mount.nodes}
    assert default_mount.params["/head_control_node/head_control_mode"].value == "track_hand"
    assert default_mount.params["/head_control_node/head_track_target"].value == "both_hands_midpoint"
chest_mode = resolve("quest_rigid_controller", "start_controller:=false", "robot_version:=62", "hmd_mount_mode:=chest", "head_control_mode:=vr_follow")
assert chest_mode.params["/rigid_head_follow/mode"].value == "fixed"
assert chest_mode.params["/absolute/head_mode_service"].value == "/quest3/set_head_control_mode"
assert chest_mode.params["/rigid_controller_mapper/chest_mount_live_shoulder_follow"].value is True
head_mode = resolve("quest_rigid_controller", "start_controller:=false", "robot_version:=62", "hmd_mount_mode:=head", "head_control_mode:=vr_follow")
assert head_mode.params["/rigid_head_follow/mode"].value == "vr_follow"
assert head_mode.params["/absolute/head_mode_service"].value == "/quest3/set_head_control_mode"
assert head_mode.params["/rigid_controller_mapper/chest_mount_live_shoulder_follow"].value is False

for entry in ("load_kuavo_real_velocity_ik","load_kuavo_absolute_sim_base"):
    config_default=resolve(entry,"robot_version:=62","dynamics_backend:=rnea","rnea_profile:=rigid","with_ik:=false")
    assert config_default.params["/j3_overshoot_profile/enabled"].value is False
    config=resolve(entry,"robot_version:=300062","dynamics_backend:=rnea","rnea_profile:=rigid","with_ik:=false","j3_overshoot_profile:=true")
    assert config.params["/j3_overshoot_profile/enabled"].value is True
    assert config.params["/j3_overshoot_profile/j3_kd"].value == 18.

audit=resolve("quest_rigid_controller","start_controller:=false","record_acceptance:=true")
for key in ("diagnostic_rate_hz","formal_reference_mirror_rate_hz"):
    assert audit.params["/rigid_velocity_ik/"+key].value==500.
assert audit.params["/rigid_velocity_ik/rigid_layer_trace"].value is True

wbc=resolve("quest_rigid_controller","real:=false","start_controller:=true","dynamics_backend:=wbc","record_acceptance:=true","robot_version:=62")
assert wbc.params["/dynamics_backend"].value=="wbc"
assert wbc.params["/dynamics/rnea_shadow"].value is False
assert wbc.params["/dynamics/record_rigid_inputs"].value is True

webxr=resolve("quest_webxr_rigid_controller","start_controller:=false","robot_version:=62","webxr_port:=9443","webxr_https:=true")
webxr_nodes={n.name:n for n in webxr.nodes}
assert webxr_nodes["quest_webxr_bridge"].type=="quest_webxr_bridge.py"
assert webxr_nodes["quest_webxr_bridge"].launch_prefix.endswith("/whole_body_ik_runtime.sh background")
assert "--port 9443" in webxr_nodes["quest_webxr_bridge"].args and "--https" in webxr_nodes["quest_webxr_bridge"].args
assert webxr.params["/quest_rigid_monitor/peer_ip"].value=="127.0.0.1"

for launch_name in ("quest_rigid_controller", "quest_dds_rigid_controller", "pico_rigid_controller", "quest_webxr_rigid_controller"):
    rb = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=true",
                 "dynamics_backend:=wbc")
    assert rb.params["/rigid_velocity_ik/world_frame"].value == "odom"
    assert rb.params["/rigid_velocity_ik/enable_base_motion"].value is True
    assert rb.params["/rigid_velocity_ik/reachability_base/enabled"].value is True
    assert rb.params["/rigid_controller_mapper/enable_reachability_base"].value is True
    assert rb.params["/vr_ik/use_whole_body_base_reference"].value is True
    assert rb.params["/base_locked"].value is False
    locked = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=true",
                     "enable_reachability_base:=false", "base_locked:=true")
    assert locked.params["/rigid_velocity_ik/enable_base_motion"].value is False
    assert locked.params["/rigid_controller_mapper/enable_reachability_base"].value is False
    assert locked.params["/vr_ik/use_whole_body_base_reference"].value is False
    assert locked.params["/base_locked"].value is True

dds = resolve("quest_dds_rigid_controller", "start_controller:=false", "robot_version:=62",
              "dds_domain_id:=7", "dds_topic:=rt/teleoperation/quest/motion_frame")
dds_nodes = {n.name: n for n in dds.nodes}
assert dds_nodes["quest_dds_rigid_bridge"].type == "quest_dds_rigid_bridge_node"
assert dds_nodes["quest_dds_rigid_bridge"].launch_prefix.endswith("/whole_body_ik_runtime.sh background")
assert "quest_rigid_monitor" not in dds_nodes
assert dds.params["/quest_dds_rigid_bridge/dds_domain_id"].value == 7
assert dds.params["/quest_dds_rigid_bridge/dds_topic"].value == "rt/teleoperation/quest/motion_frame"
assert dds.params["/rigid_controller_mapper/input_source"].value == "quest_dds"
assert dds.params["/rigid_controller_mapper/absolute_target_at_tcp"].value is False
assert dds.params["/rigid_controller_mapper/left_controller_to_wrist_offset"].value == [-0.070, 0.020, 0.075]
assert dds.params["/rigid_controller_mapper/right_controller_to_wrist_offset"].value == [-0.070, -0.020, 0.075]
assert dds.params["/rigid_controller_mapper/left_grip_to_tcp_rpy_deg"].value == [-15.0, -12.0, -10.0]
assert dds.params["/rigid_controller_mapper/right_grip_to_tcp_rpy_deg"].value == [15.0, -12.0, 10.0]
assert dds.params["/rigid_controller_mapper/enable_tpose_auto_calibration"].value is True
assert dds.params["/rigid_velocity_ik/wrist_to_tcp_position_ratio"].value == 0.
tool_profile = resolve("quest_dds_rigid_controller", "start_controller:=false", "astribot_tool:=true")
assert tool_profile.params["/rigid_controller_mapper/rigid_tool_registration"].value is True
assert tool_profile.params["/rigid_controller_mapper/left_grip_to_tcp_rpy_deg"].value == [0., -60., 0.]
assert tool_profile.params["/rigid_velocity_ik/wrist_to_tcp_position_ratio"].value == 1.
override = resolve("quest_dds_rigid_controller", "start_controller:=false", "wrist_to_tcp_position_ratio:=0.35")
assert override.params["/rigid_velocity_ik/wrist_to_tcp_position_ratio"].value == .35
real_dds = resolve("quest_dds_rigid_controller", "start_controller:=false", "real:=true")
assert real_dds.params["/rigid_controller_mapper/catchup_linear_speed"].value == 0.55
assert real_dds.params["/rigid_controller_mapper/catchup_angular_speed"].value == 2.00
assert dds.params["/rigid_controller_mapper/keymap_profile"].value == "dual_mode_grip"
for launch_name in ("quest_rigid_controller", "quest_dds_rigid_controller", "pico_rigid_controller", "quest_webxr_rigid_controller"):
    syn_locked = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=true",
                         "whole_body_mode:=synergy", "base_locked:=true")
    assert syn_locked.params["/base_locked"].value is True, "explicit base_locked:=true must still hard-lock wheels in synergy"
    syn = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=true",
                  "whole_body_mode:=synergy")
    assert syn.params["/rigid_velocity_ik/world_frame"].value == "odom"
    assert syn.params["/rigid_velocity_ik/enable_base_motion"].value is True
    assert syn.params["/rigid_velocity_ik/reachability_base/enabled"].value is True
    assert syn.params["/rigid_velocity_ik/reachability_base/whole_body_mode"].value == "synergy"
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/hand_comfort_enabled"].value is True
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/hand_yaw_comfort_enabled"].value is True
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/hand_squat_synergy_enabled"].value is False
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/hand_lean_assist_max_dx_m"].value == 0.0
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/hand_lean_assist_max_pitch_rad"].value == 0.0
    assert syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/yaw_deadzone_rad"].value == 0.24
    assert syn.params["/rigid_controller_mapper/enable_reachability_base"].value is True
    assert syn.params["/rigid_controller_mapper/enable_torso_follow"].value is True
    assert syn.params["/rigid_controller_mapper/default_work_base_linkage_enabled"].value is True
    assert syn.params["/vr_ik/use_whole_body_base_reference"].value is True
    assert syn.params["/base_locked"].value is False
real_syn_t1 = resolve("load_kuavo_real_velocity_ik", "robot_version:=62", "whole_body_mode:=synergy", "base_locked:=false")
assert real_syn_t1.params["/vr_ik/use_whole_body_base_reference"].value is True
assert real_syn_t1.params["/base_locked"].value is False
for launch_name in ("quest_rigid_controller", "quest_dds_rigid_controller", "pico_rigid_controller", "quest_webxr_rigid_controller"):
    std_cfg = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=false")
    assert std_cfg.params["/rigid_velocity_ik/waist_limit_profile"].value == "standard"
    assert abs(std_cfg.params["/rigid_velocity_ik/torso_workspace_lower_offset"].value[1] - (-0.22)) < 1e-9
    assert abs(std_cfg.params["/rigid_velocity_ik/torso_workspace_upper_offset"].value[0] - 0.40) < 1e-9
    assert "/rigid_velocity_ik/bow_manifold_max_knee_rad" not in std_cfg.params

    deep_cfg = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=false",
                       "waist_limit_profile:=deep")
    assert deep_cfg.params["/rigid_velocity_ik/waist_limit_profile"].value == "deep"
    assert abs(deep_cfg.params["/rigid_velocity_ik/torso_workspace_lower_offset"].value[1] - (-0.34)) < 1e-9
    assert abs(deep_cfg.params["/rigid_velocity_ik/torso_workspace_upper_offset"].value[0] - 0.49) < 1e-9
    assert abs(deep_cfg.params["/rigid_velocity_ik/bow_manifold_max_knee_rad"].value - 0.84) < 1e-9
    assert abs(deep_cfg.params["/rigid_velocity_ik/bow_manifold_knee_pitch_ratio"].value - 0.78) < 1e-9

    fp_cfg = resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=false",
                     "waist_limit_profile:=floor_pick")
    assert fp_cfg.params["/rigid_velocity_ik/waist_limit_profile"].value == "floor_pick"
    assert abs(fp_cfg.params["/rigid_velocity_ik/torso_workspace_lower_offset"].value[1] - (-0.48)) < 1e-9
    assert abs(fp_cfg.params["/rigid_velocity_ik/torso_workspace_upper_offset"].value[0] - 0.56) < 1e-9
    assert abs(fp_cfg.params["/rigid_velocity_ik/torso_workspace_upper_offset"].value[2] - 1.5707963267948966) < 1e-9
    assert abs(fp_cfg.params["/rigid_velocity_ik/bow_manifold_max_knee_rad"].value - 1.1344640137963142) < 1e-9
    assert abs(fp_cfg.params["/rigid_velocity_ik/bow_manifold_knee_pitch_ratio"].value - 0.95) < 1e-9

    try:
        resolve(launch_name, "robot_version:=62", "real:=false", "start_controller:=false",
                "waist_limit_profile:=invalid_profile")
        raise AssertionError(f"{launch_name} accepted invalid waist_limit_profile")
    except Exception as exc:
        if isinstance(exc, AssertionError):
            raise

s62_cfg = resolve("quest_rigid_controller", "robot_version:=400062", "real:=true", "start_controller:=false")
assert s62_cfg.params["/rigid_velocity_ik/reachability_base/base_accel_limit"].value == [0.85, 0.70, 0.72]
assert s62_cfg.params["/rigid_velocity_ik/reachability_base/base_brake_accel"].value == [0.95, 0.78, 0.80]
assert abs(s62_cfg.params["/rigid_velocity_ik/reachability_base/continuous_footprint/yaw_coast_lead_s"].value - 0.280) < 1e-9
s62_syn = resolve("quest_rigid_controller", "robot_version:=400062", "real:=true", "start_controller:=false", "whole_body_mode:=synergy")
assert s62_syn.params["/rigid_velocity_ik/reachability_base/base_accel_limit"].value == [0.85, 0.70, 0.72]
assert abs(s62_syn.params["/rigid_velocity_ik/reachability_base/continuous_footprint/yaw_deadzone_rad"].value - 0.24) < 1e-9
s62_sim = resolve("quest_rigid_controller", "robot_version:=400062", "real:=false", "start_controller:=false")
assert s62_sim.params["/rigid_velocity_ik/reachability_base/base_accel_limit"].value == [1.60, 1.05, 1.15]
assert s62_cfg.params["/rigid_controller_mapper/torso_yaw_deadband_degrees"].value == 0.0
assert abs(s62_cfg.params["/rigid_controller_mapper/pitch_deadband_degrees"].value - 2.8) < 1e-9
assert s62_cfg.params["/rigid_controller_mapper/torso_gains"].value == [0.0, 1.0, 1.0, 1.0]
assert abs(s62_cfg.params["/rigid_velocity_ik/coherent_rot_bandwidth_scale"].value - 1.05) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/wrist_envelope/j5/velocity"].value - 10.0) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/wrist_envelope/j5/acceleration"].value - 120.0) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/wrist_envelope/j6/acceleration"].value - 52.0) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/wrist_envelope/j7/acceleration"].value - 52.0) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/arm_boundary_execution_delay_wrist"].value - 0.012) < 1e-9
assert abs(s62_cfg.params["/rigid_velocity_ik/arm_boundary_execution_delay_wrist_j67"].value - 0.028) < 1e-9
print("21D reachability base + S62/S63 chassis overlays + whole_body_mode:=synergy + waist_limit_profile + Quest DDS launch profiles resolved")
