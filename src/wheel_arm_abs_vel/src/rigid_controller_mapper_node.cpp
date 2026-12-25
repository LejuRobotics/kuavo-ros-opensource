#include "wheel_arm_abs_vel/rigid_teleop/ros_geometry.h"
#include "wheel_arm_abs_vel/rigid_teleop/dual_mode_keymap.h"
#include "wheel_arm_abs_vel/rigid_teleop/tremor_filter.h"
#include "wheel_arm_abs_vel/rigid_teleop/pose_jump_guard.h"
#include "wheel_arm_abs_vel/rigid_teleop/manual_stick_shaper.h"
#include <wheel_arm_abs_vel/RigidTeleopAnchor.h>
#include <wheel_arm_abs_vel/RigidTeleopTarget.h>
#include "wheel_arm_abs_vel/rigid_teleop/control_state.h"
#include <wheel_arm_abs_vel/VrHapticEvent.h>
#include <wheel_arm_abs_vel/VrRigidTeleopFrame.h>
#include <kuavo_msgs/changeArmCtrlMode.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Int64.h>
#include <ros/callback_queue.h>
#include "wheel_arm_abs_vel/rigid_teleop/arm_scale_calibration.h"
#include <ros/ros.h>
#ifdef __linux__
#include <nlohmann/json.hpp>
#include <sched.h>
#include <sys/resource.h>
#include <system_error>
#endif

namespace rt = rigid_teleop;
using Frame = wheel_arm_abs_vel::VrRigidTeleopFrame;
using Target = wheel_arm_abs_vel::RigidTeleopTarget;
using Feedback = wheel_arm_abs_vel::RigidTeleopAnchor;
using Contract = wheel_arm_abs_vel::rigid_teleop::ControlStateContract;
using HapticMsg = wheel_arm_abs_vel::VrHapticEvent;
namespace {
void scheduleMappingThread() {
#ifdef __linux__
  const char* raw = std::getenv("KUAVO_RUNTIME_PARTITION_JSON");
  if (!raw) return;
  const auto profile = nlohmann::json::parse(raw);
  const auto cpus = profile.at("mapper_cpus").get<std::vector<int>>();
  cpu_set_t mask;
  CPU_ZERO(&mask);
  if (cpus.empty()) throw std::invalid_argument("empty mapper_cpus");
  for (int cpu : cpus) {
    if (cpu < 0 || cpu >= CPU_SETSIZE) throw std::invalid_argument("invalid mapper CPU");
    CPU_SET(cpu, &mask);
  }
  if (sched_setaffinity(0, sizeof(mask), &mask))
    throw std::system_error(errno, std::generic_category(), "Mapper CPU affinity");
  sched_param sched{};
  sched.sched_priority = profile.value("mapper_fifo_priority", 0);
  if (sched.sched_priority) {
    if (sched_setscheduler(0, SCHED_FIFO, &sched) == 0) {
      ROS_INFO("Rigid mapper thread on %s FIFO %d", profile.at("mapper_cpus").dump().c_str(), sched.sched_priority);
      return;
    }
    if (errno != EPERM && errno != EACCES)
      throw std::system_error(errno, std::generic_category(), "Mapper FIFO");
    ROS_WARN("Rigid mapper FIFO unavailable (%s), requesting mapper_nice", std::strerror(errno));
  }
  const int nice_value = profile.value("mapper_nice", 0);
  if (setpriority(PRIO_PROCESS, 0, nice_value))
    ROS_WARN("Rigid mapper nice %d unavailable (%s), effective nice %d", nice_value,
             std::strerror(errno), getpriority(PRIO_PROCESS, 0));
#endif
}
template<int N>
Eigen::Matrix<double,N,1> vectorParam(ros::NodeHandle& nh, const std::string& key,
                                       const Eigen::Matrix<double,N,1>& initial) {
  std::vector<double> v;
  if (!nh.hasParam(key)) return initial;
  if (!nh.getParam(key,v) || v.size()!=N || !Eigen::Map<Eigen::VectorXd>(v.data(),N).allFinite())
    throw std::invalid_argument("invalid "+key);
  return Eigen::Map<Eigen::Matrix<double,N,1>>(v.data());
}
rt::Parameters parameters(ros::NodeHandle& nh) {
  rt::Parameters p;
  p.hmd_to_neck=vectorParam<3>(nh,"hmd_to_neck_pivot_local",p.hmd_to_neck);
  p.grip_to_wrist[0]=vectorParam<3>(nh,"left_controller_to_wrist_offset",p.grip_to_wrist[0]);
  p.grip_to_wrist[1]=vectorParam<3>(nh,"right_controller_to_wrist_offset",p.grip_to_wrist[1]);
  p.gain=vectorParam<4>(nh,"torso_gains",p.gain);
  p.pitch_deadband=nh.param("pitch_deadband_degrees",8.)*M_PI/180.;
  p.position_scale=nh.param("position_scale",1.);
  const auto mode=nh.param<std::string>("mapping_mode","relative_incremental");
  p.absolute_target_at_tcp=nh.param("absolute_target_at_tcp",false);
  p.rigid_tool_registration=nh.param("rigid_tool_registration",false);
  if (mode=="relative_incremental") p.mapping_mode=rt::MappingMode::kRelativeIncremental;
  else if (mode=="astribot_absolute") p.mapping_mode=rt::MappingMode::kAstribotAbsolute;
  else throw std::invalid_argument("unknown rigid mapping_mode: "+mode);
  if (nh.hasParam("teleop_mode")) {
    const auto tmode=nh.param<std::string>("teleop_mode","absolute");
    if (tmode=="absolute") p.mapping_mode=rt::MappingMode::kAstribotAbsolute;
    else if (tmode=="incremental") p.mapping_mode=rt::MappingMode::kRelativeIncremental;
    else throw std::invalid_argument("unknown rigid teleop_mode: "+tmode+" (expected absolute or incremental)");
  }
  p.grip_to_tcp[0]=rt::rpyDegToQuat(vectorParam<3>(nh,"left_grip_to_tcp_rpy_deg",rt::Vec::Zero()));
  p.grip_to_tcp[1]=rt::rpyDegToQuat(vectorParam<3>(nh,"right_grip_to_tcp_rpy_deg",rt::Vec::Zero()));
  p.robot_neck_offset_from_torso=vectorParam<3>(nh,"robot_neck_offset_from_torso",p.robot_neck_offset_from_torso);
  p.hmd_to_shoulder_center=vectorParam<3>(nh,"hmd_to_shoulder_center",p.hmd_to_shoulder_center);
  p.arm_origin_offset[0]=vectorParam<3>(nh,"left_arm_origin_offset",p.arm_origin_offset[0]);
  p.arm_origin_offset[1]=vectorParam<3>(nh,"right_arm_origin_offset",p.arm_origin_offset[1]);
  p.robot_shoulder_half_width=nh.param("robot_shoulder_half_width",p.robot_shoulder_half_width);
  p.robot_usable_arm_length=nh.param("robot_usable_arm_length",p.robot_usable_arm_length);
  p.default_human_shoulder_half_width=nh.param("default_human_shoulder_half_width",p.default_human_shoulder_half_width);
  p.human_shoulder_span_ratio=nh.param("human_shoulder_span_ratio",p.human_shoulder_span_ratio);
  p.enable_tpose_auto_calibration=nh.param("enable_tpose_auto_calibration",p.enable_tpose_auto_calibration);
  p.tpose_min_span_m=nh.param("tpose_min_span_m",p.tpose_min_span_m);
  p.tpose_max_span_m=nh.param("tpose_max_span_m",p.tpose_max_span_m);
  p.tpose_max_height_diff_m=nh.param("tpose_max_height_diff_m",p.tpose_max_height_diff_m);
  p.tpose_max_depth_diff_m=nh.param("tpose_max_depth_diff_m",p.tpose_max_depth_diff_m);
  p.min_arm_scale=nh.param("min_arm_scale",p.min_arm_scale);
  p.max_arm_scale=nh.param("max_arm_scale",p.max_arm_scale);
  p.shoulder_comp_use_tcp_y=nh.param("shoulder_comp_use_tcp_y",p.shoulder_comp_use_tcp_y);
  p.midline_deadband_m=nh.param("midline_deadband_m",p.midline_deadband_m);
  p.shoulder_comp_full_y_m=nh.param("shoulder_comp_full_y_m",p.shoulder_comp_full_y_m);
  p.midline_inward_allowance_m=nh.param("midline_inward_allowance_m",p.midline_inward_allowance_m);
  p.radial_soft_knee_m=nh.param("radial_soft_knee_m",p.radial_soft_knee_m);
  p.radial_soft_cap_m=nh.param("radial_soft_cap_m",p.radial_soft_cap_m);
  p.use_controller_midpoint_engage=nh.param("use_controller_midpoint_engage",p.use_controller_midpoint_engage);
  p.catchup_on_grip_resume=nh.param("catchup_on_grip_resume",p.catchup_on_grip_resume);
  p.neck_offset_horizontal_frame=nh.param("neck_offset_horizontal_frame",p.neck_offset_horizontal_frame);
  p.torso_se3_relative_angles=nh.param("torso_se3_relative_angles",p.torso_se3_relative_angles);
  p.chest_mount_live_shoulder_follow=nh.param("chest_mount_live_shoulder_follow",p.chest_mount_live_shoulder_follow);
  p.torso_x_deadband_m=nh.param("torso_x_deadband_m",p.torso_x_deadband_m);
  p.torso_z_deadband_m=nh.param("torso_z_deadband_m",p.torso_z_deadband_m);
  p.torso_yaw_deadband=nh.param("torso_yaw_deadband_degrees",0.)*M_PI/180.;
  p.catchup_linear_speed=nh.param("catchup_linear_speed",p.catchup_linear_speed);
  p.catchup_angular_speed=nh.param("catchup_angular_speed",p.catchup_angular_speed);
  p.catchup_pos_tol=nh.param("catchup_pos_tol",p.catchup_pos_tol);
  p.catchup_ori_tol=nh.param("catchup_ori_tol",p.catchup_ori_tol);
  p.incremental_clutch_ramp_s=nh.param("incremental_clutch_ramp_s",p.incremental_clutch_ramp_s);
  if (!(std::isfinite(p.incremental_clutch_ramp_s) && p.incremental_clutch_ramp_s>=0. && p.incremental_clutch_ramp_s<=1.0))
    throw std::invalid_argument("invalid incremental_clutch_ramp_s");
  if (!(p.position_scale>0. && std::isfinite(p.position_scale) && p.pitch_deadband>=0. && p.pitch_deadband<M_PI/2 &&
        p.torso_x_deadband_m>=0. && std::isfinite(p.torso_x_deadband_m) &&
        p.torso_z_deadband_m>=0. && std::isfinite(p.torso_z_deadband_m) &&
        p.torso_yaw_deadband>=0. && p.torso_yaw_deadband<M_PI/2))
    throw std::invalid_argument("invalid rigid mapping scale or torso deadband");
  if (!(p.robot_shoulder_half_width>=0. && std::isfinite(p.robot_shoulder_half_width) &&
        p.robot_usable_arm_length>0. && std::isfinite(p.robot_usable_arm_length) &&
        p.default_human_shoulder_half_width>0. && std::isfinite(p.default_human_shoulder_half_width) &&
        p.human_shoulder_span_ratio>0.05 && p.human_shoulder_span_ratio<0.60 &&
        p.min_arm_scale>0. && p.max_arm_scale>=p.min_arm_scale &&
        p.tpose_min_span_m>0. && p.tpose_max_span_m>=p.tpose_min_span_m &&
        std::isfinite(p.midline_deadband_m) && p.midline_deadband_m>=0. && p.midline_deadband_m<=0.35 &&
        std::isfinite(p.shoulder_comp_full_y_m) && p.shoulder_comp_full_y_m>=0. && p.shoulder_comp_full_y_m<=0.80 &&
        std::isfinite(p.midline_inward_allowance_m) && p.midline_inward_allowance_m>=0. && p.midline_inward_allowance_m<=0.12 &&
        std::isfinite(p.radial_soft_knee_m) && p.radial_soft_knee_m>=0. && p.radial_soft_knee_m<=1.2 &&
        std::isfinite(p.radial_soft_cap_m) && p.radial_soft_cap_m>=0. && p.radial_soft_cap_m<=1.5 &&
        (p.radial_soft_knee_m==0. || p.radial_soft_cap_m==0. || p.radial_soft_cap_m>p.radial_soft_knee_m+1e-3)))
    throw std::invalid_argument("invalid rigid T-pose calibration parameters");
  if (!(p.catchup_linear_speed>0. && std::isfinite(p.catchup_linear_speed) &&
        p.catchup_angular_speed>0. && std::isfinite(p.catchup_angular_speed) &&
        p.catchup_pos_tol>=0. && std::isfinite(p.catchup_pos_tol) &&
        p.catchup_ori_tol>=0. && std::isfinite(p.catchup_ori_tol)))
    throw std::invalid_argument("invalid rigid catchup parameters");
  return p;
}
}

class RigidMapperNode {
 public:
  RigidMapperNode() : priv_("~"), mapping_(parameters(priv_)), mapper_(mapping_),
      timeout_(priv_.param("channel_timeout",.15)),
      calibration_(priv_.param("nominal_arm_span_m",1.5818),timeout_,mapping_.position_scale),
      service_spinner_(1,&service_queue_) {
    const auto source=priv_.param<std::string>("input_source","quest");
    if (source!="quest" && source!="quest_dds" && source!="pico")
      throw std::invalid_argument("unknown rigid input_source: "+source);
    pico_=source=="pico";
    const auto keymap_profile=priv_.param<std::string>("keymap_profile","legacy");
    if (keymap_profile!="legacy" && keymap_profile!="dual_mode_grip")
      throw std::invalid_argument("unknown rigid keymap_profile: "+keymap_profile);
    dual_mode_keymap_enabled_=keymap_profile=="dual_mode_grip";
    const auto stiffness=priv_.param<std::string>("stiffness","Flexible");
    if (stiffness!="Flexible" && stiffness!="Stable") throw std::invalid_argument("invalid torso stiffness");
    stiffness_=stiffness=="Stable" ? Target::STABLE : Target::FLEXIBLE;
    confirm_frames_=priv_.param("quest_stick_confirm_frames",100);
    if (confirm_frames_ < 1) throw std::invalid_argument("quest_stick_confirm_frames must be positive");
    correction_.fill(rt::TrackingCorrection(priv_.param("tracking_correction_speed",.08)));
    rt::HandTremorFilterConfig tf_cfg;
    tf_cfg.enabled = priv_.param("enable_hand_tremor_filter", false);
    tf_cfg.pos_min_cutoff_hz = priv_.param("tremor_pos_min_cutoff_hz", tf_cfg.pos_min_cutoff_hz);
    tf_cfg.pos_beta = priv_.param("tremor_pos_beta", tf_cfg.pos_beta);
    tf_cfg.pos_d_cutoff_hz = priv_.param("tremor_pos_d_cutoff_hz", tf_cfg.pos_d_cutoff_hz);
    tf_cfg.pos_speed_deadband_m_s = priv_.param("tremor_pos_speed_deadband_m_s", tf_cfg.pos_speed_deadband_m_s);
    tf_cfg.pos_tremor_radius_m = priv_.param("tremor_pos_radius_m", tf_cfg.pos_tremor_radius_m);
    tf_cfg.ori_min_cutoff_hz = priv_.param("tremor_ori_min_cutoff_hz", tf_cfg.ori_min_cutoff_hz);
    tf_cfg.ori_beta = priv_.param("tremor_ori_beta", tf_cfg.ori_beta);
    tf_cfg.ori_d_cutoff_hz = priv_.param("tremor_ori_d_cutoff_hz", tf_cfg.ori_d_cutoff_hz);
    tf_cfg.ori_speed_deadband_rad_s = priv_.param("tremor_ori_speed_deadband_rad_s", tf_cfg.ori_speed_deadband_rad_s);
    tf_cfg.ori_tremor_radius_rad = priv_.param("tremor_ori_radius_deg", 1.6) * M_PI / 180.0;
    tf_cfg.max_cutoff_hz = priv_.param("tremor_max_cutoff_hz", tf_cfg.max_cutoff_hz);
    tf_cfg.vel_gate_full_m_s = priv_.param("tremor_vel_gate_full_m_s", tf_cfg.vel_gate_full_m_s);
    tf_cfg.ang_vel_gate_full_rad_s = priv_.param("tremor_ang_vel_gate_full_rad_s", tf_cfg.ang_vel_gate_full_rad_s);
    for (auto& tf : tremor_filter_) tf.setConfig(tf_cfg);
    rt::HandTremorFilterConfig lf_cfg;
    lf_cfg.enabled = priv_.param("enable_chest_lanyard_filter", mapping_.chest_mount_live_shoulder_follow);
    lf_cfg.pos_min_cutoff_hz = priv_.param("lanyard_pos_min_cutoff_hz", 6.5);
    lf_cfg.pos_beta = priv_.param("lanyard_pos_beta", 120.0);
    lf_cfg.pos_d_cutoff_hz = priv_.param("lanyard_pos_d_cutoff_hz", 8.0);
    lf_cfg.pos_speed_deadband_m_s = priv_.param("lanyard_pos_speed_deadband_m_s", 0.012);
    lf_cfg.pos_tremor_radius_m = priv_.param("lanyard_pos_radius_m", 0.0035);
    lf_cfg.ori_min_cutoff_hz = priv_.param("lanyard_ori_min_cutoff_hz", 6.5);
    lf_cfg.ori_beta = priv_.param("lanyard_ori_beta", 35.0);
    lf_cfg.ori_d_cutoff_hz = priv_.param("lanyard_ori_d_cutoff_hz", 8.0);
    lf_cfg.ori_speed_deadband_rad_s = priv_.param("lanyard_ori_speed_deadband_rad_s", 0.08);
    lf_cfg.ori_tremor_radius_rad = priv_.param("lanyard_ori_radius_deg", 0.7) * M_PI / 180.0;
    lf_cfg.max_cutoff_hz = priv_.param("lanyard_max_cutoff_hz", 45.0);
    lf_cfg.vel_gate_full_m_s = priv_.param("lanyard_vel_gate_full_m_s", 0.045);
    lf_cfg.ang_vel_gate_full_rad_s = priv_.param("lanyard_ang_vel_gate_full_rad_s", 0.28);
    hmd_lanyard_filter_.setConfig(lf_cfg);
    rt::PoseJumpGuardConfig jg_cfg;
    jg_cfg.enabled = priv_.param("enable_pose_jump_guard", true);
    jg_cfg.max_linear_speed_m_s = priv_.param("pose_jump_max_linear_speed_m_s", jg_cfg.max_linear_speed_m_s);
    jg_cfg.position_slack_m = priv_.param("pose_jump_position_slack_m", jg_cfg.position_slack_m);
    jg_cfg.max_angular_speed_rad_s = priv_.param("pose_jump_max_angular_speed_rad_s", jg_cfg.max_angular_speed_rad_s);
    jg_cfg.orientation_slack_rad = priv_.param("pose_jump_orientation_slack_deg",
        jg_cfg.orientation_slack_rad * 180.0 / M_PI) * M_PI / 180.0;
    jg_cfg.max_gap_s = priv_.param("pose_jump_max_gap_s", jg_cfg.max_gap_s);
    jg_cfg.confirm_frames = priv_.param("pose_jump_confirm_frames", jg_cfg.confirm_frames);
    jg_cfg.pure_translation_max_ori_rad = priv_.param("pose_jump_pure_translation_max_ori_deg",
        jg_cfg.pure_translation_max_ori_rad * 180.0 / M_PI) * M_PI / 180.0;
    jg_cfg.teleport_hold_s = priv_.param("pose_jump_teleport_hold_s", jg_cfg.teleport_hold_s);
    jg_cfg.rejoin_linear_speed_m_s = priv_.param("pose_jump_rejoin_linear_speed_m_s", jg_cfg.rejoin_linear_speed_m_s);
    jg_cfg.rejoin_angular_speed_rad_s = priv_.param("pose_jump_rejoin_angular_speed_rad_s", jg_cfg.rejoin_angular_speed_rad_s);
    jg_cfg.rejoin_linear_accel_m_s2 = priv_.param("pose_jump_rejoin_linear_accel_m_s2", jg_cfg.rejoin_linear_accel_m_s2);
    jg_cfg.rejoin_angular_accel_rad_s2 = priv_.param("pose_jump_rejoin_angular_accel_rad_s2", jg_cfg.rejoin_angular_accel_rad_s2);
    jg_cfg.snap_back_pos_tol_m = priv_.param("pose_jump_snap_back_pos_tol_m", jg_cfg.snap_back_pos_tol_m);
    jg_cfg.snap_back_ori_tol_rad = priv_.param("pose_jump_snap_back_ori_tol_deg",
        jg_cfg.snap_back_ori_tol_rad * 180.0 / M_PI) * M_PI / 180.0;
    for (auto& jg : jump_guard_) jg.setConfig(jg_cfg);
    stop_enabled_=priv_.param("enable_vr_stop_robot",true);
    enable_reachability_base_=priv_.param("enable_reachability_base",false);
    base_auto_enabled_=enable_reachability_base_;
    rt::ManualStickConfig ms_cfg;
    ms_cfg.speed_cap=vectorParam<3>(priv_,"manual_base_speed_cap",ms_cfg.speed_cap);
    ms_cfg.deadzone=priv_.param("manual_base_deadzone",ms_cfg.deadzone);
    ms_cfg.expo=priv_.param("manual_base_expo",ms_cfg.expo);
    ms_cfg.axial_deadband_ratio=priv_.param("manual_base_axial_deadband_ratio",ms_cfg.axial_deadband_ratio);
    ms_cfg.axial_full_ratio=priv_.param("manual_base_axial_full_ratio",ms_cfg.axial_full_ratio);
    ms_cfg.tau_rise_s=priv_.param("manual_base_tau_rise_s",ms_cfg.tau_rise_s);
    ms_cfg.tau_fall_s=priv_.param("manual_base_tau_fall_s",ms_cfg.tau_fall_s);
    manual_base_deadzone_=ms_cfg.deadzone;
    manual_base_filter_alpha_=priv_.param("manual_base_filter_alpha",.80);
    if (!(manual_base_filter_alpha_>=0. && manual_base_filter_alpha_<1.))
      throw std::invalid_argument("invalid manual base joystick parameters");
    manual_shaper_.setConfig(ms_cfg);
    rt::DualModeConfig dm_cfg;
    if (priv_.hasParam("teleop_mode")) {
      const auto tmode=priv_.param<std::string>("teleop_mode","absolute");
      if (tmode=="absolute") teleop_mode_=rt::TeleopMode::kAbsolute;
      else if (tmode=="incremental") teleop_mode_=rt::TeleopMode::kIncremental;
      else throw std::invalid_argument("unknown rigid teleop_mode: "+tmode);
    } else {
      teleop_mode_=rt::TeleopMode::kAbsolute;
    }
    dm_cfg.teleop_mode=teleop_mode_;
    dm_cfg.pico_compat_y_trigger_toggle=priv_.param("pico_compat_y_trigger_toggle",pico_);
    dm_cfg.enable_vr_stop_robot=stop_enabled_;
    dm_cfg.enable_reachability_base=enable_reachability_base_;
    dm_cfg.default_work_base_linkage_enabled=
        enable_reachability_base_ && priv_.param("default_work_base_linkage_enabled",false);
    const bool enable_torso_follow=priv_.param("enable_torso_follow",priv_.param("default_fold_arm_enabled",false));
    hold_on_stream_loss_=priv_.param("hold_on_stream_loss",!dual_mode_keymap_enabled_);
    arm_occlusion_grace_s_=std::max(0., priv_.param("arm_occlusion_grace_seconds",0.10));
    comm_loss_voice_timeout_s_=priv_.param("comm_loss_voice_timeout_s",1.0);
    const double tracking_loss_voice_s=priv_.param("tracking_loss_voice_timeout_s",0.35);
    const double voice_reject_throttle_s=priv_.param("voice_reject_throttle_s",3.0);
    if (!(std::isfinite(comm_loss_voice_timeout_s_) && comm_loss_voice_timeout_s_>0. &&
          std::isfinite(tracking_loss_voice_s) && tracking_loss_voice_s>0. &&
          std::isfinite(voice_reject_throttle_s) && voice_reject_throttle_s>=0.))
      throw std::invalid_argument("invalid voice prompt timeout/throttle parameters");
    tracking_voice_=rt::TrackingVoiceTracker(tracking_loss_voice_s);
    voice_reject_throttle_=rt::VoiceRejectThrottle(voice_reject_throttle_s);
    dm_cfg.default_fold_arm_enabled=enable_torso_follow;
    dm_cfg.torso_single_grip_allowed=priv_.param("torso_single_grip_allowed",false);
    dm_cfg.hold_on_stream_loss=hold_on_stream_loss_;
    dm_cfg.stick_deadzone=manual_base_deadzone_;
    dm_cfg.manual_lift_speed_m_s=priv_.param("manual_lift_speed_m_s",.14);
    dm_cfg.gesture_touch_dwell_s=priv_.param("gesture_touch_dwell_s",.25);
    if (!(std::isfinite(dm_cfg.manual_lift_speed_m_s) && dm_cfg.manual_lift_speed_m_s>0. &&
          std::isfinite(dm_cfg.gesture_touch_dwell_s) && dm_cfg.gesture_touch_dwell_s>=0.))
      throw std::invalid_argument("invalid dual_mode_grip parameters");
    dual_keymap_=rt::DualModeKeymap(dm_cfg);
    if (dual_mode_keymap_enabled_ || priv_.hasParam("enable_torso_follow")) {
      torso_enabled_=enable_torso_follow;
    }
    default_torso_enabled_=torso_enabled_;
    if (dual_mode_keymap_enabled_) {
      ROS_INFO("[RigidMapper] keymap_profile=dual_mode_grip (source=%s, teleop_mode=%s, mapping_mode=%s, torso_init=%s, base_linkage_init=%s, hold_on_stream_loss=%s; %s, waist: BOTH Grips+Y, base linkage: BOTH Grips+X, Z lift: Right Stick Y)",
               source.c_str(),
               teleop_mode_==rt::TeleopMode::kIncremental ? "incremental" : "absolute",
               mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute ? "astribot_absolute" : "relative_incremental",
               enable_torso_follow ? "ON" : "LOCKED",
               dm_cfg.default_work_base_linkage_enabled ? "ON" : "OFF",
               hold_on_stream_loss_ ? "ON" : "OFF",
               teleop_mode_==rt::TeleopMode::kIncremental
                   ? "start & re-anchor: Side Grip, reset: X+A"
                   : "start/reset: X+A, auto-align & joint-interp: Side Grip");
    }
    stop_pub_=nh_.advertise<std_msgs::Bool>("/stop_robot",1);
    haptic_pub_=nh_.advertise<HapticMsg>("/wheel_arm/vr_haptic_event",8);
    service_nh_.setCallbackQueue(&service_queue_);
    calibration_srv_=service_nh_.advertiseService("/rigid_teleop/calibrate_arm_scale",
                                                 &rt::ArmScaleCalibration::request,&calibration_);
    service_spinner_.start();
    if (!(timeout_>0. && std::isfinite(timeout_))) throw std::invalid_argument("invalid channel timeout");
    pub_=nh_.advertise<Target>("/wheel_arm/rigid_teleop_target",1);
    anchor_sub_=nh_.subscribe("/wheel_arm/rigid_anchor",1,&RigidMapperNode::feedback,this,ros::TransportHints().tcpNoDelay());
    input_=nh_.subscribe("/wheel_arm/vr_rigid_frame",1,&RigidMapperNode::receive,this,ros::TransportHints().tcpNoDelay());
    session_end_sub_=nh_.subscribe("/wheel_arm/vr_session_end",4,&RigidMapperNode::onSessionEnd,this,ros::TransportHints().tcpNoDelay());
    comm_watchdog_timer_=nh_.createTimer(ros::Duration(0.02),&RigidMapperNode::checkCommWatchdog,this);
  }

 private:
  void publishHaptic(const rt::HapticSignal& sig, int64_t now_ns) {
    const uint32_t filtered_voice = voice_reject_throttle_.filter(sig.voice_code, now_ns);
    if (sig.pattern==rt::HapticPattern::kNone && filtered_voice==rt::kVoiceNone) return;
    HapticMsg m;
    m.header.stamp=ros::Time::now();
    m.event_seq=++haptic_seq_;
    m.generated_monotonic_ns=now_ns;
    m.hand_mask=static_cast<uint8_t>(sig.hand);
    m.pattern=static_cast<uint8_t>(sig.pattern);
    m.amplitude=sig.amplitude;
    m.pulse_ms=sig.pulse_ms;
    m.gap_ms=sig.gap_ms;
    m.pulse_count=sig.pulse_count;
    m.priority=sig.priority;
    m.reason=sig.reason;
    m.voice_code=filtered_voice;
    m.voice_interrupt=(filtered_voice!=rt::kVoiceNone) ? sig.voice_interrupt : false;
    m.voice_ttl_ms=(filtered_voice!=rt::kVoiceNone) ? (sig.voice_ttl_ms ? sig.voice_ttl_ms : 2000u) : 0u;
    haptic_pub_.publish(m);
  }

  void feedback(const Feedback::ConstPtr& msg) {
    rt::Anchor a;
    for (int i=0;i<2;++i) {
      a.tcp[i]=rt::readPose(msg->tcp_pose[i]);
      a.control_to_tcp[i]=rt::xyz(msg->control_to_tcp_local[i]);
      if (!rt::validPose(a.tcp[i]) || !a.control_to_tcp[i].allFinite()) { ROS_ERROR_THROTTLE(1.,"Invalid rigid FK anchor"); return; }
    }
    a.torso=Eigen::Map<const rt::Feature>(msg->torso_feature.data());
    a.base_pose=Eigen::Map<const rt::Vec>(msg->base_pose.data());
    a.base_velocity=Eigen::Map<const rt::Vec>(msg->base_velocity.data());
    a.base_moving=msg->base_moving;
    {
      const auto& mq = msg->measured_torso_orientation;
      const rt::Quat q_torso(mq.w, mq.x, mq.y, mq.z);
      if (q_torso.coeffs().allFinite() && q_torso.squaredNorm() > 0.25) {
        a.torso_orientation = q_torso.normalized();
        a.torso_orientation_valid = true;
      }
    }
    if (!a.torso.allFinite() || !a.base_pose.allFinite() || !a.base_velocity.allFinite() ||
        msg->header.frame_id.empty() || msg->generated_monotonic_ns<=0) {
      ROS_ERROR_THROTTLE(1.,"Invalid rigid torso/base anchor"); return;
    }
    if (anchor_ns_==0) {
      ROS_INFO("[RigidMapper] Received first FK anchor (world=%s)", msg->header.frame_id.c_str());
    }
    anchor_=a; world_=msg->header.frame_id; anchor_ns_=msg->generated_monotonic_ns;
  }

  bool requestExternalMode() {
    kuavo_msgs::changeArmCtrlMode srv;
    srv.request.control_mode=2;
    for (const char* service : {"/wheel_arm_change_arm_ctrl_mode", "/change_arm_ctrl_mode"}) {
      if (!ros::service::call(service,srv) || !srv.response.result) {
        ROS_ERROR_STREAM("External arm mode rejected by " << service);
        if (std::string(service)=="/change_arm_ctrl_mode") {
          srv.request.control_mode=1;
          ros::service::call("/wheel_arm_change_arm_ctrl_mode",srv);
        }
        return false;
      }
    }
    return true;
  }

  void updateStick(double y, bool x) {
    if (std::abs(y)<.5) stick_ready_=true;
    if (!stick_ready_ || std::abs(y)<=.8) {stick_count_=0; return;}
    const int choice=(y>0 ? 1 : -1)*(x ? 2 : 1);
    if (choice!=stick_choice_) {stick_choice_=choice; stick_count_=0;}
    if (++stick_count_<confirm_frames_) return;
    torso_enabled_=choice!=-2;
    position_hold_=choice==-1;
    stick_ready_=false; stick_count_=0;
  }

  void filterManualStick(const std::array<double,3>& raw, double dt, rt::Vec& twist_body) {
    twist_body = manual_shaper_.step(raw, dt);
    manual_filtered_ = manual_shaper_.normalizedState();
  }
  void resetManualStick() {
    manual_shaper_.reset();
    manual_filtered_.setZero();
  }

  void receiveDualMode(const Frame::ConstPtr& f, std::array<rt::Sample,3>& s,
                       bool gap, bool interrupted, bool frame_origin_reset) {
    const auto& b=f->buttons;
    const double dt=last_receive_ ? std::clamp((f->receive_time_ns-last_receive_)*1.e-9,0.,0.1) : 0.;
    rt::DualModeButtons dm_b;
    dm_b.left_x=b.left_x; dm_b.left_y=b.left_y; dm_b.left_trigger=b.left_trigger; dm_b.left_grip=b.left_grip;
    dm_b.x_pressed=b.left_first_button_pressed; dm_b.y_pressed=b.left_second_button_pressed;
    dm_b.x_touched=b.left_first_button_touched; dm_b.y_touched=b.left_second_button_touched;
    dm_b.right_x=b.right_x; dm_b.right_y=b.right_y; dm_b.right_trigger=b.right_trigger; dm_b.right_grip=b.right_grip;
    dm_b.a_pressed=b.right_first_button_pressed; dm_b.b_pressed=b.right_second_button_pressed;
    dm_b.a_touched=b.right_first_button_touched; dm_b.b_touched=b.right_second_button_touched;

    const bool was_active=state_==Contract::CONTROL_ACTIVE;
    const bool prev_fold_enabled=dual_keymap_.foldArmEnabled();
    const bool prev_base_linkage=dual_keymap_.workBaseLinkageEnabled();
    const bool controllers_tracking_valid =
        (dm_b.left_grip <= 0.45 || f->pose_valid[0]) &&
        (dm_b.right_grip <= 0.45 || f->pose_valid[1]);
    const bool comm_recovered = comm_voice_lost_;
    if (comm_recovered) {
      comm_voice_lost_ = false;
      tracking_voice_.clearPendingLossStarts();
      ROS_INFO("[RigidMapper] VR stream recovered after comm timeout -> voice 307 (comm_recovered)");
      publishHaptic(rt::HapticSignal::voiceOnly(
          rt::kVoiceCommRecovered, /*prio=*/2, /*interrupt=*/false, "comm_recovered"),
          f->receive_time_ns);
    }
    const bool effective_interrupted = interrupted && !comm_fault_latched_;
    comm_fault_latched_ = false;
    const auto dm=dual_keymap_.step(dm_b, f->receive_time_ns, was_active, session_>0,
                                    effective_interrupted, f->pose_valid[2], anchor_.base_moving,
                                    controllers_tracking_valid, gap,
                                    f->pose_valid[0], f->pose_valid[1]);
    if (was_active && dm.mode_changed) {
      ROS_INFO("[RigidMapper] Operation mode -> %s",
               dm.mode==rt::OperationMode::kMove ? "MOVE" : "WORK");
    }
    if (was_active && dm.fold_arm_enabled!=prev_fold_enabled) {
      ROS_INFO("[RigidMapper] Waist/torso follow -> %s (mode=%s)",
               dm.fold_arm_enabled ? "ENABLED" : "LOCKED",
               dm.mode==rt::OperationMode::kMove ? "MOVE" : "WORK");
    }
    if (was_active && dm.work_base_linkage_enabled!=prev_base_linkage) {
      ROS_INFO("[RigidMapper] Work-mode base linkage -> %s (enable_reachability_base=%s)",
               dm.work_base_linkage_enabled ? "ENABLED" : "OFF",
               enable_reachability_base_ ? "true" : "false");
    }
    for (const auto& h : dm.haptics) {
      if (h.reason == "base_linkage_hold_too_long") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Base linkage toggle ignored: X held > 3.5s (release within 3.5s while holding BOTH grips)");
      } else if (h.reason == "base_linkage_need_both_grips") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Base linkage toggle ignored: squeeze BOTH grips while clicking X (current=%s)",
                          dm.work_base_linkage_enabled ? "ON" : "OFF");
      } else if (h.reason == "base_linkage_base_moving") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Base linkage toggle ignored: chassis is still moving (stop chassis first)");
      } else if (h.reason == "base_linkage_rejected") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Base linkage toggle ignored: only available in WORK mode (click B to switch from MOVE)");
      } else if (h.reason == "fold_hold_too_long") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Waist/torso toggle ignored: Y held > 3.5s (release within 3.5s while holding BOTH grips)");
      } else if (h.reason == "fold_need_both_grips") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Waist/torso toggle ignored: squeeze BOTH grips while clicking Y (current=%s)",
                          dm.fold_arm_enabled ? "ON" : "LOCKED");
      } else if (h.reason == "fold_rejected") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] Waist/torso toggle ignored: only available in WORK mode (click B to switch from MOVE)");
      } else if (h.reason == "prepare_rejected") {
        ROS_WARN_THROTTLE(0.5, "[RigidMapper] X+A start/reset rejected: hmd_valid=%d base_moving=%d interrupted=%d",
                          int(f->pose_valid[2]), int(anchor_.base_moving), int(effective_interrupted));
      }
    }

    // 06 Soft stop never waits for haptics: publish /stop_robot FIRST.
    if (dm.soft_stop_triggered) {
      std_msgs::Bool command; command.data=true;
      stop_pub_.publish(command);
    }
    for (const auto& h : dm.haptics) publishHaptic(h, f->receive_time_ns);

    if (dm.soft_stop_triggered || dm.fault_hold_triggered) {
      if (dm.soft_stop_triggered) {
        comm_voice_active_session_ = false;
        comm_voice_lost_ = false;
        tracking_voice_armed_ = false;
        tracking_voice_.reset();
      }
      if (was_active && dm.fault_hold_triggered && !dm.soft_stop_triggered) {
        ROS_WARN_THROTTLE(1.0,
            "[RigidMapper] Tracking/stream loss while active (pose_valid=[L:%d,R:%d,H:%d], grips=[%.2f,%.2f]) -> CONTROL_HOLD (check controller battery/FOV, then press X+A to resume)",
            int(f->pose_valid[0]), int(f->pose_valid[1]), int(f->pose_valid[2]),
            dm_b.left_grip, dm_b.right_grip);
      }
      state_=Contract::CONTROL_HOLD;
      manual_transit_active_=false; manual_transit_settling_=false; manual_transit_commanded_=false;
      auto_base_tracking_active_=false;
      manual_lift_active_=false; manual_lift_settling_=false;
      resetManualStick();
      arm_anchored_.fill(false); arm_pose_was_valid_.fill(false); arm_last_valid_ns_.fill(0);
      prev_any_grip_=false;
      for (auto& jg : jump_guard_) jg.reset();
      hmd_lanyard_filter_.reset();
    } else if (dm.engage_requested && !was_active) {
      const double anchor_age_s = anchor_ns_ ? (rt::hostTimeNs()-anchor_ns_)*1.e-9 : 1e9;
      if (!anchor_ns_ || anchor_age_s > timeout_ || !f->pose_valid[2]) {
        ROS_WARN_THROTTLE(1.0, "[RigidMapper] Engage ignored: anchor_ready=%d anchor_age=%.3fs hmd_valid=%d",
                          int(anchor_ns_!=0), anchor_age_s, int(f->pose_valid[2]));
        const uint32_t reject_voice =
            !f->pose_valid[2] ? rt::kVoiceCalibrationFailed : rt::kVoiceUnlockFailed;
        publishHaptic(rt::HapticSignal::rejectOrLimit(rt::HapticHand::kBoth,"prepare_rejected")
                          .withVoice(reject_voice),
                      f->receive_time_ns);
      } else if (requestExternalMode()) {
        // X+A engage / Side-Grip engage must NOT alter whether waist follow is locked or active!
        dual_keymap_.resetForNewSession(/*preserve_fold_arm=*/true);
        mapper_.setPositionScale(calibration_.beginActive());
        const bool check_tpose = (mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute) &&
                                 f->pose_valid[0] && f->pose_valid[1];
        const auto cal=mapper_.engageWithArms(s[2],s[0],s[1],check_tpose,anchor_);
        arm_anchored_.fill(false); arm_engaged_in_session_.fill(false); arm_pose_was_valid_.fill(false); arm_last_valid_ns_.fill(0); torso_live_=false;
        prev_any_grip_=false;
        manual_transit_active_=false; manual_transit_settling_=false; manual_transit_commanded_=false;
        auto_base_tracking_active_=false; auto_prev_base_=anchor_.base_pose;
        manual_lift_active_=false; manual_lift_settling_=false; manual_lift_was_clamped_=false;
        resetManualStick(); manual_prev_base_=anchor_.base_pose;
        manual_lift_prev_torso_world_=torsoWorldPos(anchor_);
        state_=Contract::CONTROL_ACTIVE; ++session_; generation_=std::max(generation_+1, session_); session_epoch_=f->tracking_epoch;
        last_engage_rx_ns_ = f->receive_time_ns;
        for (auto& c : correction_) c.reset();
        for (auto& tf : tremor_filter_) tf.reset();
        for (auto& jg : jump_guard_) jg.reset();
        hmd_lanyard_filter_.reset();
        comm_voice_active_session_ = true;
        comm_voice_lost_ = false;
        tracking_voice_armed_ = true;
        tracking_voice_.reset();
        publishHaptic(rt::HapticSignal::confirmShort2(rt::HapticHand::kBoth,"mode_work")
                          .withVoice(rt::kVoiceReadyWork),
                      f->receive_time_ns);
        if (teleop_mode_==rt::TeleopMode::kIncremental) {
          ROS_INFO("[RigidMapper] Incremental session engaged on Side Grip (scale=%.3f; X+A resets to startup pose)",
                   mapping_.position_scale);
        } else if (mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute) {
          if (mapping_.rigid_tool_registration) {
            ROS_INFO("[RigidMapper] Registered Astribot tool frame at the HMD neck pivot");
          } else if (cal.tpose_used) {
            ROS_INFO("[RigidMapper] T-POSE CALIBRATED on engage: span=%.3fm -> W_hum=%.3fm L_hum=%.3fm s_arm=%.3f dW=%.3fm",
                     cal.measured_span_m, cal.human_shoulder_half_width_m, cal.human_arm_length_m,
                     cal.arm_scale, cal.shoulder_width_comp_m);
          } else {
            ROS_INFO("[RigidMapper] Engaged absolute mode (non-T-pose): s_arm=%.3f W_hum=%.3fm dW=%.3fm (Side Grip auto-follows & joint-interpolates; X+A resets)",
                     cal.arm_scale, cal.human_shoulder_half_width_m, cal.shoulder_width_comp_m);
          }
        }
      } else {
        publishHaptic(rt::HapticSignal::rejectOrLimit(rt::HapticHand::kBoth,"prepare_rejected")
                          .withVoice(rt::kVoiceUnlockFailed),
                      f->receive_time_ns);
      }
    } else if (dm.reset_requested && was_active &&
               teleop_mode_ == rt::TeleopMode::kAbsolute &&
               !arm_engaged_in_session_[0] && !arm_engaged_in_session_[1] &&
               last_engage_rx_ns_ > 0 &&
               f->receive_time_ns >= last_engage_rx_ns_ &&
               (f->receive_time_ns - last_engage_rx_ns_) * 1.e-9 < engage_reset_holdoff_s_) {
      ROS_INFO_THROTTLE(0.5,
          "[RigidMapper] Ignored blind duplicate X+A %.2fs after engage (no Side Grip squeezed yet); re-confirming Ready/Work",
          (f->receive_time_ns - last_engage_rx_ns_) * 1.e-9);
      publishHaptic(rt::HapticSignal::confirmShort2(rt::HapticHand::kBoth, "mode_work")
                        .withVoice(rt::kVoiceReadyWork),
                    f->receive_time_ns);
    } else if (dm.reset_requested && (was_active || state_!=Contract::CONTROL_PREPARE)) {
      const bool manual_base_commanded =
          (manual_transit_active_ || manual_transit_settling_) &&
          manual_filtered_.norm() > 1e-3;
      const double anchor_age_s = anchor_ns_ ? (rt::hostTimeNs()-anchor_ns_)*1.e-9 : 1e9;
      const bool ready_for_reset = !manual_base_commanded && !anchor_.base_moving &&
                                   anchor_ns_ && anchor_age_s <= timeout_ &&
                                   (session_>0 || requestExternalMode());
      if (ready_for_reset) {
        // X+A reset returns all motors (waist+arms+head) to initial pose without altering waist lock/active state!
        dual_keymap_.resetForNewSession(/*preserve_fold_arm=*/true);
        state_=Contract::CONTROL_PREPARE;
        if (!session_) {
          session_=1;
          generation_=1;
          session_epoch_=f->tracking_epoch;
        } else {
          ++generation_;
        }
        arm_anchored_.fill(false); arm_engaged_in_session_.fill(false); arm_pose_was_valid_.fill(false); arm_last_valid_ns_.fill(0);
        prev_any_grip_=false;
        torso_live_=false;
        manual_transit_active_=false; manual_transit_settling_=false; manual_transit_commanded_=false;
        auto_base_tracking_active_=false;
        manual_lift_active_=false; manual_lift_settling_=false; manual_lift_was_clamped_=false;
        resetManualStick();
        for (auto& c : correction_) c.reset();
        for (auto& tf : tremor_filter_) tf.reset();
        for (auto& jg : jump_guard_) jg.reset();
        hmd_lanyard_filter_.reset();
        comm_voice_active_session_ = false;
        comm_voice_lost_ = false;
        last_engage_rx_ns_ = 0;
        tracking_voice_armed_ = false;
        tracking_voice_.reset();
        publishHaptic(rt::HapticSignal::confirmShort1(rt::HapticHand::kBoth,"mode_reset"), f->receive_time_ns);
        ROS_INFO("[RigidMapper] X+A reset -> CONTROL_PREPARE (smooth joint-space return to startup pose; %s)",
                 teleop_mode_==rt::TeleopMode::kIncremental
                     ? "squeeze Side Grip to resume incremental control"
                     : "press X+A again to start");
      } else {
        ROS_WARN_THROTTLE(1.0,
            "[RigidMapper] Reset ignored: manual_cmd=%d base_moving=%d anchor_ready=%d anchor_age=%.3fs",
            int(manual_base_commanded), int(anchor_.base_moving), int(anchor_ns_!=0), anchor_age_s);
        const uint32_t reset_reject_voice =
            (manual_base_commanded || anchor_.base_moving) ? rt::kVoiceBaseNotStopped : rt::kVoiceNone;
        publishHaptic(rt::HapticSignal::rejectOrLimit(rt::HapticHand::kBoth,"prepare_rejected")
                          .withVoice(reset_reject_voice),
                      f->receive_time_ns);
      }
    } else if ((!was_active || (!dm.arm_authorized[0] && !dm.arm_authorized[1])) &&
               !dm.soft_stop_triggered && !dm_b.y_pressed && !dm_b.b_pressed &&
               teleop_mode_==rt::TeleopMode::kAbsolute) {
      // Immediate tactile + log feedback if the operator attempts X+A while one hand is outside
      // chest-mounted Quest 3 FOV (QRT1 zeroes buttons on untracked hands). Holding the visible
      // button continuously for 0.18 s still completes unlock/reset automatically.
      const bool x_blocked_by_right_fov = dm_b.x_pressed && !dm_b.a_pressed && f->pose_valid[0] && !f->pose_valid[1];
      const bool a_blocked_by_left_fov = dm_b.a_pressed && !dm_b.x_pressed && f->pose_valid[1] && !f->pose_valid[0];
      if ((x_blocked_by_right_fov && !prev_inactive_x_fov_warn_) ||
          (a_blocked_by_left_fov && !prev_inactive_a_fov_warn_)) {
        if ((f->receive_time_ns - last_fov_haptic_ns_) * 1e-9 >= 0.55) {
          last_fov_haptic_ns_ = f->receive_time_ns;
          publishHaptic(
              rt::HapticSignal::weakShort1(
                  x_blocked_by_right_fov ? rt::HapticHand::kLeft : rt::HapticHand::kRight,
                  "controller_fov_lost"),
              f->receive_time_ns);
        }
        ROS_WARN_THROTTLE(1.0,
            "[RigidMapper] X+A %s: %s controller out of Quest FOV (pose_valid=[L:%d,R:%d,H:%d]) — raise hand into view or hold %s for 0.18s",
            was_active ? "reset" : "unlock",
            x_blocked_by_right_fov ? "RIGHT" : "LEFT",
            int(f->pose_valid[0]), int(f->pose_valid[1]), int(f->pose_valid[2]),
            x_blocked_by_right_fov ? "X" : "A");
      }
      prev_inactive_x_fov_warn_ = x_blocked_by_right_fov;
      prev_inactive_a_fov_warn_ = a_blocked_by_left_fov;
      if (!was_active && state_!=Contract::CONTROL_PREPARE && b.left_trigger > 0.5 && b.right_trigger > 0.5) {
        ROS_INFO_THROTTLE(2.0, "[RigidMapper] Inactive (absolute): press X + A simultaneously to start");
      }
    } else if (!was_active && state_!=Contract::CONTROL_PREPARE &&
               (b.left_trigger > 0.5 && b.right_trigger > 0.5)) {
      prev_inactive_x_fov_warn_ = false;
      prev_inactive_a_fov_warn_ = false;
      ROS_INFO_THROTTLE(2.0,
          teleop_mode_==rt::TeleopMode::kIncremental
              ? "[RigidMapper] Inactive (incremental): squeeze Side Grip to engage directly"
              : "[RigidMapper] Inactive (absolute): press X + A simultaneously to start");
    } else {
      prev_inactive_x_fov_warn_ = false;
      prev_inactive_a_fov_warn_ = false;
    }

    if (tracking_voice_armed_ && !dm.soft_stop_triggered) {
      if (gap || comm_recovered) {
        tracking_voice_.clearPendingLossStarts();
      } else {
        std::vector<rt::HapticSignal> tracking_events;
        tracking_voice_.step({{bool(f->pose_valid[0]), bool(f->pose_valid[1]), bool(f->pose_valid[2])}},
                             f->receive_time_ns, tracking_events);
        for (const auto& tev : tracking_events) {
          publishHaptic(tev, f->receive_time_ns);
        }
      }
    }

    const bool now_active=state_==Contract::CONTROL_ACTIVE;
    const double frame_time_s = f->receive_time_ns * 1.e-9;
    for (int i=0;i<3;++i) {
      const bool arm_ok=i==2 || dm.arm_authorized[i];
      if (!now_active || !arm_ok || interrupted) {
        jump_guard_[i].reset();
      } else if (i < 2 && arm_anchored_[i] && !arm_pose_was_valid_[i] &&
                 arm_last_valid_ns_[i] > 0 &&
                 (f->receive_time_ns - arm_last_valid_ns_[i]) * 1.e-9 > arm_occlusion_grace_s_) {
        // Prolonged arm drop (> arm_occlusion_grace_s_) engages C2 quintic joint-space catchup in IK;
        // reset PoseJumpGuard so quintic catchup targets the true re-acquired hand pose directly.
        jump_guard_[i].reset();
      }
      if (!now_active || !f->pose_valid[i] || !arm_ok) {
        correction_[i].reset();
        if (i < 2) tremor_filter_[i].reset();
        else hmd_lanyard_filter_.reset();
      } else {
        const auto jg_res = jump_guard_[i].filter(s[i], f->twist_valid[i], frame_time_s);
        if (jg_res.status == rt::PoseJumpStatus::kQuarantined) {
          ROS_WARN_THROTTLE(0.5,
              "[RigidMapper] PoseJumpGuard quarantined ch=%d optical jump (dp=%.3fm>%.3fm, dth=%.3frad>%.3frad)",
              i, jg_res.raw_pos_step_m, jg_res.pos_limit_m, jg_res.raw_ori_step_rad, jg_res.ori_limit_rad);
        }
        s[i] = jg_res.sample;
        const bool eff_twist_valid = f->twist_valid[i] || jg_res.status == rt::PoseJumpStatus::kRecovering;
        s[i].p=correction_[i].apply(s[i].p,s[i].v,eff_twist_valid,f->pose_time_ns);
        if (i < 2) {
          if (interrupted) tremor_filter_[i].reset();
          s[i] = tremor_filter_[i].filter(s[i], eff_twist_valid, dt);
        } else {
          if (interrupted) hmd_lanyard_filter_.reset();
          s[i] = hmd_lanyard_filter_.filter(s[i], eff_twist_valid, dt);
        }
      }
    }
    const bool valid=f->pose_valid[0] && f->pose_valid[1] && f->pose_valid[2];
    const double span=valid && !now_active ?
        (mapper_.virtualWrist(0,s[0])-mapper_.virtualWrist(1,s[1])).head<2>().norm() : 0.;
    calibration_.observe(now_active,valid,interrupted,f->receive_time_ns,span);
    last_seq_=f->frame_seq; legacy_=f->legacy_quest;
    last_gateway_session_id_=f->gateway_session_id;
    last_buttons_=f->buttons;
    last_receive_=f->receive_time_ns; epoch_=f->tracking_epoch;
    if (!session_) return;

    // 03 Base state: Move+both_grips -> MANUAL_TRANSIT; Work+both_grips -> AUTO_ASSIST; else LOCKED.
    rt::Vec manual_twist_body=rt::Vec::Zero();
    if (now_active && !interrupted && !dm.soft_stop_triggered && dm.drive_base_manual) {
      if (!manual_transit_active_ && !manual_transit_settling_) {
        manual_prev_base_=anchor_.base_pose;
        manual_transit_commanded_=false;
        resetManualStick();
      }
      manual_transit_active_=true;
      manual_transit_settling_=false;
      pending_base_realign_=false;
      filterManualStick(dm.raw_base_stick, dt, manual_twist_body);
      if (manual_twist_body.norm() > 1.0e-4) manual_transit_commanded_=true;
    } else if (manual_transit_active_) {
      manual_transit_active_=false;
      resetManualStick();
      const bool need_coast_settle = anchor_.base_moving || anchor_.base_velocity.norm() > 0.01;
      if (need_coast_settle) {
        manual_transit_settling_=true;
      } else {
        manual_transit_commanded_=false;
        ++base_realign_seq_;
        if (f->pose_valid[2]) mapper_.rebaseHmdIntentXY(s[2]);
      }
    } else if (manual_transit_settling_) {
      resetManualStick();
      if (!anchor_.base_moving && anchor_.base_velocity.norm() < 0.01) {
        manual_transit_settling_=false;
        manual_transit_commanded_=false;
        ++base_realign_seq_;
        if (f->pose_valid[2]) mapper_.rebaseHmdIntentXY(s[2]);
      }
    } else if (pending_base_realign_) {
      resetManualStick();
      if (!anchor_.base_moving && anchor_.base_velocity.norm() < 0.01) {
        pending_base_realign_=false;
        ++base_realign_seq_;
        if (f->pose_valid[2]) mapper_.rebaseHmdIntentXY(s[2]);
      }
    } else {
      resetManualStick();
    }
    const bool in_manual_transit=manual_transit_active_ || manual_transit_settling_;
    if (in_manual_transit) {
      mapper_.coTransportBase(manual_prev_base_,anchor_.base_pose);
      manual_prev_base_=anchor_.base_pose;
      auto_base_tracking_active_=false;
    }

    Target out;
    out.anchor_monotonic_ns=anchor_ns_;
    out.buttons=b;
    out.header=f->header; out.header.frame_id=world_;
    out.target_frame_mode=Target::WORLD_ALIGNED; out.stiffness_mode=stiffness_;
    out.receive_time_ns=nextTargetReceiveTimeNs(f->receive_time_ns);
    out.frame_seq=f->frame_seq; out.pose_time_domain=f->pose_time_domain;
    const uint32_t effective_epoch = hold_on_stream_loss_ ? epoch_ : (session_ > 0 ? session_epoch_ : epoch_);
    out.session_id=session_; out.generation=generation_; out.tracking_epoch=effective_epoch; out.control_state=state_;
    out.operation_mode=dm.mode==rt::OperationMode::kMove ? Target::OPERATION_MODE_MOVE : Target::OPERATION_MODE_WORK;
    out.gesture_step_request=dm.gesture_step_request;
    out.base_control_mode=in_manual_transit
        ? Target::BASE_MODE_MANUAL_TRANSIT
        : (dm.allow_base_auto_ik ? Target::BASE_MODE_AUTO_ASSIST : Target::BASE_MODE_LOCKED);
    rt::setXyz(out.manual_base_twist_body, manual_twist_body);
    out.base_realign_seq=base_realign_seq_;

    if (!now_active) {
      out.arm_release_hold={{true, true}};
      out.torso_control_enabled=false;
      out.torso_position_hold=false;
      out.torso_pose_valid=false;
      out.torso_twist_valid=false;
      out.hmd_intent_valid=false;
      arm_anchored_.fill(false);
      arm_pose_was_valid_.fill(false);
      arm_last_valid_ns_.fill(0);
      prev_any_grip_=false;
      torso_live_=false;
      manual_lift_active_=false;
      manual_lift_settling_=false;
      pub_.publish(out);
      return;
    }

    // 04 Fold-arm control & manual lift co-transport: evaluated BEFORE arm mapping so
    // right-stick folding-arm lift (dm.manual_lift_vz) co-transports the robot shoulder
    // origin p_sh_rob0_ 1:1 with actual robot torso feedback (zero need for X+A after lifting!).
    const bool torso_live=now_active && dm.torso_live_enabled && f->pose_valid[2] && !in_manual_transit;
    out.torso_control_enabled=torso_live;
    out.torso_position_hold=in_manual_transit;
    out.torso_pose_valid=torso_live;
    out.torso_twist_valid=torso_live && (f->twist_valid[2] || std::abs(dm.manual_lift_vz)>1e-9);
    bool torso_lift_clamped=false;
    if (torso_live) {
      if (!torso_live_ || gap || interrupted) mapper_.anchorTorso(s[2],anchor_.torso);
      auto torso=mapper_.mapTorso(s[2], false,
                                  enable_reachability_base_ ? anchor_.base_pose.z() : 0.,
                                  dm.manual_lift_vz, dt);
      if (std::abs(dm.manual_lift_vz)>1e-9 &&
          mapper_.clampTorsoHeightToActual(s[2], anchor_.torso[1], 0.045)) {
        torso_lift_clamped=true;
        torso.first[1]=anchor_.torso[1]+std::copysign(0.045, dm.manual_lift_vz);
        if ((f->receive_time_ns-last_torso_limit_haptic_ns_)*1e-9>=0.65) {
          last_torso_limit_haptic_ns_=f->receive_time_ns;
          publishHaptic(rt::HapticSignal::rejectOrLimit(rt::HapticHand::kBoth,"torso_limit"), f->receive_time_ns);
        }
      }
      std::copy_n(torso.first.data(),4,out.torso_target.begin());
      std::copy_n(torso.second.data(),4,out.torso_velocity.begin());
    }
    torso_live_=torso_live;

    // Upright gate for sagittal-X rebasing & 3D lift co-transport:
    // NEVER overwrite the upright sagittal X baseline (torso0_[0]) or shift shoulder origin p_sh_rob0_
    // with forward-bend displacement when the operator bends down during/after a right-stick lift!
    const rt::HmdIntent hi_lift = f->pose_valid[2] ? mapper_.observeHmdIntent(s[2]) : rt::HmdIntent{};
    const bool torso_upright_for_rebase =
        (std::abs(anchor_.torso[2]) < 0.06) &&
        (!torso_live || std::abs(out.torso_target[2]) < 0.06) &&
        (!hi_lift.valid || std::abs(hi_lift.pitch_delta) < 0.08);
    const bool stick_lifting = torso_live && std::abs(dm.manual_lift_vz) > 1e-9;
    if (in_manual_transit || !now_active) {
      manual_lift_active_ = false;
      manual_lift_settling_ = false;
      manual_lift_was_clamped_ = false;
    } else if (stick_lifting) {
      if (!manual_lift_active_ && !manual_lift_settling_) {
        manual_lift_prev_torso_world_ = torsoWorldPos(anchor_);
      }
      manual_lift_active_ = true;
      manual_lift_settling_ = false;
      manual_lift_was_clamped_ = torso_lift_clamped;
      manual_lift_target_z_ = mapper_.lastTorsoHeight();
      manual_lift_settle_deadline_ns_ = f->receive_time_ns + 750000000LL;
    } else if (manual_lift_active_) {
      manual_lift_active_ = false;
      const bool was_clamped = manual_lift_was_clamped_;
      manual_lift_was_clamped_ = false;
      if (was_clamped && torso_upright_for_rebase && f->pose_valid[2]) {
        // Releasing the stick against a physical upper/lower Z stop must immediately re-anchor
        // torso0_[1] to actual achieved height so unreachable Z lead never persists or triggers phantom bend_u!
        mapper_.rebaseTorsoHeight(s[2], anchor_.torso[1]);
        out.torso_target[1] = anchor_.torso[1];
      }
      manual_lift_target_z_ = mapper_.lastTorsoHeight();
      manual_lift_settle_deadline_ns_ = f->receive_time_ns + 750000000LL;
      if (f->pose_valid[2] && torso_upright_for_rebase) {
        mapper_.rebaseTorsoSagittalX(s[2], anchor_.torso[0]);
      }
      manual_lift_settling_ =
          torso_upright_for_rebase && !was_clamped &&
          std::abs(anchor_.torso[1] - manual_lift_target_z_) > 0.003;
    } else if (manual_lift_settling_) {
      if (!torso_upright_for_rebase) {
        // Operator started bending forward during lift coast: immediately cancel lift settling
        // WITHOUT corrupting upright torso0_[0] or feeding bend displacement into p_sh_rob0_!
        manual_lift_settling_ = false;
      } else if (std::abs(anchor_.torso[1] - manual_lift_target_z_) <= 0.003 ||
                 f->receive_time_ns >= manual_lift_settle_deadline_ns_) {
        manual_lift_settling_ = false;
        if (f->pose_valid[2]) {
          if (std::abs(anchor_.torso[1] - manual_lift_target_z_) > 0.008) {
            mapper_.rebaseTorsoHeight(s[2], anchor_.torso[1]);
            out.torso_target[1] = anchor_.torso[1];
          }
          mapper_.rebaseTorsoSagittalX(s[2], anchor_.torso[0]);
        }
      }
    }
    if (manual_lift_active_ || manual_lift_settling_) {
      const rt::Vec curr_torso_w = torsoWorldPos(anchor_);
      rt::Vec dp_lift = curr_torso_w - manual_lift_prev_torso_world_;
      if (!torso_upright_for_rebase) {
        // While bent forward, only co-transport pure vertical lift Z, never forward-bend sagittal X.
        dp_lift.x() = 0.0;
        dp_lift.y() = 0.0;
      }
      mapper_.coTransportTorsoLift(dp_lift);
      manual_lift_prev_torso_world_ = curr_torso_w;
    }
    const double effective_lift_vz = (manual_lift_active_ && !torso_lift_clamped) ? dm.manual_lift_vz : 0.0;

    const bool any_grip = dm.arm_authorized[0] || dm.arm_authorized[1];
    const bool grip_rising_realign =
        any_grip && !prev_any_grip_ && !in_manual_transit &&
        !manual_lift_active_ && !manual_lift_settling_ &&
        !anchor_.base_moving && f->pose_valid[2];
    const bool grip_held_origin_realign =
        any_grip && prev_any_grip_ && frame_origin_reset && !in_manual_transit &&
        !manual_lift_active_ && !manual_lift_settling_ &&
        anchor_ns_ != 0 && f->pose_valid[2];
    if (grip_rising_realign || grip_held_origin_realign) {
      if (mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute) {
        const auto cal = mapper_.realignAbsoluteOriginOnGrip(
            s[2], s[0], s[1], f->pose_valid[0] && f->pose_valid[1], anchor_, torso_live_);
        if (grip_held_origin_realign) {
          ROS_WARN_THROTTLE(0.5,
              "[RigidMapper] VR coordinate epoch/stream reset while holding Grip -> re-aligned absolute origin & triggered C2 quintic handoff");
        } else if (cal.tpose_used) {
          ROS_INFO("[RigidMapper] Auto T-POSE CALIBRATED on Grip: span=%.3fm -> s_arm=%.3f dW=%.3fm",
                   cal.measured_span_m, cal.arm_scale, cal.shoulder_width_comp_m);
        }
      } else {
        mapper_.alignIncrementalHeading(s[2], anchor_, torso_live_);
        if (grip_held_origin_realign) {
          ROS_WARN_THROTTLE(0.5,
              "[RigidMapper] VR coordinate epoch/stream reset while holding Grip -> re-aligned incremental heading & FK clutch");
        }
      }
      // Whenever grip re-alignment resets hmd_intent anchor (!torso_live_), bump base_realign_seq_
      // on the exact same frame so IK auto_assist_origin_base_ stays 1:1 synchronized (zero phantom step!).
      if (!torso_live_) {
        ++base_realign_seq_;
        out.base_realign_seq = base_realign_seq_;
      }
      auto_prev_base_ = anchor_.base_pose;
      auto_base_tracking_active_ = false;
    }
    const bool pulse_grip_interrupt_handoff =
        any_grip && prev_any_grip_ && interrupted && !in_manual_transit;
    prev_any_grip_ = any_grip;

    mapper_.updateLiveChestShoulder(
        s[2], f->pose_valid[2], f->twist_valid[2],
        anchor_.base_pose.z(),
        torso_live ? out.torso_target[0] : anchor_.torso[0],
        (torso_live && f->twist_valid[2]) ? out.torso_velocity[0] : 0.0,
        torso_live ? out.torso_target[2] : anchor_.torso[2],
        (torso_live && f->twist_valid[2]) ? out.torso_velocity[2] : 0.0,
        torso_live && !in_manual_transit, dt);
    rt::Vec v_auto_base_transport = rt::Vec::Zero();
    if (enable_reachability_base_ && !in_manual_transit && dm.allow_base_auto_ik) {
      if (!auto_base_tracking_active_) {
        auto_prev_base_ = anchor_.base_pose;
        auto_base_tracking_active_ = true;
      }
      v_auto_base_transport = mapper_.syncAutoBaseMotion(
          auto_prev_base_, anchor_.base_pose, s[2], f->pose_valid[2], anchor_.base_moving, dt);
      auto_prev_base_ = anchor_.base_pose;
    } else if (!in_manual_transit) {
      auto_base_tracking_active_ = false;
    }

    // 05 Independent per-arm side-grip authorization:
    // - astribot_absolute: auto-aligns VR origin on Grip squeeze and publishes live 1:1 target
    //   for smooth quintic joint-space interpolation in pinocchio_velocity_ik_node.
    // - relative_incremental: release holds posture & grasp; re-press anchors BOTH position and
    //   wrist orientation at current FK with zero-step C1 twist ramp-in.
    mapper_.updateLiveRobotShoulders(anchor_);
    mapper_.setShoulderCompChestYaw(
        torso_live ? out.torso_target[3] : anchor_.torso[3],
        (torso_live && f->twist_valid[2]) ? out.torso_velocity[3] : 0.0);
    mapper_.setRadialSoftCapActive(!(enable_reachability_base_ && dm.allow_base_auto_ik));
    for (int i=0;i<2;++i) {
      const bool arm_hold_pulse = !dm.arm_authorized[i] || pulse_grip_interrupt_handoff;
      out.arm_release_hold[i]=arm_hold_pulse;
      out.arm_pose_valid[i]=f->pose_valid[i];
      out.arm_twist_valid[i]=!arm_hold_pulse && f->pose_valid[i] && (f->twist_valid[i] || std::abs(effective_lift_vz)>1e-9);
      if (arm_hold_pulse) {
        arm_anchored_[i]=false;
        arm_pose_was_valid_[i]=false;
        arm_last_valid_ns_[i]=0;
        continue;
      }
      if (!f->pose_valid[i]) {
        arm_pose_was_valid_[i]=false;
        continue;
      }
      const double arm_occluded_s = arm_last_valid_ns_[i] > 0
          ? (f->receive_time_ns - arm_last_valid_ns_[i]) * 1.e-9 : 1e9;
      // Ignore short optical flickers (<= arm_occlusion_grace_s_): never reset incremental offset
      // or force a re-anchor twitch on 1-12 frame FOV blinks!
      const bool prolonged_arm_drop = arm_anchored_[i] &&
          ((!arm_pose_was_valid_[i] && arm_occluded_s > arm_occlusion_grace_s_) || interrupted);
      arm_last_valid_ns_[i]=f->receive_time_ns;
      arm_pose_was_valid_[i]=true;
      const bool recovered_from_drop = prolonged_arm_drop;
      if (mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute) {
        if (!arm_anchored_[i] || recovered_from_drop) {
          mapper_.prepareArmAbsoluteDirect(i,anchor_);
          arm_anchored_[i]=true;
          arm_engaged_in_session_[i]=true;
        }
        auto tcp=mapper_.mapArmAbsoluteLive(i,s[i]);
        if (in_manual_transit) {
          const rt::Vec rel(tcp.p.x() - anchor_.base_pose.x(), tcp.p.y() - anchor_.base_pose.y(), 0.);
          const rt::Vec omega_base(0., 0., anchor_.base_velocity.z());
          const rt::Vec lin_base(anchor_.base_velocity.x(), anchor_.base_velocity.y(), 0.);
          tcp.v += lin_base + omega_base.cross(rel);
          tcp.w += omega_base;
        } else {
          tcp.v += v_auto_base_transport;
          if (std::abs(effective_lift_vz)>1e-9) tcp.v.z() += effective_lift_vz;
        }
        out.tcp_pose[i]=rt::writePose(tcp); out.tcp_twist[i]=rt::writeTwist(tcp);
      } else {
        if (!arm_anchored_[i] || recovered_from_drop) {mapper_.anchorArm(i,s[i],anchor_); arm_anchored_[i]=true;}
        auto tcp=in_manual_transit
            ? mapper_.mapArmIncrementalWithBaseCoTransport(i,s[i],dt,anchor_.base_pose,anchor_.base_velocity)
            : mapper_.mapArmIncremental(i,s[i],dt);
        if (!in_manual_transit) {
          tcp.v += v_auto_base_transport;
          if (std::abs(effective_lift_vz)>1e-9) tcp.v.z() += effective_lift_vz;
        }
        out.tcp_pose[i]=rt::writePose(tcp); out.tcp_twist[i]=rt::writeTwist(tcp);
      }
    }
    if (now_active && f->pose_valid[2] && !in_manual_transit) {
      const auto hi = mapper_.observeHmdIntent(s[2]);
      out.hmd_intent_valid = hi.valid;
      if (hi.valid) {
        rt::setXyz(out.hmd_chest_delta_world, hi.chest_delta_world);
        out.hmd_pitch_delta = hi.pitch_delta;
        out.hmd_yaw_world = hi.yaw_world;
      }
    }
    pub_.publish(out);
  }

  void receive(const Frame::ConstPtr& f) {
    if (f->header.frame_id!="vr_tracking_robot_axes" || f->receive_time_ns<=last_receive_ ||
        f->receive_time_ns<=last_session_end_ns_ ||
        f->receive_time_ns>rt::hostTimeNs()) {ROS_WARN_THROTTLE(2.,"Invalid rigid frame time or axes"); return;}
    std::array<rt::Sample,3> s;
    for (int i=0;i<3;++i) {
      if (f->pose_valid[i]) {
        s[i]=rt::readPose(f->pose[i]);
        if (!rt::validPose(s[i])) {ROS_WARN_THROTTLE(2.,"Invalid ROS rigid pose"); return;}
      }
      if (f->twist_valid[i]) {
        s[i].v=rt::xyz(f->twist[i].linear); s[i].w=rt::xyz(f->twist[i].angular);
        if (!s[i].v.allFinite() || !s[i].w.allFinite()) {ROS_WARN_THROTTLE(2.,"Invalid ROS rigid twist"); return;}
      }
    }
    const auto& b=f->buttons;
    if (!std::isfinite(b.left_trigger) || !std::isfinite(b.right_trigger) || !std::isfinite(b.right_y) ||
        !std::isfinite(b.left_x) || !std::isfinite(b.left_y) || !std::isfinite(b.right_x) ||
        !std::isfinite(b.left_grip) || !std::isfinite(b.right_grip)) {
      ROS_WARN_THROTTLE(2.,"Non-finite rigid ROS buttons"); return;
    }
    if (last_receive_==0) {
      ROS_INFO("[RigidMapper] Received first VR frame (legacy=%d, valid=[%d,%d,%d])",
               int(f->legacy_quest), int(f->pose_valid[0]), int(f->pose_valid[1]), int(f->pose_valid[2]));
    }
    last_host_rx_ns_=rt::hostTimeNs();
    const bool recentered=last_receive_ && epoch_!=f->tracking_epoch;
    const bool gap=last_receive_ && (f->receive_time_ns-last_receive_)*1.e-9>timeout_;
    const bool gateway_session_changed=last_receive_ &&
        (f->gateway_session_id != 0 || last_gateway_session_id_ != 0) &&
        f->gateway_session_id != last_gateway_session_id_;
    const bool restarted=last_receive_ && (f->legacy_quest != legacy_ ||
        gateway_session_changed || (!f->legacy_quest && f->frame_seq <= last_seq_));
    const bool interrupted=gap || recentered || restarted;

    if (dual_mode_keymap_enabled_) {
      // PICO 新会话切换（网关会话代次变化或帧序号回退）时，即使独立 /wheel_arm/vr_session_end
      // 话题乱序晚到或尚未首次激活（session_==0），也先彻底清态；处于激活/复位态时强制退回 CONTROL_HOLD。
      if (pico_ && restarted) {
        resetSessionControlState();
        if (session_ > 0 && (state_ == Contract::CONTROL_ACTIVE || state_ == Contract::CONTROL_PREPARE)) {
          state_ = Contract::CONTROL_HOLD;
        }
        ROS_INFO("[RigidMapper] PICO session restarted (gen=%lu->%lu, seq=%lu->%lu) -> CONTROL_HOLD",
                 static_cast<unsigned long>(last_gateway_session_id_),
                 static_cast<unsigned long>(f->gateway_session_id),
                 static_cast<unsigned long>(last_seq_),
                 static_cast<unsigned long>(f->frame_seq));
      }
      receiveDualMode(f, s, gap, interrupted, recentered || restarted);
      return;
    }

    if (pico_ && restarted) {
      resetSessionControlState();
      if (session_ > 0 && (state_ == Contract::CONTROL_ACTIVE || state_ == Contract::CONTROL_PREPARE)) {
        state_ = Contract::CONTROL_HOLD;
      }
      ROS_INFO("[RigidMapper] PICO legacy session restarted (gen=%lu->%lu, seq=%lu->%lu) -> CONTROL_HOLD",
               static_cast<unsigned long>(last_gateway_session_id_),
               static_cast<unsigned long>(f->gateway_session_id),
               static_cast<unsigned long>(last_seq_),
               static_cast<unsigned long>(f->frame_seq));
    }

    const double dt=last_receive_ ? std::clamp((f->receive_time_ns-last_receive_)*1.e-9,0.,0.1) : 0.;
    const bool trigger=b.left_trigger>.5 && b.right_trigger>.5;
    const bool xa=b.left_first_button_pressed && b.right_first_button_pressed;
    const bool xb=b.left_first_button_pressed && b.right_second_button_pressed;
    const bool toggle=pico_ && b.right_trigger>.5 && b.left_second_button_pressed;
    const bool b_only=b.right_second_button_pressed && !b.left_first_button_pressed &&
        !b.right_first_button_pressed && !b.left_second_button_pressed;
    const bool xy=b.left_first_button_pressed && b.left_second_button_pressed;
    const bool stop=stop_enabled_ && xy;
    const bool active=state_==Contract::CONTROL_ACTIVE;
    const bool resume=session_ && state_==Contract::CONTROL_HOLD && ((xa && !xa_) || (xb && !xb_));
    const bool start=(!session_ && trigger && !trigger_) || resume;
    if (interrupted || !active || stop || !f->pose_valid[2]) {
      stick_count_=0;
      if (interrupted) stick_ready_=false;
      b_hold_clean_=false;
    } else {
      if (enable_reachability_base_) {
        if (b_only && !b_pressed_prev_) b_hold_clean_=true;
        else if (b.right_second_button_pressed && !b_only) b_hold_clean_=false;
        else if (!b.right_second_button_pressed && b_hold_clean_) {
          base_auto_enabled_=!base_auto_enabled_;
          b_hold_clean_=false;
          ROS_INFO("[RigidMapper] Base auto-assist toggled: %s", base_auto_enabled_ ? "ON" : "LOCKED");
        }
      }
      if (pico_) {
        if (toggle && !toggle_) torso_enabled_=!torso_enabled_;
      } else if (!(enable_reachability_base_ && b.left_grip>.5)) {
        updateStick(b.right_y,b.left_first_button_pressed);
      } else {
        stick_count_=0;
      }
    }
    if (stop && !xy_) {
      std_msgs::Bool command; command.data=true;
      stop_pub_.publish(command);
    }
    if (stop || (hold_on_stream_loss_ && session_ && interrupted) || (xb && !xb_ && active)) {
      state_=Contract::CONTROL_HOLD;
      manual_transit_active_=false; manual_transit_settling_=false; manual_transit_commanded_=false;
      auto_base_tracking_active_=false;
      resetManualStick(); b_hold_clean_=false;
    } else if (start && !active && anchor_ns_ &&
               (rt::hostTimeNs()-anchor_ns_)*1.e-9<=timeout_ && f->pose_valid[2] &&
               requestExternalMode()) {
      mapper_.setPositionScale(calibration_.beginActive());
      mapper_.engageWithArms(s[2],s[0],s[1],f->pose_valid[0] && f->pose_valid[1],anchor_);
      arm_anchored_.fill(false); arm_engaged_in_session_.fill(false); arm_pose_was_valid_.fill(false); arm_last_valid_ns_.fill(0); torso_live_=false;
      manual_transit_active_=false; manual_transit_settling_=false; manual_transit_commanded_=false;
      auto_base_tracking_active_=false; auto_prev_base_=anchor_.base_pose;
      resetManualStick(); manual_prev_base_=anchor_.base_pose;
      b_hold_clean_=false;
      state_=Contract::CONTROL_ACTIVE; ++session_; generation_=session_; session_epoch_=f->tracking_epoch;
      for (auto& c : correction_) c.reset();
      for (auto& tf : tremor_filter_) tf.reset();
      for (auto& jg : jump_guard_) jg.reset();
      hmd_lanyard_filter_.reset();  // Anchors below use the raw pose of this frame.
    }
    // Relocalisation steps only matter while the robot follows; HOLD and calibration see raw poses.
    const double leg_time_s = f->receive_time_ns * 1.e-9;
    for (int i=0;i<3;++i) {
      if (state_!=Contract::CONTROL_ACTIVE || interrupted) {
        jump_guard_[i].reset();
      }
      if (state_!=Contract::CONTROL_ACTIVE || !f->pose_valid[i]) {
        correction_[i].reset();
        if (i < 2) tremor_filter_[i].reset();
        else hmd_lanyard_filter_.reset();
      } else {
        const auto jg_res = jump_guard_[i].filter(s[i], f->twist_valid[i], leg_time_s);
        s[i] = jg_res.sample;
        const bool eff_twist_valid = f->twist_valid[i] || jg_res.status == rt::PoseJumpStatus::kRecovering;
        s[i].p=correction_[i].apply(s[i].p,s[i].v,eff_twist_valid,f->pose_time_ns);
        if (i < 2) {
          if (interrupted) tremor_filter_[i].reset();
          s[i] = tremor_filter_[i].filter(s[i], eff_twist_valid, dt);
        } else {
          if (interrupted) hmd_lanyard_filter_.reset();
          s[i] = hmd_lanyard_filter_.filter(s[i], eff_twist_valid, dt);
        }
      }
    }
    const bool valid=f->pose_valid[0] && f->pose_valid[1] && f->pose_valid[2];
    const bool now_active=state_==Contract::CONTROL_ACTIVE;
    const double span=valid && !now_active ?
        (mapper_.virtualWrist(0,s[0])-mapper_.virtualWrist(1,s[1])).head<2>().norm() : 0.;
    calibration_.observe(now_active,valid,interrupted,f->receive_time_ns,span);
    xy_=xy; b_pressed_prev_=b.right_second_button_pressed;
    trigger_=trigger; xa_=xa; xb_=xb; toggle_=toggle;
    last_seq_=f->frame_seq; legacy_=f->legacy_quest;
    last_gateway_session_id_=f->gateway_session_id;
    last_buttons_=f->buttons;
    last_receive_=f->receive_time_ns; epoch_=f->tracking_epoch;
    if (!session_) return;

    rt::Vec manual_twist_body=rt::Vec::Zero();
    if (enable_reachability_base_ && now_active && !interrupted && !stop) {
      if (b.left_grip>.5) {
        if (!manual_transit_active_ && !manual_transit_settling_) {
          manual_prev_base_=anchor_.base_pose;
          manual_transit_commanded_=false;
          resetManualStick();
        }
        manual_transit_active_=true;
        manual_transit_settling_=false;
        filterManualStick({{b.left_y,-b.left_x,-b.right_x}}, dt, manual_twist_body);
        if (manual_twist_body.norm() > 1.0e-4) manual_transit_commanded_=true;
      } else if (manual_transit_active_) {
        manual_transit_active_=false;
        resetManualStick();
        if (anchor_.base_moving || anchor_.base_velocity.norm() > 0.01) {
          manual_transit_settling_=true;
        } else {
          manual_transit_commanded_=false;
          ++base_realign_seq_;
          if (f->pose_valid[2]) mapper_.rebaseHmdIntentXY(s[2]);
        }
      } else if (manual_transit_settling_) {
        resetManualStick();
        if (!anchor_.base_moving && anchor_.base_velocity.norm() < 0.01) {
          manual_transit_settling_=false;
          manual_transit_commanded_=false;
          ++base_realign_seq_;
          if (f->pose_valid[2]) mapper_.rebaseHmdIntentXY(s[2]);
        }
      }
    } else {
      manual_transit_active_=false;
      manual_transit_settling_=false;
      manual_transit_commanded_=false;
      resetManualStick();
    }
    const bool in_manual_transit=manual_transit_active_ || manual_transit_settling_;
    if (in_manual_transit) {
      mapper_.coTransportBase(manual_prev_base_,anchor_.base_pose);
      manual_prev_base_=anchor_.base_pose;
      auto_base_tracking_active_=false;
    } else if (now_active && enable_reachability_base_ && base_auto_enabled_) {
      if (!auto_base_tracking_active_) {
        auto_prev_base_=anchor_.base_pose;
        auto_base_tracking_active_=true;
      }
      mapper_.syncAutoBaseMotion(auto_prev_base_, anchor_.base_pose, s[2], f->pose_valid[2], anchor_.base_moving, dt);
      auto_prev_base_=anchor_.base_pose;
    } else {
      auto_base_tracking_active_=false;
    }

    Target out;
    out.anchor_monotonic_ns=anchor_ns_;
    out.buttons=b;
    out.header=f->header; out.header.frame_id=world_;
    out.target_frame_mode=Target::WORLD_ALIGNED; out.stiffness_mode=stiffness_;
    out.receive_time_ns=nextTargetReceiveTimeNs(f->receive_time_ns);
    out.frame_seq=f->frame_seq; out.pose_time_domain=f->pose_time_domain;
    const uint32_t effective_epoch = hold_on_stream_loss_ ? epoch_ : (session_ > 0 ? session_epoch_ : epoch_);
    out.session_id=session_; out.generation=generation_; out.tracking_epoch=effective_epoch; out.control_state=state_;
    out.operation_mode=in_manual_transit ? Target::OPERATION_MODE_MOVE : Target::OPERATION_MODE_WORK;
    out.arm_release_hold={{false,false}};
    out.gesture_step_request=0;
    out.base_control_mode=in_manual_transit
        ? Target::BASE_MODE_MANUAL_TRANSIT
        : ((enable_reachability_base_ && base_auto_enabled_)
               ? Target::BASE_MODE_AUTO_ASSIST : Target::BASE_MODE_LOCKED);
    rt::setXyz(out.manual_base_twist_body, manual_twist_body);
    out.base_realign_seq=base_realign_seq_;
    out.torso_control_enabled=torso_enabled_; out.torso_position_hold=position_hold_ || in_manual_transit;
    const bool live=f->pose_valid[2] && torso_enabled_;
    out.torso_pose_valid=live;
    out.torso_twist_valid=live && f->twist_valid[2];
    if (live) {
      if (!torso_live_ || gap || interrupted) mapper_.anchorTorso(s[2],anchor_.torso);
      auto torso=mapper_.mapTorso(s[2],position_hold_ || in_manual_transit,
                                  enable_reachability_base_ ? anchor_.base_pose.z() : 0.);
      std::copy_n(torso.first.data(),4,out.torso_target.begin());
      std::copy_n(torso.second.data(),4,out.torso_velocity.begin());
    }
    torso_live_=live;
    mapper_.updateLiveChestShoulder(
        s[2], f->pose_valid[2], f->twist_valid[2],
        anchor_.base_pose.z(),
        live ? out.torso_target[0] : anchor_.torso[0],
        (live && f->twist_valid[2]) ? out.torso_velocity[0] : 0.0,
        live ? out.torso_target[2] : anchor_.torso[2],
        (live && f->twist_valid[2]) ? out.torso_velocity[2] : 0.0,
        live && !in_manual_transit && !position_hold_, dt);
    mapper_.setShoulderCompChestYaw(
        live ? out.torso_target[3] : anchor_.torso[3],
        (live && f->twist_valid[2]) ? out.torso_velocity[3] : 0.0);
    for (int i=0;i<2;++i) {
      out.arm_pose_valid[i]=f->pose_valid[i];
      // TCP velocity needs the observed orientation to rotate the two physical lever arms.
      out.arm_twist_valid[i]=f->pose_valid[i] && f->twist_valid[i];
      if (!f->pose_valid[i]) continue;
      if (mapping_.mapping_mode==rt::MappingMode::kAstribotAbsolute) {
        if (!arm_anchored_[i]) {
          if (!arm_engaged_in_session_[i] || mapping_.catchup_on_grip_resume) {
            mapper_.beginArmCatchup(i,anchor_);
          } else {
            mapper_.anchorArmClutch(i,s[i],anchor_);
          }
          arm_anchored_[i]=true;
        }
        const auto tcp=in_manual_transit
            ? mapper_.mapArmAbsoluteWithBaseCoTransport(i,s[i],dt,anchor_.base_pose,anchor_.base_velocity)
            : mapper_.mapArmAbsolute(i,s[i],dt);
        if (!mapper_.isArmCatchingUp(i)) {
          arm_engaged_in_session_[i]=true;
        }
        out.tcp_pose[i]=rt::writePose(tcp); out.tcp_twist[i]=rt::writeTwist(tcp);
      } else {
        if (!arm_anchored_[i]) {mapper_.anchorArm(i,s[i],anchor_); arm_anchored_[i]=true;}
        const auto tcp=in_manual_transit
            ? mapper_.mapArmWithBaseCoTransport(i,s[i],anchor_.base_pose,anchor_.base_velocity)
            : mapper_.mapArm(i,s[i]);
        out.tcp_pose[i]=rt::writePose(tcp); out.tcp_twist[i]=rt::writeTwist(tcp);
      }
    }
    if (now_active && f->pose_valid[2] && !in_manual_transit) {
      const auto hi = mapper_.observeHmdIntent(s[2]);
      out.hmd_intent_valid = hi.valid;
      if (hi.valid) {
        rt::setXyz(out.hmd_chest_delta_world, hi.chest_delta_world);
        out.hmd_pitch_delta = hi.pitch_delta;
        out.hmd_yaw_world = hi.yaw_world;
      }
    }
    pub_.publish(out);
  }
  void checkCommWatchdog(const ros::TimerEvent&) {
    if (!dual_mode_keymap_enabled_ || last_host_rx_ns_ == 0) return;
    const int64_t now_ns = rt::hostTimeNs();
    const double silent_s = (now_ns - last_host_rx_ns_) * 1.e-9;
    const bool in_active_or_prepare =
        (state_ == Contract::CONTROL_ACTIVE || state_ == Contract::CONTROL_PREPARE);

    bool emit_comm_voice_now = false;
    if (comm_voice_active_session_ && !comm_voice_lost_ &&
        silent_s >= comm_loss_voice_timeout_s_) {
      comm_voice_lost_ = true;
      tracking_voice_.clearPendingLossStarts();
      emit_comm_voice_now = true;
    }

    if (!in_active_or_prepare || silent_s <= timeout_) {
      if (emit_comm_voice_now) {
        ROS_WARN("[RigidMapper] VR stream timeout (%.3fs >= %.3fs) -> voice 303 (comm_fault)",
                 silent_s, comm_loss_voice_timeout_s_);
        publishHaptic(rt::HapticSignal::voiceOnly(
            rt::kVoiceCommLost, /*prio=*/2, /*interrupt=*/true, "comm_fault"), now_ns);
      }
      return;
    }
    if (!hold_on_stream_loss_) {
      if (!comm_fault_latched_) {
        comm_fault_latched_ = true;
        resetTransientMotionState();
        dual_keymap_.clearPendingClicks();
        tracking_voice_.clearPendingLossStarts();
        if (state_ == Contract::CONTROL_PREPARE) {
          // 复位运动中遇到断流：立刻切 CONTROL_HOLD 刹停，严禁重发新鲜 CONTROL_PREPARE 续命。
          state_ = Contract::CONTROL_HOLD;
          prev_any_grip_ = false;
          publishSafeHoldTarget(Contract::CONTROL_HOLD);
          ROS_WARN("[RigidMapper] VR stream timeout during CONTROL_PREPARE (%.3fs > %.3fs) -> CONTROL_HOLD",
                   silent_s, timeout_);
        } else {
          publishSafeHoldTarget(Contract::CONTROL_ACTIVE);
          ROS_WARN_THROTTLE(2.0,
              "[RigidMapper] VR stream pause (%.3fs > %.3fs): holding arms & locking chassis until stream resumes",
              silent_s, timeout_);
        }
      }
      if (emit_comm_voice_now) {
        ROS_WARN("[RigidMapper] VR stream timeout (%.3fs >= %.3fs) -> voice 303 (comm_fault)",
                 silent_s, comm_loss_voice_timeout_s_);
        publishHaptic(rt::HapticSignal::voiceOnly(
            rt::kVoiceCommLost, /*prio=*/2, /*interrupt=*/true, "comm_fault"), now_ns);
      }
      return;
    }
    state_ = Contract::CONTROL_HOLD;
    comm_fault_latched_ = true;
    prev_any_grip_ = false;
    resetTransientMotionState();
    dual_keymap_.clearPendingClicks();
    tracking_voice_.clearPendingLossStarts();
    ROS_WARN("[RigidMapper] VR stream timeout (%.3fs > %.3fs) -> CONTROL_HOLD + comm_fault haptic",
             silent_s, timeout_);
    auto comm_sig = rt::HapticSignal::faultLong1(rt::HapticHand::kBoth, "comm_fault");
    if (emit_comm_voice_now) {
      comm_sig = comm_sig.withVoice(rt::kVoiceCommLost, /*interrupt=*/true);
    }
    publishHaptic(comm_sig, now_ns);
    publishSafeHoldTarget(Contract::CONTROL_HOLD);
  }

  int64_t nextTargetReceiveTimeNs(int64_t preferred_ns) {
    // 出站目标单调水位与入站帧时间戳 last_receive_ 分离：确保 IK 节点单调且 <= hostTimeNs，
    // 同时不污染入站 gap/dt 计算。
    int64_t ts_ns = preferred_ns;
    if (ts_ns <= last_target_publish_ns_) {
      ts_ns = rt::hostTimeNs();
      while (ts_ns <= last_target_publish_ns_) ts_ns = rt::hostTimeNs();
    }
    last_target_publish_ns_ = ts_ns;
    return ts_ns;
  }

  void resetTransientMotionState() {
    if (manual_transit_active_ || manual_transit_settling_) {
      // 手动开车中途被看门狗打断：立即推进底盘重对齐序号，并待流恢复停稳后重定 HMD 意图原点。
      ++base_realign_seq_;
      pending_base_realign_ = true;
    }
    manual_transit_active_ = false;
    manual_transit_settling_ = false;
    manual_transit_commanded_ = false;
    auto_base_tracking_active_ = false;
    manual_lift_active_ = false;
    manual_lift_settling_ = false;
    resetManualStick();
    torso_live_ = false;
    arm_anchored_.fill(false);
    arm_pose_was_valid_.fill(false);
    arm_last_valid_ns_.fill(0);
    for (auto& jg : jump_guard_) jg.reset();
    for (auto& tf : tremor_filter_) tf.reset();
    for (auto& c : correction_) c.reset();
    hmd_lanyard_filter_.reset();
  }

  void publishSafeHoldTarget(uint8_t control_state) {
    if (session_ == 0 || world_.empty()) return;
    const int64_t floor_ns = std::max(last_target_publish_ns_, last_receive_);
    int64_t ts_ns = rt::hostTimeNs();
    while (ts_ns <= floor_ns) ts_ns = rt::hostTimeNs();
    last_target_publish_ns_ = ts_ns;
    const uint32_t effective_epoch =
        hold_on_stream_loss_ ? epoch_ : (session_ > 0 ? session_epoch_ : epoch_);
    Target hold;
    hold.anchor_monotonic_ns = anchor_ns_;
    hold.header.stamp = ros::Time::now();
    hold.header.frame_id = world_;
    hold.target_frame_mode = Target::WORLD_ALIGNED;
    hold.stiffness_mode = stiffness_;
    hold.receive_time_ns = ts_ns;
    hold.frame_seq = last_seq_;
    hold.session_id = session_;
    hold.generation = generation_;
    hold.tracking_epoch = effective_epoch;
    hold.control_state = control_state;
    hold.operation_mode = dual_keymap_.mode() == rt::OperationMode::kMove
                              ? Target::OPERATION_MODE_MOVE
                              : Target::OPERATION_MODE_WORK;
    hold.base_control_mode = Target::BASE_MODE_LOCKED;
    hold.base_realign_seq = base_realign_seq_;
    hold.arm_release_hold = {{true, true}};
    hold.torso_control_enabled = false;
    if (control_state == Contract::CONTROL_ACTIVE) {
      // 短时断流保持 CONTROL_ACTIVE 时回填最近一帧按键，防止末端扳机释放互锁被全 0 误解除。
      hold.buttons = last_buttons_;
    }
    pub_.publish(hold);
  }

  void resetSessionControlState() {
    comm_voice_active_session_ = false;
    comm_voice_lost_ = false;
    comm_fault_latched_ = false;
    tracking_voice_armed_ = false;
    tracking_voice_.reset();
    last_engage_rx_ns_ = 0;
    prev_any_grip_ = false;
    resetTransientMotionState();
    pending_base_realign_ = false;
    // 显式会话结束/重启彻底清空按键与模式前态，确保下一会话首帧不吞急停且从默认安全态起步。
    dual_keymap_.resetOnSessionEnd();
    voice_reject_throttle_.reset();
    torso_enabled_ = default_torso_enabled_;
    position_hold_ = false;
    base_auto_enabled_ = enable_reachability_base_;
    stick_choice_ = 0;
    xa_ = false;
    xb_ = false;
    trigger_ = false;
    xy_ = false;
    toggle_ = false;
    b_pressed_prev_ = false;
    b_hold_clean_ = false;
    stick_count_ = 0;
    stick_ready_ = true;
    last_buttons_ = kuavo_msgs::JoySticks();
  }

  void onSessionEnd(const std_msgs::Int64::ConstPtr& msg) {
    if (!msg) return;
    const int64_t now_ns = rt::hostTimeNs();
    const int64_t end_ns = std::min(now_ns, static_cast<int64_t>(msg->data));
    if (end_ns <= last_session_end_ns_) {
      return;
    }
    // 仅推进会话结束水位拦截 END 之前发出、因双话题乱序迟到的旧帧，不篡改入站 last_receive_。
    last_session_end_ns_ = end_ns;
    if (last_receive_ > end_ns) {
      ROS_INFO("[RigidMapper] Ignoring stale VR session END (end_ns=%lld < last_receive=%lld)",
               static_cast<long long>(end_ns), static_cast<long long>(last_receive_));
      return;
    }
    resetSessionControlState();
    if (session_ > 0 && state_ != Contract::CONTROL_INACTIVE) {
      state_ = Contract::CONTROL_HOLD;
      publishSafeHoldTarget(Contract::CONTROL_HOLD);
    }
    ROS_INFO("[RigidMapper] Explicit VR session END received -> CONTROL_HOLD (comm_voice reset)");
  }

  ros::NodeHandle nh_,priv_;
  rt::Parameters mapping_;
  rt::Mapper mapper_;
  double timeout_;
  rt::ArmScaleCalibration calibration_;
  ros::CallbackQueue service_queue_;
  ros::NodeHandle service_nh_;
  ros::ServiceServer calibration_srv_;
  ros::AsyncSpinner service_spinner_;
  ros::Timer comm_watchdog_timer_;
  ros::Publisher stop_pub_, haptic_pub_;
  uint64_t haptic_seq_=0;
  int64_t last_torso_limit_haptic_ns_=0;
  int64_t last_host_rx_ns_=0;
  int64_t last_engage_rx_ns_=0;
  double engage_reset_holdoff_s_=1.35;
  bool comm_fault_latched_=false;
  bool comm_voice_active_session_=false;
  bool comm_voice_lost_=false;
  bool tracking_voice_armed_=false;
  double comm_loss_voice_timeout_s_=1.0;
  rt::TrackingVoiceTracker tracking_voice_;
  rt::VoiceRejectThrottle voice_reject_throttle_;
  bool hold_on_stream_loss_=false;
  bool dual_mode_keymap_enabled_=false;
  bool prev_any_grip_=false;
  rt::TeleopMode teleop_mode_=rt::TeleopMode::kAbsolute;
  uint32_t session_epoch_=0;
  double arm_occlusion_grace_s_{0.10};
  std::array<bool,2> arm_pose_was_valid_{{false,false}};
  std::array<int64_t,2> arm_last_valid_ns_{{0,0}};
  rt::DualModeKeymap dual_keymap_;
  int confirm_frames_=100,stick_count_=0,stick_choice_=0;
  bool stop_enabled_=true,xy_=false,stick_ready_=true;
  rt::Anchor anchor_;
  ros::Subscriber input_,anchor_sub_,session_end_sub_;
  ros::Publisher pub_;
  std::string world_;
  int64_t last_receive_=0, anchor_ns_=0;
  int64_t last_target_publish_ns_=0, last_session_end_ns_=0;
  uint32_t epoch_=0;
  uint64_t session_=0, generation_=0, last_seq_=0, last_gateway_session_id_=0;
  kuavo_msgs::JoySticks last_buttons_;
  bool legacy_=false;
  uint8_t state_=Contract::CONTROL_INACTIVE,stiffness_=Target::FLEXIBLE;
  bool trigger_=false,xa_=false,xb_=false,toggle_=false,pico_=false;
  bool torso_enabled_=true,default_torso_enabled_=true,position_hold_=false,torso_live_=false;
  bool enable_reachability_base_=false,base_auto_enabled_=false;
  bool b_pressed_prev_=false,b_hold_clean_=false;
  static rt::Vec torsoWorldPos(const rt::Anchor& a) {
    return rt::Vec(a.base_pose.x(), a.base_pose.y(), 0.) +
           rt::rz(a.base_pose.z()) * rt::Vec(a.torso[0], 0., a.torso[1]);
  }

  bool manual_transit_active_=false,manual_transit_settling_=false,manual_transit_commanded_=false;
  bool pending_base_realign_=false;
  int64_t manual_transit_settle_min_until_ns_=0;
  bool auto_base_tracking_active_=false;
  rt::Vec auto_prev_base_=rt::Vec::Zero();
  bool manual_lift_active_=false,manual_lift_settling_=false,manual_lift_was_clamped_=false;
  bool prev_inactive_x_fov_warn_=false,prev_inactive_a_fov_warn_=false;
  int64_t last_fov_haptic_ns_=0;
  rt::Vec manual_lift_prev_torso_world_=rt::Vec::Zero();
  double manual_lift_target_z_=0.;
  int64_t manual_lift_settle_deadline_ns_=0;
  rt::ManualStickShaper manual_shaper_;
  double manual_base_deadzone_=.08,manual_base_filter_alpha_=.80;
  rt::Vec manual_filtered_=rt::Vec::Zero(),manual_prev_base_=rt::Vec::Zero();
  uint64_t base_realign_seq_=0;
  std::array<bool,2> arm_anchored_{};
  std::array<bool,2> arm_engaged_in_session_{};
  std::array<rt::TrackingCorrection,3> correction_;
  std::array<rt::HandTremorFilter,2> tremor_filter_;
  rt::HandTremorFilter hmd_lanyard_filter_;
  std::array<rt::PoseJumpGuard,3> jump_guard_;
};

int main(int argc,char** argv) {
  ros::init(argc,argv,"rigid_controller_mapper");
  RigidMapperNode node;
  scheduleMappingThread();  // ROS transport threads were created on the background partition.
  ros::spin();
}
