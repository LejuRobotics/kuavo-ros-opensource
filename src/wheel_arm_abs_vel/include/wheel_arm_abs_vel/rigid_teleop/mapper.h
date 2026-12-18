#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace rigid_teleop {
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Feature = Eigen::Vector4d;

struct Sample {
  Vec p = Vec::Zero();
  Quat q = Quat::Identity();
  Vec v = Vec::Zero(), w = Vec::Zero();
};

struct Anchor {
  std::array<Sample, 2> tcp;
  std::array<Vec, 2> control_to_tcp;
  Feature torso;
  Vec base_pose = Vec::Zero();      // [x, y, yaw] in world frame
  Vec base_velocity = Vec::Zero();  // [vx, vy, wz] in world frame
  bool base_moving = false;
  Quat torso_orientation = Quat::Identity();
  bool torso_orientation_valid = false;
};

enum class MappingMode : uint8_t {
  kRelativeIncremental = 0,
  kAstribotAbsolute = 1,
};

struct Parameters {
  std::array<Vec, 2> grip_to_wrist{Vec::Zero(), Vec::Zero()};
  Vec hmd_to_neck{0., 0., -.20};
  Feature gain{.75, .85, .80, .85};
  double position_scale = 1., pitch_deadband = 8. * M_PI / 180.;
  // Astribot-style global absolute SE(3) mapping (defaults preserve relative_incremental).
  MappingMode mapping_mode = MappingMode::kRelativeIncremental;
  bool absolute_target_at_tcp = false;
  bool rigid_tool_registration = false;  // Register a rigid tracker space at the HMD neck pivot.
  std::array<Quat, 2> grip_to_tcp{Quat::Identity(), Quat::Identity()};
  // S62 waist_yaw_link -> shoulder-line center ([0, 0, 0.227] m in S62 URDF).
  Vec robot_neck_offset_from_torso{0.0, 0.0, 0.227};
  // Fallback HMD -> human shoulder center in gravity-horizontal HMD-yaw frame (non-T-pose engage).
  Vec hmd_to_shoulder_center{-0.08, 0.0, -0.22};
  std::array<Vec, 2> arm_origin_offset{Vec::Zero(), Vec::Zero()};
  // Per-operator T-pose arm-length calibration & C1 smooth shoulder-width compensation.
  double robot_shoulder_half_width = 0.2527;          // S62 zarm_l1/r1 half shoulder width (m)
  double robot_usable_arm_length = 0.532;             // S62 shoulder->wrist reach with 7 deg elbow margin (m)
  double default_human_shoulder_half_width = 0.20;    // Default human half shoulder width without T-pose (m)
  double human_shoulder_span_ratio = 0.258;           // W_hum / (W_hum + L_hum) anatomical ratio
  bool enable_tpose_auto_calibration = true;          // Auto-calibrate when engaging/recalibrating in T-pose
  double tpose_min_span_m = 1.10;
  double tpose_max_span_m = 2.15;
  double tpose_max_height_diff_m = 0.25;
  double tpose_max_depth_diff_m = 0.35;
  double min_arm_scale = 0.72;
  double max_arm_scale = 1.30;
  bool shoulder_comp_use_tcp_y = false;      // Default false: keep lateral comp purely on wrist y (zero wrist-rotation lateral lurch!)
  double midline_deadband_m = 0.0;           // Outward y deadband before shoulder-width comp starts (m)
  double shoulder_comp_full_y_m = 0.0;       // Outward y where full +dW shoulder-width comp is reached (0 = W_hum) (m)
  double midline_inward_allowance_m = 0.0;   // Smooth inward allowance near midline for wide VR controller shells (m)
  // C^2 smooth radial workspace soft-cap from each robot shoulder (0 = disabled, preserves legacy tests).
  // Prevents position_scale > 1 from slamming J4 into its extension stop while preserving 1:1 linearity inside knee.
  double radial_soft_knee_m = 0.0;
  double radial_soft_cap_m = 0.0;
  bool use_controller_midpoint_engage = false;  // Astribot-style HMD-height-free non-T-pose engage
  bool catchup_on_grip_resume = true;           // false = zero-creep clutch on mid-session grip resume
  bool neck_offset_horizontal_frame = false;    // Project HMD->neck offset in horizontal yaw frame (neck-hanging safe)
  // Singularity-free 3D SE(3) relative torso angles (immune to chest/neck-hanging HMD pitch gimbal lock)
  // and C1 smooth deadbands on X, Z, yaw (default 0 / false preserves legacy unit-test contract).
  bool torso_se3_relative_angles = false;
  // Chest-mounted HMD live horizontal shoulder tracking: tracks the operator's actual moving
  // chest/spine XY (and open-loop robot shoulder bow shift) while torso following is live so
  // turning the waist +-60 deg with hands fixed in front of the chest introduces 0.0 mm phantom
  // arm drift regardless of lanyard orbit radius or spine sway. Default false keeps head-mount
  // mode 100% immune to head turns and preserves legacy unit-test contracts.
  bool chest_mount_live_shoulder_follow = false;
  double torso_x_deadband_m = 0.0;
  double torso_z_deadband_m = 0.0;
  double torso_yaw_deadband = 0.0;
  double catchup_linear_speed = 0.35;    // m/s bounded ramp on engage & grip re-press
  double catchup_angular_speed = 1.60;   // rad/s SLERP ramp on engage & grip re-press
  double catchup_pos_tol = 0.005;        // m convergence tolerance
  double catchup_ori_tol = 0.025;        // rad convergence tolerance
  double incremental_clutch_ramp_s = 0.14;  // s C1 differential clutch engagement ramp on Grip press
};

struct HmdIntent {
  Vec chest_delta_world = Vec::Zero();  // [dx, dy, dz] in world frame relative to upright engage (m)
  double pitch_delta = 0.;              // +rad = forward bend relative to upright engage
  double yaw_world = 0.;                // live HMD heading in world frame (rad)
  bool valid = false;
};

struct CalibrationReport {
  bool tpose_used = false;
  double measured_span_m = 0.;
  double human_shoulder_half_width_m = 0.;
  double human_arm_length_m = 0.;
  double arm_scale = 1.;
  double shoulder_width_comp_m = 0.;
};

inline Quat rpyDegToQuat(const Vec& rpy_deg) {
  const Vec rad = rpy_deg * (M_PI / 180.0);
  const Eigen::AngleAxisd rx(rad.x(), Vec::UnitX());
  const Eigen::AngleAxisd ry(rad.y(), Vec::UnitY());
  const Eigen::AngleAxisd rz_a(rad.z(), Vec::UnitZ());
  return Quat(rz_a * ry * rx).normalized();
}

inline double yaw(const Quat& q) {
  const Vec forward = q * Vec::UnitX();
  return std::atan2(forward.y(), forward.x());
}

// Singularity-free horizontal heading extraction for head-worn AND chest-hung HMDs:
// - Identical to yaw(q) for normal head-worn pitches (|pitch| <= 56.6 deg, cos(pitch) >= 0.55);
// - Smoothly C1-blends to the HMD lateral +Y axis [left.y, -left.x] near vertical chest pitch
//   (60..120 deg), completely eliminating the +-180 deg Euler gimbal flip near 90 deg pitch.
inline double chestSafeYaw(const Quat& q) {
  const Vec fwd = q * Vec::UnitX();
  const double h_fwd = std::hypot(fwd.x(), fwd.y());
  if (h_fwd >= 0.55) {
    return std::atan2(fwd.y(), fwd.x());
  }
  const Vec left = q * Vec::UnitY();
  const Eigen::Vector2d dir_lat(left.y(), -left.x());
  const double n_lat = dir_lat.norm();
  if (n_lat <= 1.0e-9) {
    return std::atan2(fwd.y(), fwd.x());
  }
  const Eigen::Vector2d u_lat = dir_lat / n_lat;
  if (h_fwd <= 0.20) {
    return std::atan2(u_lat.y(), u_lat.x());
  }
  const double t = (0.55 - h_fwd) / 0.35;
  const double w_lat = t * t * (3.0 - 2.0 * t);
  const Eigen::Vector2d u_fwd(fwd.x() / h_fwd, fwd.y() / h_fwd);
  const Eigen::Vector2d blended = (1.0 - w_lat) * u_fwd + w_lat * u_lat;
  return std::atan2(blended.y(), blended.x());
}

// Exact closed-form analytical time derivative d/dt[chestSafeYaw(q(t))] for spatial angular
// velocity w_world (where dR/dt = [w_world]_x R). Eliminates 25-50 cm/s fake shoulder velocity
// spikes when a chest-hung HMD (tilted 60-85 deg) nods or swings in pitch/roll on its lanyard,
// while reducing identically to w_world.z() for pure world-Z yaw rotations.
inline double chestSafeYawRate(const Quat& q, const Vec& w_world) {
  if (!w_world.allFinite() || !q.coeffs().allFinite()) return 0.0;
  const Vec fwd = q * Vec::UnitX();
  const Vec dfwd = w_world.cross(fwd);
  const double h_fwd2 = fwd.x() * fwd.x() + fwd.y() * fwd.y();
  const double h_fwd = std::sqrt(h_fwd2);
  if (h_fwd >= 0.55) {
    return (fwd.x() * dfwd.y() - fwd.y() * dfwd.x()) / std::max(h_fwd2, 1.0e-12);
  }
  const Vec left = q * Vec::UnitY();
  const Vec dleft = w_world.cross(left);
  const Eigen::Vector2d dir_lat(left.y(), -left.x());
  const Eigen::Vector2d ddir_lat(dleft.y(), -dleft.x());
  const double n_lat2 = dir_lat.squaredNorm();
  const double n_lat = std::sqrt(n_lat2);
  if (n_lat <= 1.0e-9) {
    return (fwd.x() * dfwd.y() - fwd.y() * dfwd.x()) / std::max(h_fwd2, 1.0e-12);
  }
  if (h_fwd <= 0.20) {
    return (dir_lat.x() * ddir_lat.y() - dir_lat.y() * ddir_lat.x()) / n_lat2;
  }
  const Eigen::Vector2d u_fwd(fwd.x() / h_fwd, fwd.y() / h_fwd);
  const Eigen::Vector2d dfwd_xy(dfwd.x(), dfwd.y());
  const double dh_fwd = u_fwd.dot(dfwd_xy);
  const Eigen::Vector2d du_fwd = (dfwd_xy - dh_fwd * u_fwd) / h_fwd;

  const Eigen::Vector2d u_lat = dir_lat / n_lat;
  const double dn_lat = u_lat.dot(ddir_lat);
  const Eigen::Vector2d du_lat = (ddir_lat - dn_lat * u_lat) / n_lat;

  const double t = (0.55 - h_fwd) / 0.35;
  const double dt_val = -dh_fwd / 0.35;
  const double w_lat = t * t * (3.0 - 2.0 * t);
  const double dw_lat = 6.0 * t * (1.0 - t) * dt_val;

  const Eigen::Vector2d blended = (1.0 - w_lat) * u_fwd + w_lat * u_lat;
  const Eigen::Vector2d dblended =
      dw_lat * (u_lat - u_fwd) + (1.0 - w_lat) * du_fwd + w_lat * du_lat;
  const double b2 = std::max(blended.squaredNorm(), 1.0e-12);
  return (blended.x() * dblended.y() - blended.y() * dblended.x()) / b2;
}

inline Quat rz(double angle) { return Quat(Eigen::AngleAxisd(angle, Vec::UnitZ())); }

inline double pitch(const Quat& rotation, double heading) {
  const Eigen::Matrix3d horizontal = (rz(-heading) * rotation).toRotationMatrix();
  return std::atan2(-horizontal(2,0), std::hypot(horizontal(2,1), horizontal(2,2)));
}

// A C1 dead zone, with continuous derivative for the matching pitch feedforward.
inline std::pair<double,double> softPitch(double value, double width) {
  if (width == 0.) return {value, 1.};
  const double outside = std::abs(value) - width;
  if (outside <= 0.) return {0., 0.};
  const double decay = std::exp(-outside / width);
  return {std::copysign(outside + width * std::expm1(-outside/width), value), 1.-decay};
}

// C1 smooth torso deadband with a compact quadratic shoulder (25% of width) that reaches
// exact unit slope 1.0 right above the deadband instead of asymptotically losing 2*width.
inline std::pair<double, double> softTorsoDeadband(double value, double width) {
  if (width <= 0.) return {value, 1.};
  const double outside = std::abs(value) - width;
  if (outside <= 0.) return {0., 0.};
  const double blend = 0.25 * width;
  if (outside < blend) {
    return {std::copysign(0.5 * outside * outside / blend, value), outside / blend};
  }
  return {std::copysign(outside - 0.5 * blend, value), 1.0};
}

// Tracking corrections are position changes the device's own velocity does not
// explain (optical relocalisation). They are admitted at a bounded speed, so the
// output still converges exactly to the measured pose. speed == 0 disables it.
class TrackingCorrection {
 public:
  explicit TrackingCorrection(double speed = 0.) : speed_(speed) {
    if (!(std::isfinite(speed) && speed >= 0.))
      throw std::invalid_argument("tracking correction speed must be finite and non-negative");
  }
  void reset() { valid_ = false; backlog_.setZero(); }
  const Vec& backlog() const { return backlog_; }
  // p, v in one frame; t_ns strictly increasing device pose time of consecutive frames.
  Vec apply(const Vec& p, const Vec& v, bool twist_valid, int64_t t_ns) {
    if (speed_ == 0.) return p;
    if (valid_) {
      const double dt = (t_ns - last_ns_) * 1.e-9;
      if (twist_valid && last_twist_valid_)
        backlog_ += (p - last_p_) - .5 * dt * (v + last_v_);
      const double norm = backlog_.norm(), step = speed_ * dt;
      if (norm > step) backlog_ *= (norm - step) / norm;
      else backlog_.setZero();
    }
    valid_ = true; last_p_ = p; last_v_ = v; last_twist_valid_ = twist_valid; last_ns_ = t_ns;
    return p - backlog_;
  }

 private:
  double speed_;
  bool valid_ = false, last_twist_valid_ = false;
  int64_t last_ns_ = 0;
  Vec last_p_ = Vec::Zero(), last_v_ = Vec::Zero(), backlog_ = Vec::Zero();
};

class Mapper {
 public:
  explicit Mapper(const Parameters& params) : params_(params) {}

  void setPositionScale(double scale) {
    params_.position_scale = scale;
    if (!has_tpose_calibration_) calibrated_arm_scale_ = scale;
  }
  MappingMode mappingMode() const { return params_.mapping_mode; }
  bool isArmCatchingUp(int side) const { return arms_[side].catching_up; }
  bool isArmOriCatchingUp(int side) const { return arms_[side].ori_catching_up; }
  bool hasTposeCalibration() const { return has_tpose_calibration_; }
  double activeArmScale() const { return abs_scale_; }
  void setRadialSoftCapActive(bool active) { radial_soft_cap_active_ = active; }

  // Updates the live chest heading used exclusively to orient the lateral
  // shoulder-width compensation axis (and its exact analytical velocity derivative),
  // leaving live_chest_yaw_ strictly head-turn-immune for AutoBaseAssist sync.
  void setShoulderCompChestYaw(double yaw, double yaw_rate = 0.0) {
    if (std::isfinite(yaw)) {
      shoulder_comp_yaw_ = std::remainder(yaw, 2.0 * M_PI);
    }
    shoulder_comp_yaw_rate_ = std::isfinite(yaw_rate) ? yaw_rate : 0.0;
  }

  // Tracks the chest-mounted operator's live horizontal shoulder center in VR frame and the
  // robot's open-loop forward shoulder shift during waist bowing. Zero-step continuous across
  // torso lock/unlock transitions and compatible with AutoBaseAssist walking & turning.
  void updateLiveChestShoulder(const Sample& head, bool head_valid, bool head_twist_valid,
                               double base_yaw, double torso_x, double torso_vx,
                               double torso_pitch, double torso_pitch_rate,
                               bool torso_live, double dt) {
    const bool want_live = params_.chest_mount_live_shoulder_follow &&
                           params_.mapping_mode == MappingMode::kAstribotAbsolute &&
                           !params_.rigid_tool_registration &&
                           torso_live && head_valid &&
                           head.p.allFinite() && head.q.coeffs().allFinite();
    if (!want_live) {
      if (chest_live_sh_active_) {
        p_sh_hum0_.head<2>() = p_sh_hum_active_xy_;
        chest_live_sh_active_ = false;
      }
      v_sh_hum_active_xy_.setZero();
      v_sh_rob_bow_xy_.setZero();
      return;
    }
    const double head_yaw = chestSafeYaw(head.q);
    const Vec off_vr =
        rz(head_yaw) * Vec(hum_head_to_sh_local0_.x(), hum_head_to_sh_local0_.y(), 0.0);
    const Eigen::Vector2d p_sh_live_xy = head.p.head<2>() + off_vr.head<2>();
    Eigen::Vector2d v_sh_live_xy = Eigen::Vector2d::Zero();
    if (head_twist_valid && head.v.allFinite() && head.w.allFinite()) {
      const double wz = chestSafeYawRate(head.q, head.w);
      v_sh_live_xy = head.v.head<2>() + Eigen::Vector2d(-wz * off_vr.y(), wz * off_vr.x());
    }

    const double safe_base_yaw = std::isfinite(base_yaw) ? base_yaw : 0.0;
    const double safe_tx = std::isfinite(torso_x) ? torso_x : chest_rob_torso0_x_;
    const double safe_tvx = (head_twist_valid && std::isfinite(torso_vx)) ? torso_vx : 0.0;
    const double safe_tp = std::isfinite(torso_pitch) ? torso_pitch : chest_rob_torso0_pitch_;
    const double safe_tp_dot = (head_twist_valid && std::isfinite(torso_pitch_rate)) ? torso_pitch_rate : 0.0;
    const double L_neck_z = params_.robot_neck_offset_from_torso.z();
    const double ds_rob = (safe_tx - chest_rob_torso0_x_) +
                          L_neck_z * (std::sin(safe_tp) - std::sin(chest_rob_torso0_pitch_));
    const double ds_rob_dot = safe_tvx + L_neck_z * std::cos(safe_tp) * safe_tp_dot;
    const double c_b = std::cos(safe_base_yaw), s_b = std::sin(safe_base_yaw);
    const Eigen::Vector2d target_rob_bow_xy(c_b * ds_rob, s_b * ds_rob);
    const Eigen::Vector2d target_rob_bow_v_xy(c_b * ds_rob_dot, s_b * ds_rob_dot);

    constexpr double kBleedTauS = 0.25;
    if (!chest_live_sh_active_) {
      chest_sh_hum_offset_xy_ = p_sh_hum0_.head<2>() - p_sh_live_xy;
      chest_sh_rob_offset_xy_ = chest_sh_rob_bow_xy_ - target_rob_bow_xy;
      chest_live_sh_active_ = true;
    } else if (std::isfinite(dt) && dt > 1.0e-5) {
      const double eff_dt = std::clamp(dt, 1.0e-5, 0.1);
      const double decay = std::exp(-eff_dt / kBleedTauS);
      chest_sh_hum_offset_xy_ *= decay;
      chest_sh_rob_offset_xy_ *= decay;
      if (chest_sh_hum_offset_xy_.squaredNorm() < 1.0e-12) chest_sh_hum_offset_xy_.setZero();
      if (chest_sh_rob_offset_xy_.squaredNorm() < 1.0e-12) chest_sh_rob_offset_xy_.setZero();
    }
    p_sh_hum_active_xy_ = p_sh_live_xy + chest_sh_hum_offset_xy_;
    v_sh_hum_active_xy_ = v_sh_live_xy - (chest_sh_hum_offset_xy_ / kBleedTauS);
    p_sh_hum0_.head<2>() = p_sh_hum_active_xy_;

    chest_sh_rob_bow_xy_ = target_rob_bow_xy + chest_sh_rob_offset_xy_;
    v_sh_rob_bow_xy_ = target_rob_bow_v_xy - (chest_sh_rob_offset_xy_ / kBleedTauS);
  }

  Vec virtualWrist(int side, const Sample& grip) const {
    return grip.p + grip.q * params_.grip_to_wrist[side];
  }

  void engage(const Sample& head, const Anchor& anchor) {
    Sample unused;
    engageWithArms(head, unused, unused, false, anchor);
  }

  // Engage or recalibrate global VR->robot alignment. When both arms are stretched out
  // sideways in a T-pose, automatically measures exact 3D human shoulder center, chest
  // heading (immune to head turn/pitch), human shoulder width W_hum, and arm length L_hum,
  // setting per-operator arm scale s_arm = L_rob / L_hum with C1 shoulder-width compensation.
  CalibrationReport engageWithArms(const Sample& head, const Sample& left, const Sample& right,
                                   bool arms_valid, const Anchor& anchor) {
    CalibrationReport rep;
    const double head_yaw = chestSafeYaw(head.q);
    const Vec p_torso_world =
        Vec(anchor.base_pose.x(), anchor.base_pose.y(), 0.) +
        rz(anchor.base_pose.z()) * Vec(anchor.torso[0], 0., anchor.torso[1]);
    session_yaw_ = anchor.torso[3];
    live_chest_yaw_ = session_yaw_;
    shoulder_comp_yaw_ = session_yaw_;
    shoulder_comp_yaw_rate_ = 0.0;
    auto_base_moved_since_sync_ = false;
    p_sh_rob0_ = p_torso_world + rz(session_yaw_) * params_.robot_neck_offset_from_torso;

    bool tpose_ok = false;
    double chest_yaw = head_yaw;
    if (!params_.rigid_tool_registration && params_.enable_tpose_auto_calibration && arms_valid) {
      const Vec p_wL = virtualWrist(0, left);
      const Vec p_wR = virtualWrist(1, right);
      const Vec d_RL = p_wL - p_wR;
      const double span_xy = std::hypot(d_RL.x(), d_RL.y());
      const Vec d_in_head = rz(-head_yaw) * d_RL;
      if (span_xy >= params_.tpose_min_span_m && span_xy <= params_.tpose_max_span_m &&
          d_in_head.y() > 0.70 * span_xy &&
          std::abs(d_RL.z()) <= params_.tpose_max_height_diff_m) {
        tpose_ok = true;
        chest_yaw = std::remainder(std::atan2(d_RL.y(), d_RL.x()) - M_PI * 0.5, 2. * M_PI);
        const double half_span = 0.5 * span_xy;
        const double w_hum = params_.human_shoulder_span_ratio * half_span;
        const double l_hum = (1.0 - params_.human_shoulder_span_ratio) * half_span;
        calibrated_arm_scale_ = std::clamp(
            params_.robot_usable_arm_length / std::max(l_hum, 0.10),
            params_.min_arm_scale, params_.max_arm_scale);
        calibrated_human_shoulder_half_width_ = w_hum;
        has_tpose_calibration_ = true;
        p_sh_hum0_ = 0.5 * (p_wL + p_wR);
        rep.tpose_used = true;
        rep.measured_span_m = span_xy;
        rep.human_arm_length_m = l_hum;
      }
    }
    align_ = rz(session_yaw_ - chest_yaw);
    abs_scale_ = tpose_ok ? calibrated_arm_scale_
                          : (has_tpose_calibration_ ? calibrated_arm_scale_ : params_.position_scale);
    human_shoulder_half_width_ = tpose_ok ? calibrated_human_shoulder_half_width_
                                          : (has_tpose_calibration_ ? calibrated_human_shoulder_half_width_
                                                                     : params_.default_human_shoulder_half_width);
    if (!tpose_ok) {
      calibrated_arm_scale_ = abs_scale_;
      calibrated_human_shoulder_half_width_ = human_shoulder_half_width_;
      if (params_.rigid_tool_registration) {
        p_sh_hum0_ = head.p + head.q * params_.hmd_to_neck;
      } else if (params_.use_controller_midpoint_engage && arms_valid) {
        // Astribot S1 controller-midpoint registration: anchors 3D translation from the two
        // hand controllers and current robot FK wrists, 100% immune to HMD height/neck-hanging.
        const Vec p_w_mid = 0.5 * (virtualWrist(0, left) + virtualWrist(1, right));
        const Vec lev0 = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[0];
        const Vec lev1 = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[1];
        const Vec p_ctrl_rob_mid = 0.5 * ((anchor.tcp[0].p - anchor.tcp[0].q.normalized() * lev0) +
                                          (anchor.tcp[1].p - anchor.tcp[1].q.normalized() * lev1));
        const Vec rob_origin_mid = rz(session_yaw_) *
            (0.5 * (params_.arm_origin_offset[0] + params_.arm_origin_offset[1]));
        p_sh_hum0_ = p_w_mid - align_.conjugate() *
            ((p_ctrl_rob_mid - p_sh_rob0_ - rob_origin_mid) / std::max(abs_scale_, 0.10));
      } else {
        p_sh_hum0_ = head.p + rz(head_yaw) * params_.hmd_to_shoulder_center;
      }
    }
    hum_head_to_sh_chest0_ = (rz(-live_chest_yaw_) * align_) * (p_sh_hum0_ - head.p);
    hum_head_to_sh_local0_ = rz(-head_yaw) * (p_sh_hum0_ - head.p);
    chest_live_sh_active_ = false;
    p_sh_hum_active_xy_ = p_sh_hum0_.head<2>();
    v_sh_hum_active_xy_.setZero();
    chest_sh_hum_offset_xy_.setZero();
    v_sh_rob_bow_xy_.setZero();
    chest_sh_rob_offset_xy_.setZero();
    chest_rob_torso0_x_ = anchor.torso[0];
    chest_rob_torso0_pitch_ = params_.use_controller_midpoint_engage ? anchor.torso[2] : 0.0;
    if (params_.chest_mount_live_shoulder_follow && !params_.rigid_tool_registration &&
        !params_.use_controller_midpoint_engage && std::isfinite(anchor.torso[2])) {
      const double ds0 = params_.robot_neck_offset_from_torso.z() * std::sin(anchor.torso[2]);
      const double by0 = std::isfinite(anchor.base_pose.z()) ? anchor.base_pose.z() : 0.0;
      chest_sh_rob_bow_xy_ = Eigen::Vector2d(std::cos(by0) * ds0, std::sin(by0) * ds0);
    } else {
      chest_sh_rob_bow_xy_.setZero();
    }
    rep.arm_scale = abs_scale_;
    rep.human_shoulder_half_width_m = human_shoulder_half_width_;
    shoulder_width_comp_m_ = params_.rigid_tool_registration ? 0.0 :
        std::max(0.0, params_.robot_shoulder_half_width - abs_scale_ * human_shoulder_half_width_);
    rep.shoulder_width_comp_m = shoulder_width_comp_m_;
    for (auto& arm : arms_) {
      arm.catching_up = false;
      arm.catchup_just_started = false;
      arm.ori_catching_up = false;
      arm.ori_catchup_just_started = false;
      arm.ori_catchup_elapsed = 0.0;
      arm.clutch_control_offset.setZero();
      arm.clutch_rot_offset = Quat::Identity();
    }
    anchorTorso(head, anchor.torso);
    anchorHmdIntent(head);
    updateLiveRobotShoulders(anchor);
    return rep;
  }

  // Exact world orientation of the robot's waist_yaw_link (uses Pinocchio FK quaternion when present,
  // falling back to exact S62 R_z(base_yaw) * R_y(torso_pitch) * R_z(torso_yaw) kinematics).
  static Quat torsoRotationWorld(const Anchor& anchor) {
    if (anchor.torso_orientation_valid && anchor.torso_orientation.coeffs().allFinite() &&
        anchor.torso_orientation.squaredNorm() > 0.25) {
      return anchor.torso_orientation.normalized();
    }
    return (rz(anchor.base_pose.z()) *
            Quat(Eigen::AngleAxisd(anchor.torso[2], Vec::UnitY())) *
            rz(anchor.torso[3])).normalized();
  }

  // Track the robot's ACTUAL moving left/right shoulder positions in chest frame (relative to p_sh_rob0_)
  // so radial_soft_cap is ALWAYS centered on the physical bent/squatted/twisted shoulders rather than
  // the stale standing engage shoulder (unlocks full downward reach when bending at the waist!).
  void updateLiveRobotShoulders(const Anchor& anchor) {
    const Vec p_torso_w =
        Vec(anchor.base_pose.x(), anchor.base_pose.y(), 0.) +
        rz(anchor.base_pose.z()) * Vec(anchor.torso[0], 0., anchor.torso[1]);
    const Quat R_torso_w = torsoRotationWorld(anchor);
    const Quat R_chest_from_world = rz(live_chest_yaw_).conjugate();
    for (int s = 0; s < 2; ++s) {
      const double sgn = (s == 0) ? 1.0 : -1.0;
      const Vec sh_in_torso =
          params_.robot_neck_offset_from_torso + Vec(0.0, sgn * params_.robot_shoulder_half_width, 0.0);
      const Vec p_sh_w = p_torso_w + R_torso_w * sh_in_torso;
      live_sh_chest_[s] = R_chest_from_world * (p_sh_w - p_sh_rob0_);
    }
    has_live_sh_chest_ = true;
  }

  void prepareArmAbsoluteDirect(int side, const Anchor& anchor) {
    auto& arm = arms_[side];
    arm.lever = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[side];
    arm.clutch_control_offset.setZero();
    arm.clutch_rot_offset = Quat::Identity();
    arm.cur_q = anchor.tcp[side].q.normalized();
    arm.cur_control = anchor.tcp[side].p - arm.cur_q * arm.lever;
    arm.catching_up = false;
    arm.catchup_just_started = false;
    arm.ori_catching_up = false;
    arm.ori_catchup_just_started = false;
    arm.ori_catchup_elapsed = 0.0;
  }

  // Automatic VR->robot origin alignment on Grip squeeze (when transitioning from both-grips-released
  // to gripping in Absolute mode): refreshes shoulder/HMD origin and heading to the operator's current
  // body pose while preserving any T-pose arm-length calibration already acquired in the session.
  CalibrationReport realignAbsoluteOriginOnGrip(const Sample& head, const Sample& left,
                                                const Sample& right, bool arms_valid,
                                                const Anchor& anchor, bool keep_torso_live = false) {
    CalibrationReport rep;
    const double head_yaw = chestSafeYaw(head.q);
    const Vec p_torso_world =
        Vec(anchor.base_pose.x(), anchor.base_pose.y(), 0.) +
        rz(anchor.base_pose.z()) * Vec(anchor.torso[0], 0., anchor.torso[1]);
    session_yaw_ = anchor.torso[3];
    live_chest_yaw_ = session_yaw_;
    shoulder_comp_yaw_ = session_yaw_;
    shoulder_comp_yaw_rate_ = 0.0;
    auto_base_moved_since_sync_ = false;
    p_sh_rob0_ = p_torso_world + rz(session_yaw_) * params_.robot_neck_offset_from_torso;

    bool tpose_ok = false;
    double chest_yaw = head_yaw;
    if (!has_tpose_calibration_ && !params_.rigid_tool_registration &&
        params_.enable_tpose_auto_calibration && arms_valid) {
      const Vec p_wL = virtualWrist(0, left);
      const Vec p_wR = virtualWrist(1, right);
      const Vec d_RL = p_wL - p_wR;
      const double span_xy = std::hypot(d_RL.x(), d_RL.y());
      const Vec d_in_head = rz(-head_yaw) * d_RL;
      if (span_xy >= params_.tpose_min_span_m && span_xy <= params_.tpose_max_span_m &&
          d_in_head.y() > 0.70 * span_xy &&
          std::abs(d_RL.z()) <= params_.tpose_max_height_diff_m) {
        tpose_ok = true;
        chest_yaw = std::remainder(std::atan2(d_RL.y(), d_RL.x()) - M_PI * 0.5, 2. * M_PI);
        const double half_span = 0.5 * span_xy;
        const double w_hum = params_.human_shoulder_span_ratio * half_span;
        const double l_hum = (1.0 - params_.human_shoulder_span_ratio) * half_span;
        calibrated_arm_scale_ = std::clamp(
            params_.robot_usable_arm_length / std::max(l_hum, 0.10),
            params_.min_arm_scale, params_.max_arm_scale);
        calibrated_human_shoulder_half_width_ = w_hum;
        has_tpose_calibration_ = true;
        p_sh_hum0_ = 0.5 * (p_wL + p_wR);
        rep.tpose_used = true;
        rep.measured_span_m = span_xy;
        rep.human_arm_length_m = l_hum;
      }
    }
    align_ = rz(session_yaw_ - chest_yaw);
    abs_scale_ = has_tpose_calibration_ ? calibrated_arm_scale_ : params_.position_scale;
    human_shoulder_half_width_ = has_tpose_calibration_
                                     ? calibrated_human_shoulder_half_width_
                                     : params_.default_human_shoulder_half_width;
    if (!tpose_ok) {
      if (params_.rigid_tool_registration) {
        p_sh_hum0_ = head.p + head.q * params_.hmd_to_neck;
      } else if (params_.use_controller_midpoint_engage && arms_valid) {
        const Vec p_w_mid = 0.5 * (virtualWrist(0, left) + virtualWrist(1, right));
        const Vec lev0 = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[0];
        const Vec lev1 = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[1];
        const Vec p_ctrl_rob_mid = 0.5 * ((anchor.tcp[0].p - anchor.tcp[0].q.normalized() * lev0) +
                                          (anchor.tcp[1].p - anchor.tcp[1].q.normalized() * lev1));
        const Vec rob_origin_mid = rz(session_yaw_) *
            (0.5 * (params_.arm_origin_offset[0] + params_.arm_origin_offset[1]));
        p_sh_hum0_ = p_w_mid - align_.conjugate() *
            ((p_ctrl_rob_mid - p_sh_rob0_ - rob_origin_mid) / std::max(abs_scale_, 0.10));
      } else {
        p_sh_hum0_ = head.p + rz(head_yaw) * params_.hmd_to_shoulder_center;
      }
    }
    hum_head_to_sh_chest0_ = (rz(-live_chest_yaw_) * align_) * (p_sh_hum0_ - head.p);
    hum_head_to_sh_local0_ = rz(-head_yaw) * (p_sh_hum0_ - head.p);
    chest_live_sh_active_ = false;
    p_sh_hum_active_xy_ = p_sh_hum0_.head<2>();
    v_sh_hum_active_xy_.setZero();
    chest_sh_hum_offset_xy_.setZero();
    v_sh_rob_bow_xy_.setZero();
    chest_sh_rob_offset_xy_.setZero();
    chest_rob_torso0_x_ = anchor.torso[0];
    chest_rob_torso0_pitch_ = params_.use_controller_midpoint_engage ? anchor.torso[2] : 0.0;
    if (params_.chest_mount_live_shoulder_follow && !params_.rigid_tool_registration &&
        !params_.use_controller_midpoint_engage && std::isfinite(anchor.torso[2])) {
      const double ds0 = params_.robot_neck_offset_from_torso.z() * std::sin(anchor.torso[2]);
      const double by0 = std::isfinite(anchor.base_pose.z()) ? anchor.base_pose.z() : 0.0;
      chest_sh_rob_bow_xy_ = Eigen::Vector2d(std::cos(by0) * ds0, std::sin(by0) * ds0);
    } else {
      chest_sh_rob_bow_xy_.setZero();
    }
    shoulder_width_comp_m_ = params_.rigid_tool_registration ? 0.0 :
        std::max(0.0, params_.robot_shoulder_half_width - abs_scale_ * human_shoulder_half_width_);
    rep.arm_scale = abs_scale_;
    rep.human_shoulder_half_width_m = human_shoulder_half_width_;
    rep.shoulder_width_comp_m = shoulder_width_comp_m_;
    for (int s = 0; s < 2; ++s) {
      clearArmClutch(s);
    }
    if (!keep_torso_live) {
      anchorTorso(head, anchor.torso);
      anchorHmdIntent(head);
    }
    updateLiveRobotShoulders(anchor);
    return rep;
  }

  // Refresh horizontal VR->robot heading alignment when gripping from both-grips-released in Incremental mode.
  void alignIncrementalHeading(const Sample& head, const Anchor& anchor, bool keep_torso_live = false) {
    session_yaw_ = anchor.torso[3];
    live_chest_yaw_ = session_yaw_;
    shoulder_comp_yaw_ = session_yaw_;
    shoulder_comp_yaw_rate_ = 0.0;
    auto_base_moved_since_sync_ = false;
    align_ = rz(session_yaw_ - chestSafeYaw(head.q));
    if (!keep_torso_live) {
      anchorTorso(head, anchor.torso);
      anchorHmdIntent(head);
    }
  }

  // Zero-creep mid-session grip clutch: locks incremental position offset between current robot
  // FK and raw global target so releasing & re-pressing Grip never triggers position crawling,
  // while keeping orientation 1:1 (no permanent wrist skew baked into clutch_rot_offset) via a
  // brief orientation-only smooth slerp from FK to live hand orientation.
  void anchorArmClutch(int side, const Sample& grip, const Anchor& anchor) {
    auto& arm = arms_[side];
    arm.lever = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[side];
    arm.clutch_control_offset.setZero();
    arm.clutch_rot_offset = Quat::Identity();
    const Sample raw = mapArmAbsoluteLive(side, grip);
    const Quat fk_q = anchor.tcp[side].q.normalized();
    const Vec fk_ctrl = anchor.tcp[side].p - fk_q * arm.lever;
    const Vec raw_ctrl = raw.p - raw.q * arm.lever;
    arm.clutch_control_offset = fk_ctrl - raw_ctrl;
    arm.cur_q = fk_q;
    arm.cur_control = fk_ctrl;
    arm.catching_up = false;
    arm.catchup_just_started = false;
    const double ori_err = fk_q.angularDistance(raw.q);
    arm.ori_catching_up = ori_err > params_.catchup_ori_tol;
    arm.ori_catchup_just_started = arm.ori_catching_up;
    arm.ori_catchup_elapsed = 0.0;
  }

  void clearArmClutch(int side) {
    arms_[side].clutch_control_offset.setZero();
    arms_[side].clutch_rot_offset = Quat::Identity();
    arms_[side].ori_catching_up = false;
    arms_[side].ori_catchup_just_started = false;
  }

  // Astribot-style clutch resume: preserve locked global VR->robot calibration (align_, p_sh_rob0_, p_sh_hum0_)
  // and ramp smoothly from the current robot FK pose to the live absolute target.
  void beginArmCatchup(int side, const Anchor& anchor) {
    auto& arm = arms_[side];
    // A calibrated human tool point already drives the physical TCP. The
    // translation point chosen inside IK must not add the robot tool a second time.
    arm.lever = params_.absolute_target_at_tcp ? Vec::Zero() : anchor.control_to_tcp[side];
    arm.cur_q = anchor.tcp[side].q.normalized();
    arm.cur_control = anchor.tcp[side].p - arm.cur_q * arm.lever;
    arm.catching_up = true;
    arm.catchup_just_started = true;
    arm.ori_catching_up = false;
    arm.ori_catchup_just_started = false;
  }

  Sample mapArmAbsoluteLive(int side, const Sample& grip) const {
    const auto& arm = arms_[side];
    const Vec wrist_offset_vr = grip.q * params_.grip_to_wrist[side];
    const Vec p_wrist_vr = grip.p + wrist_offset_vr;
    const Vec v_wrist_vr = grip.v + grip.w.cross(wrist_offset_vr);

    const Quat R_world_from_chest = rz(live_chest_yaw_);
    const Vec p_sh_hum_ref = chest_live_sh_active_
        ? Vec(p_sh_hum_active_xy_.x(), p_sh_hum_active_xy_.y(), p_sh_hum0_.z())
        : p_sh_hum0_;
    const Vec v_sh_hum_ref = chest_live_sh_active_
        ? Vec(v_sh_hum_active_xy_.x(), v_sh_hum_active_xy_.y(), 0.0)
        : Vec::Zero();
    const Vec d_world = align_ * (p_wrist_vr - p_sh_hum_ref);
    const Vec v_world = align_ * (v_wrist_vr - v_sh_hum_ref);

    const Quat q_raw = (align_ * grip.q * params_.grip_to_tcp[side]).normalized();
    const Quat q_tcp = (q_raw * arm.clutch_rot_offset).normalized();
    const Vec w_tcp = align_ * grip.w;
    const Vec lever_world = q_tcp * arm.lever;
    const Vec v_lever_world = w_tcp.cross(lever_world);

    // C1 smoothstep lateral shoulder-width & VR controller-shell midline compensation:
    // - Oriented along the LIVE chest lateral axis e_y(shoulder_comp_yaw_) with exact
    //   analytical transport derivative so turning the waist +-90 deg with hands fixed to
    //   the chest introduces 0.000 mm phantom lateral drift (instead of 70-100 mm along a
    //   frozen session axis), while remaining bit-for-bit identical when facing forward.
    const double sgn = (side == 0) ? 1.0 : -1.0;
    const double dW = shoulder_width_comp_m_;
    const double c_mid = params_.rigid_tool_registration ? 0.0 : std::max(0.0, params_.midline_inward_allowance_m);
    Vec d_rob_world = abs_scale_ * d_world;
    Vec v_rob_world = abs_scale_ * v_world;
    if ((dW + c_mid) > 1e-9 && human_shoulder_half_width_ > 1e-4) {
      const double c_yaw = std::cos(shoulder_comp_yaw_);
      const double s_yaw = std::sin(shoulder_comp_yaw_);
      const Vec e_x_comp(c_yaw, s_yaw, 0.0);
      const Vec e_y_comp(-s_yaw, c_yaw, 0.0);
      const double omega_comp_z = shoulder_comp_yaw_rate_;
      const double d_comp_x = e_x_comp.dot(d_world);
      const double d_comp_y = e_y_comp.dot(d_world);
      const double v_comp_y = e_y_comp.dot(v_world) - omega_comp_z * d_comp_x;
      double signed_delta_y = 0.0;
      double signed_delta_y_dot = 0.0;
      if (params_.shoulder_comp_use_tcp_y) {
        const double lever_comp_x = e_x_comp.dot(lever_world);
        const double lever_comp_y = e_y_comp.dot(lever_world);
        const double v_lever_comp_y = e_y_comp.dot(v_lever_world) - omega_comp_z * lever_comp_x;
        const double y_ref = abs_scale_ * d_comp_y + lever_comp_y;
        const double vy_ref = abs_scale_ * v_comp_y + v_lever_comp_y;
        const double y0 = std::max(0.0, params_.midline_deadband_m);
        const double w_full = std::max(abs_scale_ * human_shoulder_half_width_, y0 + 1e-3);
        const double span = std::max(w_full - y0, 1e-4);
        const double u_raw = (sgn * y_ref - y0) / span;
        const double u = std::clamp(u_raw, 0.0, 1.0);
        const double smooth = u * u * (3.0 - 2.0 * u);
        signed_delta_y = sgn * (-c_mid + (dW + c_mid) * smooth);
        if (u_raw > 0.0 && u_raw < 1.0) {
          signed_delta_y_dot = ((dW + c_mid) / span) * 6.0 * u * (1.0 - u) * vy_ref;
        }
      } else {
        const double y0 = std::max(0.0, params_.midline_deadband_m);
        const double y1_base = (params_.shoulder_comp_full_y_m > 1e-4)
                                   ? params_.shoulder_comp_full_y_m
                                   : human_shoulder_half_width_;
        const double y1 = std::max(y1_base, y0 + 1e-3);
        const double span = std::max(y1 - y0, 1e-4);
        const double u_raw = (sgn * d_comp_y - y0) / span;
        const double u = std::clamp(u_raw, 0.0, 1.0);
        const double smooth = u * u * (3.0 - 2.0 * u);
        signed_delta_y = sgn * (-c_mid + (dW + c_mid) * smooth);
        if (u_raw > 0.0 && u_raw < 1.0) {
          signed_delta_y_dot = ((dW + c_mid) / span) * 6.0 * u * (1.0 - u) * v_comp_y;
        }
      }
      d_rob_world += signed_delta_y * e_y_comp;
      v_rob_world += signed_delta_y_dot * e_y_comp - (omega_comp_z * signed_delta_y) * e_x_comp;
    }
    if (params_.chest_mount_live_shoulder_follow && !params_.rigid_tool_registration) {
      d_rob_world.head<2>() += chest_sh_rob_bow_xy_;
      v_rob_world.head<2>() += v_sh_rob_bow_xy_;
    }
    const Quat R_chest_from_world = R_world_from_chest.conjugate();
    Vec d_rob_chest = R_chest_from_world * d_rob_world;
    Vec v_rob_chest = R_chest_from_world * v_rob_world;

    // Exact C^2 hyperbolic-tangent radial workspace soft-cap around each LIVE physical robot shoulder
    // (tracks actual waist bend, squat, and torso yaw so bending down NEVER traps hands at standing height!):
    // r_out(r) = r_k + delta * tanh((r - r_k) / delta) for r > r_k (r_out'(r_k)=1, r_out''(r_k)=0, lim r_out = r_cap).
    if (radial_soft_cap_active_ && !params_.rigid_tool_registration &&
        params_.radial_soft_knee_m > 1.0e-4 && params_.radial_soft_cap_m > params_.radial_soft_knee_m + 1.0e-4) {
      const Vec p_sh_local = has_live_sh_chest_
          ? live_sh_chest_[side]
          : Vec(0.0, sgn * params_.robot_shoulder_half_width, 0.0);
      const Vec p_arm = d_rob_chest - p_sh_local;
      const double r = p_arm.norm();
      const double rk = params_.radial_soft_knee_m;
      if (r > rk) {
        const double delta = params_.radial_soft_cap_m - rk;
        const double u = (r - rk) / delta;
        const double th = std::tanh(u);
        const double r_out = rk + delta * th;
        const double s = r_out / r;
        const double sp = 1.0 - th * th;  // sech^2(u) = dr_out / dr
        const Vec u_hat = p_arm / r;
        d_rob_chest = p_sh_local + s * p_arm;
        v_rob_chest = s * v_rob_chest + (sp - s) * v_rob_chest.dot(u_hat) * u_hat;
      }
    }

    const Vec p_control = p_sh_rob0_ + R_world_from_chest * (d_rob_chest + params_.arm_origin_offset[side]) +
                          arm.clutch_control_offset;
    Sample tcp;
    tcp.q = q_tcp;
    tcp.w = w_tcp;
    tcp.p = p_control + lever_world;
    tcp.v = R_world_from_chest * v_rob_chest + v_lever_world;
    return tcp;
  }

  Sample mapArmAbsolute(int side, const Sample& grip, double dt) {
    auto& arm = arms_[side];
    const Sample live = mapArmAbsoluteLive(side, grip);
    const Vec p_control_des = live.p - live.q * arm.lever;
    if (!arm.catching_up) {
      if (!arm.ori_catching_up) {
        arm.cur_q = live.q;
        arm.cur_control = p_control_des;
        return live;
      }
      // Orientation-only clutch convergence: wrist control position tracks 1:1 immediately
      // (zero position crawl/lag) while wrist orientation smoothly aligns to true 1:1 hand
      // orientation so releasing/re-pressing grip never leaves a permanent crooked wrist.
      const Vec v_ctrl_live = live.v - live.w.cross(live.q * arm.lever);
      arm.cur_control = p_control_des;
      Quat q_target = live.q;
      if (arm.cur_q.coeffs().dot(q_target.coeffs()) < 0.) q_target.coeffs() *= -1.;
      const double ang = arm.cur_q.angularDistance(q_target);
      if (ang <= params_.catchup_ori_tol) {
        arm.ori_catching_up = false;
        arm.ori_catchup_just_started = false;
        arm.cur_q = live.q;
        return live;
      }
      if (arm.ori_catchup_just_started || !(dt > 0. && std::isfinite(dt))) {
        arm.ori_catchup_just_started = false;
        Sample out;
        out.q = arm.cur_q;
        out.p = p_control_des + arm.cur_q * arm.lever;
        out.w = Vec::Zero();
        out.v = v_ctrl_live;
        return out;
      }
      arm.ori_catchup_elapsed += dt;
      const double ramp_in = std::clamp(arm.ori_catchup_elapsed / 0.04, 0.24, 1.0);
      const double max_ori_speed = std::max(params_.catchup_angular_speed, 2.55);
      const double ori_speed = std::min(max_ori_speed * ramp_in, std::max(1.20, 14.0 * ang));
      const double step_a = std::min(ang, ori_speed * dt);
      Vec w_ramp = Vec::Zero();
      if (ang > 1e-12 && step_a > 0.) {
        const double frac = std::clamp(step_a / ang, 0., 1.);
        const Quat prev_q = arm.cur_q;
        arm.cur_q = prev_q.slerp(frac, q_target).normalized();
        Quat dq = arm.cur_q * prev_q.conjugate();
        if (dq.w() < 0.) dq.coeffs() *= -1.;
        const Eigen::AngleAxisd aa(dq);
        if (std::isfinite(aa.angle()) && aa.axis().allFinite() && aa.angle() > 1e-12) {
          w_ramp = aa.axis() * (aa.angle() / dt);
        }
      }
      if (arm.cur_q.angularDistance(q_target) <= params_.catchup_ori_tol) {
        arm.ori_catching_up = false;
      }
      const Vec cur_lever = arm.cur_q * arm.lever;
      Sample out;
      out.q = arm.cur_q;
      out.p = p_control_des + cur_lever;
      out.w = w_ramp;
      out.v = v_ctrl_live + w_ramp.cross(cur_lever);
      return out;
    }
    Quat q_target = live.q;
    if (arm.cur_q.coeffs().dot(q_target.coeffs()) < 0.) q_target.coeffs() *= -1.;
    const Vec dp = p_control_des - arm.cur_control;
    const double dist = dp.norm();
    const double ang = arm.cur_q.angularDistance(q_target);
    if (dist <= params_.catchup_pos_tol && ang <= params_.catchup_ori_tol) {
      arm.catching_up = false;
      arm.catchup_just_started = false;
      arm.cur_control = p_control_des;
      arm.cur_q = live.q;
      return live;
    }
    if (arm.catchup_just_started || !(dt > 0. && std::isfinite(dt))) {
      arm.catchup_just_started = false;
      Sample out;
      out.q = arm.cur_q;
      out.p = arm.cur_control + arm.cur_q * arm.lever;
      out.v = Vec::Zero();
      out.w = Vec::Zero();
      return out;
    }
    const double step_p = std::min(dist, params_.catchup_linear_speed * dt);
    const double step_a = std::min(ang, params_.catchup_angular_speed * dt);
    Vec v_ctrl = Vec::Zero();
    if (dist > 1e-12 && step_p > 0.) {
      const Vec dir = dp / dist;
      arm.cur_control += dir * step_p;
      v_ctrl = dir * (step_p / dt);
    }
    Vec w_ramp = Vec::Zero();
    if (ang > 1e-12 && step_a > 0.) {
      const double frac = std::clamp(step_a / ang, 0., 1.);
      const Quat prev_q = arm.cur_q;
      arm.cur_q = prev_q.slerp(frac, q_target).normalized();
      Quat dq = arm.cur_q * prev_q.conjugate();
      if (dq.w() < 0.) dq.coeffs() *= -1.;
      const Eigen::AngleAxisd aa(dq);
      if (std::isfinite(aa.angle()) && aa.axis().allFinite() && aa.angle() > 1e-12) {
        w_ramp = aa.axis() * (aa.angle() / dt);
      }
    }
    if ((p_control_des - arm.cur_control).norm() <= params_.catchup_pos_tol &&
        arm.cur_q.angularDistance(q_target) <= params_.catchup_ori_tol) {
      arm.catching_up = false;
    }
    const Vec cur_lever = arm.cur_q * arm.lever;
    Sample out;
    out.q = arm.cur_q;
    out.p = arm.cur_control + cur_lever;
    out.w = w_ramp;
    out.v = v_ctrl + w_ramp.cross(cur_lever);
    return out;
  }

  Sample mapArmAbsoluteWithBaseCoTransport(int side, const Sample& grip, double dt,
                                           const Vec& base_pose, const Vec& base_velocity_world) {
    Sample tcp = mapArmAbsolute(side, grip, dt);
    const Vec rel(tcp.p.x() - base_pose.x(), tcp.p.y() - base_pose.y(), 0.);
    const Vec omega_base(0., 0., base_velocity_world.z());
    const Vec lin_base(base_velocity_world.x(), base_velocity_world.y(), 0.);
    tcp.v += lin_base + omega_base.cross(rel);
    tcp.w += omega_base;
    return tcp;
  }

  void anchorArm(int side, const Sample& grip, const Anchor& anchor) {
    auto& arm = arms_[side];
    arm.wrist0 = virtualWrist(side,grip);
    arm.scale = params_.position_scale;
    arm.grip0 = grip.q.normalized();
    arm.tcp0 = anchor.tcp[side].q.normalized();
    arm.lever = anchor.control_to_tcp[side];
    arm.control0 = anchor.tcp[side].p - arm.tcp0 * arm.lever;
    arm.entry_elapsed_s = 0.0;
    arm.entry_just_anchored = true;
  }

  Sample mapArm(int side, const Sample& grip) const {
    const auto& arm = arms_[side];
    const Vec offset = grip.q * params_.grip_to_wrist[side];
    const Vec control = arm.control0 + arm.scale *
        (align_ * (grip.p + offset - arm.wrist0));
    Sample tcp;
    tcp.q = (align_ * grip.q * arm.grip0.conjugate() * align_.conjugate() * arm.tcp0).normalized();
    tcp.w = align_ * grip.w;
    const Vec lever = tcp.q * arm.lever;
    tcp.p = control + lever;
    tcp.v = arm.scale * (align_ * (grip.v + grip.w.cross(offset))) + tcp.w.cross(lever);
    return tcp;
  }

  // Incremental mapping with C1 smooth differential clutch engagement on Grip press:
  // Attenuates physical middle-finger grip-squeeze shake & hand-repositioning residual over
  // incremental_clutch_ramp_s while continuously advancing the anchor (zero stored catch-up step),
  // then locks into exact drift-free closed-form incremental SE(3) tracking once fully engaged.
  Sample mapArmIncremental(int side, const Sample& grip, double dt) {
    auto& arm = arms_[side];
    const double ramp_s = std::max(0.0, params_.incremental_clutch_ramp_s);
    if (arm.entry_just_anchored) {
      arm.entry_just_anchored = false;
      arm.entry_elapsed_s = 0.0;
      arm.wrist0 = virtualWrist(side, grip);
      arm.grip0 = grip.q.normalized();
      Sample tcp;
      tcp.q = arm.tcp0;
      tcp.p = arm.control0 + arm.tcp0 * arm.lever;
      tcp.v.setZero();
      tcp.w.setZero();
      return tcp;
    }
    if (ramp_s > 1.0e-6 && arm.entry_elapsed_s < ramp_s) {
      if (dt > 0. && std::isfinite(dt)) {
        arm.entry_elapsed_s = std::min(ramp_s, arm.entry_elapsed_s + dt);
      }
      const double u = std::clamp(arm.entry_elapsed_s / ramp_s, 0.0, 1.0);
      // C^2 quintic smoothstep: alpha(0)=alpha'(0)=alpha''(0)=0, alpha(0.5)=0.5, alpha(1)=1.
      // Rejects >96% of 0-40 ms physical middle-finger grip-squeeze shock (4x stronger anti-twitch than cubic)
      // while continuously absorbing the squeeze into the anchor with zero stored catch-up jump!
      const double alpha = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      const Vec offset = grip.q * params_.grip_to_wrist[side];
      const Vec w_vr = grip.p + offset;
      const Vec dp_vr = w_vr - arm.wrist0;
      Quat q_vr = grip.q.normalized();
      if (arm.grip0.coeffs().dot(q_vr.coeffs()) < 0.0) {
        q_vr.coeffs() *= -1.0;
      }
      Quat dq_vr = q_vr * arm.grip0.conjugate();
      if (dq_vr.w() < 0.0) {
        dq_vr.coeffs() *= -1.0;
      }
      const Quat dq_scaled = Quat::Identity().slerp(alpha, dq_vr).normalized();
      arm.control0 += (alpha * arm.scale) * (align_ * dp_vr);
      arm.tcp0 = (align_ * dq_scaled * align_.conjugate() * arm.tcp0).normalized();
      arm.wrist0 = w_vr;
      arm.grip0 = q_vr;

      const Vec w_tcp = alpha * (align_ * grip.w);
      const Vec lever = arm.tcp0 * arm.lever;
      Sample tcp;
      tcp.q = arm.tcp0;
      tcp.p = arm.control0 + lever;
      tcp.w = w_tcp;
      tcp.v = (alpha * arm.scale) * (align_ * (grip.v + grip.w.cross(offset))) + w_tcp.cross(lever);
      return tcp;
    }
    return mapArm(side, grip);
  }

  Sample mapArmIncrementalWithBaseCoTransport(int side, const Sample& grip, double dt,
                                              const Vec& base_pose, const Vec& base_velocity_world) {
    Sample tcp = mapArmIncremental(side, grip, dt);
    const Vec rel(tcp.p.x() - base_pose.x(), tcp.p.y() - base_pose.y(), 0.);
    const Vec omega_base(0., 0., base_velocity_world.z());
    const Vec lin_base(base_velocity_world.x(), base_velocity_world.y(), 0.);
    tcp.v += lin_base + omega_base.cross(rel);
    tcp.w += omega_base;
    return tcp;
  }

  void anchorTorso(const Sample& head, const Feature& feature) {
    torso0_ = last_ = feature;
    const Quat rotation = (align_ * head.q).normalized();
    torso_q0_ = rotation;
    torso_heading0_ = session_yaw_;
    prev_rel_yaw_ = 0.;
    rel_pitch0_ = 0.;
    heading_ = yaw(rotation);
    delta_yaw_ = 0.;
    rebasePosition(head, rotation, heading_);
    lift_was_active_ = false;
  }

  // Re-anchor only the vertical Z reference to a new target height so releasing the
  // manual lift stick never snaps back to the old HMD height while preserving live X/pitch/yaw.
  void rebaseTorsoHeight(const Sample& head, double new_z) {
    const Vec neck = neckOffsetInVr(head);
    pivot0_.z() = (head.p + neck).z();
    torso0_[1] = new_z;
    last_[1] = new_z;
  }

  // Re-anchor sagittal torso X baseline after manual folding-arm lift so straightening
  // or crouching the 2-link leg never leaves a stale crouched torso_x command fighting limits.
  void rebaseTorsoSagittalX(const Sample& head, double actual_x) {
    const Vec neck = neckOffsetInVr(head);
    const Vec p = head.p + neck;
    pivot0_.x() = p.x();
    pivot0_.y() = p.y();
    torso0_[0] = actual_x;
    last_[0] = actual_x;
    if (std::isfinite(actual_x)) {
      chest_rob_torso0_x_ = actual_x;
    }
  }

  double lastTorsoHeight() const { return last_[1]; }

  // Rigid 3D translation co-transport of world arm shoulder origin during explicit
  // joystick folding-arm lift (Right Stick Y) so stationary VR controllers remain 1:1
  // aligned with the robot's chest/shoulders without requiring an X+A recalibration.
  void coTransportTorsoLift(const Vec& dp_torso_world) {
    if (!dp_torso_world.allFinite() || dp_torso_world.squaredNorm() <= 1.0e-18) return;
    p_sh_rob0_ += dp_torso_world;
    for (auto& arm : arms_) {
      arm.control0 += dp_torso_world;
      arm.cur_control += dp_torso_world;
    }
  }

  // Clamp manual height integrator near the robot's physical torso height to avoid windup
  // when pushing against upper/lower Z workspace limits. Returns true if clamped (limit hit).
  bool clampTorsoHeightToActual(const Sample& head, double actual_z, double max_lead = 0.035) {
    const double diff = last_[1] - actual_z;
    if (std::abs(diff) <= max_lead) return false;
    const double clamped = actual_z + std::copysign(max_lead, diff);
    rebaseTorsoHeight(head, clamped);
    return true;
  }

  // Rigid SE(2) co-transport of world arm/torso anchors during explicit ManualTransit.
  // Never called during AutoBaseAssist so world hand targets remain pinned on objects.
  void coTransportBase(const Vec& prev_base, const Vec& curr_base) {
    const double dyaw = std::remainder(curr_base.z() - prev_base.z(), 2. * M_PI);
    const Quat R = rz(dyaw);
    const Vec p_prev(prev_base.x(), prev_base.y(), 0.);
    const Vec p_curr(curr_base.x(), curr_base.y(), 0.);
    align_ = R * align_;
    p_sh_rob0_ = p_curr + R * (p_sh_rob0_ - p_prev);
    session_yaw_ = std::remainder(session_yaw_ + dyaw, 2. * M_PI);
    live_chest_yaw_ = std::remainder(live_chest_yaw_ + dyaw, 2. * M_PI);
    shoulder_comp_yaw_ = std::remainder(shoulder_comp_yaw_ + dyaw, 2. * M_PI);
    shoulder_comp_yaw_rate_ = 0.0;
    auto_base_moved_since_sync_ = false;
    {
      const Vec bow_rot = R * Vec(chest_sh_rob_bow_xy_.x(), chest_sh_rob_bow_xy_.y(), 0.0);
      const Vec off_rot = R * Vec(chest_sh_rob_offset_xy_.x(), chest_sh_rob_offset_xy_.y(), 0.0);
      chest_sh_rob_bow_xy_ = bow_rot.head<2>();
      chest_sh_rob_offset_xy_ = off_rot.head<2>();
      v_sh_rob_bow_xy_.setZero();
    }
    for (auto& arm : arms_) {
      arm.control0 = p_curr + R * (arm.control0 - p_prev);
      arm.tcp0 = R * arm.tcp0;
      arm.cur_control = p_curr + R * (arm.cur_control - p_prev);
      arm.cur_q = R * arm.cur_q;
      arm.clutch_control_offset = R * arm.clutch_control_offset;
    }
    torso0_[3] += dyaw;
    last_[3] += dyaw;
    heading_ = std::remainder(heading_ + dyaw, 2. * M_PI);
    torso_q0_ = (R * torso_q0_).normalized();
    torso_heading0_ = std::remainder(torso_heading0_ + dyaw, 2. * M_PI);
    if (hmd_intent_valid_) {
      hmd_intent_q0_ = (R * hmd_intent_q0_).normalized();
      hmd_intent_heading0_ = std::remainder(hmd_intent_heading0_ + dyaw, 2. * M_PI);
    }
  }

  // Synchronize mapper anchors during Work-mode AutoBaseAssist:
  // 1) Tracks live robot base yaw (live_chest_yaw_) so lateral shoulder-width compensation,
  //    arm_origin_offset, and live_sh_chest_ stay aligned after arbitrary 30/90/180 deg turns.
  // 2) Co-advances (p_sh_rob0_xy, p_sh_hum0_xy) 1:1 with base XY displacement so walking
  //    produces zero (abs_scale - 1)*dist drift while preserving world-pinned reach.
  // 3) Smoothly eliminates base-to-human horizontal slip (e.g. after low-pick retreat, IK
  //    stand-up re-anchor, or chassis lag on backward step) using a head-turn-immune live
  //    chest estimator so hands never crush into the robot chest or explode out of reach.
  // Returns bounded world-frame velocity feedforward [vx, vy, 0] of the anchor sync.
  Vec syncAutoBaseMotion(const Vec& prev_base, const Vec& curr_base, const Sample& head,
                         bool head_valid, bool base_moving, double dt) {
    const double dyaw_base = std::remainder(curr_base.z() - prev_base.z(), 2. * M_PI);
    live_chest_yaw_ = std::remainder(curr_base.z(), 2. * M_PI);
    shoulder_comp_yaw_ = live_chest_yaw_;
    shoulder_comp_yaw_rate_ = 0.0;
    if (std::abs(dyaw_base) > 1.0e-4) {
      auto_base_moved_since_sync_ = true;
    }
    const Vec dp_base(curr_base.x() - prev_base.x(), curr_base.y() - prev_base.y(), 0.0);
    Vec dp_rob_applied = Vec::Zero();
    Vec dp_hum_vr_applied = Vec::Zero();
    if (dp_base.head<2>().squaredNorm() > 1.0e-12) {
      const Vec dp_hum_walk = align_.conjugate() * dp_base;
      p_sh_rob0_.head<2>() += dp_base.head<2>();
      if (!chest_live_sh_active_) {
        p_sh_hum0_.head<2>() += dp_hum_walk.head<2>();
      }
      for (auto& arm : arms_) {
        arm.control0.head<2>() += dp_base.head<2>();
        arm.cur_control.head<2>() += dp_base.head<2>();
        arm.wrist0.head<2>() += dp_hum_walk.head<2>();
      }
      dp_rob_applied += dp_base;
      if (!chest_live_sh_active_) {
        dp_hum_vr_applied += dp_hum_walk;
      }
      auto_base_moved_since_sync_ = true;
    }
    if (base_moving) {
      auto_base_moved_since_sync_ = true;
    }
    if (!chest_live_sh_active_ && head_valid && std::isfinite(dt) && dt > 1.0e-4 &&
        params_.mapping_mode == MappingMode::kAstribotAbsolute &&
        !params_.rigid_tool_registration) {
      const double eff_dt = std::clamp(dt, 1.0e-4, 0.1);
      // Head-turn-immune live human chest estimate: rotates hum_head_to_sh_chest0_ by
      // live robot chest yaw mapped into VR (never raw head yaw), so looking +-90 deg
      // shifts p_hum_live by 0.000 mm.
      const Quat R_vr_from_chest = align_.conjugate() * rz(live_chest_yaw_);
      const Vec p_hum_live = head.p + R_vr_from_chest * hum_head_to_sh_chest0_;
      const Vec e_hum_world = align_ * Vec(p_hum_live.x() - p_sh_hum0_.x(),
                                           p_hum_live.y() - p_sh_hum0_.y(), 0.0);
      const Vec e_chest = rz(-live_chest_yaw_) * e_hum_world;
      const HmdIntent hi = observeHmdIntent(head);
      const bool bent_now = hi.valid && (hi.pitch_delta >= 0.18 || hi.chest_delta_world.z() <= -0.06);

      constexpr double kBackCrushMinX = -0.04;
      const double max_fwd_x = bent_now ? 0.18 : 0.14;
      constexpr double kMaxLatY = 0.12;
      constexpr double kTauExcess = 0.065;
      constexpr double kTauBleedMoving = 0.20;
      constexpr double kTauBleedSettling = 0.22;

      Vec step_chest = Vec::Zero();
      if (base_moving || auto_base_moved_since_sync_) {
        const Vec e_clamped(
            std::clamp(e_chest.x(), kBackCrushMinX, max_fwd_x),
            std::clamp(e_chest.y(), -kMaxLatY, kMaxLatY), 0.0);
        const Vec excess = e_chest - e_clamped;
        if (excess.head<2>().squaredNorm() > 1.0e-10) {
          step_chest += (-std::expm1(-eff_dt / kTauExcess)) * excess;
        }
        if (base_moving) {
          step_chest += (-std::expm1(-eff_dt / kTauBleedMoving)) * e_clamped;
        } else if (!bent_now) {
          step_chest += (-std::expm1(-eff_dt / kTauBleedSettling)) * e_clamped;
          if (e_chest.head<2>().norm() < 0.008) {
            auto_base_moved_since_sync_ = false;
          }
        }
      } else if (e_chest.x() < kBackCrushMinX) {
        // Even before the base starts backing up (deadzone + chassis lag), never allow
        // negative chest-crush slip to drive hands into the robot torso.
        step_chest.x() = (-std::expm1(-eff_dt / kTauExcess)) * (e_chest.x() - kBackCrushMinX);
      }
      if (step_chest.head<2>().squaredNorm() > 1.0e-12) {
        const Vec step_vr = R_vr_from_chest * step_chest;
        p_sh_hum0_.head<2>() += step_vr.head<2>();
        dp_hum_vr_applied.head<2>() += step_vr.head<2>();
      }
    }
    if (!std::isfinite(dt) || dt <= 1.0e-4) {
      return Vec::Zero();
    }
    const double eff_dt = std::clamp(dt, 1.0e-4, 0.1);
    const double scale = (params_.mapping_mode == MappingMode::kAstribotAbsolute)
                             ? abs_scale_
                             : params_.position_scale;
    Vec v_ctrl_world = (dp_rob_applied - scale * (align_ * dp_hum_vr_applied)) / eff_dt;
    v_ctrl_world.z() = 0.0;
    const double vn = v_ctrl_world.norm();
    const double max_sync_vel = chest_live_sh_active_ ? 1.5 : 0.45;
    if (vn > max_sync_vel) v_ctrl_world *= (max_sync_vel / vn);
    return v_ctrl_world;
  }

  void anchorHmdIntent(const Sample& head) {
    hmd_intent_q0_ = (align_ * head.q).normalized();
    hmd_intent_heading0_ = session_yaw_;
    hmd_intent_pivot0_ = head.p + neckOffsetInVr(head);
    hmd_intent_valid_ = true;
  }

  // Re-center horizontal XY baseline after joystick ManualTransit while preserving upright Z & pitch.
  void rebaseHmdIntentXY(const Sample& head) {
    if (!hmd_intent_valid_) return;
    const Vec p = head.p + neckOffsetInVr(head);
    hmd_intent_pivot0_.x() = p.x();
    hmd_intent_pivot0_.y() = p.y();
  }

  HmdIntent observeHmdIntent(const Sample& head) const {
    HmdIntent out;
    if (!hmd_intent_valid_) return out;
    const Quat rotation = (align_ * head.q).normalized();
    const Quat dQ = rotation * hmd_intent_q0_.conjugate();
    const Eigen::Matrix3d R_rel =
        (rz(-hmd_intent_heading0_) * dQ * rz(hmd_intent_heading0_)).toRotationMatrix();
    const double rel_yaw = std::atan2(R_rel(1, 0), R_rel(0, 0));
    const double rel_pitch = std::atan2(-R_rel(2, 0), std::hypot(R_rel(2, 1), R_rel(2, 2)));
    out.chest_delta_world = align_ * (head.p + neckOffsetInVr(head) - hmd_intent_pivot0_);
    out.pitch_delta = rel_pitch;
    out.yaw_world = std::remainder(hmd_intent_heading0_ + rel_yaw, 2. * M_PI);
    out.valid = out.chest_delta_world.allFinite() &&
                std::isfinite(out.pitch_delta) &&
                std::isfinite(out.yaw_world);
    return out;
  }

  Sample mapArmWithBaseCoTransport(int side, const Sample& grip,
                                   const Vec& base_pose, const Vec& base_velocity_world) const {
    Sample tcp = mapArm(side, grip);
    const Vec rel(tcp.p.x() - base_pose.x(), tcp.p.y() - base_pose.y(), 0.);
    const Vec omega_base(0., 0., base_velocity_world.z());
    const Vec lin_base(base_velocity_world.x(), base_velocity_world.y(), 0.);
    tcp.v += lin_base + omega_base.cross(rel);
    tcp.w += omega_base;
    return tcp;
  }

  std::pair<Feature, Feature> mapTorso(const Sample& head, bool hold, double base_yaw = 0.,
                                       double manual_lift_vz = 0., double dt = 0.) {
    const Quat rotation = (align_ * head.q).normalized();
    if (params_.torso_se3_relative_angles) {
      // Astribot-style 3D SE(3) relative orientation from anchor: completely immune to
      // Euler gimbal lock and tan(theta)*omega.x roll-to-yaw amplification when Quest 3
      // hangs tilted 55-80 deg on the chest/neck strap.
      const Quat dQ = rotation * torso_q0_.conjugate();
      const Eigen::Matrix3d R_rel =
          (rz(-torso_heading0_) * dQ * rz(torso_heading0_)).toRotationMatrix();
      const double rel_yaw = std::atan2(R_rel(1, 0), R_rel(0, 0));
      const double rel_pitch = std::atan2(-R_rel(2, 0), std::hypot(R_rel(2, 1), R_rel(2, 2)));
      delta_yaw_ += std::remainder(rel_yaw - prev_rel_yaw_, 2. * M_PI);
      prev_rel_yaw_ = rel_yaw;
      if (was_held_ && !hold) {
        torso0_.head<3>() = last_.head<3>();
        pivot0_ = head.p + neckOffsetInVr(head);
        rel_pitch0_ = rel_pitch;
        lift_was_active_ = false;
      }
      was_held_ = hold;
      const bool lift_active = !hold && std::abs(manual_lift_vz) > 1e-9 && dt > 0.;
      if (lift_was_active_ && !lift_active) {
        rebaseTorsoHeight(head, last_[1]);
      }
      const Vec neck = neckOffsetInVr(head);
      const Vec neck_vel = params_.neck_offset_horizontal_frame
          ? Vec(0., 0., chestSafeYawRate(head.q, head.w)).cross(neck)
          : head.w.cross(neck);
      const Vec delta = align_ * (head.p + neck - pivot0_);
      const double c = std::cos(base_yaw), s = std::sin(base_yaw);
      const double delta_sagittal = c * delta.x() + s * delta.y();
      const auto bx = softTorsoDeadband(delta_sagittal, params_.torso_x_deadband_m);
      const auto bz = softTorsoDeadband(delta.z(), params_.torso_z_deadband_m);
      const auto bp = softTorsoDeadband(rel_pitch - rel_pitch0_, params_.pitch_deadband);
      const auto by = softTorsoDeadband(delta_yaw_, params_.torso_yaw_deadband);
      const Vec pivot_v = align_ * (head.v + neck_vel);
      const double pivot_v_sagittal = c * pivot_v.x() + s * pivot_v.y();
      const Vec omega_world = align_ * head.w;
      const double omega_pitch = (rz(-(torso_heading0_ + rel_yaw)) * omega_world).y();
      const Vec omega_h0 = rz(-torso_heading0_) * omega_world;
      const Vec c0 = R_rel.col(0);
      const Vec c0_dot = omega_h0.cross(c0);
      const double h_rel2 = std::max(c0.x() * c0.x() + c0.y() * c0.y(), 0.04);
      const double omega_yaw = (c0.x() * c0_dot.y() - c0.y() * c0_dot.x()) / h_rel2;
      Feature velocity;
      velocity << bx.second * pivot_v_sagittal,
                  bz.second * pivot_v.z(),
                  bp.second * omega_pitch,
                  by.second * omega_yaw;
      velocity = params_.gain.cwiseProduct(velocity);
      if (!hold) {
        last_[0] = torso0_[0] + params_.gain[0] * bx.first;
        last_[2] = torso0_[2] + params_.gain[2] * bp.first;
        if (lift_active) {
          last_[1] += manual_lift_vz * dt;
          velocity[1] = manual_lift_vz;
        } else {
          last_[1] = torso0_[1] + params_.gain[1] * bz.first;
        }
      } else {
        velocity.head<3>().setZero();
      }
      lift_was_active_ = lift_active;
      last_[3] = torso0_[3] + params_.gain[3] * by.first;
      return {last_, velocity};
    }

    const double heading = yaw(rotation);
    delta_yaw_ += std::remainder(heading-heading_, 2.*M_PI);
    heading_ = heading;
    if (was_held_ && !hold) {
      torso0_.head<3>() = last_.head<3>();
      rebasePosition(head, rotation, heading);
      lift_was_active_ = false;
    }
    was_held_ = hold;
    const bool lift_active = !hold && std::abs(manual_lift_vz) > 1e-9 && dt > 0.;
    if (lift_was_active_ && !lift_active) {
      // Stick returned to neutral: rebuild Z baseline at the achieved height so it never snaps back.
      rebaseTorsoHeight(head, last_[1]);
    }
    const Vec neck = neckOffsetInVr(head);
    const Vec neck_vel = params_.neck_offset_horizontal_frame ? Vec::Zero() : head.w.cross(neck);
    const Vec delta = align_ * (head.p + neck - pivot0_);
    const double c = std::cos(base_yaw), s = std::sin(base_yaw);
    const double delta_sagittal = c * delta.x() + s * delta.y();
    const double theta = pitch(rotation, heading);
    const auto bend = softPitch(theta-pitch0_, params_.pitch_deadband);
    const Vec pivot_v = align_ * (head.v + neck_vel);
    const double pivot_v_sagittal = c * pivot_v.x() + s * pivot_v.y();
    const Vec omega = rz(-heading) * (align_ * head.w);
    Feature velocity;
    velocity << pivot_v_sagittal, pivot_v.z(), bend.second * omega.y(),
                omega.z() + std::clamp(std::tan(theta), -4.0, 4.0) * omega.x();
    velocity = params_.gain.cwiseProduct(velocity);
    if (!hold) {
      last_[0] = torso0_[0] + params_.gain[0] * delta_sagittal;
      last_[2] = torso0_[2] + params_.gain[2] * bend.first;
      if (lift_active) {
        last_[1] += manual_lift_vz * dt;
        velocity[1] = manual_lift_vz;
      } else {
        last_[1] = torso0_[1] + params_.gain[1] * delta.z();
      }
    } else {
      velocity.head<3>().setZero();
    }
    lift_was_active_ = lift_active;
    last_[3] = torso0_[3] + params_.gain[3] * delta_yaw_;
    return {last_, velocity};
  }

 private:
  Vec neckOffsetInVr(const Sample& head) const {
    return params_.neck_offset_horizontal_frame
        ? (rz(chestSafeYaw(head.q)) * params_.hmd_to_neck)
        : (head.q * params_.hmd_to_neck);
  }
  void rebasePosition(const Sample& head, const Quat& rotation, double heading) {
    pivot0_ = head.p + neckOffsetInVr(head);
    pitch0_ = pitch(rotation, heading);
  }
  struct ArmAnchor {
    Vec wrist0 = Vec::Zero(), control0 = Vec::Zero(), lever = Vec::Zero();
    Quat grip0 = Quat::Identity(), tcp0 = Quat::Identity();
    double scale = 1.;
    Vec cur_control = Vec::Zero();
    Quat cur_q = Quat::Identity();
    Vec clutch_control_offset = Vec::Zero();
    Quat clutch_rot_offset = Quat::Identity();
    bool catching_up = false;
    bool catchup_just_started = false;
    bool ori_catching_up = false;
    bool ori_catchup_just_started = false;
    double ori_catchup_elapsed = 0.0;
    double entry_elapsed_s = 1.0;
    bool entry_just_anchored = false;
  };
  Parameters params_;
  std::array<ArmAnchor, 2> arms_;
  Quat align_ = Quat::Identity();
  Vec p_sh_hum0_ = Vec::Zero(), p_sh_rob0_ = Vec::Zero();
  double session_yaw_ = 0., live_chest_yaw_ = 0., shoulder_comp_yaw_ = 0., shoulder_comp_yaw_rate_ = 0., abs_scale_ = 1., human_shoulder_half_width_ = 0.20;
  Vec hum_head_to_sh_chest0_{-0.08, 0.0, -0.22};
  Vec hum_head_to_sh_local0_{-0.08, 0.0, -0.22};
  bool chest_live_sh_active_ = false;
  Eigen::Vector2d p_sh_hum_active_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d v_sh_hum_active_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d chest_sh_hum_offset_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d chest_sh_rob_bow_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d v_sh_rob_bow_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d chest_sh_rob_offset_xy_ = Eigen::Vector2d::Zero();
  double chest_rob_torso0_x_ = 0.0;
  double chest_rob_torso0_pitch_ = 0.0;
  bool auto_base_moved_since_sync_ = false;
  double calibrated_arm_scale_ = 1., calibrated_human_shoulder_half_width_ = 0.20;
  double shoulder_width_comp_m_ = 0.;
  bool has_tpose_calibration_ = false;
  bool radial_soft_cap_active_ = true;
  std::array<Vec, 2> live_sh_chest_{Vec::Zero(), Vec::Zero()};
  bool has_live_sh_chest_ = false;
  Vec pivot0_ = Vec::Zero();
  Feature torso0_ = Feature::Zero(), last_ = Feature::Zero();
  Quat torso_q0_ = Quat::Identity();
  bool hmd_intent_valid_ = false;
  Quat hmd_intent_q0_ = Quat::Identity();
  double hmd_intent_heading0_ = 0.;
  Vec hmd_intent_pivot0_ = Vec::Zero();
  double torso_heading0_ = 0., prev_rel_yaw_ = 0., rel_pitch0_ = 0.;
  double heading_ = 0., delta_yaw_ = 0., pitch0_ = 0.;
  bool was_held_ = false;
  bool lift_was_active_ = false;
};
}  // namespace rigid_teleop
