#pragma once

#include "link_clearance_model.h"
#include "model_pinocchio.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace velocity_ik {

enum class WaistMode : uint8_t {
  kFullFollow = 0,
  kYawOnly = 1,
  kLocked = 2,
};

inline Eigen::Vector3d bodyToWorldPlanarVelocity(double base_yaw,
                                                 const Eigen::Vector3d& v_body) {
  const double c = std::cos(base_yaw);
  const double s = std::sin(base_yaw);
  return Eigen::Vector3d(c * v_body.x() - s * v_body.y(),
                         s * v_body.x() + c * v_body.y(),
                         v_body.z());
}

enum class FixedBaseVerdict : uint8_t {
  kFeasible = 0,
  kHeightUnreachable = 1,
  kWorkspaceOutOfReach = 2,
  kClearanceBlocked = 3,
  kPathBlocked = 4,
  kComUnsupported = 5,
  kJointLimitBlocked = 6,
  kUncertainHold = 7,
};

enum class BasePlanAction : uint8_t {
  kKeepBaseFixed = 0,
  kRelocateBaseTo = 1,
  kUnreachableHold = 2,
};

inline const char* fixedBaseVerdictName(FixedBaseVerdict v) {
  switch (v) {
    case FixedBaseVerdict::kFeasible: return "FEASIBLE";
    case FixedBaseVerdict::kHeightUnreachable: return "HEIGHT_UNREACHABLE";
    case FixedBaseVerdict::kWorkspaceOutOfReach: return "WORKSPACE_OUT_OF_REACH";
    case FixedBaseVerdict::kClearanceBlocked: return "CLEARANCE_BLOCKED";
    case FixedBaseVerdict::kPathBlocked: return "PATH_BLOCKED";
    case FixedBaseVerdict::kComUnsupported: return "COM_UNSUPPORTED";
    case FixedBaseVerdict::kJointLimitBlocked: return "JOINT_LIMIT_BLOCKED";
    case FixedBaseVerdict::kUncertainHold: return "UNCERTAIN_HOLD";
  }
  return "UNKNOWN";
}

struct ArmTarget6D {
  bool controlled{false};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};
  bool elbow_valid{false};
  Eigen::Vector3d elbow_in_torso{Eigen::Vector3d::Zero()};
};

struct PlannerModelBinding {
  const ModelPinocchio* plant{nullptr};
  std::array<int, 3> base_q_idx{{0, 1, 2}};
  std::array<int, 3> base_v_idx{{0, 1, 2}};
  std::array<int, 4> lower_q_idx{{3, 4, 5, 6}};
  std::array<int, 4> lower_v_idx{{3, 4, 5, 6}};
  std::array<std::array<int, 7>, 2> arm_q_idx{{
      {{7, 8, 9, 10, 11, 12, 13}},
      {{14, 15, 16, 17, 18, 19, 20}}}};
  std::array<std::array<int, 7>, 2> arm_v_idx{{
      {{7, 8, 9, 10, 11, 12, 13}},
      {{14, 15, 16, 17, 18, 19, 20}}}};
  Eigen::VectorXd q_lower;
  Eigen::VectorXd q_upper;
  Eigen::VectorXd q_neutral;
  // [torso_x, torso_z, torso_pitch, torso_yaw] in base_link frame
  std::array<double, 4> torso_workspace_lower{{-0.18, 0.75, -0.5236, -1.5708}};
  std::array<double, 4> torso_workspace_upper{{0.40, 1.32, 0.8727, 1.5708}};
  std::string base_frame_name{"base_link"};
  std::string torso_frame_name{"waist_yaw_link"};
  std::array<std::string, 2> hand_frame_names{{"zarm_l7_end_effector", "zarm_r7_end_effector"}};
  std::array<std::string, 2> wrist_link_names{{"zarm_l7_link", "zarm_r7_link"}};
  std::array<std::string, 2> shoulder_frame_names{{"zarm_l1_link", "zarm_r1_link"}};
  std::array<std::string, 2> elbow_frame_names{{"zarm_l4_link", "zarm_r4_link"}};
  int robot_version{400062};
};

struct PlannerConfig {
  double pos_tol_m{0.025};
  double ori_tol_rad{0.22};
  double clearance_margin_trigger_m{0.015};
  double clearance_margin_release_m{0.018};
  double clearance_margin_goal_m{0.022};
  double path_clearance_margin_m{0.010};
  double com_min_margin_m{0.0};
  double equivalent_footprint_radius_m{0.37};
  double max_relocation_xy_m{1.20};
  double max_relocation_yaw_rad{0.80};
  double object_floor_clearance_radius_m{0.08};
  double low_object_height_threshold_m{0.45};
  double approach_pregrasp_lift_m{0.05};
  double prev_goal_hysteresis_cost{0.0004};
  int ik_max_iters{36};
  int path_samples{8};
  int max_fixed_seeds{8};
  int max_candidate_seeds{4};
  double max_search_budget_ms{25.0};

  // Receding-horizon base velocity law (body frame)
  Eigen::Vector3d base_speed_cap{0.35, 0.25, 0.55};
  Eigen::Vector3d base_brake_accel{0.75, 0.60, 1.10};
  double velocity_kp_xy{2.8};
  double velocity_kp_yaw{2.8};
  double stop_tol_xy_m{0.012};
  double stop_tol_yaw_rad{0.025};
  double lateral_relocation_cost_scale{2.5};
  double min_effective_vel_xy{0.035};
  double min_effective_vel_yaw{0.050};
  double low_pick_clamp_min_z_m{0.260};
  double low_pick_clearance_trigger_m{0.030};
  double low_pick_clearance_release_m{0.034};
  double low_pick_clearance_goal_m{0.042};
  double comfort_reach_margin_m{0.055};
  bool enable_best_effort_fallback{true};
};

struct PlannerQuery {
  uint64_t session_id{0};
  uint64_t generation{0};
  uint64_t base_coordinate_epoch{0};
  uint64_t query_seq{0};
  Eigen::VectorXd q_curr;
  std::array<ArmTarget6D, 2> arms{};
  bool torso_intent_valid{false};
  Eigen::Vector3d torso_intent_zpy{Eigen::Vector3d::Zero()};
  bool torso_intent_yaw_world{false};
  WaistMode waist_mode{WaistMode::kFullFollow};
  bool base_session_bounds_valid{false};
  std::array<double, 3> base_lower{{-2.0, -2.0, -3.14159}};
  std::array<double, 3> base_upper{{2.0, 2.0, 3.14159}};
  bool currently_relocating{false};
  bool has_prev_goal_base{false};
  Eigen::Vector3d prev_goal_base{Eigen::Vector3d::Zero()};
  bool live_limit_saturated{false};
  bool constrain_waist_to_intent{false};
  bool waist_intent_x_valid{false};
  double waist_intent_x_ref_m{0.0};
  double waist_intent_x_tol_m{0.035};
  double waist_intent_z_tol_m{0.045};
  double waist_intent_pitch_tol_rad{0.12};
  bool clamp_low_pick_height{false};
  bool low_pick_active{false};
  double rt_min_clearance_m{std::numeric_limits<double>::infinity()};
  double hmd_step_offset_xy_m{0.0};
  bool has_hmd_yaw_world{false};
  double hmd_yaw_world{0.0};
  // Internal flag for decoupled-waist kLocked probe: freeze sagittal [knee, leg, waist_pitch]
  // at q_curr while setting waist_yaw(base_yaw) = clamp(torso_intent_yaw_world - base_yaw)
  // to match real 500 Hz world-frame torso yaw control (eliminates yaw wind-up spiral!).
  bool waist_yaw_tracks_world_intent{false};
};

struct PlannerResult {
  bool valid{false};
  uint64_t session_id{0};
  uint64_t generation{0};
  uint64_t base_coordinate_epoch{0};
  uint64_t query_seq{0};
  FixedBaseVerdict fixed_verdict{FixedBaseVerdict::kUncertainHold};
  BasePlanAction action{BasePlanAction::kKeepBaseFixed};
  Eigen::Vector3d current_base{Eigen::Vector3d::Zero()};
  Eigen::Vector3d target_base{Eigen::Vector3d::Zero()};
  Eigen::VectorXd q_guide;
  double fixed_min_clearance_m{0.0};
  double fixed_pos_error_m{0.0};
  double fixed_ori_error_rad{0.0};
  double plan_min_clearance_m{0.0};
  double plan_com_margin_m{0.0};
  double relocation_cost{0.0};
  double solve_time_ms{0.0};
  int candidates_evaluated{0};
};

namespace planner_detail {

inline double wrapAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

inline Eigen::Vector3d rotationLogSO3(const Eigen::Matrix3d& R) {
  const double cos_theta = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  const Eigen::Vector3d skew_v(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  if (theta < 1.0e-5) {
    return 0.5 * skew_v;
  }
  if (M_PI - theta < 1.0e-4) {
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
  }
  return (0.5 * theta / std::sin(theta)) * skew_v;
}

inline double pointToAabbDistSq(const Eigen::Vector3d& p,
                                const Eigen::Vector3d& bmin,
                                const Eigen::Vector3d& bmax) {
  const Eigen::Vector3d cl = p.cwiseMax(bmin).cwiseMin(bmax);
  return (p - cl).squaredNorm();
}

inline double pointToSegmentDistSq2D(const Eigen::Vector2d& p,
                                     const Eigen::Vector2d& a,
                                     const Eigen::Vector2d& b) {
  const Eigen::Vector2d ab = b - a;
  const double ab2 = ab.squaredNorm();
  if (ab2 <= 1.0e-12) return (p - a).squaredNorm();
  const double t = std::clamp((p - a).dot(ab) / ab2, 0.0, 1.0);
  return (p - (a + t * ab)).squaredNorm();
}

}  // namespace planner_detail

// Receding-horizon braking velocity law from measured planar base pose to a
// verified candidate base pose (x*, y*, yaw*). Output is in world frame [vx, vy, wz].
inline Eigen::Vector3d computeRelocationBaseVelocityWorld(
    const Eigen::Vector3d& current_base,
    const Eigen::Vector3d& target_base,
    const PlannerConfig& cfg) {
  const double yaw = current_base.z();
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double dx_w = target_base.x() - current_base.x();
  const double dy_w = target_base.y() - current_base.y();
  const double dx_b = c * dx_w + s * dy_w;
  const double dy_b = -s * dx_w + c * dy_w;
  const double dyaw = planner_detail::wrapAngle(target_base.z() - yaw);

  const double d_xy = std::hypot(dx_b, dy_b);
  Eigen::Vector3d v_body = Eigen::Vector3d::Zero();
  if (d_xy > cfg.stop_tol_xy_m) {
    const double dir_x = dx_b / d_xy;
    const double dir_y = dy_b / d_xy;
    const double dir_vmax = 1.0 / std::hypot(
        dir_x / std::max(cfg.base_speed_cap.x(), 1.0e-3),
        dir_y / std::max(cfg.base_speed_cap.y(), 1.0e-3));
    const double dir_amax = 1.0 / std::hypot(
        dir_x / std::max(cfg.base_brake_accel.x(), 1.0e-3),
        dir_y / std::max(cfg.base_brake_accel.y(), 1.0e-3));
    const double v_brake = std::sqrt(
        2.0 * dir_amax * std::max(0.0, d_xy - 0.5 * cfg.stop_tol_xy_m));
    const double v_prop = std::max(cfg.velocity_kp_xy * d_xy,
                                   std::max(0.0, cfg.min_effective_vel_xy));
    const double v_mag = std::min({dir_vmax, v_prop, v_brake});
    v_body.x() = dir_x * v_mag;
    v_body.y() = dir_y * v_mag;
  }
  if (std::abs(dyaw) > cfg.stop_tol_yaw_rad) {
    const double v_brake = std::sqrt(
        2.0 * std::max(cfg.base_brake_accel.z(), 1.0e-3) *
        std::max(0.0, std::abs(dyaw) - 0.5 * cfg.stop_tol_yaw_rad));
    const double w_prop = std::max(cfg.velocity_kp_yaw * std::abs(dyaw),
                                   std::max(0.0, cfg.min_effective_vel_yaw));
    const double w_mag = std::min({cfg.base_speed_cap.z(), w_prop, v_brake});
    v_body.z() = std::copysign(w_mag, dyaw);
  }
  return bodyToWorldPlanarVelocity(yaw, v_body);
}

class BaseReachabilityPlanner {
 public:
  struct LowerBodyCell {
    Eigen::Vector3d mid_sh_min{Eigen::Vector3d::Zero()};
    Eigen::Vector3d mid_sh_max{Eigen::Vector3d::Zero()};
    std::array<Eigen::Vector3d, 2> sh_min{};
    std::array<Eigen::Vector3d, 2> sh_max{};
    Eigen::Vector3d torso_xzp_min{Eigen::Vector3d::Zero()};
    Eigen::Vector3d torso_xzp_max{Eigen::Vector3d::Zero()};
  };

  struct LowerBodySeed {
    Eigen::Vector4d q_lower{Eigen::Vector4d::Zero()};
    Eigen::Vector3d torso_xzp{Eigen::Vector3d::Zero()};
    double torso_z{0.97};
  };

  struct EnvelopeSummary {
    double dual_avg_z_min{0.0};
    double dual_avg_z_max{2.5};
    std::array<double, 2> single_z_min{{0.0, 0.0}};
    std::array<double, 2> single_z_max{{2.5, 2.5}};
    std::array<double, 2> max_arm_reach{{0.72, 0.72}};
    int legal_cell_count{0};
    int seed_count{0};
  };

  BaseReachabilityPlanner() = default;

  bool initialize(const PlannerModelBinding& binding,
                  const ClearanceModelConfig& clearance_cfg,
                  const PlannerConfig& cfg = PlannerConfig()) {
    if (!binding.plant) return false;
    binding_ = binding;
    cfg_ = cfg;
    clearance_.setConfig(clearance_cfg);
    clearance_.bind(*binding_.plant, binding_.hand_frame_names);
    ctx_ = binding_.plant->CreateDefaultContext();

    base_frame_ = &binding_.plant->GetFrameByName(binding_.base_frame_name);
    torso_frame_ = &binding_.plant->GetFrameByName(binding_.torso_frame_name);
    for (int arm = 0; arm < 2; ++arm) {
      hand_frames_[arm] = &binding_.plant->GetFrameByName(binding_.hand_frame_names[arm]);
      wrist_frames_[arm] = &binding_.plant->GetFrameByName(binding_.wrist_link_names[arm]);
      shoulder_frames_[arm] = &binding_.plant->GetFrameByName(binding_.shoulder_frame_names[arm]);
      elbow_frames_[arm] = &binding_.plant->GetFrameByName(binding_.elbow_frame_names[arm]);
    }

    // 1. Compute exact rigid transforms T_tcp_to_wrist and shoulder local positions in torso
    Eigen::VectorXd q0 = binding_.q_neutral;
    if (q0.size() != binding_.plant->num_positions()) {
      q0 = Eigen::VectorXd::Zero(binding_.plant->num_positions());
    }
    for (int i = 0; i < 3; ++i) q0(binding_.base_q_idx[i]) = 0.0;
    binding_.plant->SetPositions(ctx_.get(), q0);
    for (int arm = 0; arm < 2; ++arm) {
      const Pose Tw = wrist_frames_[arm]->CalcPoseInWorld(*ctx_);
      const Pose Tt = hand_frames_[arm]->CalcPoseInWorld(*ctx_);
      const Eigen::Matrix3d RtT = Tt.R.matrix().transpose();
      tcp_to_wrist_p_[arm] = RtT * (Tw.p - Tt.p);
      tcp_to_wrist_R_[arm] = RtT * Tw.R.matrix();
      shoulder_in_torso_[arm] = shoulder_frames_[arm]->CalcPose(*ctx_, *torso_frame_).p;
    }

    // 2. Calibrate exact maximum shoulder-to-TCP reach for each arm
    for (int arm = 0; arm < 2; ++arm) {
      double best = 0.0;
      Eigen::VectorXd q = q0;
      for (int trial = 0; trial < 9; ++trial) {
        for (int j = 0; j < 7; ++j) {
          const int qi = binding_.arm_q_idx[arm][j];
          if (trial == 0) {
            q(qi) = std::clamp(0.0, binding_.q_lower(qi), binding_.q_upper(qi));
          } else {
            const double frac = static_cast<double>((trial * 37 + j * 13) % 11) / 10.0;
            q(qi) = binding_.q_lower(qi) + frac * (binding_.q_upper(qi) - binding_.q_lower(qi));
          }
        }
        for (int pass = 0; pass < 3; ++pass) {
          for (int j = 3; j < 7; ++j) {
            const int qi = binding_.arm_q_idx[arm][j];
            const double lo = binding_.q_lower(qi);
            const double hi = binding_.q_upper(qi);
            double best_qj = q(qi);
            double best_r = -1.0;
            for (int s = 0; s <= 12; ++s) {
              q(qi) = lo + (hi - lo) * static_cast<double>(s) / 12.0;
              binding_.plant->SetPositions(ctx_.get(), q);
              const double r = (hand_frames_[arm]->CalcPoseInWorld(*ctx_).p -
                                shoulder_frames_[arm]->CalcPoseInWorld(*ctx_).p).norm();
              if (r > best_r) {
                best_r = r;
                best_qj = q(qi);
              }
            }
            q(qi) = best_qj;
            best = std::max(best, best_r);
          }
        }
      }
      max_arm_reach_[arm] = best + 0.005;
    }

    // 3. Build offline/startup LowerBodyWorkspaceTable over legal (knee, leg, waist_pitch) cells
    buildLowerBodyTable(q0);

    // 4. Pre-compute cost-sorted planar base offset table for Condition 2 search
    buildCoarseBaseCandidates();

    initialized_ = true;
    return true;
  }

  bool initialized() const { return initialized_; }
  const EnvelopeSummary& envelope() const { return envelope_; }
  const PlannerConfig& config() const { return cfg_; }
  const LinkClearanceModel& clearanceModel() const { return clearance_; }

  void resetWarmStart() {
    has_prev_feasible_q_ = false;
  }

  // Main two-condition planning entry point. Thread-safe when called from one worker thread.
  PlannerResult plan(const PlannerQuery& raw_query) {
    PlannerQuery query = raw_query;
    if (query.clamp_low_pick_height && query.waist_mode == WaistMode::kFullFollow) {
      for (int arm = 0; arm < 2; ++arm) {
        if (!query.arms[arm].controlled) continue;
        const double z_floor = std::max(
            {envelope_.single_z_min[arm] + 0.045,
             envelope_.dual_avg_z_min + 0.045,
             cfg_.low_pick_clamp_min_z_m});
        if (query.arms[arm].position.z() < z_floor) {
          query.arms[arm].position.z() = z_floor;
        }
      }
    }
    // When 500 Hz waist-from-hands decoupling is active (and not in low-pick waist assist),
    // activate exact kLocked decoupled-waist planning as soon as hands exceed current
    // upright shoulder reach, OR operator steps >= 10 cm from current base, OR live arm
    // saturation fires. Keeps stationary in-place transitions (e.g. [S2]) at strict 0.0
    // base drift while completely eliminating the +40 cm fantasy waist lunge during steps!
    if (query.waist_mode == WaistMode::kFullFollow && query.constrain_waist_to_intent &&
        initialized_ && query.q_curr.size() == binding_.plant->num_positions() &&
        query.q_curr.allFinite()) {
      const Eigen::Vector3d curr_b = extractBase(query.q_curr);
      PlannerQuery q_probe = query;
      q_probe.waist_mode = WaistMode::kLocked;
      q_probe.constrain_waist_to_intent = false;
      q_probe.waist_yaw_tracks_world_intent =
          query.torso_intent_valid && query.torso_intent_yaw_world;
      // Only use locked-waist decoupling when target Z is comfortably reachable at current
      // upright waist height (vertical descent requires bending waist, never driving wheels!).
      if (passesGlobalHeightEnvelope(q_probe)) {
        Eigen::VectorXd q_tmp = query.q_curr;
        setBase(&q_tmp, Eigen::Vector3d::Zero());
        double wy_curr = 0.0, wy_excess_curr = 0.0;
        const bool wy_tracked = computeTrackedWaistYaw(q_probe, curr_b.z(), &wy_curr, &wy_excess_curr);
        if (wy_tracked) {
          q_tmp(binding_.lower_q_idx[3]) = wy_curr;
        }
        binding_.plant->SetPositions(ctx_.get(), q_tmp);
        std::array<Eigen::Vector3d, 2> p_b;
        std::array<Eigen::Matrix3d, 2> R_b;
        targetInBase(q_probe, curr_b, &p_b, &R_b);
        bool outside_locked_xy = false;
        for (int arm = 0; arm < 2; ++arm) {
          if (!q_probe.arms[arm].controlled) continue;
          const Eigen::Vector3d sh = shoulder_frames_[arm]->CalcPose(*ctx_, *base_frame_).p;
          const double d_xy = (p_b[arm].head<2>() - sh.head<2>()).norm();
          if (d_xy > max_arm_reach_[arm] + cfg_.pos_tol_m) {
            outside_locked_xy = true;
          }
        }
        const bool waist_yaw_limit_hit = wy_tracked && (wy_excess_curr > 0.04);
        if (query.live_limit_saturated || query.currently_relocating ||
            query.hmd_step_offset_xy_m >= 0.20 || outside_locked_xy || waist_yaw_limit_hit) {
          PlannerResult r_dec = planImpl(q_probe);
          if (r_dec.action == BasePlanAction::kKeepBaseFixed ||
              r_dec.action == BasePlanAction::kRelocateBaseTo) {
            return r_dec;
          }
        }
      }
    }
    return planImpl(query);
  }

  PlannerResult planImpl(const PlannerQuery& query) {
    const auto t0 = std::chrono::steady_clock::now();
    PlannerResult res;
    res.session_id = query.session_id;
    res.generation = query.generation;
    res.base_coordinate_epoch = query.base_coordinate_epoch;
    res.query_seq = query.query_seq;
    if (!initialized_ || query.q_curr.size() != binding_.plant->num_positions() ||
        !query.q_curr.allFinite()) {
      res.fixed_verdict = FixedBaseVerdict::kUncertainHold;
      res.action = BasePlanAction::kUnreachableHold;
      return res;
    }

    const Eigen::Vector3d curr_base = extractBase(query.q_curr);
    res.current_base = curr_base;
    res.target_base = curr_base;
    res.valid = true;

    const bool left_ctrl = query.arms[0].controlled;
    const bool right_ctrl = query.arms[1].controlled;
    if (!left_ctrl && !right_ctrl) {
      res.fixed_verdict = FixedBaseVerdict::kFeasible;
      res.action = BasePlanAction::kKeepBaseFixed;
      res.q_guide = query.q_curr;
      res.solve_time_ms = elapsedMs(t0);
      return res;
    }

    // ------------------------------------------------------------------
    // CONDITION 1: Check if current fixed base pose can complete the task
    // ------------------------------------------------------------------
    double min_ctrl_z = std::numeric_limits<double>::infinity();
    Eigen::Vector2d avg_hand_xy = Eigen::Vector2d::Zero();
    int n_ctrl_arms = 0;
    for (int arm = 0; arm < 2; ++arm) {
      if (query.arms[arm].controlled) {
        min_ctrl_z = std::min(min_ctrl_z, query.arms[arm].position.z());
        avg_hand_xy += query.arms[arm].position.head<2>();
        ++n_ctrl_arms;
      }
    }
    if (n_ctrl_arms > 0) avg_hand_xy /= static_cast<double>(n_ctrl_arms);

    const bool is_low_pick = query.low_pick_active ||
        (min_ctrl_z < cfg_.low_object_height_threshold_m &&
         query.waist_mode == WaistMode::kFullFollow);
    const double req_clearance = is_low_pick
        ? (query.currently_relocating ? cfg_.low_pick_clearance_release_m
                                      : cfg_.low_pick_clearance_trigger_m)
        : (query.currently_relocating ? cfg_.clearance_margin_release_m
                                      : cfg_.clearance_margin_trigger_m);
    const double goal_clearance = is_low_pick
        ? cfg_.low_pick_clearance_goal_m
        : cfg_.clearance_margin_goal_m;
    const double fixed_reach_shrink =
        (!is_low_pick && query.hmd_step_offset_xy_m >= 0.20)
            ? std::clamp(cfg_.comfort_reach_margin_m, 0.0, 0.10)
            : 0.0;

    // 1a. Exact height envelope check (invariant to planar base pose!)
    if (!passesGlobalHeightEnvelope(query)) {
      res.fixed_verdict = FixedBaseVerdict::kHeightUnreachable;
      res.action = BasePlanAction::kUnreachableHold;
      res.solve_time_ms = elapsedMs(t0);
      return res;
    }

    // 1b. Full fixed-base feasibility check at curr_base
    FixedEval fixed = evaluateAtBasePose(
        query, curr_base, req_clearance, /*is_fixed_base_check=*/true,
        cfg_.max_fixed_seeds, fixed_reach_shrink);
    // If live real-time arms are already pinned near the chassis during a low bend,
    // trigger clearance escape unless fixed stance already offers full goal clearance.
    if (fixed.verdict == FixedBaseVerdict::kFeasible && is_low_pick &&
        query.rt_min_clearance_m < 0.024 && fixed.min_clearance < goal_clearance) {
      fixed.verdict = FixedBaseVerdict::kClearanceBlocked;
      fixed.min_clearance = std::min(fixed.min_clearance, query.rt_min_clearance_m);
    }

    res.fixed_verdict = fixed.verdict;
    res.fixed_min_clearance_m = fixed.min_clearance;
    res.fixed_pos_error_m = fixed.pos_error;
    res.fixed_ori_error_rad = fixed.ori_error;
    res.plan_min_clearance_m = fixed.min_clearance;
    res.plan_com_margin_m = fixed.com_margin;

    if (fixed.verdict == FixedBaseVerdict::kFeasible) {
      res.action = BasePlanAction::kKeepBaseFixed;
      res.target_base = curr_base;
      res.q_guide = fixed.q_sol;
      prev_feasible_q_ = fixed.q_sol;
      has_prev_feasible_q_ = true;
      res.solve_time_ms = elapsedMs(t0);
      return res;
    }

    // Conservative rule: if fixed-base verdict is uncertain or globally height-unreachable,
    // NEVER move the base.
    if (fixed.verdict == FixedBaseVerdict::kUncertainHold ||
        fixed.verdict == FixedBaseVerdict::kHeightUnreachable) {
      res.action = BasePlanAction::kUnreachableHold;
      res.target_base = curr_base;
      res.solve_time_ms = elapsedMs(t0);
      return res;
    }

    // ------------------------------------------------------------------
    // CONDITION 2: Search for verified nearest feasible planar base pose
    // ------------------------------------------------------------------
    const double cy = std::cos(curr_base.z());
    const double sy = std::sin(curr_base.z());
    const double r_eq2 = cfg_.equivalent_footprint_radius_m * cfg_.equivalent_footprint_radius_m;
    const double lat_w = std::max(1.0, cfg_.lateral_relocation_cost_scale);

    // Preferred world base heading: aligns chassis with world torso yaw when waist follows
    // (naturally unwinding waist_yaw -> 0), or with operator HMD yaw when waist is locked.
    bool has_pref_yaw = false;
    double pref_yaw = curr_base.z();
    if (query.torso_intent_valid && query.torso_intent_yaw_world &&
        (query.waist_mode != WaistMode::kLocked || query.waist_yaw_tracks_world_intent)) {
      if (std::isfinite(query.torso_intent_zpy.z())) {
        has_pref_yaw = true;
        pref_yaw = query.torso_intent_zpy.z();
      }
    } else if (query.has_hmd_yaw_world && std::isfinite(query.hmd_yaw_world)) {
      has_pref_yaw = true;
      pref_yaw = planner_detail::wrapAngle(
          query.hmd_yaw_world - query.q_curr(binding_.lower_q_idx[3]));
    }
    constexpr double kYawAlignDeadbandRad = 0.14;
    constexpr double kYawAlignWeightScale = 1.6;

    const auto baseCost = [&](const Eigen::Vector3d& cand) -> double {
      const double dx_w = cand.x() - curr_base.x();
      const double dy_w = cand.y() - curr_base.y();
      const double dx_b = cy * dx_w + sy * dy_w;
      const double dy_b = -sy * dx_w + cy * dy_w;
      const double dyaw = planner_detail::wrapAngle(cand.z() - curr_base.z());
      double cost = dx_b * dx_b + lat_w * dy_b * dy_b + r_eq2 * dyaw * dyaw;
      if (has_pref_yaw) {
        const double cand_misalign = std::abs(planner_detail::wrapAngle(cand.z() - pref_yaw));
        const double excess = std::max(0.0, cand_misalign - kYawAlignDeadbandRad);
        cost += kYawAlignWeightScale * r_eq2 * excess * excess;
      }
      return cost;
    };

    const auto clampToSessionBounds = [&](const Eigen::Vector3d& p) -> Eigen::Vector3d {
      if (!query.base_session_bounds_valid) return p;
      Eigen::Vector3d out = p;
      out.x() = std::clamp(out.x(), query.base_lower[0] + 0.015, query.base_upper[0] - 0.015);
      out.y() = std::clamp(out.y(), query.base_lower[1] + 0.015, query.base_upper[1] - 0.015);
      out.z() = std::clamp(out.z(), query.base_lower[2] + 0.025, query.base_upper[2] - 0.025);
      return out;
    };

    bool found = false;
    double best_cost = std::numeric_limits<double>::infinity();
    Eigen::Vector3d best_base = curr_base;
    FixedEval best_eval;
    int evaluated = 0;

    // Best-effort safe fallback tracker (zero extra IK cost during normal search!)
    const bool need_clearance_escape =
        (fixed.verdict == FixedBaseVerdict::kClearanceBlocked) ||
        (std::isfinite(fixed.min_clearance) && fixed.min_clearance < req_clearance) ||
        (is_low_pick && query.rt_min_clearance_m < 0.025);
    const double base_ref_clr = std::min(
        std::isfinite(fixed.min_clearance) ? fixed.min_clearance : -0.10,
        std::isfinite(query.rt_min_clearance_m) ? query.rt_min_clearance_m : 1.0);
    bool has_fallback = false;
    double best_fallback_score = std::numeric_limits<double>::infinity();
    Eigen::Vector3d fallback_base = curr_base;
    FixedEval fallback_eval;

    const auto considerFallback = [&](const Eigen::Vector3d& cand, const FixedEval& ev, bool is_prev) {
      if (!cfg_.enable_best_effort_fallback || ev.q_sol.size() != query.q_curr.size()) return;
      if (!std::isfinite(ev.min_clearance) || !std::isfinite(ev.com_margin) || !std::isfinite(ev.pos_error)) return;
      if (ev.min_clearance < goal_clearance - 1.0e-3) return;
      if (ev.com_margin < cfg_.com_min_margin_m - 1.0e-3) return;
      if (ev.workspace_violation > 0.020) return;

      const double base_pe = std::isfinite(fixed.pos_error) ? fixed.pos_error : 0.50;
      const bool clr_escape_ok = need_clearance_escape &&
          (ev.min_clearance >= std::max(goal_clearance, base_ref_clr + 0.022)) &&
          (ev.pos_error <= std::max(base_pe + 0.030, 0.16));
      const bool reach_progress_ok =
          (ev.pos_error <= std::min(base_pe - 0.030, 0.25));
      if (!clr_escape_ok && !reach_progress_ok) return;

      const double c_base = baseCost(cand);
      const double oe = std::isfinite(ev.ori_error) ? std::min(ev.ori_error, 1.5) : 0.5;
      double score = ev.pos_error * ev.pos_error + 0.015 * oe * oe + 0.04 * c_base;
      if (is_prev) score -= 0.0012;
      if (score < best_fallback_score) {
        best_fallback_score = score;
        fallback_base = cand;
        fallback_eval = ev;
        has_fallback = true;
      }
    };

    const auto tryCandidate = [&](const Eigen::Vector3d& cand, bool check_cost_prune,
                                  bool is_prev, bool allow_skip_quick) -> bool {
      const double c_cand = baseCost(cand);
      if (c_cand <= 1.0e-5) return false;
      if (check_cost_prune && c_cand >= best_cost) return false;
      if (!withinSessionBounds(query, cand)) return false;
      if (!sweptFootprintClear(query, curr_base, cand)) return false;
      if (!allow_skip_quick && !quickCandidateFilter(query, cand, goal_clearance)) return false;
      ++evaluated;
      FixedEval ev = evaluateAtBasePose(
          query, cand, goal_clearance,
          /*is_fixed_base_check=*/false, cfg_.max_candidate_seeds,
          0.0, /*skip_workspace_filter=*/allow_skip_quick);
      if (ev.verdict == FixedBaseVerdict::kFeasible) {
        if (!found || c_cand < best_cost) {
          found = true;
          best_cost = c_cand;
          best_base = cand;
          best_eval = ev;
        }
        return true;
      }
      if (!found) {
        considerFallback(cand, ev, is_prev);
      }
      return false;
    };

    // 2a. Check previous relocation goal first for continuity & upper-bound pruning
    if (query.has_prev_goal_base && query.prev_goal_base.allFinite()) {
      tryCandidate(query.prev_goal_base, /*check_cost_prune=*/false, /*is_prev=*/true,
                   /*allow_skip_quick=*/false);
    }

    // 2a-bis. Analytical Ideal-Stance Seeding (~0.5-2 ms hit even for large or lateral-offset moves!)
    // Directly tests geometrically aligned standoffs behind controlled hand midpoint, including
    // heading-aligned unwind yaw when waist/HMD is turned > deadband from current chassis yaw.
    if (n_ctrl_arms > 0 && elapsedMs(t0) < cfg_.max_search_budget_ms) {
      double ideal_yaw = curr_base.z();
      if (has_pref_yaw) {
        const double err_yaw = planner_detail::wrapAngle(pref_yaw - curr_base.z());
        if (std::abs(err_yaw) > kYawAlignDeadbandRad + 0.04) {
          const double step = std::min(
              cfg_.max_relocation_yaw_rad,
              (kYawAlignWeightScale / (1.0 + kYawAlignWeightScale)) *
                  (std::abs(err_yaw) - kYawAlignDeadbandRad));
          ideal_yaw = curr_base.z() + std::copysign(step, err_yaw);
        }
      }
      std::vector<double> seed_yaws;
      if (std::abs(planner_detail::wrapAngle(ideal_yaw - curr_base.z())) > 0.04) {
        seed_yaws.push_back(ideal_yaw);
        // Also test pure in-place heading unwind first (resolves waist-yaw limit saturation with 0 XY motion)
        const Eigen::Vector3d pure_rot = clampToSessionBounds(
            Eigen::Vector3d(curr_base.x(), curr_base.y(), ideal_yaw));
        tryCandidate(pure_rot, /*check_cost_prune=*/true, /*is_prev=*/false,
                     /*allow_skip_quick=*/false);
      }
      seed_yaws.push_back(curr_base.z());

      const Eigen::Vector2d rel_w = avg_hand_xy - curr_base.head<2>();
      const std::array<double, 5> low_stands{{0.64, 0.72, 0.58, 0.78, 0.84}};
      const std::array<double, 4> hi_stands{{0.50, 0.58, 0.42, 0.66}};
      const std::array<double, 3> low_y_blends{{0.0, 0.5, 1.0}};
      const std::array<double, 3> hi_y_blends{{0.0, 0.6, 1.0}};
      const double* stands = is_low_pick ? low_stands.data() : hi_stands.data();
      const int n_stands = is_low_pick ? 5 : 4;
      const auto& y_blends = is_low_pick ? low_y_blends : hi_y_blends;

      for (double syaw : seed_yaws) {
        const double cs = std::cos(syaw);
        const double ss = std::sin(syaw);
        const double hand_x_s = cs * rel_w.x() + ss * rel_w.y();
        const double hand_y_s = -ss * rel_w.x() + cs * rel_w.y();
        for (double yb : y_blends) {
          if (yb > 0.0 && std::abs(hand_y_s) < 0.03) continue;
          for (int si = 0; si < n_stands; ++si) {
            if (elapsedMs(t0) > cfg_.max_search_budget_ms) break;
            const double dx_s = hand_x_s - stands[si];
            const double dy_s = yb * hand_y_s;
            if (std::hypot(dx_s, dy_s) > cfg_.max_relocation_xy_m + 0.15) continue;
            const Eigen::Vector3d raw_cand(
                curr_base.x() + cs * dx_s - ss * dy_s,
                curr_base.y() + ss * dx_s + cs * dy_s,
                syaw);
            const Eigen::Vector3d cand = clampToSessionBounds(raw_cand);
            if (tryCandidate(cand, /*check_cost_prune=*/true, /*is_prev=*/false,
                             /*allow_skip_quick=*/false)) {
              break;
            }
          }
        }
      }
      // Also test direct boundary-clamped stance when hands exceed local session bounds
      if (!found && query.base_session_bounds_valid && elapsedMs(t0) < cfg_.max_search_budget_ms) {
        const double st = is_low_pick ? 0.66 : 0.52;
        const double cs = std::cos(ideal_yaw);
        const double ss = std::sin(ideal_yaw);
        const Eigen::Vector3d ideal(
            avg_hand_xy.x() - cs * st,
            avg_hand_xy.y() - ss * st,
            ideal_yaw);
        const Eigen::Vector3d bnd = clampToSessionBounds(ideal);
        if ((bnd.head<2>() - curr_base.head<2>()).norm() > 0.03 ||
            std::abs(planner_detail::wrapAngle(bnd.z() - curr_base.z())) > 0.04) {
          tryCandidate(bnd, /*check_cost_prune=*/false, /*is_prev=*/false,
                       /*allow_skip_quick=*/true);
        }
      }
    }

    // 2b-0. Fast Phase-0 incumbent search along primary rays (+/-x, +/-y, target direction)
    if (elapsedMs(t0) < cfg_.max_search_budget_ms) {
      Eigen::Vector2d target_dir_b(1.0, 0.0);
      if (n_ctrl_arms > 0) {
        const Eigen::Vector2d rel_w = avg_hand_xy - curr_base.head<2>();
        const Eigen::Vector2d rel_b(cy * rel_w.x() + sy * rel_w.y(),
                                    -sy * rel_w.x() + cy * rel_w.y());
        if (rel_b.norm() > 1.0e-3) target_dir_b = rel_b.normalized();
      }
      const std::array<Eigen::Vector2d, 6> rays{{
          Eigen::Vector2d(-1.0, 0.0), Eigen::Vector2d(1.0, 0.0),
          target_dir_b, -target_dir_b,
          Eigen::Vector2d(0.0, 1.0), Eigen::Vector2d(0.0, -1.0)}};
      for (const auto& dir : rays) {
        if (elapsedMs(t0) > cfg_.max_search_budget_ms) break;
        for (double dist = 0.06; dist <= cfg_.max_relocation_xy_m + 1.0e-6; dist += 0.08) {
          if (elapsedMs(t0) > cfg_.max_search_budget_ms) break;
          const double dx_b = dir.x() * dist;
          const double dy_b = dir.y() * dist;
          const double cost = dx_b * dx_b + lat_w * dy_b * dy_b;
          if (cost >= best_cost) break;
          const Eigen::Vector3d cand(
              curr_base.x() + cy * dx_b - sy * dy_b,
              curr_base.y() + sy * dx_b + cy * dy_b,
              curr_base.z());
          if (!withinSessionBounds(query, cand)) break;
          if (tryCandidate(cand, /*check_cost_prune=*/true, /*is_prev=*/false,
                           /*allow_skip_quick=*/false)) {
            break;
          }
        }
      }
    }

    // 2b. Priority-ordered 3D (dx, dy, dyaw) branch-and-bound search pruned by best_cost
    for (const auto& off : coarse_offsets_) {
      if (off.cost >= best_cost - (query.has_prev_goal_base ? cfg_.prev_goal_hysteresis_cost : 0.0)) {
        break;
      }
      if (elapsedMs(t0) > cfg_.max_search_budget_ms) {
        break;
      }
      const Eigen::Vector3d cand(
          curr_base.x() + cy * off.dx_b - sy * off.dy_b,
          curr_base.y() + sy * off.dx_b + cy * off.dy_b,
          curr_base.z() + off.dyaw);
      const bool hit = tryCandidate(cand, /*check_cost_prune=*/true, /*is_prev=*/false,
                                    /*allow_skip_quick=*/false);
      if (hit && !has_pref_yaw) {
        break;
      }
    }

    // 2c. Stage B: Radial bisection + local fine refinement around best_base
    if (found && elapsedMs(t0) < cfg_.max_search_budget_ms) {
      double lo_alpha = 0.0;
      double hi_alpha = 1.0;
      const Eigen::Vector3d delta(
          best_base.x() - curr_base.x(),
          best_base.y() - curr_base.y(),
          planner_detail::wrapAngle(best_base.z() - curr_base.z()));
      for (int iter = 0; iter < 4 && elapsedMs(t0) < cfg_.max_search_budget_ms; ++iter) {
        const double mid = 0.5 * (lo_alpha + hi_alpha);
        if (mid < 0.05) break;
        const Eigen::Vector3d cand(
            curr_base.x() + mid * delta.x(),
            curr_base.y() + mid * delta.y(),
            curr_base.z() + mid * delta.z());
        if (!withinSessionBounds(query, cand) ||
            !sweptFootprintClear(query, curr_base, cand) ||
            !quickCandidateFilter(query, cand, goal_clearance)) {
          lo_alpha = mid;
          continue;
        }
        ++evaluated;
        FixedEval ev = evaluateAtBasePose(
            query, cand, goal_clearance,
            /*is_fixed_base_check=*/false, cfg_.max_candidate_seeds);
        const double c_mid = baseCost(cand);
        if (ev.verdict == FixedBaseVerdict::kFeasible && c_mid < best_cost) {
          hi_alpha = mid;
          best_base = cand;
          best_cost = c_mid;
          best_eval = ev;
        } else {
          lo_alpha = mid;
        }
      }

      static const std::array<Eigen::Vector3d, 6> kLocalDirs{{
          Eigen::Vector3d(0.02, 0.0, 0.0), Eigen::Vector3d(-0.02, 0.0, 0.0),
          Eigen::Vector3d(0.0, 0.02, 0.0), Eigen::Vector3d(0.0, -0.02, 0.0),
          Eigen::Vector3d(0.0, 0.0, 0.04), Eigen::Vector3d(0.0, 0.0, -0.04)}};
      for (const auto& step : kLocalDirs) {
        if (elapsedMs(t0) >= cfg_.max_search_budget_ms) break;
        const Eigen::Vector3d cand(
            best_base.x() + cy * step.x() - sy * step.y(),
            best_base.y() + sy * step.x() + cy * step.y(),
            best_base.z() + step.z());
        const double c_cand = baseCost(cand);
        if (c_cand >= best_cost - 1.0e-6) continue;
        if (!withinSessionBounds(query, cand) ||
            !sweptFootprintClear(query, curr_base, cand) ||
            !quickCandidateFilter(query, cand, goal_clearance)) {
          continue;
        }
        ++evaluated;
        FixedEval ev = evaluateAtBasePose(
            query, cand, goal_clearance,
            /*is_fixed_base_check=*/false, cfg_.max_candidate_seeds);
        if (ev.verdict == FixedBaseVerdict::kFeasible) {
          best_base = cand;
          best_cost = c_cand;
          best_eval = ev;
        }
      }
    }

    // 2d. Best-Effort Safe Clearance / Reach-Progress Fallback:
    // If exact 6D tolerance could not be met (e.g. tilted-wrist deep floor pick or target
    // beyond session bounds), verify continuous escape path to the safest/closest feasible
    // stance so the robot NEVER freezes with hands rammed into the chassis or at +6cm!
    if (!found && has_fallback && cfg_.enable_best_effort_fallback) {
      double path_sd = fallback_eval.min_clearance;
      if (verifyContinuousPath(query, fallback_eval.q_sol, &path_sd)) {
        const double d_xy = (fallback_base.head<2>() - curr_base.head<2>()).norm();
        const double d_yaw = std::abs(planner_detail::wrapAngle(fallback_base.z() - curr_base.z()));
        if (d_xy > std::max(cfg_.stop_tol_xy_m * 1.5, 0.020) ||
            d_yaw > std::max(cfg_.stop_tol_yaw_rad * 1.5, 0.04)) {
          found = true;
          best_base = fallback_base;
          best_cost = baseCost(fallback_base);
          best_eval = fallback_eval;
          best_eval.min_clearance = std::min(fallback_eval.min_clearance, path_sd);
        }
      }
    }

    res.candidates_evaluated = evaluated;
    if (found) {
      res.action = BasePlanAction::kRelocateBaseTo;
      res.target_base = best_base;
      res.q_guide = best_eval.q_sol;
      res.plan_min_clearance_m = best_eval.min_clearance;
      res.plan_com_margin_m = best_eval.com_margin;
      res.relocation_cost = best_cost;
      prev_feasible_q_ = best_eval.q_sol;
      has_prev_feasible_q_ = true;
    } else {
      res.action = BasePlanAction::kUnreachableHold;
      res.target_base = curr_base;
    }
    res.solve_time_ms = elapsedMs(t0);
    return res;
  }

 private:
  struct CoarseOffset {
    double dx_b;
    double dy_b;
    double dyaw;
    double cost;
  };

  struct FixedEval {
    FixedBaseVerdict verdict{FixedBaseVerdict::kUncertainHold};
    Eigen::VectorXd q_sol;
    double min_clearance{std::numeric_limits<double>::quiet_NaN()};
    double com_margin{std::numeric_limits<double>::quiet_NaN()};
    double pos_error{std::numeric_limits<double>::infinity()};
    double ori_error{std::numeric_limits<double>::infinity()};
    double workspace_violation{std::numeric_limits<double>::infinity()};
  };

  static double elapsedMs(const std::chrono::steady_clock::time_point& t0) {
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
  }

  Eigen::Vector3d extractBase(const Eigen::VectorXd& q) const {
    return Eigen::Vector3d(q(binding_.base_q_idx[0]),
                           q(binding_.base_q_idx[1]),
                           q(binding_.base_q_idx[2]));
  }

  void setBase(Eigen::VectorXd* q, const Eigen::Vector3d& base) const {
    (*q)(binding_.base_q_idx[0]) = base.x();
    (*q)(binding_.base_q_idx[1]) = base.y();
    (*q)(binding_.base_q_idx[2]) = base.z();
  }

  bool computeTrackedWaistYaw(const PlannerQuery& query, double base_yaw,
                              double* clamped_wy, double* limit_excess) const {
    if (!query.waist_yaw_tracks_world_intent || !query.torso_intent_valid ||
        !query.torso_intent_yaw_world || !std::isfinite(query.torso_intent_zpy.z())) {
      return false;
    }
    const int iy = binding_.lower_q_idx[3];
    const double y_lo = std::max(binding_.q_lower(iy), binding_.torso_workspace_lower[3]);
    const double y_hi = std::min(binding_.q_upper(iy), binding_.torso_workspace_upper[3]);
    const double wy_raw = planner_detail::wrapAngle(query.torso_intent_zpy.z() - base_yaw);
    const double wy_c = std::clamp(wy_raw, y_lo, y_hi);
    if (clamped_wy) *clamped_wy = wy_c;
    if (limit_excess) *limit_excess = std::abs(wy_raw - wy_c);
    return true;
  }

  Eigen::Vector4d torsoFeatureAtContext() const {
    const Pose T = torso_frame_->CalcPose(*ctx_, *base_frame_);
    const Eigen::VectorXd q = binding_.plant->GetPositions(*ctx_);
    const double pitch = q(binding_.lower_q_idx[0]) +
                         q(binding_.lower_q_idx[1]) +
                         q(binding_.lower_q_idx[2]);
    const double yaw = q(binding_.lower_q_idx[3]);
    return Eigen::Vector4d(T.p.x(), T.p.z(), pitch, yaw);
  }

  double torsoWorkspaceViolation(const Eigen::Vector4d& tf) const {
    double v = 0.0;
    for (int i = 0; i < 4; ++i) {
      if (tf(i) < binding_.torso_workspace_lower[i]) {
        v = std::max(v, binding_.torso_workspace_lower[i] - tf(i));
      } else if (tf(i) > binding_.torso_workspace_upper[i]) {
        v = std::max(v, tf(i) - binding_.torso_workspace_upper[i]);
      }
    }
    return v;
  }

  bool torsoWithinWorkspace(const Eigen::Vector4d& tf, double tol = 2.0e-3) const {
    for (int i = 0; i < 4; ++i) {
      if (tf(i) < binding_.torso_workspace_lower[i] - tol ||
          tf(i) > binding_.torso_workspace_upper[i] + tol) {
        return false;
      }
    }
    return true;
  }

  void buildLowerBodyTable(const Eigen::VectorXd& q0) {
    legal_cells_.clear();
    seeds_.clear();

    const int ik = binding_.lower_q_idx[0];
    const int il = binding_.lower_q_idx[1];
    const int ip = binding_.lower_q_idx[2];
    const int iy = binding_.lower_q_idx[3];

    const double k_lo = binding_.q_lower(ik), k_hi = binding_.q_upper(ik);
    const double l_lo = binding_.q_lower(il), l_hi = binding_.q_upper(il);
    const double p_lo = binding_.q_lower(ip), p_hi = binding_.q_upper(ip);
    const double y_lo = std::max(binding_.q_lower(iy), binding_.torso_workspace_lower[3]);
    const double y_hi = std::min(binding_.q_upper(iy), binding_.torso_workspace_upper[3]);

    const int nk = std::max(1, static_cast<int>(std::ceil((k_hi - k_lo) / 0.18)));
    const int nl = std::max(1, static_cast<int>(std::ceil((l_hi - l_lo) / 0.18)));
    const int np = std::max(1, static_cast<int>(std::ceil((p_hi - p_lo) / 0.18)));

    // Analytical exact height envelope from URDF shoulder offsets + torso workspace
    const Eigen::Vector3d mid_sh_local = 0.5 * (shoulder_in_torso_[0] + shoulder_in_torso_[1]);
    double min_mid_dz = std::numeric_limits<double>::infinity();
    double max_mid_dz = -std::numeric_limits<double>::infinity();
    std::array<double, 2> min_arm_dz{{std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::infinity()}};
    std::array<double, 2> max_arm_dz{{-std::numeric_limits<double>::infinity(),
                                      -std::numeric_limits<double>::infinity()}};
    const double ws_p_lo = binding_.torso_workspace_lower[2];
    const double ws_p_hi = binding_.torso_workspace_upper[2];
    for (int pi = 0; pi <= 40; ++pi) {
      const double pitch = ws_p_lo + (ws_p_hi - ws_p_lo) * static_cast<double>(pi) / 40.0;
      const double cp = std::cos(pitch), sp = std::sin(pitch);
      const double dz_mid = mid_sh_local.z() * cp - mid_sh_local.x() * sp;
      min_mid_dz = std::min(min_mid_dz, dz_mid);
      max_mid_dz = std::max(max_mid_dz, dz_mid);
      for (int yi = 0; yi <= 20; ++yi) {
        const double yaw = y_lo + (y_hi - y_lo) * static_cast<double>(yi) / 20.0;
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        for (int arm = 0; arm < 2; ++arm) {
          const Eigen::Vector3d& s = shoulder_in_torso_[arm];
          const double sx_rot = s.x() * cy - s.y() * sy;
          const double dz = s.z() * cp - sx_rot * sp;
          min_arm_dz[arm] = std::min(min_arm_dz[arm], dz);
          max_arm_dz[arm] = std::max(max_arm_dz[arm], dz);
        }
      }
    }

    const double mean_arm_reach = 0.5 * (max_arm_reach_[0] + max_arm_reach_[1]);
    envelope_.dual_avg_z_min = binding_.torso_workspace_lower[1] + min_mid_dz - mean_arm_reach;
    envelope_.dual_avg_z_max = binding_.torso_workspace_upper[1] + max_mid_dz + mean_arm_reach;
    for (int arm = 0; arm < 2; ++arm) {
      envelope_.single_z_min[arm] = binding_.torso_workspace_lower[1] + min_arm_dz[arm] - max_arm_reach_[arm];
      envelope_.single_z_max[arm] = binding_.torso_workspace_upper[1] + max_arm_dz[arm] + max_arm_reach_[arm];
      envelope_.max_arm_reach[arm] = max_arm_reach_[arm];
    }

    std::array<double, 5> yaw_samples{{y_lo, 0.5 * y_lo, 0.0, 0.5 * y_hi, y_hi}};
    for (double& yv : yaw_samples) yv = std::clamp(yv, y_lo, y_hi);

    Eigen::VectorXd q = q0;
    std::vector<LowerBodySeed> raw_seeds;

    for (int a = 0; a < nk; ++a) {
      const double k0 = k_lo + (k_hi - k_lo) * static_cast<double>(a) / nk;
      const double k1 = k_lo + (k_hi - k_lo) * static_cast<double>(a + 1) / nk;
      for (int b = 0; b < nl; ++b) {
        const double l0 = l_lo + (l_hi - l_lo) * static_cast<double>(b) / nl;
        const double l1 = l_lo + (l_hi - l_lo) * static_cast<double>(b + 1) / nl;
        for (int c = 0; c < np; ++c) {
          const double p0 = p_lo + (p_hi - p_lo) * static_cast<double>(c) / np;
          const double p1 = p_lo + (p_hi - p_lo) * static_cast<double>(c + 1) / np;

          const double cell_pitch_lo = k0 + l0 + p0;
          const double cell_pitch_hi = k1 + l1 + p1;
          if (cell_pitch_hi < binding_.torso_workspace_lower[2] - 0.03 ||
              cell_pitch_lo > binding_.torso_workspace_upper[2] + 0.03) {
            continue;
          }

          double tx_min = std::numeric_limits<double>::infinity();
          double tx_max = -std::numeric_limits<double>::infinity();
          double tz_min = std::numeric_limits<double>::infinity();
          double tz_max = -std::numeric_limits<double>::infinity();

          LowerBodyCell cell;
          cell.mid_sh_min.setConstant(std::numeric_limits<double>::infinity());
          cell.mid_sh_max.setConstant(-std::numeric_limits<double>::infinity());
          for (int arm = 0; arm < 2; ++arm) {
            cell.sh_min[arm].setConstant(std::numeric_limits<double>::infinity());
            cell.sh_max[arm].setConstant(-std::numeric_limits<double>::infinity());
          }

          for (int corner = 0; corner < 9; ++corner) {
            const double kv = (corner == 8) ? 0.5 * (k0 + k1) : ((corner & 1) ? k1 : k0);
            const double lv = (corner == 8) ? 0.5 * (l0 + l1) : ((corner & 2) ? l1 : l0);
            const double pv = (corner == 8) ? 0.5 * (p0 + p1) : ((corner & 4) ? p1 : p0);
            q(ik) = kv;
            q(il) = lv;
            q(ip) = pv;
            q(iy) = 0.0;
            binding_.plant->SetPositions(ctx_.get(), q);
            const Pose Tt = torso_frame_->CalcPose(*ctx_, *base_frame_);
            tx_min = std::min(tx_min, Tt.p.x());
            tx_max = std::max(tx_max, Tt.p.x());
            tz_min = std::min(tz_min, Tt.p.z());
            tz_max = std::max(tz_max, Tt.p.z());

            const Eigen::Vector3d p_mid = Tt.p + Tt.R.matrix() * mid_sh_local;
            cell.mid_sh_min = cell.mid_sh_min.cwiseMin(p_mid);
            cell.mid_sh_max = cell.mid_sh_max.cwiseMax(p_mid);

            for (double yv : yaw_samples) {
              const Eigen::Matrix3d Ry =
                  Eigen::AngleAxisd(yv, Eigen::Vector3d::UnitZ()).toRotationMatrix();
              for (int arm = 0; arm < 2; ++arm) {
                const Eigen::Vector3d p_sh = Tt.p + Tt.R.matrix() * (Ry * shoulder_in_torso_[arm]);
                cell.sh_min[arm] = cell.sh_min[arm].cwiseMin(p_sh);
                cell.sh_max[arm] = cell.sh_max[arm].cwiseMax(p_sh);
              }
            }

            if (corner == 8) {
              const Eigen::Vector4d tf(Tt.p.x(), Tt.p.z(), kv + lv + pv, 0.0);
              if (torsoWithinWorkspace(tf, -0.005)) {
                const auto cr = clearance_.evaluate(*binding_.plant, *ctx_, {false, false}, true);
                if (cr.com_supported) {
                  LowerBodySeed sd;
                  sd.q_lower = Eigen::Vector4d(kv, lv, pv, 0.0);
                  sd.torso_xzp = Eigen::Vector3d(Tt.p.x(), Tt.p.z(), kv + lv + pv);
                  sd.torso_z = Tt.p.z();
                  raw_seeds.push_back(sd);
                }
              }
            }
          }

          constexpr double kCellPad = 0.015;
          if (tx_max + kCellPad < binding_.torso_workspace_lower[0] ||
              tx_min - kCellPad > binding_.torso_workspace_upper[0] ||
              tz_max + kCellPad < binding_.torso_workspace_lower[1] ||
              tz_min - kCellPad > binding_.torso_workspace_upper[1]) {
            continue;
          }
          cell.mid_sh_min.array() -= kCellPad;
          cell.mid_sh_max.array() += kCellPad;
          for (int arm = 0; arm < 2; ++arm) {
            cell.sh_min[arm].array() -= kCellPad;
            cell.sh_max[arm].array() += kCellPad;
          }
          cell.torso_xzp_min = Eigen::Vector3d(tx_min - kCellPad, tz_min - kCellPad,
                                               std::min(k0 + l0 + p0, k1 + l1 + p1) - 0.04);
          cell.torso_xzp_max = Eigen::Vector3d(tx_max + kCellPad, tz_max + kCellPad,
                                               std::max(k0 + l0 + p0, k1 + l1 + p1) + 0.04);
          legal_cells_.push_back(cell);
        }
      }
    }

    {
      Eigen::VectorXd qn = q0;
      binding_.plant->SetPositions(ctx_.get(), qn);
      const Eigen::Vector4d tfn = torsoFeatureAtContext();
      LowerBodySeed neutral_seed;
      for (int j = 0; j < 4; ++j) neutral_seed.q_lower(j) = qn(binding_.lower_q_idx[j]);
      neutral_seed.torso_xzp = Eigen::Vector3d(tfn(0), tfn(1), tfn(2));
      neutral_seed.torso_z = tfn(1);
      seeds_.push_back(neutral_seed);
    }

    // Explicitly sample the deep-crouch valley (leg near upper bound l_hi) so seeds_
    // always covers torso_z down to torso_workspace_lower[1] (~0.76-0.82 m) for floor picks!
    for (double leg_off : {0.0, -0.04, -0.12}) {
      const double lv = std::clamp(l_hi + leg_off, l_lo, l_hi);
      for (int ik_s = 0; ik_s <= 16; ++ik_s) {
        const double kv = k_lo + (k_hi - k_lo) * static_cast<double>(ik_s) / 16.0;
        for (int ip_s = 0; ip_s <= 12; ++ip_s) {
          const double pitch_des = binding_.torso_workspace_lower[2] +
              (binding_.torso_workspace_upper[2] - binding_.torso_workspace_lower[2]) *
              static_cast<double>(ip_s) / 12.0;
          const double pv = std::clamp(pitch_des - kv - lv, p_lo, p_hi);
          q(ik) = kv; q(il) = lv; q(ip) = pv; q(iy) = 0.0;
          binding_.plant->SetPositions(ctx_.get(), q);
          const Eigen::Vector4d tf = torsoFeatureAtContext();
          if (torsoWithinWorkspace(tf, 1.0e-3)) {
            LowerBodySeed sd;
            sd.q_lower = Eigen::Vector4d(kv, lv, pv, 0.0);
            sd.torso_xzp = Eigen::Vector3d(tf(0), tf(1), tf(2));
            sd.torso_z = tf(1);
            raw_seeds.push_back(sd);
          }
        }
      }
    }

    if (!raw_seeds.empty()) {
      auto lowest_it = std::min_element(
          raw_seeds.begin(), raw_seeds.end(),
          [](const LowerBodySeed& a, const LowerBodySeed& b) {
            return (a.torso_z - 0.12 * a.torso_xzp.z()) < (b.torso_z - 0.12 * b.torso_xzp.z());
          });
      seeds_.push_back(*lowest_it);
      // Also pin pure lowest-z legal crouch seed
      auto min_z_it = std::min_element(
          raw_seeds.begin(), raw_seeds.end(),
          [](const LowerBodySeed& a, const LowerBodySeed& b) {
            return a.torso_z < b.torso_z;
          });
      if ((min_z_it->torso_xzp - lowest_it->torso_xzp).norm() > 0.02) {
        seeds_.push_back(*min_z_it);
      }

      constexpr int kMaxSeeds = 16;
      while (static_cast<int>(seeds_.size()) < kMaxSeeds) {
        double best_dist = -1.0;
        int best_idx = -1;
        for (size_t i = 0; i < raw_seeds.size(); ++i) {
          double min_d = std::numeric_limits<double>::infinity();
          for (const auto& chosen : seeds_) {
            const Eigen::Vector3d d = raw_seeds[i].torso_xzp - chosen.torso_xzp;
            const double dist = d.x() * d.x() + 2.0 * d.y() * d.y() + 0.15 * d.z() * d.z();
            min_d = std::min(min_d, dist);
          }
          if (min_d > best_dist) {
            best_dist = min_d;
            best_idx = static_cast<int>(i);
          }
        }
        if (best_idx < 0 || best_dist < 1.0e-4) break;
        seeds_.push_back(raw_seeds[best_idx]);
      }
    }

    envelope_.legal_cell_count = static_cast<int>(legal_cells_.size());
    envelope_.seed_count = static_cast<int>(seeds_.size());
  }

  void buildCoarseBaseCandidates() {
    coarse_offsets_.clear();
    // Coarse priority grid; Stage B refines the first feasible hit down to <= 2 cm / 0.04 rad.
    std::vector<double> dx_vals{0.0};
    for (double v = 0.06; v <= cfg_.max_relocation_xy_m + 1.0e-6;) {
      dx_vals.push_back(v);
      dx_vals.push_back(-v);
      v += (v < 0.40 ? 0.06 : 0.10);
    }
    std::vector<double> dy_vals{0.0};
    const double max_y = std::min(cfg_.max_relocation_xy_m, 0.80);
    for (double v = 0.08; v <= max_y + 1.0e-6;) {
      dy_vals.push_back(v);
      dy_vals.push_back(-v);
      v += (v < 0.30 ? 0.08 : 0.16);
    }
    std::vector<double> yaw_vals{0.0};
    for (double a = 0.24; a <= cfg_.max_relocation_yaw_rad + 1.0e-6; a += 0.26) {
      yaw_vals.push_back(a);
      yaw_vals.push_back(-a);
    }

    const double r_eq2 = cfg_.equivalent_footprint_radius_m * cfg_.equivalent_footprint_radius_m;
    const double lat_w = std::max(1.0, cfg_.lateral_relocation_cost_scale);
    for (double dx : dx_vals) {
      for (double dy : dy_vals) {
        if (dx * dx + dy * dy > cfg_.max_relocation_xy_m * cfg_.max_relocation_xy_m + 1.0e-6) {
          continue;
        }
        for (double dyaw : yaw_vals) {
          const double cost = dx * dx + lat_w * dy * dy + r_eq2 * dyaw * dyaw;
          if (cost < 1.0e-6) continue;
          coarse_offsets_.push_back({dx, dy, dyaw, cost});
        }
      }
    }
    std::sort(coarse_offsets_.begin(), coarse_offsets_.end(),
              [](const CoarseOffset& a, const CoarseOffset& b) { return a.cost < b.cost; });
  }

  bool passesGlobalHeightEnvelope(const PlannerQuery& query) const {
    const double tol = cfg_.pos_tol_m;
    if (query.waist_mode == WaistMode::kFullFollow) {
      for (int arm = 0; arm < 2; ++arm) {
        if (!query.arms[arm].controlled) continue;
        const double z = query.arms[arm].position.z();
        if (z < envelope_.single_z_min[arm] - tol || z > envelope_.single_z_max[arm] + tol) {
          return false;
        }
      }
      if (query.arms[0].controlled && query.arms[1].controlled) {
        const double z_avg = 0.5 * (query.arms[0].position.z() + query.arms[1].position.z());
        if (z_avg < envelope_.dual_avg_z_min - tol || z_avg > envelope_.dual_avg_z_max + tol) {
          return false;
        }
      }
      return true;
    }

    Eigen::VectorXd q_tmp = query.q_curr;
    setBase(&q_tmp, Eigen::Vector3d::Zero());
    if (query.waist_mode == WaistMode::kLocked) {
      binding_.plant->SetPositions(ctx_.get(), q_tmp);
      for (int arm = 0; arm < 2; ++arm) {
        if (!query.arms[arm].controlled) continue;
        const double sz = shoulder_frames_[arm]->CalcPose(*ctx_, *base_frame_).p.z();
        const double z = query.arms[arm].position.z();
        if (z < sz - max_arm_reach_[arm] - tol || z > sz + max_arm_reach_[arm] + tol) {
          return false;
        }
      }
      return true;
    }

    const int iy = binding_.lower_q_idx[3];
    const double y_lo = std::max(binding_.q_lower(iy), binding_.torso_workspace_lower[3]);
    const double y_hi = std::min(binding_.q_upper(iy), binding_.torso_workspace_upper[3]);
    std::array<double, 2> s_zmin{{1e9, 1e9}}, s_zmax{{-1e9, -1e9}};
    double mid_z = 0.0;
    for (int s = 0; s <= 12; ++s) {
      q_tmp(iy) = y_lo + (y_hi - y_lo) * static_cast<double>(s) / 12.0;
      binding_.plant->SetPositions(ctx_.get(), q_tmp);
      const double zl = shoulder_frames_[0]->CalcPose(*ctx_, *base_frame_).p.z();
      const double zr = shoulder_frames_[1]->CalcPose(*ctx_, *base_frame_).p.z();
      s_zmin[0] = std::min(s_zmin[0], zl);
      s_zmax[0] = std::max(s_zmax[0], zl);
      s_zmin[1] = std::min(s_zmin[1], zr);
      s_zmax[1] = std::max(s_zmax[1], zr);
      mid_z = 0.5 * (zl + zr);
    }
    for (int arm = 0; arm < 2; ++arm) {
      if (!query.arms[arm].controlled) continue;
      const double z = query.arms[arm].position.z();
      if (z < s_zmin[arm] - max_arm_reach_[arm] - tol || z > s_zmax[arm] + max_arm_reach_[arm] + tol) {
        return false;
      }
    }
    if (query.arms[0].controlled && query.arms[1].controlled) {
      const double mean_r = 0.5 * (max_arm_reach_[0] + max_arm_reach_[1]);
      const double z_avg = 0.5 * (query.arms[0].position.z() + query.arms[1].position.z());
      if (z_avg < mid_z - mean_r - tol || z_avg > mid_z + mean_r + tol) {
        return false;
      }
    }
    return true;
  }

  void targetInBase(const PlannerQuery& query,
                    const Eigen::Vector3d& base_pose,
                    std::array<Eigen::Vector3d, 2>* p_b,
                    std::array<Eigen::Matrix3d, 2>* R_b) const {
    const double c = std::cos(base_pose.z());
    const double s = std::sin(base_pose.z());
    Eigen::Matrix3d Rb_from_w;
    Rb_from_w << c, s, 0.0,
                -s, c, 0.0,
                 0.0, 0.0, 1.0;
    const Eigen::Vector3d base_p(base_pose.x(), base_pose.y(), 0.0);
    for (int arm = 0; arm < 2; ++arm) {
      (*p_b)[arm] = Rb_from_w * (query.arms[arm].position - base_p);
      (*R_b)[arm] = Rb_from_w * query.arms[arm].rotation;
    }
  }

  bool passesWorkspaceCellsAtBase(const PlannerQuery& query,
                                  const Eigen::Vector3d& base_pose,
                                  double reach_shrink_m = 0.0) const {
    std::array<Eigen::Vector3d, 2> p_b;
    std::array<Eigen::Matrix3d, 2> R_b;
    targetInBase(query, base_pose, &p_b, &R_b);
    const double shrink = std::max(0.0, reach_shrink_m);
    const double r0 = std::max(0.15, max_arm_reach_[0] + cfg_.pos_tol_m - shrink);
    const double r1 = std::max(0.15, max_arm_reach_[1] + cfg_.pos_tol_m - shrink);
    const double r_mid = std::max(0.15, 0.5 * (max_arm_reach_[0] + max_arm_reach_[1]) + cfg_.pos_tol_m - shrink);
    const double r0_2 = r0 * r0, r1_2 = r1 * r1, rmid_2 = r_mid * r_mid;
    const bool c0 = query.arms[0].controlled;
    const bool c1 = query.arms[1].controlled;

    if (query.waist_mode == WaistMode::kFullFollow) {
      const Eigen::Vector3d p_mid = 0.5 * (p_b[0] + p_b[1]);
      for (const auto& cell : legal_cells_) {
        if (c0 && planner_detail::pointToAabbDistSq(p_b[0], cell.sh_min[0], cell.sh_max[0]) > r0_2) {
          continue;
        }
        if (c1 && planner_detail::pointToAabbDistSq(p_b[1], cell.sh_min[1], cell.sh_max[1]) > r1_2) {
          continue;
        }
        if (c0 && c1 &&
            planner_detail::pointToAabbDistSq(p_mid, cell.mid_sh_min, cell.mid_sh_max) > rmid_2) {
          continue;
        }
        return true;
      }
      return false;
    }

    Eigen::VectorXd q_tmp = query.q_curr;
    setBase(&q_tmp, Eigen::Vector3d::Zero());
    if (query.waist_mode == WaistMode::kLocked) {
      double wy_c = 0.0, wy_ex = 0.0;
      if (computeTrackedWaistYaw(query, base_pose.z(), &wy_c, &wy_ex)) {
        if (wy_ex > 0.05) return false;
        q_tmp(binding_.lower_q_idx[3]) = wy_c;
      }
      binding_.plant->SetPositions(ctx_.get(), q_tmp);
      if (c0 && (p_b[0] - shoulder_frames_[0]->CalcPose(*ctx_, *base_frame_).p).squaredNorm() > r0_2) {
        return false;
      }
      if (c1 && (p_b[1] - shoulder_frames_[1]->CalcPose(*ctx_, *base_frame_).p).squaredNorm() > r1_2) {
        return false;
      }
      return true;
    }

    const int iy = binding_.lower_q_idx[3];
    const double y_lo = std::max(binding_.q_lower(iy), binding_.torso_workspace_lower[3]);
    const double y_hi = std::min(binding_.q_upper(iy), binding_.torso_workspace_upper[3]);
    for (int s = 0; s <= 16; ++s) {
      q_tmp(iy) = y_lo + (y_hi - y_lo) * static_cast<double>(s) / 16.0;
      binding_.plant->SetPositions(ctx_.get(), q_tmp);
      const bool ok0 = !c0 || (p_b[0] - shoulder_frames_[0]->CalcPose(*ctx_, *base_frame_).p).squaredNorm() <= r0_2 + 0.02;
      const bool ok1 = !c1 || (p_b[1] - shoulder_frames_[1]->CalcPose(*ctx_, *base_frame_).p).squaredNorm() <= r1_2 + 0.02;
      if (ok0 && ok1) return true;
    }
    return false;
  }

  double deterministicWristBaseClearance(const PlannerQuery& query,
                                         const Eigen::Vector3d& base_pose) const {
    std::array<Eigen::Vector3d, 2> p_b;
    std::array<Eigen::Matrix3d, 2> R_b;
    targetInBase(query, base_pose, &p_b, &R_b);
    double min_sd = std::numeric_limits<double>::infinity();
    for (int arm = 0; arm < 2; ++arm) {
      if (!query.arms[arm].controlled) continue;
      const Eigen::Vector3d p_w = p_b[arm] + R_b[arm] * tcp_to_wrist_p_[arm];
      const Eigen::Matrix3d R_w = R_b[arm] * tcp_to_wrist_R_[arm];
      min_sd = std::min(min_sd, clearance_.evaluateWristCapsuleAgainstFixedBase(arm, p_w, R_w));
    }
    return min_sd;
  }

  bool withinSessionBounds(const PlannerQuery& query, const Eigen::Vector3d& base_pose) const {
    if (!query.base_session_bounds_valid) return true;
    return base_pose.x() >= query.base_lower[0] + 0.01 &&
           base_pose.x() <= query.base_upper[0] - 0.01 &&
           base_pose.y() >= query.base_lower[1] + 0.01 &&
           base_pose.y() <= query.base_upper[1] - 0.01 &&
           base_pose.z() >= query.base_lower[2] + 0.02 &&
           base_pose.z() <= query.base_upper[2] - 0.02;
  }

  bool sweptFootprintClear(const PlannerQuery& query,
                           const Eigen::Vector3d& from_base,
                           const Eigen::Vector3d& to_base) const {
    const double min_r = clearance_.config().base_cylinder.radius +
                         cfg_.object_floor_clearance_radius_m;
    const double min_r2 = min_r * min_r;
    const Eigen::Vector2d a(from_base.x(), from_base.y());
    const Eigen::Vector2d b(to_base.x(), to_base.y());
    for (int arm = 0; arm < 2; ++arm) {
      if (!query.arms[arm].controlled) continue;
      if (query.arms[arm].position.z() > cfg_.low_object_height_threshold_m) continue;
      const Eigen::Vector2d obj_xy(query.arms[arm].position.x(), query.arms[arm].position.y());
      const double d_start2 = (obj_xy - a).squaredNorm();
      const double d_end2 = (obj_xy - b).squaredNorm();
      if (d_start2 >= min_r2) {
        if (planner_detail::pointToSegmentDistSq2D(obj_xy, a, b) < min_r2) {
          return false;
        }
      } else {
        if (d_end2 <= d_start2 + 1.0e-4) {
          return false;
        }
      }
    }
    return true;
  }

  bool quickCandidateFilter(const PlannerQuery& query,
                            const Eigen::Vector3d& cand_base,
                            double req_clearance) const {
    if (deterministicWristBaseClearance(query, cand_base) < req_clearance - 0.020) {
      return false;
    }
    if (!passesWorkspaceCellsAtBase(query, cand_base)) {
      return false;
    }
    return true;
  }

  struct IkAttempt {
    bool task_converged{false};
    bool collision_free{false};
    bool com_supported{false};
    bool workspace_ok{false};
    bool intent_ok{true};
    bool all_ok{false};
    Eigen::VectorXd q;
    double max_pos_err{std::numeric_limits<double>::infinity()};
    double max_ori_err{std::numeric_limits<double>::infinity()};
    double min_clearance{-std::numeric_limits<double>::infinity()};
    double com_margin{-std::numeric_limits<double>::infinity()};
    double workspace_violation{std::numeric_limits<double>::infinity()};
  };

  IkAttempt solve18DofIkFromSeed(
      const PlannerQuery& query,
      const Eigen::Vector3d& fixed_base,
      const Eigen::VectorXd& q_seed,
      double req_clearance,
      const std::array<Eigen::Vector3d, 2>* override_pos = nullptr,
      bool enforce_waist_intent_box = false) {
    IkAttempt out;
    Eigen::VectorXd q = q_seed;
    setBase(&q, fixed_base);

    std::array<int, 18> q_idx{};
    std::array<int, 18> v_idx{};
    std::array<bool, 18> dof_free{};
    double tracked_wy_excess = 0.0;
    for (int j = 0; j < 4; ++j) {
      q_idx[j] = binding_.lower_q_idx[j];
      v_idx[j] = binding_.lower_v_idx[j];
      if (query.waist_mode == WaistMode::kLocked) {
        dof_free[j] = false;
      } else if (query.waist_mode == WaistMode::kYawOnly) {
        dof_free[j] = (j == 3);
      } else {
        dof_free[j] = true;
      }
      if (!dof_free[j]) {
        double wy_c = 0.0;
        if (j == 3 && computeTrackedWaistYaw(query, fixed_base.z(), &wy_c, &tracked_wy_excess)) {
          q(q_idx[j]) = wy_c;
        } else {
          q(q_idx[j]) = query.q_curr(q_idx[j]);
        }
      }
    }
    for (int arm = 0; arm < 2; ++arm) {
      for (int j = 0; j < 7; ++j) {
        const int k = 4 + arm * 7 + j;
        q_idx[k] = binding_.arm_q_idx[arm][j];
        v_idx[k] = binding_.arm_v_idx[arm][j];
        dof_free[k] = query.arms[arm].controlled;
        if (!dof_free[k]) {
          q(q_idx[k]) = query.q_curr(q_idx[k]);
        }
      }
    }
    for (int k = 0; k < 18; ++k) {
      if (dof_free[k]) {
        q(q_idx[k]) = std::clamp(q(q_idx[k]), binding_.q_lower(q_idx[k]), binding_.q_upper(q_idx[k]));
      }
    }

    const auto& world = binding_.plant->world_frame();
    const int nv = binding_.plant->num_velocities();
    Eigen::MatrixXd J_sp(6, nv);
    Eigen::MatrixXd J_tr(3, nv);
    Eigen::MatrixXd J_tr_body(3, nv);

    Eigen::Matrix<double, 18, 18> H;
    Eigen::Matrix<double, 18, 1> g;
    Eigen::Matrix<double, 3, 18> Jp_18, Jr_18;
    Eigen::Matrix<double, 1, 18> Jn_18;
    constexpr double L_char = 0.25;

    for (int iter = 0; iter < cfg_.ik_max_iters; ++iter) {
      binding_.plant->SetPositions(ctx_.get(), q);
      const ClearanceReport cr = clearance_.evaluate(
          *binding_.plant, *ctx_, {true, true}, true,
          {query.arms[0].controlled, query.arms[1].controlled});
      const Eigen::Vector4d tf = torsoFeatureAtContext();

      double max_pe = 0.0, max_oe = 0.0;
      H.setZero();
      g.setZero();

      // 1. Primary 6D hand tasks
      for (int arm = 0; arm < 2; ++arm) {
        if (!query.arms[arm].controlled) continue;
        const Pose T_hand = hand_frames_[arm]->CalcPoseInWorld(*ctx_);
        const Eigen::Vector3d& p_goal = override_pos ? (*override_pos)[arm] : query.arms[arm].position;
        const Eigen::Matrix3d& R_goal = query.arms[arm].rotation;
        const Eigen::Vector3d ep_raw = p_goal - T_hand.p;
        const Eigen::Vector3d er_raw = planner_detail::rotationLogSO3(R_goal * T_hand.R.matrix().transpose());
        max_pe = std::max(max_pe, ep_raw.norm());
        max_oe = std::max(max_oe, er_raw.norm());

        Eigen::Vector3d ep = ep_raw;
        if (ep.norm() > 0.14) ep *= (0.14 / ep.norm());
        Eigen::Vector3d er = er_raw;
        if (er.norm() > 0.40) er *= (0.40 / er.norm());

        binding_.plant->spatialJacobian(*ctx_, *hand_frames_[arm], Eigen::Vector3d::Zero(),
                                        world, world, &J_sp);
        for (int k = 0; k < 18; ++k) {
          if (dof_free[k]) {
            Jr_18.col(k) = L_char * J_sp.block<3, 1>(0, v_idx[k]);
            Jp_18.col(k) = J_sp.block<3, 1>(3, v_idx[k]);
          } else {
            Jr_18.col(k).setZero();
            Jp_18.col(k).setZero();
          }
        }
        const double wp = 120.0;
        const double wr = 35.0;
        H.noalias() += wp * (Jp_18.transpose() * Jp_18);
        g.noalias() += wp * (Jp_18.transpose() * ep);
        H.noalias() += wr * (Jr_18.transpose() * Jr_18);
        g.noalias() += wr * (Jr_18.transpose() * (L_char * er));

        if (query.arms[arm].elbow_valid) {
          const Eigen::Vector3d p_el = elbow_frames_[arm]->CalcPose(*ctx_, *torso_frame_).p;
          Eigen::Vector3d ee = query.arms[arm].elbow_in_torso - p_el;
          if (ee.norm() > 0.10) ee *= (0.10 / ee.norm());
          binding_.plant->translationJacobian(
              *ctx_, *elbow_frames_[arm], Eigen::Vector3d::Zero(),
              *torso_frame_, *torso_frame_, &J_tr);
          for (int k = 0; k < 18; ++k) {
            if (dof_free[k]) Jp_18.col(k) = J_tr.col(v_idx[k]);
            else Jp_18.col(k).setZero();
          }
          constexpr double w_el = 0.4;
          H.noalias() += w_el * (Jp_18.transpose() * Jp_18);
          g.noalias() += w_el * (Jp_18.transpose() * ee);
        }
      }

      const bool ws_ok = torsoWithinWorkspace(tf, 1.5e-3);
      const bool clr_ok = (cr.min_signed_distance >= req_clearance);
      const bool com_ok = (cr.com_margin_m >= cfg_.com_min_margin_m);
      const bool intent_box_ok = !enforce_waist_intent_box || (
          (!query.waist_intent_x_valid ||
           std::abs(tf(0) - query.waist_intent_x_ref_m) <= query.waist_intent_x_tol_m) &&
          std::abs(tf(1) - query.torso_intent_zpy.x()) <= query.waist_intent_z_tol_m &&
          std::abs(tf(2) - query.torso_intent_zpy.y()) <= query.waist_intent_pitch_tol_rad);

      if (max_pe <= cfg_.pos_tol_m * 0.45 && max_oe <= cfg_.ori_tol_rad * 0.45 &&
          ws_ok && clr_ok && com_ok && intent_box_ok) {
        break;
      }

      // 2. Secondary torso intent guidance (aligned with decouple_waist_from_hands when active)
      if (query.torso_intent_valid && query.waist_mode != WaistMode::kLocked) {
        const bool strict_intent = enforce_waist_intent_box;
        binding_.plant->translationJacobian(
            *ctx_, *torso_frame_, Eigen::Vector3d::Zero(),
            *base_frame_, *base_frame_, &J_tr);
        if (query.waist_mode == WaistMode::kFullFollow) {
          if (strict_intent && query.waist_intent_x_valid) {
            Jn_18.setZero();
            for (int j = 0; j < 4; ++j) if (dof_free[j]) Jn_18(0, j) = J_tr(0, v_idx[j]);
            const double dx_i = query.waist_intent_x_ref_m - tf(0);
            const double w_tx = (std::abs(dx_i) > query.waist_intent_x_tol_m * 0.7) ? 900.0 : 40.0;
            const double ex = std::clamp(dx_i, -0.15, 0.15);
            H.noalias() += w_tx * (Jn_18.transpose() * Jn_18);
            g.noalias() += w_tx * (Jn_18.transpose() * ex);
          }
          Jn_18.setZero();
          for (int j = 0; j < 4; ++j) if (dof_free[j]) Jn_18(0, j) = J_tr(2, v_idx[j]);
          const double dz_i = query.torso_intent_zpy.x() - tf(1);
          const double ez = std::clamp(dz_i, -0.15, 0.15);
          const double w_tz = strict_intent
              ? ((std::abs(dz_i) > query.waist_intent_z_tol_m * 0.7) ? 900.0 : 40.0)
              : 0.35;
          H.noalias() += w_tz * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_tz * (Jn_18.transpose() * ez);

          Jn_18.setZero();
          for (int j = 0; j < 3; ++j) if (dof_free[j]) Jn_18(0, j) = 1.0;
          const double dp_i = query.torso_intent_zpy.y() - tf(2);
          const double epitch = std::clamp(dp_i, -0.22, 0.22);
          const double w_tp = strict_intent
              ? ((std::abs(dp_i) > query.waist_intent_pitch_tol_rad * 0.7) ? 400.0 : 20.0)
              : 0.20;
          H.noalias() += w_tp * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_tp * (Jn_18.transpose() * epitch);
        }
        if (dof_free[3]) {
          const double desired_waist_yaw = query.torso_intent_yaw_world
              ? planner_detail::wrapAngle(query.torso_intent_zpy.z() - fixed_base.z())
              : query.torso_intent_zpy.z();
          const double eyaw = std::clamp(desired_waist_yaw - tf(3), -0.25, 0.25);
          const double w_ty = strict_intent ? 1.5 : 0.15;
          H(3, 3) += w_ty;
          g(3) += w_ty * eyaw;
        }
      }

      // 3. 3D Clearance repulsion
      const double clr_activate = req_clearance + 0.020;
      for (int arm = 0; arm < 2; ++arm) {
        const auto& c = cr.worst_per_arm[arm];
        if (!c.valid || !c.arm_frame || !c.body_frame || c.signed_distance >= clr_activate) {
          continue;
        }
        binding_.plant->translationJacobian(*ctx_, *c.arm_frame, c.arm_point_local, world, world, &J_tr);
        binding_.plant->translationJacobian(*ctx_, *c.body_frame, c.body_point_local, world, world, &J_tr_body);
        for (int k = 0; k < 18; ++k) {
          if (dof_free[k]) {
            Jn_18(0, k) = c.normal_world.dot(J_tr.col(v_idx[k]) - J_tr_body.col(v_idx[k]));
          } else {
            Jn_18(0, k) = 0.0;
          }
        }
        const double push = (req_clearance + 0.006) - c.signed_distance;
        if (push > 0.0) {
          const double w_clr = (c.signed_distance < req_clearance) ? 650.0 : 120.0;
          H.noalias() += w_clr * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_clr * (Jn_18.transpose() * std::min(push, 0.08));
        }
      }

      // 4. Torso workspace barrier (final 4-DOF projection after loop guarantees strict interior)
      if (!ws_ok && query.waist_mode != WaistMode::kLocked) {
        binding_.plant->translationJacobian(
            *ctx_, *torso_frame_, Eigen::Vector3d::Zero(),
            *base_frame_, *base_frame_, &J_tr);
        constexpr double w_ws = 4000.0;
        if (tf(0) < binding_.torso_workspace_lower[0] || tf(0) > binding_.torso_workspace_upper[0]) {
          Jn_18.setZero();
          for (int j = 0; j < 4; ++j) if (dof_free[j]) Jn_18(0, j) = J_tr(0, v_idx[j]);
          const double target_x = std::clamp(tf(0), binding_.torso_workspace_lower[0], binding_.torso_workspace_upper[0]);
          H.noalias() += w_ws * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_ws * (Jn_18.transpose() * (target_x - tf(0)));
        }
        if (tf(1) < binding_.torso_workspace_lower[1] || tf(1) > binding_.torso_workspace_upper[1]) {
          Jn_18.setZero();
          for (int j = 0; j < 4; ++j) if (dof_free[j]) Jn_18(0, j) = J_tr(2, v_idx[j]);
          const double target_z = std::clamp(tf(1), binding_.torso_workspace_lower[1], binding_.torso_workspace_upper[1]);
          H.noalias() += w_ws * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_ws * (Jn_18.transpose() * (target_z - tf(1)));
        }
        if (tf(2) < binding_.torso_workspace_lower[2] || tf(2) > binding_.torso_workspace_upper[2]) {
          Jn_18.setZero();
          for (int j = 0; j < 3; ++j) if (dof_free[j]) Jn_18(0, j) = 1.0;
          const double target_p = std::clamp(tf(2), binding_.torso_workspace_lower[2], binding_.torso_workspace_upper[2]);
          H.noalias() += w_ws * (Jn_18.transpose() * Jn_18);
          g.noalias() += w_ws * (Jn_18.transpose() * (target_p - tf(2)));
        }
        if (dof_free[3] &&
            (tf(3) < binding_.torso_workspace_lower[3] || tf(3) > binding_.torso_workspace_upper[3])) {
          const double target_y = std::clamp(tf(3), binding_.torso_workspace_lower[3], binding_.torso_workspace_upper[3]);
          H(3, 3) += w_ws;
          g(3) += w_ws * (target_y - tf(3));
        }
      }

      // 5. CoM support restoring preference
      if (cr.com_margin_m < cfg_.com_min_margin_m + 0.015 && query.waist_mode == WaistMode::kFullFollow) {
        binding_.plant->translationJacobian(
            *ctx_, *torso_frame_, Eigen::Vector3d::Zero(),
            *base_frame_, *base_frame_, &J_tr);
        Jn_18.setZero();
        for (int j = 0; j < 4; ++j) if (dof_free[j]) Jn_18(0, j) = J_tr(0, v_idx[j]);
        const double desired_dx = -std::copysign(0.03, cr.com_in_base.x());
        H.noalias() += 120.0 * (Jn_18.transpose() * Jn_18);
        g.noalias() += 120.0 * (Jn_18.transpose() * desired_dx);
      }

      // 6. Regularization + weak seed anchor + locked-DOF identity
      for (int k = 0; k < 18; ++k) {
        if (!dof_free[k]) {
          H(k, k) = 1.0;
          g(k) = 0.0;
        } else {
          const double damp = (k < 4) ? 0.06 : 0.025;
          H(k, k) += damp;
          g(k) += 0.005 * (q_seed(q_idx[k]) - q(q_idx[k]));
        }
      }

      const Eigen::Matrix<double, 18, 1> dq = H.ldlt().solve(g);
      if (!dq.allFinite()) break;
      const double max_dq = dq.cwiseAbs().maxCoeff();
      const double scale = (max_dq > 0.35) ? (0.35 / max_dq) : 1.0;
      for (int k = 0; k < 18; ++k) {
        if (dof_free[k]) {
          q(q_idx[k]) = std::clamp(q(q_idx[k]) + scale * dq(k),
                                   binding_.q_lower(q_idx[k]),
                                   binding_.q_upper(q_idx[k]));
        }
      }
      if (max_dq < 1.0e-4 && max_pe <= cfg_.pos_tol_m && max_oe <= cfg_.ori_tol_rad) {
        break;
      }
    }

    // Final lower-body projection into legal torso workspace (eliminates last-iter overshoot)
    if (query.waist_mode != WaistMode::kLocked) {
      for (int proj = 0; proj < 6; ++proj) {
        binding_.plant->SetPositions(ctx_.get(), q);
        const Eigen::Vector4d tf_p = torsoFeatureAtContext();
        if (torsoWorkspaceViolation(tf_p) <= 1.2e-3) break;
        binding_.plant->translationJacobian(
            *ctx_, *torso_frame_, Eigen::Vector3d::Zero(),
            *base_frame_, *base_frame_, &J_tr);
        Eigen::Matrix4d Hw = Eigen::Matrix4d::Identity() * 0.02;
        Eigen::Vector4d gw = Eigen::Vector4d::Zero();
        Eigen::RowVector4d jrow;
        if (tf_p(0) < binding_.torso_workspace_lower[0] || tf_p(0) > binding_.torso_workspace_upper[0]) {
          for (int j = 0; j < 4; ++j) jrow(j) = dof_free[j] ? J_tr(0, v_idx[j]) : 0.0;
          const double tx = std::clamp(tf_p(0), binding_.torso_workspace_lower[0], binding_.torso_workspace_upper[0]);
          Hw += 400.0 * (jrow.transpose() * jrow);
          gw += 400.0 * jrow.transpose() * (tx - tf_p(0));
        }
        if (tf_p(1) < binding_.torso_workspace_lower[1] || tf_p(1) > binding_.torso_workspace_upper[1]) {
          for (int j = 0; j < 4; ++j) jrow(j) = dof_free[j] ? J_tr(2, v_idx[j]) : 0.0;
          const double tz = std::clamp(tf_p(1), binding_.torso_workspace_lower[1], binding_.torso_workspace_upper[1]);
          Hw += 400.0 * (jrow.transpose() * jrow);
          gw += 400.0 * jrow.transpose() * (tz - tf_p(1));
        }
        if (tf_p(2) < binding_.torso_workspace_lower[2] || tf_p(2) > binding_.torso_workspace_upper[2]) {
          jrow << (dof_free[0] ? 1.0 : 0.0), (dof_free[1] ? 1.0 : 0.0), (dof_free[2] ? 1.0 : 0.0), 0.0;
          const double tp = std::clamp(tf_p(2), binding_.torso_workspace_lower[2], binding_.torso_workspace_upper[2]);
          Hw += 400.0 * (jrow.transpose() * jrow);
          gw += 400.0 * jrow.transpose() * (tp - tf_p(2));
        }
        if (dof_free[3] &&
            (tf_p(3) < binding_.torso_workspace_lower[3] || tf_p(3) > binding_.torso_workspace_upper[3])) {
          const double ty = std::clamp(tf_p(3), binding_.torso_workspace_lower[3], binding_.torso_workspace_upper[3]);
          Hw(3, 3) += 400.0;
          gw(3) += 400.0 * (ty - tf_p(3));
        }
        const Eigen::Vector4d dql = Hw.ldlt().solve(gw);
        if (!dql.allFinite() || dql.cwiseAbs().maxCoeff() < 1.0e-5) break;
        const double sc = (dql.cwiseAbs().maxCoeff() > 0.20) ? (0.20 / dql.cwiseAbs().maxCoeff()) : 1.0;
        for (int j = 0; j < 4; ++j) {
          if (dof_free[j]) {
            q(q_idx[j]) = std::clamp(q(q_idx[j]) + sc * dql(j),
                                     binding_.q_lower(q_idx[j]), binding_.q_upper(q_idx[j]));
          }
        }
      }
    }

    // Strict independent final verification
    binding_.plant->SetPositions(ctx_.get(), q);
    double max_pe = 0.0, max_oe = 0.0;
    for (int arm = 0; arm < 2; ++arm) {
      if (!query.arms[arm].controlled) continue;
      const Pose T_hand = hand_frames_[arm]->CalcPoseInWorld(*ctx_);
      const Eigen::Vector3d& p_goal = override_pos ? (*override_pos)[arm] : query.arms[arm].position;
      max_pe = std::max(max_pe, (p_goal - T_hand.p).norm());
      max_oe = std::max(max_oe, planner_detail::rotationLogSO3(
          query.arms[arm].rotation * T_hand.R.matrix().transpose()).norm());
    }
    const ClearanceReport cr = clearance_.evaluate(
        *binding_.plant, *ctx_, {true, true}, true,
        {query.arms[0].controlled, query.arms[1].controlled});
    const Eigen::Vector4d tf = torsoFeatureAtContext();

    out.q = q;
    out.max_pos_err = max_pe;
    out.max_ori_err = max_oe;
    out.min_clearance = cr.min_signed_distance;
    out.com_margin = cr.com_margin_m;
    out.task_converged = (max_pe <= cfg_.pos_tol_m && max_oe <= cfg_.ori_tol_rad);
    out.collision_free = (cr.min_signed_distance >= req_clearance);
    out.com_supported = (cr.com_margin_m >= cfg_.com_min_margin_m);
    out.workspace_violation = torsoWorkspaceViolation(tf);
    out.workspace_ok = (out.workspace_violation <= 2.0e-3);
    if (tracked_wy_excess > 0.05) {
      out.intent_ok = false;
    }
    if (enforce_waist_intent_box) {
      const bool x_ok = !query.waist_intent_x_valid ||
          std::abs(tf(0) - query.waist_intent_x_ref_m) <= query.waist_intent_x_tol_m;
      const bool z_ok = std::abs(tf(1) - query.torso_intent_zpy.x()) <= query.waist_intent_z_tol_m;
      const bool p_ok = std::abs(tf(2) - query.torso_intent_zpy.y()) <= query.waist_intent_pitch_tol_rad;
      out.intent_ok = out.intent_ok && x_ok && z_ok && p_ok;
    }
    out.all_ok = out.task_converged && out.collision_free && out.com_supported &&
                 out.workspace_ok && out.intent_ok;
    return out;
  }

  bool verifyContinuousPath(const PlannerQuery& query,
                            const Eigen::VectorXd& q_goal,
                            double* min_path_clearance) {
    const int N = std::max(2, cfg_.path_samples);
    const Eigen::Vector3d b0 = extractBase(query.q_curr);
    const Eigen::Vector3d b1 = extractBase(q_goal);
    const double dyaw = planner_detail::wrapAngle(b1.z() - b0.z());
    const auto& world = binding_.plant->world_frame();
    const int nv = binding_.plant->num_velocities();
    Eigen::MatrixXd J_tr(3, nv), J_tr_body(3, nv);

    // Evaluate starting clearance/CoM so a robot already pinned near the chassis can
    // execute a monotonic clearance-increasing escape path instead of deadlocking.
    binding_.plant->SetPositions(ctx_.get(), query.q_curr);
    const ClearanceReport cr_start = clearance_.evaluate(
        *binding_.plant, *ctx_, {true, true}, true,
        {query.arms[0].controlled, query.arms[1].controlled});
    const double sd_start = cr_start.min_signed_distance;
    const double com_start = cr_start.com_margin_m;

    double worst_sd = std::numeric_limits<double>::infinity();
    for (int step = 1; step < N; ++step) {
      const double s = static_cast<double>(step) / static_cast<double>(N);
      const double req_wp_sd = (sd_start < cfg_.path_clearance_margin_m)
          ? std::min(cfg_.path_clearance_margin_m,
                     sd_start - 0.002 + s * (cfg_.path_clearance_margin_m - sd_start + 0.004))
          : cfg_.path_clearance_margin_m;
      const double req_wp_com = (com_start < cfg_.com_min_margin_m - 0.01)
          ? std::min(cfg_.com_min_margin_m - 0.01,
                     com_start - 0.002 + s * ((cfg_.com_min_margin_m - 0.01) - com_start + 0.004))
          : (cfg_.com_min_margin_m - 0.01);

      Eigen::VectorXd q_wp = (1.0 - s) * query.q_curr + s * q_goal;
      q_wp(binding_.base_q_idx[0]) = b0.x() + s * (b1.x() - b0.x());
      q_wp(binding_.base_q_idx[1]) = b0.y() + s * (b1.y() - b0.y());
      q_wp(binding_.base_q_idx[2]) = b0.z() + s * dyaw;
      double wy_wp = 0.0;
      if (computeTrackedWaistYaw(query, q_wp(binding_.base_q_idx[2]), &wy_wp, nullptr)) {
        q_wp(binding_.lower_q_idx[3]) = wy_wp;
      }

      binding_.plant->SetPositions(ctx_.get(), q_wp);
      ClearanceReport cr = clearance_.evaluate(
          *binding_.plant, *ctx_, {true, true}, true,
          {query.arms[0].controlled, query.arms[1].controlled});

      if (cr.min_signed_distance < req_wp_sd) {
        const Eigen::VectorXd q_orig = q_wp;
        for (int proj = 0; proj < 8 && cr.min_signed_distance < cfg_.path_clearance_margin_m; ++proj) {
          Eigen::VectorXd dq_step = Eigen::VectorXd::Zero(q_wp.size());
          for (int arm = 0; arm < 2; ++arm) {
            const auto& c = cr.worst_per_arm[arm];
            if (!c.valid || !c.arm_frame || !c.body_frame ||
                c.signed_distance >= cfg_.path_clearance_margin_m + 0.005) {
              continue;
            }
            binding_.plant->translationJacobian(*ctx_, *c.arm_frame, c.arm_point_local, world, world, &J_tr);
            binding_.plant->translationJacobian(*ctx_, *c.body_frame, c.body_point_local, world, world, &J_tr_body);
            Eigen::VectorXd grad = Eigen::VectorXd::Zero(q_wp.size());
            double g2 = 0.0;
            if (query.arms[arm].controlled) {
              for (int j = 0; j < 7; ++j) {
                const int qi = binding_.arm_q_idx[arm][j];
                const int vi = binding_.arm_v_idx[arm][j];
                const double val = c.normal_world.dot(J_tr.col(vi) - J_tr_body.col(vi));
                grad(qi) = val;
                g2 += val * val;
              }
            }
            if (g2 > 1.0e-8) {
              const double need = (cfg_.path_clearance_margin_m + 0.006) - c.signed_distance;
              dq_step += (std::min(need, 0.05) / (g2 + 0.02)) * grad;
            }
          }
          if (dq_step.cwiseAbs().maxCoeff() < 1.0e-5) break;
          for (int i = 0; i < q_wp.size(); ++i) {
            if (i == binding_.base_q_idx[0] || i == binding_.base_q_idx[1] || i == binding_.base_q_idx[2]) {
              continue;
            }
            const double next = std::clamp(q_wp(i) + dq_step(i),
                                           q_orig(i) - 0.45, q_orig(i) + 0.45);
            q_wp(i) = std::clamp(next, binding_.q_lower(i), binding_.q_upper(i));
          }
          binding_.plant->SetPositions(ctx_.get(), q_wp);
          cr = clearance_.evaluate(
              *binding_.plant, *ctx_, {true, true}, true,
              {query.arms[0].controlled, query.arms[1].controlled});
        }
      }

      worst_sd = std::min(worst_sd, cr.min_signed_distance);
      if (cr.min_signed_distance < req_wp_sd ||
          cr.com_margin_m < req_wp_com) {
        *min_path_clearance = worst_sd;
        return false;
      }
    }
    *min_path_clearance = worst_sd;
    return true;
  }

  bool verifyPregraspApproach(const PlannerQuery& query,
                              const Eigen::Vector3d& base_pose,
                              const Eigen::VectorXd& q_goal,
                              double req_clearance) {
    if (cfg_.approach_pregrasp_lift_m <= 1.0e-4) return true;
    bool has_low = false;
    std::array<Eigen::Vector3d, 2> lifted_pos{{query.arms[0].position, query.arms[1].position}};
    for (int arm = 0; arm < 2; ++arm) {
      if (query.arms[arm].controlled &&
          query.arms[arm].position.z() < cfg_.low_object_height_threshold_m) {
        lifted_pos[arm].z() += cfg_.approach_pregrasp_lift_m;
        has_low = true;
      }
    }
    if (!has_low) return true;
    IkAttempt pre = solve18DofIkFromSeed(
        query, base_pose, q_goal, std::min(req_clearance, cfg_.path_clearance_margin_m),
        &lifted_pos);
    return pre.all_ok;
  }

  FixedEval evaluateAtBasePose(const PlannerQuery& query,
                               const Eigen::Vector3d& base_pose,
                               double req_clearance,
                               bool is_fixed_base_check,
                               int max_seeds,
                               double reach_shrink_m = 0.0,
                               bool skip_workspace_filter = false) {
    FixedEval out;

    if (!skip_workspace_filter && !passesWorkspaceCellsAtBase(query, base_pose, reach_shrink_m)) {
      out.verdict = FixedBaseVerdict::kWorkspaceOutOfReach;
      return out;
    }

    const double det_sd = deterministicWristBaseClearance(query, base_pose);
    const double det_tol_slack = cfg_.pos_tol_m + 0.16 * std::sin(cfg_.ori_tol_rad);
    if (det_sd < req_clearance - det_tol_slack) {
      out.verdict = FixedBaseVerdict::kClearanceBlocked;
      out.min_clearance = det_sd;
      return out;
    }

    std::vector<Eigen::VectorXd> seed_list;
    seed_list.reserve(static_cast<size_t>(max_seeds + 2));
    seed_list.push_back(query.q_curr);
    if (has_prev_feasible_q_ && prev_feasible_q_.size() == query.q_curr.size()) {
      seed_list.push_back(prev_feasible_q_);
    }

    // Build a clean natural front-working arm seed (independent of any transiently
    // lagged or wrist-twisted q_curr during fast hand waving).
    Eigen::VectorXd q_front_arm = binding_.q_neutral;
    if (q_front_arm.size() != query.q_curr.size()) q_front_arm = query.q_curr;
    for (int arm = 0; arm < 2; ++arm) {
      if (!query.arms[arm].controlled) {
        for (int j = 0; j < 7; ++j) {
          const int qi = binding_.arm_q_idx[arm][j];
          q_front_arm(qi) = query.q_curr(qi);
        }
      } else {
        // Natural bent-elbow working pose: shoulder pitch forward, elbow flexed
        const std::array<double, 7> nat{{-0.35, 0.0, 0.0, -0.85, 0.0, 0.0, 0.0}};
        for (int j = 0; j < 7; ++j) {
          const int qi = binding_.arm_q_idx[arm][j];
          q_front_arm(qi) = std::clamp(nat[j], binding_.q_lower(qi), binding_.q_upper(qi));
        }
      }
    }
    if (is_fixed_base_check || query.waist_mode != WaistMode::kFullFollow) {
      // Try clean arm posture at current lower-body pose to escape fast-wave or straight-arm traps
      // (essential for WaistMode::kLocked / kYawOnly candidate poses too!).
      Eigen::VectorXd qs_clean = query.q_curr;
      for (int arm = 0; arm < 2; ++arm) {
        if (!query.arms[arm].controlled) continue;
        for (int j = 0; j < 7; ++j) {
          const int qi = binding_.arm_q_idx[arm][j];
          qs_clean(qi) = q_front_arm(qi);
        }
      }
      seed_list.push_back(qs_clean);
    }

    if (query.waist_mode == WaistMode::kFullFollow && !seeds_.empty()) {
      double min_target_z = std::numeric_limits<double>::infinity();
      for (int arm = 0; arm < 2; ++arm) {
        if (query.arms[arm].controlled) {
          min_target_z = std::min(min_target_z, query.arms[arm].position.z());
        }
      }
      const double desired_torso_z = std::clamp(min_target_z + 0.45, 0.72, 1.05);
      std::vector<size_t> order(seeds_.size());
      for (size_t i = 0; i < seeds_.size(); ++i) order[i] = i;
      std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return std::abs(seeds_[a].torso_z - desired_torso_z) <
               std::abs(seeds_[b].torso_z - desired_torso_z);
      });
      const bool need_crouch_escape =
          !is_fixed_base_check && min_target_z < 0.55 &&
          std::abs(query.q_curr(binding_.lower_q_idx[0])) < 0.15;
      int seed_added = 0;
      for (size_t idx : order) {
        // Never allow upright q_curr + prev_feasible_q_ (straight-leg vertical singularity)
        // to starve out folded LowerBodyWorkspaceTable seeds during bend-over floor pickups.
        if (static_cast<int>(seed_list.size()) >= max_seeds && seed_added >= 2) break;
        // Alternate between q_curr arm angles and clean natural bent-elbow arm angles
        Eigen::VectorXd qs = (seed_added % 2 == 0) ? q_front_arm : query.q_curr;
        for (int j = 0; j < 4; ++j) qs(binding_.lower_q_idx[j]) = seeds_[idx].q_lower(j);
        if (need_crouch_escape && seed_added == 0) {
          seed_list.insert(seed_list.begin(), qs);
        } else {
          seed_list.push_back(qs);
        }
        ++seed_added;
      }
    }

    bool any_task_converged = false;
    bool any_clearance_fail = false;
    bool any_path_fail = false;
    bool any_com_fail = false;
    bool any_workspace_fail = false;
    bool any_intent_fail = false;
    double min_ws_violation = std::numeric_limits<double>::infinity();
    double best_err = std::numeric_limits<double>::infinity();
    double best_safe_err = std::numeric_limits<double>::infinity();
    bool has_safe_best = false;
    const bool enforce_fixed_intent = false;

    for (const auto& qs : seed_list) {
      IkAttempt att = solve18DofIkFromSeed(
          query, base_pose, qs, req_clearance, nullptr, enforce_fixed_intent);
      const bool att_safe = att.collision_free && att.com_supported && att.workspace_violation <= 0.020;
      if (att_safe && att.max_pos_err < best_safe_err) {
        best_safe_err = att.max_pos_err;
        has_safe_best = true;
        out.q_sol = att.q;
        out.pos_error = att.max_pos_err;
        out.ori_error = att.max_ori_err;
        out.min_clearance = att.min_clearance;
        out.com_margin = att.com_margin;
        out.workspace_violation = att.workspace_violation;
      } else if (!has_safe_best && att.max_pos_err < best_err) {
        out.q_sol = att.q;
        out.pos_error = att.max_pos_err;
        out.ori_error = att.max_ori_err;
        out.min_clearance = att.min_clearance;
        out.com_margin = att.com_margin;
        out.workspace_violation = att.workspace_violation;
      }
      best_err = std::min(best_err, att.max_pos_err);
      if (att.all_ok) {
        double path_sd = att.min_clearance;
        const bool approach_ok = verifyPregraspApproach(query, base_pose, att.q, req_clearance);
        const bool path_ok = approach_ok && verifyContinuousPath(query, att.q, &path_sd);
        if (path_ok) {
          out.verdict = FixedBaseVerdict::kFeasible;
          out.q_sol = att.q;
          out.pos_error = att.max_pos_err;
          out.ori_error = att.max_ori_err;
          out.min_clearance = std::min(att.min_clearance, path_sd);
          out.com_margin = att.com_margin;
          out.workspace_violation = att.workspace_violation;
          return out;
        }
        any_path_fail = true;
        out.min_clearance = std::min(out.min_clearance, path_sd);
      } else {
        if (att.task_converged) {
          any_task_converged = true;
          min_ws_violation = std::min(min_ws_violation, att.workspace_violation);
        }
        if (!att.collision_free) any_clearance_fail = true;
        if (!att.com_supported) any_com_fail = true;
        if (!att.workspace_ok) any_workspace_fail = true;
        if (!att.intent_ok) any_intent_fail = true;
      }
    }

    const int min_seeds_for_cert =
        (query.waist_mode == WaistMode::kFullFollow) ? std::min(4, max_seeds) : 2;
    if (any_path_fail) {
      out.verdict = FixedBaseVerdict::kPathBlocked;
    } else if (det_sd < req_clearance || (any_task_converged && any_clearance_fail)) {
      out.verdict = FixedBaseVerdict::kClearanceBlocked;
    } else if (any_task_converged && any_com_fail) {
      out.verdict = FixedBaseVerdict::kComUnsupported;
    } else if (any_task_converged && any_intent_fail) {
      out.verdict = FixedBaseVerdict::kJointLimitBlocked;
    } else if (any_task_converged && any_workspace_fail && min_ws_violation > 0.002) {
      out.verdict = FixedBaseVerdict::kJointLimitBlocked;
    } else if (!is_fixed_base_check) {
      out.verdict = FixedBaseVerdict::kJointLimitBlocked;
    } else if (any_clearance_fail && best_err > cfg_.pos_tol_m) {
      out.verdict = FixedBaseVerdict::kClearanceBlocked;
    } else if ((best_err > cfg_.pos_tol_m * 1.5 ||
                (query.currently_relocating && best_err > cfg_.pos_tol_m) ||
                (query.waist_mode != WaistMode::kFullFollow &&
                 (best_err > cfg_.pos_tol_m * 1.15 ||
                  (std::isfinite(out.ori_error) && out.ori_error > cfg_.ori_tol_rad * 1.25)))) &&
               static_cast<int>(seed_list.size()) >= min_seeds_for_cert) {
      out.verdict = FixedBaseVerdict::kJointLimitBlocked;
    } else {
      out.verdict = FixedBaseVerdict::kUncertainHold;
    }
    return out;
  }

  PlannerModelBinding binding_;
  PlannerConfig cfg_;
  LinkClearanceModel clearance_;
  std::unique_ptr<ModelContext> ctx_;
  const Frame* base_frame_{nullptr};
  const Frame* torso_frame_{nullptr};
  std::array<const Frame*, 2> hand_frames_{{nullptr, nullptr}};
  std::array<const Frame*, 2> wrist_frames_{{nullptr, nullptr}};
  std::array<const Frame*, 2> shoulder_frames_{{nullptr, nullptr}};
  std::array<const Frame*, 2> elbow_frames_{{nullptr, nullptr}};

  std::array<Eigen::Vector3d, 2> tcp_to_wrist_p_{};
  std::array<Eigen::Matrix3d, 2> tcp_to_wrist_R_{};
  std::array<Eigen::Vector3d, 2> shoulder_in_torso_{};
  std::array<double, 2> max_arm_reach_{{0.72, 0.72}};

  std::vector<LowerBodyCell> legal_cells_;
  std::vector<LowerBodySeed> seeds_;
  std::vector<CoarseOffset> coarse_offsets_;
  EnvelopeSummary envelope_;

  bool has_prev_feasible_q_{false};
  Eigen::VectorXd prev_feasible_q_;
  bool initialized_{false};
};

}  // namespace velocity_ik
