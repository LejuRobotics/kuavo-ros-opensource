#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace velocity_ik {

struct WristMarginAllocationSettings {
  bool enabled{false};
  // Proximal-only SEW swivel blending when J5/J6/J7 approaches its safe envelope.
  // Acting strictly through J_swivel (which has zero columns on J5/J6/J7) guarantees
  // zero backward drag on wrist joints even when elbow clearance or joint bounds bind.
  double swivel_margin_weight{0.020};
  double swivel_margin_gain{3.5};
  double swivel_margin_max_speed_rad_s{1.8};
  double swivel_coupling_damping{0.15};
  double sigma_min_onset{0.015};
  double sigma_min_full{0.045};
  // Safe-envelope approach thresholds (fraction of half-span from safe bound;
  // 0.0 = at safe bound, 1.0 = at safe center).
  double wrist_j67_approach_ratio{0.30};
  double wrist_j5_approach_ratio{0.25};
  double proximal_approach_ratio{0.25};
  double wrist_j67_gradient_weight{1.0};
  double wrist_j5_gradient_weight{0.55};
  double proximal_gradient_weight{0.45};
  // Smooth release of proximalRollWeights when J6/J7 nears limit or non-axial error grows.
  double proximal_release_margin_full{0.25};
  double proximal_release_margin_zero{0.02};
  double proximal_release_non_axial_onset_rad{0.30};
  double proximal_release_non_axial_full_rad{0.50};
  // Smoothly damp wrist-margin swivel push before hitting the torso clearance barrier (CBF).
  double clearance_gate_zero_m{0.020};
  double clearance_gate_full_m{0.045};

  void validate() const {
    for (const double x : {
             swivel_margin_weight, swivel_margin_gain, swivel_margin_max_speed_rad_s,
             swivel_coupling_damping, sigma_min_onset, sigma_min_full,
             wrist_j67_approach_ratio, wrist_j5_approach_ratio, proximal_approach_ratio,
             wrist_j67_gradient_weight, wrist_j5_gradient_weight,
             proximal_gradient_weight, proximal_release_margin_full,
             proximal_release_margin_zero, proximal_release_non_axial_onset_rad,
             proximal_release_non_axial_full_rad,
             clearance_gate_zero_m, clearance_gate_full_m}) {
      if (!std::isfinite(x) || x < 0.0) {
        throw std::invalid_argument("non-finite or negative wrist_margin_allocation parameter");
      }
    }
    if (swivel_coupling_damping <= 0.0 ||
        sigma_min_full <= sigma_min_onset ||
        wrist_j67_approach_ratio <= 0.0 || wrist_j67_approach_ratio > 1.0 ||
        wrist_j5_approach_ratio <= 0.0 || wrist_j5_approach_ratio > 1.0 ||
        proximal_approach_ratio <= 0.0 || proximal_approach_ratio > 1.0 ||
        proximal_release_margin_full <= proximal_release_margin_zero ||
        proximal_release_margin_full > 1.0 ||
        proximal_release_non_axial_full_rad <= proximal_release_non_axial_onset_rad ||
        clearance_gate_full_m <= clearance_gate_zero_m) {
      throw std::invalid_argument("invalid wrist_margin_allocation range");
    }
  }
};

struct WristMarginAllocationResult {
  // Smooth [0, 1] scale multiplying proximalRollWeights (1 = full lock, 0 = released).
  double proximal_lock_scale{1.0};
  // Overall wrist limit urgency in [0, 1] used to blend natural droop -> margin swivel.
  double wrist_urgency{0.0};
  // Singularity admission in [0, 1] for nullspace-derived swivel velocity.
  double sigma_admit{0.0};
  // Signed projection n^T g_margin along the caller's unit arm nullspace vector n.
  double nullspace_margin_dot{0.0};
  Eigen::Matrix<double, 7, 1> unit_null_direction{Eigen::Matrix<double, 7, 1>::Zero()};
  Eigen::Matrix<double, 7, 1> margin_gradient{Eigen::Matrix<double, 7, 1>::Zero()};
};

inline double wristMarginSmoothStep01(double x) {
  const double u = std::clamp(x, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

inline double wristMarginJointSafeRatio(
    double q, double safe_center, double safe_lower, double safe_upper) {
  const double lower_span = std::max(safe_center - safe_lower, 1.0e-6);
  const double upper_span = std::max(safe_upper - safe_center, 1.0e-6);
  return std::min((q - safe_lower) / lower_span, (safe_upper - q) / upper_span);
}

// Computes smooth [0, 1] release scale for proximalRollWeights when J6/J7 nears
// its safe envelope or when non-axial hand orientation error grows (which J5
// cannot resolve on its own).
inline double proximalRollReleaseScale(
    const Eigen::Matrix<double, 7, 1>& q_arm,
    const Eigen::Matrix<double, 7, 1>& safe_center,
    const Eigen::Matrix<double, 7, 1>& safe_lower,
    const Eigen::Matrix<double, 7, 1>& safe_upper,
    double non_axial_ori_error_rad,
    const WristMarginAllocationSettings& settings) {
  if (!settings.enabled) return 1.0;
  const double m_j6 = wristMarginJointSafeRatio(q_arm(5), safe_center(5), safe_lower(5), safe_upper(5));
  const double m_j7 = wristMarginJointSafeRatio(q_arm(6), safe_center(6), safe_lower(6), safe_upper(6));
  const double min_j67 = std::min(m_j6, m_j7);
  const double margin_gate = wristMarginSmoothStep01(
      (min_j67 - settings.proximal_release_margin_zero) /
      (settings.proximal_release_margin_full - settings.proximal_release_margin_zero));
  const double err_gate = 1.0 - wristMarginSmoothStep01(
      (std::abs(non_axial_ori_error_rad) - settings.proximal_release_non_axial_onset_rad) /
      (settings.proximal_release_non_axial_full_rad - settings.proximal_release_non_axial_onset_rad));
  return margin_gate * err_gate;
}

inline WristMarginAllocationResult computeWristMarginAllocation(
    const Eigen::Matrix<double, 7, 1>& q_arm,
    const Eigen::Matrix<double, 7, 1>& safe_center,
    const Eigen::Matrix<double, 7, 1>& safe_lower,
    const Eigen::Matrix<double, 7, 1>& safe_upper,
    const Eigen::Matrix<double, 7, 1>& null_direction,
    double sigma_min,
    double non_axial_ori_error_rad,
    const WristMarginAllocationSettings& settings) {
  WristMarginAllocationResult out;
  if (!settings.enabled) return out;

  out.proximal_lock_scale = proximalRollReleaseScale(
      q_arm, safe_center, safe_lower, safe_upper, non_axial_ori_error_rad, settings);

  double act_j5 = 0.0;
  double act_j6 = 0.0;
  double act_j7 = 0.0;
  for (int j = 0; j < 7; ++j) {
    const double lower_span = std::max(safe_center(j) - safe_lower(j), 1.0e-6);
    const double upper_span = std::max(safe_upper(j) - safe_center(j), 1.0e-6);
    const double lower_ratio = (q_arm(j) - safe_lower(j)) / lower_span;
    const double upper_ratio = (safe_upper(j) - q_arm(j)) / upper_span;
    const double approach = j >= 5 ? settings.wrist_j67_approach_ratio
                                   : (j == 4 ? settings.wrist_j5_approach_ratio
                                             : settings.proximal_approach_ratio);
    const double weight = j >= 5 ? settings.wrist_j67_gradient_weight
                                 : (j == 4 ? settings.wrist_j5_gradient_weight
                                           : settings.proximal_gradient_weight);
    const double act_lo = wristMarginSmoothStep01((approach - lower_ratio) / approach);
    const double act_hi = wristMarginSmoothStep01((approach - upper_ratio) / approach);
    out.margin_gradient(j) = weight * (act_lo - act_hi);
    const double act = std::max(act_lo, act_hi);
    if (j == 4) act_j5 = act;
    else if (j == 5) act_j6 = act;
    else if (j == 6) act_j7 = act;
  }

  out.wrist_urgency = std::clamp(std::max({act_j6, act_j7, 0.7 * act_j5}), 0.0, 1.0);
  out.sigma_admit = wristMarginSmoothStep01(
      (sigma_min - settings.sigma_min_onset) /
      (settings.sigma_min_full - settings.sigma_min_onset));
  const double n_norm = null_direction.norm();
  if (n_norm > 1.0e-6) {
    out.unit_null_direction = null_direction / n_norm;
    out.nullspace_margin_dot = out.unit_null_direction.dot(out.margin_gradient);
  }
  return out;
}

// Projects the exact 1-DOF arm nullspace wrist-margin direction onto the proximal
// elbow swivel angle psi (whose Jacobian j_swivel_arm is zero on J5/J6/J7).
// Because both gamma = j_swivel_arm^T n and n^T g_margin flip sign when n -> -n,
// the resulting desired swivel velocity is C-infinity smooth and strictly sign-invariant.
inline double swivelWristMarginVelocity(
    const Eigen::Matrix<double, 7, 1>& j_swivel_arm,
    const WristMarginAllocationResult& allocation,
    const WristMarginAllocationSettings& settings) {
  if (!settings.enabled || allocation.wrist_urgency <= 0.0 || allocation.sigma_admit <= 0.0) {
    return 0.0;
  }
  const double gamma = j_swivel_arm.dot(allocation.unit_null_direction);
  const double eps = settings.swivel_coupling_damping;
  const double smooth_sign = gamma / std::sqrt(gamma * gamma + eps * eps);
  return std::clamp(
      allocation.sigma_admit * settings.swivel_margin_gain *
          smooth_sign * allocation.nullspace_margin_dot,
      -settings.swivel_margin_max_speed_rad_s,
      settings.swivel_margin_max_speed_rad_s);
}

// Smooth [0, 1] clearance gate so wrist-margin swivel push smoothly backs off
// before pressing the elbow against the torso collision clearance barrier (CBF).
inline double wristMarginClearanceGate(
    double arm_clearance_m, const WristMarginAllocationSettings& settings) {
  if (!settings.enabled || !std::isfinite(arm_clearance_m)) return 1.0;
  return wristMarginSmoothStep01(
      (arm_clearance_m - settings.clearance_gate_zero_m) /
      (settings.clearance_gate_full_m - settings.clearance_gate_zero_m));
}

}  // namespace velocity_ik
