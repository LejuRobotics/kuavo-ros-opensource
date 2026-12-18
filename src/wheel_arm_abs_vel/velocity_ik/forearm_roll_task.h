#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace velocity_ik {
struct ForearmRollSettings {
  bool enabled{false};
  double max_shoulder_roll_assist_rad_s{0.};
  double transient_roll_assist_rad_s{-1.};
  double saturated_roll_weight_scale{.15};
  double position_limit_roll_assist_scale{0.};
  double weight_transition_rad_s{.35};
  double j5_allocation_weight{0.};
  double excess_deadband_rad_s{0.};
  double wrist_pivot_proximal_weight{0.};
  double roll_catchup_j2_weight{0.};
  double roll_catchup_onset_rad_s{1.1};
  double roll_pivot_radius_extension_m{0.};
  double wrist_pivot_radius_m{.22};
  double wrist_pivot_onset_rad_s{.9};
  double wrist_quiet_speed_onset_m_s{0.};
  double wrist_quiet_speed_full_m_s{0.};
  double elbow_quiet_speed_onset_m_s{0.};
  double elbow_quiet_speed_full_m_s{0.};
  double elbow_quiet_error_onset_m{0.};
  double elbow_quiet_error_full_m{0.};
};

inline double rollSmoothStep(double x) {
  const double u = std::clamp(x, 0., 1.);
  return u * u * (3. - 2. * u);
}

struct ProximalRollWeights {
  double pivot{0.};
  double axial_pivot{0.};
  double shoulder_catchup{0.};
};

// Soft preferences in the same QP. A rotating TCP moves even when its wrist
// is fixed. Compare the implied wrist-center speed to the input angular speed.
inline ProximalRollWeights proximalRollWeights(
    const Eigen::Vector3d& linear_ff, const Eigen::Vector3d& angular_ff,
    const Eigen::Vector3d& wrist_to_tcp, const Eigen::Vector3d& roll_axis,
    double roll_feedback, const ForearmRollSettings& settings,
    const Eigen::Vector3d& elbow_linear_ff = Eigen::Vector3d::Zero(),
    const Eigen::Vector3d& elbow_error = Eigen::Vector3d::Zero()) {
  ProximalRollWeights weights;
  const double speed = angular_ff.norm();
  const double onset = settings.wrist_pivot_onset_rad_s;
  if (speed <= onset) return weights;
  const double turning = rollSmoothStep((speed - onset) / onset);
  const double wrist_speed = (linear_ff - angular_ff.cross(wrist_to_tcp)).norm();
  const double radius = wrist_speed / speed;
  const auto pivot = [&](double limit) {
    return turning * rollSmoothStep((limit - radius) / (.5 * limit));
  };
  weights.pivot = settings.wrist_pivot_proximal_weight * pivot(settings.wrist_pivot_radius_m);
  if (settings.roll_pivot_radius_extension_m > 0.) {
    const double fraction = roll_axis.dot(angular_ff) / speed;
    weights.axial_pivot = settings.wrist_pivot_proximal_weight * fraction * fraction *
        pivot(settings.wrist_pivot_radius_m + settings.roll_pivot_radius_extension_m);
  }
  if (settings.wrist_quiet_speed_onset_m_s > 0.) {
    const double full = settings.wrist_quiet_speed_full_m_s > settings.wrist_quiet_speed_onset_m_s
        ? settings.wrist_quiet_speed_full_m_s : 2. * settings.wrist_quiet_speed_onset_m_s;
    const double wrist_quiet = 1. - rollSmoothStep(
        (wrist_speed - settings.wrist_quiet_speed_onset_m_s) / (full - settings.wrist_quiet_speed_onset_m_s));
    weights.pivot *= wrist_quiet;
    weights.axial_pivot *= wrist_quiet;
  }
  // A large unresolved axial orientation error during a turn can recruit J2
  // even when the source wrist center also translates. Keep the position task
  // and its available joints, and discourage using shoulder roll for catch-up.
  const double feedback_onset = settings.roll_catchup_onset_rad_s;
  weights.shoulder_catchup = settings.roll_catchup_j2_weight * turning *
      rollSmoothStep((std::abs(roll_feedback) - feedback_onset) / feedback_onset);
  double elbow_quiet = 1.;
  if (settings.elbow_quiet_speed_onset_m_s > 0.) {
    const double full = settings.elbow_quiet_speed_full_m_s > settings.elbow_quiet_speed_onset_m_s
        ? settings.elbow_quiet_speed_full_m_s : 2. * settings.elbow_quiet_speed_onset_m_s;
    elbow_quiet = std::min(elbow_quiet, 1. - rollSmoothStep(
        (elbow_linear_ff.norm() - settings.elbow_quiet_speed_onset_m_s) / (full - settings.elbow_quiet_speed_onset_m_s)));
  }
  if (settings.elbow_quiet_error_onset_m > 0.) {
    const double full = settings.elbow_quiet_error_full_m > settings.elbow_quiet_error_onset_m
        ? settings.elbow_quiet_error_full_m : 2. * settings.elbow_quiet_error_onset_m;
    elbow_quiet = std::min(elbow_quiet, 1. - rollSmoothStep(
        (elbow_error.norm() - settings.elbow_quiet_error_onset_m) / (full - settings.elbow_quiet_error_onset_m)));
  }
  weights.pivot *= elbow_quiet;
  weights.axial_pivot *= elbow_quiet;
  weights.shoulder_catchup *= elbow_quiet;
  return weights;
}

struct ForearmRollTask {
  Eigen::Vector3d velocity;
  Eigen::Matrix3d sqrt_weight{Eigen::Matrix3d::Identity()};
  bool saturated{false};
  double feasible_joint_speed{0.}, desired_joint_speed{0.}, activation{0.};
};

// The one-step box can exclude zero, especially during reversals. Keep its
// signed braking endpoint. The metric leaves both orthogonal axes unchanged.
inline ForearmRollTask forearmRollTask(const Eigen::Vector3d& velocity,
    const Eigen::Vector3d& column, double lower, double upper,
    double lower_outward_scale, double upper_outward_scale,
    const ForearmRollSettings& settings,
    const Eigen::Vector3d& reference_angular_velocity = Eigen::Vector3d::Zero(),
    double reference_j5_speed = 0.) {
  ForearmRollTask task{velocity};
  const double norm = column.norm();
  if (!settings.enabled || norm <= 1e-6 || lower > upper) return task;
  const Eigen::Vector3d axis = column / norm;
  const double requested = axis.dot(velocity);
  // Only J5's residual demand belongs in its one-step acceleration box.
  const double other = axis.dot(reference_angular_velocity) - norm * reference_j5_speed;
  const double joint_request = requested - other;
  const double lo = norm * lower, hi = norm * upper;
  const double excess = std::max({lo - joint_request, joint_request - hi, 0.});
  if (excess <= settings.excess_deadband_rad_s) return task;

  const bool upper_saturated = joint_request > hi;
  const double outward = upper_saturated ? upper_outward_scale : lower_outward_scale;
  const double pos_lim_assist =
      settings.max_shoulder_roll_assist_rad_s * settings.position_limit_roll_assist_scale;
  const double free_assist = settings.transient_roll_assist_rad_s >= 0.
      ? settings.transient_roll_assist_rad_s
      : settings.max_shoulder_roll_assist_rad_s;
  const double assist = outward * free_assist + (1. - outward) * pos_lim_assist;
  // Same-direction proximal roll has already spent part of the assist budget.
  // Opposite-direction roll can be necessary for translation with a level hand.
  const double direction = upper_saturated ? 1. : -1.;
  const double remaining = std::max(0., assist - std::max(0., direction * other));
  const double command = upper_saturated ? std::min(requested, other + hi + remaining)
                                         : std::max(requested, other + lo - remaining);
  task.activation = rollSmoothStep((excess - settings.excess_deadband_rad_s) / settings.weight_transition_rad_s);
  const double scale = 1. - (1. - settings.saturated_roll_weight_scale) * task.activation;
  task.saturated = true;
  task.desired_joint_speed = joint_request / norm;
  task.feasible_joint_speed = std::clamp(task.desired_joint_speed, lower, upper);
  task.velocity += (command - requested) * axis;
  task.sqrt_weight += (std::sqrt(scale) - 1.) * axis * axis.transpose();
  return task;
}
}  // namespace velocity_ik
