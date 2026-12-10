#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace velocity_ik {

struct OrientationGuardSettings {
  bool enabled{true};
  // Exact identity (effective_error == er, weight_scale == 1.0) below this
  // angle (~48.7 deg), so normal tracking and small-angle linearity tests are
  // bit-for-bit untouched.
  double linear_angle_rad{0.85};
  // C1-smooth tanh asymptote (~65.9 deg) bounding extreme orientation pull.
  double max_effective_angle_rad{1.15};
  // Smooth C1 taper to zero at the exact +/-pi SO(3) antipodal cut locus so
  // crossing 180 deg never causes an axis-flip slam without creating a flat
  // dead-zone below 180 deg during unlock or stationary recovery.
  double antipodal_start_rad{2.45};
  double antipodal_end_rad{3.14159265358979323846};
  // Position-first protection when a wrist joint (J5/J6/J7) is near its bound
  // and orientation remains unreachable (e.g. tilted controller against J7 stop).
  double wrist_bound_weight_start_rad{0.85};
  double wrist_bound_weight_full_rad{1.50};
  double wrist_bound_min_weight_scale{0.20};
  // Mild fallback attenuation for extreme unreachable errors even off wrist stop.
  double extreme_weight_start_rad{1.20};
  double extreme_weight_full_rad{2.20};
  double extreme_min_weight_scale{0.35};
};

struct OrientationGuardResult {
  Eigen::Vector3d effective_error{Eigen::Vector3d::Zero()};
  double weight_scale{1.0};
  double antipodal_taper{1.0};
  bool saturated{false};
};

inline double orientationGuardSmoothStep01(double x) {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

inline OrientationGuardResult evaluateOrientationGuard(
    const Eigen::Vector3d& er, double wrist_bound_pressure,
    const OrientationGuardSettings& settings) {
  OrientationGuardResult out;
  out.effective_error = er;
  if (!settings.enabled || !er.allFinite()) {
    return out;
  }
  const double theta = er.norm();
  if (theta <= settings.linear_angle_rad || theta <= 1e-12) {
    return out;
  }
  out.saturated = true;
  const double excess_cap =
      std::max(settings.max_effective_angle_rad - settings.linear_angle_rad, 1e-6);
  const double theta_sat =
      settings.linear_angle_rad +
      excess_cap * std::tanh((theta - settings.linear_angle_rad) / excess_cap);

  double antipodal_taper = 1.0;
  if (theta > settings.antipodal_start_rad) {
    const double span =
        std::max(settings.antipodal_end_rad - settings.antipodal_start_rad, 1e-6);
    antipodal_taper =
        1.0 - orientationGuardSmoothStep01((theta - settings.antipodal_start_rad) / span);
  }
  out.antipodal_taper = antipodal_taper;
  out.effective_error = er * ((theta_sat * antipodal_taper) / theta);

  double weight_scale = 1.0;
  const double pressure = std::clamp(wrist_bound_pressure, 0.0, 1.0);
  if (pressure > 0.0 && theta > settings.wrist_bound_weight_start_rad) {
    const double span = std::max(
        settings.wrist_bound_weight_full_rad - settings.wrist_bound_weight_start_rad, 1e-6);
    const double u =
        orientationGuardSmoothStep01((theta - settings.wrist_bound_weight_start_rad) / span);
    const double wrist_scale =
        1.0 - pressure * u * (1.0 - settings.wrist_bound_min_weight_scale);
    weight_scale = std::min(weight_scale, wrist_scale);
  }
  if (theta > settings.extreme_weight_start_rad) {
    const double span = std::max(
        settings.extreme_weight_full_rad - settings.extreme_weight_start_rad, 1e-6);
    const double u =
        orientationGuardSmoothStep01((theta - settings.extreme_weight_start_rad) / span);
    const double extreme_scale =
        1.0 - u * (1.0 - settings.extreme_min_weight_scale);
    weight_scale = std::min(weight_scale, extreme_scale);
  }
  out.weight_scale = std::clamp(weight_scale, 0.05, 1.0);
  return out;
}

}  // namespace velocity_ik
