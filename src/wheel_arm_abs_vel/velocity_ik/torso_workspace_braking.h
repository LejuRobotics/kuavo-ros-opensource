#pragma once

#include "stop_reserve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace velocity_ik {

// Exact 1-D discrete stopping upper bound on next-tick rate w for a coordinate
// with value p, current rate v, guaranteed braking deceleration b (> 0), and
// upper limit upper_pos.
//  - When p <= upper_pos and stopping from w >= 0 is feasible, any w <= U keeps
//    both the 1-step trapezoidal segment and the full discrete braking path
//    <= upper_pos.
//  - When p > upper_pos (already outside), U = min(0, -v) forbids any further
//    outward motion while always permitting inward recovery (w <= 0) and
//    maximal braking via makeConstraintsRecursivelyFeasible.
inline double exactScalarStopVelocityUpper(
    double p, double v, double upper_pos, double b, double dt, double search_hi,
    double min_stop_time = 0.0) {
  if (p > upper_pos) {
    return std::min(0.0, -v);
  }
  const double p1_zero = p + 0.5 * dt * v;
  if (p1_zero > upper_pos) {
    return 2.0 * (upper_pos - p) / dt - v;
  }
  const double hi_init = std::max(0.0, search_hi);
  const double prop_horizon = std::max(0.0, min_stop_time);
  const auto stop_pos = [&](double w) {
    const double p1 = p + 0.5 * dt * (v + w);
    if (w <= 0.0) {
      return p1;
    }
    const double d_accel = discreteStopDistance(w, 0.0, 0.0, b, dt);
    const double d_prop = w * prop_horizon;
    return p1 + std::max(d_accel, d_prop);
  };
  if (stop_pos(hi_init) <= upper_pos) {
    return hi_init;
  }
  double lo = 0.0;
  double hi = hi_init;
  for (int iter = 0; iter < 52; ++iter) {
    const double mid = 0.5 * (lo + hi);
    if (stop_pos(mid) <= upper_pos) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return lo;
}

inline double exactScalarStopVelocityLower(
    double p, double v, double lower_pos, double b, double dt, double search_mag,
    double min_stop_time = 0.0) {
  return -exactScalarStopVelocityUpper(-p, -v, -lower_pos, b, dt, search_mag, min_stop_time);
}

// Coordinated proportional braking state for the 3 coupled planar joints
// (knee, leg, waist_pitch). Scaling (v0, v1, v2) toward zero by a common factor
// alpha in [0, 1) respects every individual joint's acceleration box [lo, hi]
// while keeping opposite-sign nullspace motions (e.g. squatting while holding
// pitch on its cap) at zero pitch leak and terminating all 3 joints together.
struct ProportionalBrakingPlan {
  std::array<double, 3> next_v{0.0, 0.0, 0.0};
  double alpha{0.0};
  double stop_time{0.0};
  int stop_ticks{0};
};

inline ProportionalBrakingPlan computePlanarProportionalBraking(
    const std::array<double, 3>& v,
    const std::array<double, 3>& accel,
    const std::array<double, 3>& box_lo,
    const std::array<double, 3>& box_hi,
    double dt) {
  ProportionalBrakingPlan plan;
  double max_stop_time = 0.0;
  double max_alpha = 0.0;
  int max_ticks = 0;
  for (int j = 0; j < 3; ++j) {
    const double speed = std::abs(v[j]);
    if (speed <= 1.0e-12) {
      continue;
    }
    const double t_stop = speed / accel[j];
    max_stop_time = std::max(max_stop_time, t_stop);
    const int n_j = static_cast<int>(std::ceil(speed / (accel[j] * dt)));
    max_ticks = std::max(max_ticks, n_j);
    const double alpha_accel = std::max(0.0, 1.0 - (accel[j] * dt) / speed);
    // Also respect the actual hard box [box_lo[j], box_hi[j]].
    const double target_zero = std::clamp(0.0, box_lo[j], box_hi[j]);
    double alpha_box = 0.0;
    if (v[j] > 0.0 && target_zero > 0.0) {
      alpha_box = std::min(1.0, target_zero / v[j]);
    } else if (v[j] < 0.0 && target_zero < 0.0) {
      alpha_box = std::min(1.0, target_zero / v[j]);
    }
    max_alpha = std::max({max_alpha, alpha_accel, alpha_box});
  }
  plan.alpha = std::clamp(max_alpha, 0.0, 1.0);
  plan.stop_time = max_stop_time;
  plan.stop_ticks = max_ticks;
  for (int j = 0; j < 3; ++j) {
    plan.next_v[j] = std::clamp(plan.alpha * v[j], box_lo[j], box_hi[j]);
  }
  return plan;
}

// Position of joint j at tick m in [0, N] along the proportional braking
// trajectory starting from (q, v) and stopping linearly in N ticks of dt.
inline double proportionalBrakingJointPosition(
    double q, double v, double dt, int m, int N) {
  if (m <= 0 || N <= 0 || v == 0.0) {
    return q;
  }
  const int clamped = std::min(m, N);
  const double dm = static_cast<double>(clamped);
  const double dN = static_cast<double>(N);
  return q + v * dt * (dm * (2.0 * dN - dm)) / (2.0 * dN);
}

// Sample tick indices along [1, N] to inspect exact FK along the proportional
// braking arc.
inline std::vector<int> buildProportionalCheckpoints(int stop_ticks) {
  std::vector<int> ticks;
  if (stop_ticks <= 0) {
    return ticks;
  }
  ticks.reserve(10);
  ticks.push_back(1);
  constexpr int kSegments = 8;
  for (int s = 1; s < kSegments; ++s) {
    const int sample = (stop_ticks * s) / kSegments;
    if (sample > 1 && sample < stop_ticks) {
      ticks.push_back(sample);
    }
  }
  if (stop_ticks > 1) {
    ticks.push_back(stop_ticks);
  }
  std::sort(ticks.begin(), ticks.end());
  ticks.erase(std::unique(ticks.begin(), ticks.end()), ticks.end());
  return ticks;
}

}  // namespace velocity_ik
