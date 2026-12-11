#include "orientation_guard.h"
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  using namespace velocity_ik;
  OrientationGuardSettings s;

  // 1. Exact identity for all normal errors <= 0.85 rad (~48.7 deg), even on wrist stop.
  for (double ang : {0.0, 0.05, 0.25, 0.50, 0.80, 0.85}) {
    const Eigen::Vector3d er(ang, 0.0, 0.0);
    const auto r = evaluateOrientationGuard(er, 1.0, s);
    assert(!r.saturated);
    assert((r.effective_error - er).norm() == 0.0);
    assert(r.weight_scale == 1.0);
    assert(r.antipodal_taper == 1.0);
  }

  // 2. C1 continuity right across linear_angle_rad boundary.
  {
    const double eps = 1e-6;
    const auto r0 = evaluateOrientationGuard(Eigen::Vector3d(s.linear_angle_rad, 0, 0), 0.0, s);
    const auto r1 = evaluateOrientationGuard(Eigen::Vector3d(s.linear_angle_rad + eps, 0, 0), 0.0, s);
    const double slope = (r1.effective_error.x() - r0.effective_error.x()) / eps;
    assert(std::abs(slope - 1.0) < 1e-4);
  }

  // 3. Monotonic saturation well below raw error for unreachable wrist pitch (~90..130 deg).
  {
    const auto r90 = evaluateOrientationGuard(Eigen::Vector3d(0, 1.57, 0), 1.0, s);
    const auto r120 = evaluateOrientationGuard(Eigen::Vector3d(0, 2.09, 0), 1.0, s);
    assert(r90.saturated && r120.saturated);
    assert(r90.effective_error.norm() < s.max_effective_angle_rad);
    assert(r120.effective_error.norm() < s.max_effective_angle_rad);
    assert(r120.effective_error.norm() > r90.effective_error.norm());
    assert(std::abs(r90.weight_scale - s.wrist_bound_min_weight_scale) < 1e-9);
  }

  // 4. Antipodal continuity across +/-pi without a flat dead-zone below 180 deg.
  {
    constexpr double kPi = 3.14159265358979323846;
    const auto rpi_p = evaluateOrientationGuard(Eigen::Vector3d(0, 0, kPi), 1.0, s);
    const auto rpi_m = evaluateOrientationGuard(Eigen::Vector3d(0, 0, -kPi), 1.0, s);
    assert(rpi_p.effective_error.norm() == 0.0);
    assert(rpi_m.effective_error.norm() == 0.0);
    // At +/-179 deg (3.124 rad), discontinuity across +/-pi is tiny (< 0.02 rad)
    const auto rp179 = evaluateOrientationGuard(Eigen::Vector3d(0, 0, 3.124), 1.0, s);
    const auto rm179 = evaluateOrientationGuard(Eigen::Vector3d(0, 0, -3.124), 1.0, s);
    assert((rp179.effective_error - rm179.effective_error).norm() < 0.02);
    // At 178 deg (3.106 rad), pull remains strictly non-zero (no flat dead-zone)
    const auto r178 = evaluateOrientationGuard(Eigen::Vector3d(0, 0, 3.106), 0.0, s);
    assert(r178.effective_error.norm() > 1e-3);
    // Still smooth and non-zero at 150 deg (2.618 rad)
    const auto r150 = evaluateOrientationGuard(Eigen::Vector3d(0, 0, 2.618), 0.0, s);
    assert(r150.effective_error.norm() > 0.2 && r150.effective_error.norm() < 1.0);
  }

  // 5. Disabled mode returns exact identity even at extreme errors.
  {
    OrientationGuardSettings off;
    off.enabled = false;
    const Eigen::Vector3d er(0, 2.8, 0);
    const auto r = evaluateOrientationGuard(er, 1.0, off);
    assert(!r.saturated);
    assert((r.effective_error - er).norm() == 0.0);
    assert(r.weight_scale == 1.0);
  }

  std::cout << "orientation_guard_test PASSED\n";
  return 0;
}
