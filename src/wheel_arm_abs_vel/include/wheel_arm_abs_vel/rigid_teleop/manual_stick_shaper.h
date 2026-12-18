#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace rigid_teleop {

struct ManualStickConfig {
  Eigen::Vector3d speed_cap{0.45, 0.30, 0.48};
  double deadzone{0.08};
  // Cubic progressive curve weight in [0, 1]: shaped = (1 - expo) * u + expo * u^3.
  // Gives millimeter docking precision near center while reaching full speed_cap at full tilt.
  double expo{0.65};
  // Swerve-friendly XY axial assist: when pushing strongly along X or Y, suppress minor
  // unintentional cross-axis thumb drift below deadband_ratio (smoothly ramps to full diagonal
  // over [deadband_ratio, full_ratio]) so 4-wheel swerve pods stay aligned on straight drives.
  double axial_deadband_ratio{0.35};
  double axial_full_ratio{0.60};
  double axial_primary_min{0.20};
  // dt-based exponential smoothing time constants (seconds). Deceleration glides smoothly to
  // zero on stick release instead of snapping to 0 in a single frame and slamming chassis brakes.
  double tau_rise_s{0.095};
  double tau_fall_s{0.075};
  double stop_snap_threshold{0.005};
};

class ManualStickShaper {
 public:
  ManualStickShaper() = default;
  explicit ManualStickShaper(const ManualStickConfig& cfg) { setConfig(cfg); }

  void setConfig(const ManualStickConfig& cfg) {
    if (!(cfg.speed_cap.allFinite() && cfg.speed_cap.minCoeff() > 0.0 &&
          std::isfinite(cfg.deadzone) && cfg.deadzone >= 0.0 && cfg.deadzone < 1.0 &&
          std::isfinite(cfg.expo) && cfg.expo >= 0.0 && cfg.expo <= 1.0 &&
          std::isfinite(cfg.axial_deadband_ratio) && cfg.axial_deadband_ratio >= 0.0 &&
          std::isfinite(cfg.axial_full_ratio) && cfg.axial_full_ratio >= cfg.axial_deadband_ratio &&
          std::isfinite(cfg.tau_rise_s) && cfg.tau_rise_s >= 0.0 &&
          std::isfinite(cfg.tau_fall_s) && cfg.tau_fall_s >= 0.0)) {
      throw std::invalid_argument("invalid ManualStickConfig");
    }
    cfg_ = cfg;
  }

  const ManualStickConfig& config() const { return cfg_; }
  const Eigen::Vector3d& normalizedState() const { return filtered_; }

  void reset() { filtered_.setZero(); }

  Eigen::Vector3d shapeRawNormalized(const std::array<double, 3>& raw) const {
    Eigen::Vector3d u = Eigen::Vector3d::Zero();
    const double dz = cfg_.deadzone;
    const double inv_span = 1.0 / std::max(1.0 - dz, 1.0e-6);
    for (int axis = 0; axis < 3; ++axis) {
      const double r = std::isfinite(raw[axis]) ? std::clamp(raw[axis], -1.0, 1.0) : 0.0;
      const double mag = std::abs(r);
      if (mag > dz) {
        const double lin = std::clamp((mag - dz) * inv_span, 0.0, 1.0);
        u[axis] = std::copysign(lin, r);
      }
    }

    // Swerve-friendly XY cross-axis bleed suppression with C1 cubic smoothstep transition.
    if (cfg_.axial_deadband_ratio > 1.0e-6) {
      const double ax = std::abs(u.x());
      const double ay = std::abs(u.y());
      auto smoothGain = [&](double minor, double major) -> double {
        if (major < cfg_.axial_primary_min || minor <= 0.0) return 1.0;
        const double ratio = minor / major;
        if (ratio <= cfg_.axial_deadband_ratio) return 0.0;
        if (ratio >= cfg_.axial_full_ratio) return 1.0;
        const double span = std::max(cfg_.axial_full_ratio - cfg_.axial_deadband_ratio, 1.0e-6);
        const double t = std::clamp((ratio - cfg_.axial_deadband_ratio) / span, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
      };
      if (ax >= ay) {
        u.y() *= smoothGain(ay, ax);
      } else {
        u.x() *= smoothGain(ax, ay);
      }
    }

    // Progressive cubic response curve on each axis.
    Eigen::Vector3d shaped = Eigen::Vector3d::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      const double a = std::abs(u[axis]);
      if (a > 0.0) {
        const double curved = (1.0 - cfg_.expo) * a + cfg_.expo * a * a * a;
        shaped[axis] = std::copysign(curved, u[axis]);
      }
    }
    return shaped;
  }

  Eigen::Vector3d step(const std::array<double, 3>& raw, double dt) {
    const double eff_dt = (std::isfinite(dt) && dt > 1.0e-4) ? std::clamp(dt, 1.0e-4, 0.1) : (1.0 / 90.0);
    const Eigen::Vector3d target = shapeRawNormalized(raw);
    for (int axis = 0; axis < 3; ++axis) {
      const double t = target[axis];
      const double cur = filtered_[axis];
      const bool decelerating = (std::abs(t) < std::abs(cur)) || (t * cur < -1.0e-9);
      const double tau = decelerating ? cfg_.tau_fall_s : cfg_.tau_rise_s;
      if (tau <= 1.0e-5) {
        filtered_[axis] = t;
      } else {
        const double alpha = -std::expm1(-eff_dt / tau);
        filtered_[axis] = cur + alpha * (t - cur);
      }
      if (t == 0.0 && std::abs(filtered_[axis]) < cfg_.stop_snap_threshold) {
        filtered_[axis] = 0.0;
      }
    }
    return filtered_.cwiseProduct(cfg_.speed_cap);
  }

 private:
  ManualStickConfig cfg_;
  Eigen::Vector3d filtered_{Eigen::Vector3d::Zero()};
};

}  // namespace rigid_teleop
