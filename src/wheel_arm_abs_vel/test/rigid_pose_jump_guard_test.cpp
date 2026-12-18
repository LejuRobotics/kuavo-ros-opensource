#include "wheel_arm_abs_vel/rigid_teleop/pose_jump_guard.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace rigid_teleop;

namespace {
void require(bool ok, const char* msg) {
  if (!ok) throw std::runtime_error(msg);
}

Quat expRot(const Vec& r) {
  const double a = r.norm();
  if (a < 1e-12) return Quat::Identity();
  return Quat(Eigen::AngleAxisd(a, r / a)).normalized();
}
}  // namespace

int main() {
  // 1) Zero-latency bit-exact pass-through during aggressive 4.8 m/s & 36 rad/s human motion
  {
    PoseJumpGuard guard;
    Sample s;
    s.p = Vec(0.32, 0.18, 1.05);
    s.q = Quat::Identity();
    const double dt = 0.01;
    for (int k = 0; k < 250; ++k) {
      const double t = k * dt;
      s.v = Vec(2.8 * std::cos(5.0 * t), -2.6 * std::sin(4.0 * t), 2.2 * std::cos(6.0 * t));
      s.w = Vec(18.0 * std::sin(7.0 * t), -20.0 * std::cos(5.0 * t), 22.0 * std::sin(6.0 * t));
      if (k > 0) {
        s.p += s.v * dt;
        s.q = (expRot(s.w * dt) * s.q).normalized();
      }
      const auto res = guard.filter(s, true, t);
      require(k == 0 ? res.status == PoseJumpStatus::kReset
                     : res.status == PoseJumpStatus::kPassThrough,
              "fast voluntary motion must never enter quarantine");
      require((res.sample.p - s.p).norm() == 0.0, "bit-exact position pass-through violated");
      require((res.sample.q.coeffs() - s.q.coeffs()).norm() == 0.0, "bit-exact orientation pass-through violated");
      require((res.sample.v - s.v).norm() == 0.0, "bit-exact linear velocity pass-through violated");
      require((res.sample.w - s.w).norm() == 0.0, "bit-exact angular velocity pass-through violated");
    }
    require(guard.jumpCount() == 0, "jumpCount must remain 0 during fast voluntary motion");
  }

  // 2) Transient 6-frame (60 ms) chest-FOV pure-translation optical teleport -> 0.0 mm twitch + instant snap-back
  {
    PoseJumpGuard guard;
    const double dt = 0.01;
    Sample base;
    base.p = Vec(0.35, -0.22, 0.96);
    base.q = Quat(Eigen::AngleAxisd(0.25, Vec::UnitZ()));
    base.v = Vec(0.05, 0.0, 0.0);
    base.w = Vec::Zero();

    guard.filter(base, true, 0.00);
    guard.filter(base, true, 0.01);

    // Frames 2..7 (60 ms < 100 ms teleport_hold_s): sudden +18 cm optical teleport with 1.5 deg rotation
    for (int k = 2; k <= 7; ++k) {
      Sample glitch = base;
      glitch.p += Vec(0.18, -0.04, 0.02);
      glitch.q = (expRot(Vec(0.0, 0.026, 0.0)) * base.q).normalized();
      glitch.v = Vec(18.0, -4.0, 2.0);
      const auto res = guard.filter(glitch, true, k * dt);
      require(res.status == PoseJumpStatus::kQuarantined, "60 ms optical teleport must stay quarantined");
      require((res.sample.p - base.p).norm() == 0.0, "quarantined output must have 0.0 mm twitch");
      require(res.sample.v.norm() == 0.0 && res.sample.w.norm() == 0.0 && res.twist_zeroed,
              "quarantined output must zero false teleport velocity");
    }

    // Frame 8: Quest SLAM snaps back within 18 mm of real hand pose -> immediate pass-through
    Sample back = base;
    back.p += Vec(0.015, -0.005, 0.0);
    const auto res_back = guard.filter(back, true, 8 * dt);
    require(res_back.status == PoseJumpStatus::kPassThrough, "snap-back must resume kPassThrough immediately");
    require((res_back.sample.p - back.p).norm() == 0.0, "snap-back must be exact raw");
  }

  // 3) Permanent +14 cm & +22 deg SLAM relocalisation -> C1 acceleration-bounded S-curve recovery (zero velocity step!)
  {
    PoseJumpGuardConfig cfg;
    cfg.rejoin_linear_speed_m_s = 0.65;
    cfg.rejoin_linear_accel_m_s2 = 4.5;
    cfg.rejoin_angular_speed_rad_s = 3.0;
    cfg.rejoin_angular_accel_rad_s2 = 22.0;
    PoseJumpGuard guard(cfg);

    const double dt = 0.01;
    Sample s0;
    s0.p = Vec(0.30, 0.20, 1.00);
    s0.q = Quat::Identity();
    guard.filter(s0, true, 0.0);

    Sample shifted = s0;
    shifted.p += Vec(0.12, -0.06, 0.04);  // ~0.14 m jump
    shifted.q = expRot(Vec(0.0, 0.0, 22.0 * M_PI / 180.0));  // > 5 deg -> non-pure-translation, recovers after confirm_frames
    shifted.v.setZero();
    shifted.w.setZero();

    Vec prev_p = s0.p;
    Vec prev_v = Vec::Zero();
    Vec prev_w = Vec::Zero();
    double max_lin_acc = 0.0;
    double max_ang_acc = 0.0;
    double first_rec_speed = -1.0;
    bool saw_recovering = false;
    bool converged = false;

    for (int k = 1; k <= 120; ++k) {
      const auto res = guard.filter(shifted, true, k * dt);
      if (res.status == PoseJumpStatus::kRecovering) {
        saw_recovering = true;
        if (first_rec_speed < 0.0) first_rec_speed = res.sample.v.norm();
        require(((res.sample.p - prev_p) / dt - res.sample.v).norm() < 1.0e-9,
                "C1 recovery v must match exact finite-difference dp/dt");
      }
      const double lin_acc = (res.sample.v - prev_v).norm() / dt;
      const double ang_acc = (res.sample.w - prev_w).norm() / dt;
      max_lin_acc = std::max(max_lin_acc, lin_acc);
      max_ang_acc = std::max(max_ang_acc, ang_acc);
      require(res.sample.v.norm() <= cfg.rejoin_linear_speed_m_s + 1.0e-6, "rejoin linear speed exceeded");
      require(res.sample.w.norm() <= cfg.rejoin_angular_speed_rad_s + 1.0e-6, "rejoin angular speed exceeded");

      prev_p = res.sample.p;
      prev_v = res.sample.v;
      prev_w = res.sample.w;

      if (saw_recovering && res.status == PoseJumpStatus::kPassThrough) {
        require((res.sample.p - shifted.p).norm() == 0.0, "converged pose must match raw bit-identically");
        require(res.sample.q.angularDistance(shifted.q) < 1.0e-12, "converged orientation must match raw");
        converged = true;
        break;
      }
    }
    require(saw_recovering && converged, "permanent relocalisation must recover and converge");
    require(first_rec_speed <= cfg.rejoin_linear_accel_m_s2 * dt + 1.0e-6,
            "first recovery frame must start smoothly from zero velocity (no C0 step)");
    require(max_lin_acc <= cfg.rejoin_linear_accel_m_s2 + 1.0e-4,
            "C1 linear acceleration bound exceeded during recovery");
    require(max_ang_acc <= cfg.rejoin_angular_accel_rad_s2 + 1.0e-3,
            "C1 angular acceleration bound exceeded during recovery");
    std::cout << "PoseJumpGuard C1 recovery OK: first_v=" << first_rec_speed
              << " m/s max_a=" << max_lin_acc << " m/s^2 max_alpha=" << max_ang_acc << " rad/s^2\n";
  }

  // 4) Non-latching gap reset (> max_gap_s) and invalid config rejection
  {
    PoseJumpGuard guard;
    Sample a, b;
    a.p = Vec::Zero();
    b.p = Vec(0.50, 0.40, -0.30);
    guard.filter(a, false, 1.0);
    const auto after_gap = guard.filter(b, false, 1.5);  // 0.50 s > 0.25 s max_gap_s
    require(after_gap.status == PoseJumpStatus::kReset && (after_gap.sample.p - b.p).norm() == 0.0,
            "stream gap > max_gap_s must reset cleanly without latching");

    bool rejected = false;
    try {
      PoseJumpGuardConfig bad;
      bad.rejoin_linear_accel_m_s2 = -1.0;
      PoseJumpGuard g_bad(bad);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    require(rejected, "negative rejoin_linear_accel_m_s2 must be rejected");
  }

  std::cout << "PASS: rigid_pose_jump_guard_test\n";
  return 0;
}
