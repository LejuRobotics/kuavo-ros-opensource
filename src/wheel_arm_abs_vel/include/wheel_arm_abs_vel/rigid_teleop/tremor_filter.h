#pragma once

#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rigid_teleop {

struct HandTremorFilterConfig {
  bool enabled = false;
  // Position 1-Euro + physiological tremor envelope parameters
  double pos_min_cutoff_hz = 1.5;          // Stationary cutoff (suppresses 3-12 Hz hand tremor & 20 Hz beat)
  double pos_beta = 48.0;                  // Speed gain [Hz / (m/s)]
  double pos_d_cutoff_hz = 1.2;            // Net velocity LPF cutoff (cancels zero-mean tremor oscillation)
  double pos_speed_deadband_m_s = 0.018;   // Net drift speed deadband [m/s]
  double pos_tremor_radius_m = 0.0055;     // Fast-breakout innovation envelope radius [m]
  // Orientation SO(3) 1-Euro + physiological wrist tremor envelope parameters
  double ori_min_cutoff_hz = 1.4;          // Stationary wrist orientation cutoff [Hz]
  double ori_beta = 14.0;                  // Angular speed gain [Hz / (rad/s)]
  double ori_d_cutoff_hz = 1.2;            // Net angular velocity LPF cutoff [Hz]
  double ori_speed_deadband_rad_s = 0.14;  // Net angular speed deadband (~8 deg/s) [rad/s]
  double ori_tremor_radius_rad = 1.6 * M_PI / 180.0;  // Fast-breakout orientation envelope [rad]
  // Shared dynamic ceiling & smooth IMU twist feedforward gating
  double max_cutoff_hz = 24.0;
  double vel_gate_full_m_s = 0.055;        // Full linear twist FF above 5.5 cm/s
  double ang_vel_gate_full_rad_s = 0.38;   // Full angular twist FF above ~22 deg/s

  void validate() const {
    if (!(std::isfinite(pos_min_cutoff_hz) && pos_min_cutoff_hz >= 0.3 &&
          std::isfinite(ori_min_cutoff_hz) && ori_min_cutoff_hz >= 0.3 &&
          std::isfinite(max_cutoff_hz) && max_cutoff_hz >= std::max(pos_min_cutoff_hz, ori_min_cutoff_hz) &&
          max_cutoff_hz <= 60.0 &&
          std::isfinite(pos_beta) && pos_beta >= 0.0 &&
          std::isfinite(ori_beta) && ori_beta >= 0.0 &&
          std::isfinite(pos_d_cutoff_hz) && pos_d_cutoff_hz > 0.1 &&
          std::isfinite(ori_d_cutoff_hz) && ori_d_cutoff_hz > 0.1 &&
          std::isfinite(pos_speed_deadband_m_s) && pos_speed_deadband_m_s >= 0.0 &&
          std::isfinite(ori_speed_deadband_rad_s) && ori_speed_deadband_rad_s >= 0.0 &&
          std::isfinite(pos_tremor_radius_m) && pos_tremor_radius_m > 1e-4 &&
          std::isfinite(ori_tremor_radius_rad) && ori_tremor_radius_rad > 1e-4 &&
          std::isfinite(vel_gate_full_m_s) && vel_gate_full_m_s > pos_speed_deadband_m_s &&
          std::isfinite(ang_vel_gate_full_rad_s) && ang_vel_gate_full_rad_s > ori_speed_deadband_rad_s)) {
      throw std::invalid_argument("invalid HandTremorFilterConfig parameters");
    }
  }
};

class HandTremorFilter {
 public:
  explicit HandTremorFilter(const HandTremorFilterConfig& cfg = {}) : cfg_(cfg) {}

  void setConfig(const HandTremorFilterConfig& cfg) {
    cfg.validate();
    cfg_ = cfg;
    reset();
  }

  const HandTremorFilterConfig& config() const { return cfg_; }

  void reset() {
    initialized_ = false;
    p_.setZero();
    prev_raw_p_.setZero();
    q_ = Quat::Identity();
    prev_raw_q_ = Quat::Identity();
    v_hat_.setZero();
    w_hat_.setZero();
    v_lpf_.setZero();
    w_lpf_.setZero();
    last_pos_cutoff_hz_ = cfg_.pos_min_cutoff_hz;
    last_ori_cutoff_hz_ = cfg_.ori_min_cutoff_hz;
  }

  double lastPosCutoffHz() const { return last_pos_cutoff_hz_; }
  double lastOriCutoffHz() const { return last_ori_cutoff_hz_; }

  Sample filter(const Sample& raw, bool twist_valid, double dt) {
    if (!cfg_.enabled) return raw;
    const Quat q_in = raw.q.normalized();
    if (!initialized_ || !(std::isfinite(dt) && dt > 1.0e-5 && dt <= 0.20)) {
      initialized_ = true;
      p_ = raw.p;
      prev_raw_p_ = raw.p;
      q_ = q_in;
      prev_raw_q_ = q_in;
      v_hat_.setZero();
      w_hat_.setZero();
      v_lpf_ = twist_valid ? raw.v : Vec::Zero();
      w_lpf_ = twist_valid ? raw.w : Vec::Zero();
      last_pos_cutoff_hz_ = cfg_.pos_min_cutoff_hz;
      last_ori_cutoff_hz_ = cfg_.ori_min_cutoff_hz;
      Sample out;
      out.p = p_;
      out.q = q_;
      // Gate initial stationary IMU noise on first frame using raw twist magnitude
      const double g_p0 = twist_valid ? smoothGate(raw.v.norm(), cfg_.pos_speed_deadband_m_s, cfg_.vel_gate_full_m_s) : 0.0;
      const double g_o0 = twist_valid ? smoothGate(raw.w.norm(), cfg_.ori_speed_deadband_rad_s, cfg_.ang_vel_gate_full_rad_s) : 0.0;
      out.v = g_p0 * v_lpf_;
      out.w = g_o0 * w_lpf_;
      return out;
    }

    // 1. Position 1-Euro filter with zero-mean-canceling raw derivative LPF + fast breakout envelope
    Vec v_raw_diff = (raw.p - prev_raw_p_) / dt;
    const double v_raw_norm = v_raw_diff.norm();
    if (v_raw_norm > 5.0) v_raw_diff *= (5.0 / v_raw_norm);
    const double a_d_pos = lpfAlpha(cfg_.pos_d_cutoff_hz, dt);
    v_hat_ = a_d_pos * v_raw_diff + (1.0 - a_d_pos) * v_hat_;

    // C^inf smooth open-loop 1-Euro speed law (zero feedback stick-slip, zero deadband corner harmonics)
    const double v_spd = v_hat_.norm();
    const double v_eff = (v_spd * v_spd) / std::max(v_spd + cfg_.pos_speed_deadband_m_s, 1.0e-6);
    const double fc_pos = std::clamp(cfg_.pos_min_cutoff_hz + cfg_.pos_beta * v_eff,
                                     cfg_.pos_min_cutoff_hz, cfg_.max_cutoff_hz);
    last_pos_cutoff_hz_ = fc_pos;
    const double a_pos = lpfAlpha(fc_pos, dt);
    p_ = a_pos * raw.p + (1.0 - a_pos) * p_;
    prev_raw_p_ = raw.p;

    // 2. Orientation SO(3) 1-Euro filter with geodesic raw angular velocity LPF + fast breakout envelope
    Quat q_raw_aligned = q_in;
    if (prev_raw_q_.coeffs().dot(q_raw_aligned.coeffs()) < 0.0) {
      q_raw_aligned.coeffs() *= -1.0;
    }
    Quat dq_raw = q_raw_aligned * prev_raw_q_.conjugate();
    if (dq_raw.w() < 0.0) dq_raw.coeffs() *= -1.0;
    const Eigen::AngleAxisd aa_raw(dq_raw);
    Vec w_raw_diff = Vec::Zero();
    if (std::isfinite(aa_raw.angle()) && aa_raw.axis().allFinite() && aa_raw.angle() > 1.0e-12) {
      const double rate = std::min(aa_raw.angle() / dt, 18.0);
      w_raw_diff = aa_raw.axis() * rate;
    }
    const double a_d_ori = lpfAlpha(cfg_.ori_d_cutoff_hz, dt);
    w_hat_ = a_d_ori * w_raw_diff + (1.0 - a_d_ori) * w_hat_;

    const double w_spd = w_hat_.norm();
    const double w_eff = (w_spd * w_spd) / std::max(w_spd + cfg_.ori_speed_deadband_rad_s, 1.0e-6);
    const double fc_ori = std::clamp(cfg_.ori_min_cutoff_hz + cfg_.ori_beta * w_eff,
                                     cfg_.ori_min_cutoff_hz, cfg_.max_cutoff_hz);
    last_ori_cutoff_hz_ = fc_ori;
    const double a_ori = lpfAlpha(fc_ori, dt);
    Quat q_target = q_in;
    if (q_.coeffs().dot(q_target.coeffs()) < 0.0) q_target.coeffs() *= -1.0;
    q_ = q_.slerp(a_ori, q_target).normalized();
    prev_raw_q_ = q_raw_aligned;

    // 3. Smooth IMU velocity feedforward filtering & physiological tremor quiet gate
    Sample out;
    out.p = p_;
    out.q = q_;
    if (twist_valid) {
      v_lpf_ = a_pos * raw.v + (1.0 - a_pos) * v_lpf_;
      w_lpf_ = a_ori * raw.w + (1.0 - a_ori) * w_lpf_;
      const double g_pos = smoothGate(v_spd, cfg_.pos_speed_deadband_m_s, cfg_.vel_gate_full_m_s);
      const double g_ori = smoothGate(w_spd, cfg_.ori_speed_deadband_rad_s, cfg_.ang_vel_gate_full_rad_s);
      out.v = g_pos * v_lpf_;
      out.w = g_ori * w_lpf_;
    } else {
      v_lpf_.setZero();
      w_lpf_.setZero();
      out.v.setZero();
      out.w.setZero();
    }
    return out;
  }

 private:
  static double lpfAlpha(double cutoff_hz, double dt) {
    const double tau = 1.0 / (2.0 * M_PI * std::max(cutoff_hz, 1.0e-3));
    return dt / (tau + dt);
  }

  static double smoothStep(double u) {
    const double x = std::clamp(u, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
  }

  static double smoothGate(double val, double lo, double hi) {
    if (val <= lo) return 0.0;
    if (val >= hi) return 1.0;
    return smoothStep((val - lo) / std::max(hi - lo, 1.0e-6));
  }

  HandTremorFilterConfig cfg_;
  bool initialized_ = false;
  Vec p_ = Vec::Zero();
  Vec prev_raw_p_ = Vec::Zero();
  Quat q_ = Quat::Identity();
  Quat prev_raw_q_ = Quat::Identity();
  Vec v_hat_ = Vec::Zero();
  Vec w_hat_ = Vec::Zero();
  Vec v_lpf_ = Vec::Zero();
  Vec w_lpf_ = Vec::Zero();
  double last_pos_cutoff_hz_ = 1.5;
  double last_ori_cutoff_hz_ = 1.4;
};

}  // namespace rigid_teleop
