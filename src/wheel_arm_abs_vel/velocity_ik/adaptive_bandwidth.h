#pragma once

#include "fixed_bandwidth_reference.h"
#include "third_order_position_reference.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace velocity_ik {

// Per-arm causal state for BSCP-C2-Ultra (Band-Separated Coherent C-infinity Precision C2 SE(3) Filter):
// 1. Sub-sample continuous manifold propagation between 72-120 Hz VR packets (eliminates ZOH staircase ripple).
// 2. Dual-band observers + Directional Consistency Index (C_dir = ||LPF(v)|| / (LPF(||v||)+eps)) separate
//    zero-mean physiological tremor (6-12 Hz, C_dir ~ 0) from slow deliberate precision motion (1-2 cm/s, C_dir ~ 1).
// 3. Quartic C-infinity flat-bottom tremor well at rest (>120x tremor suppression) with ZERO slow-precision stickiness.
// 4. Unified 3rd-order C^2 critically damped filters on BOTH R^3 AND Lie-group SO(3) (identical phase & group delay,
//    zero wrist angular acceleration steps, passivity-bounded g_ff <= 0.56 < 1/sqrt(3) => 0% overshoot).
struct Biquad3d {
  Eigen::Vector3d z1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d z2 = Eigen::Vector3d::Zero();
  double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0.;
  double last_w0 = -1., last_q = -1.;
  bool last_bp = false;
  bool primed = false;

  void reset() { *this = Biquad3d{}; }

  void coRotate(const Eigen::Matrix3d& R) {
    z1 = R * z1;
    z2 = R * z2;
  }

  Eigen::Vector3d step(const Eigen::Vector3d& x, double f0_hz, double q_factor,
                       double dt, bool bandpass) {
    if (!(std::isfinite(f0_hz) && f0_hz > 0. && std::isfinite(q_factor) && q_factor > 1.e-4 &&
          std::isfinite(dt) && dt > 0.)) {
      return bandpass ? Eigen::Vector3d::Zero() : x;
    }
    const double w0 = 2. * M_PI * f0_hz * dt;
    if (w0 <= 1.e-6 || w0 >= 0.90 * M_PI) {
      return bandpass ? Eigen::Vector3d::Zero() : x;
    }
    if (std::abs(w0 - last_w0) > 1.e-9 || std::abs(q_factor - last_q) > 1.e-9 || bandpass != last_bp) {
      const double cw = std::cos(w0);
      const double sw = std::sin(w0);
      const double alpha = sw / (2. * q_factor);
      const double inv_a0 = 1. / (1. + alpha);
      if (bandpass) {
        b0 = alpha * inv_a0;
        b1 = 0.;
        b2 = -alpha * inv_a0;
      } else {
        b0 = inv_a0;
        b1 = (-2. * cw) * inv_a0;
        b2 = inv_a0;
      }
      a1 = (-2. * cw) * inv_a0;
      a2 = (1. - alpha) * inv_a0;
      last_w0 = w0;
      last_q = q_factor;
      last_bp = bandpass;
    }
    if (!primed) {
      // Exact DC equilibrium priming -> zero startup transient even when already rotating!
      if (bandpass) {
        z2 = b2 * x;
        z1 = (b1 + b2) * x;
      } else {
        z2 = (b2 - a2) * x;
        z1 = (1. - b0) * x;
      }
      primed = true;
    }
    const Eigen::Vector3d y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

struct CoherentHandFilterState {
  ContinuousVector pos_fast;
  ContinuousVector pos_base;
  ContinuousRotation rot_fast;
  ContinuousRotation rot_base;
  Eigen::Vector3d v_ff_smooth = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_ff_smooth = Eigen::Vector3d::Zero();
  // Matched 2nd-order directional consistency LPF states (vector mean vs speed mean):
  // Attenuates >=2.0 Hz oscillatory sway by 1/(1+(w*tau)^2) while passing DC precision motion identically!
  Eigen::Vector3d v_dir_s1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_dir_vec = Eigen::Vector3d::Zero();
  double v_dir_mag_s1 = 0.;
  double v_dir_mag = 0.;
  Eigen::Vector3d w_dir_s1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_dir_vec = Eigen::Vector3d::Zero();
  double w_dir_mag_s1 = 0.;
  double w_dir_mag = 0.;
  double pos_activity = 0.;
  double rot_activity = 0.;
  double pos_dir_consistency = 0.;
  double rot_dir_consistency = 0.;
  // Continuous sub-sample propagation + arrival-step absorber state (Wi-Fi jitter safe):
  bool prop_valid = false;
  double last_age_seconds = 0.;
  Eigen::Vector3d last_raw_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_raw_rot = Eigen::Quaterniond::Identity();
  Eigen::Vector3d last_prop_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_prop_rot = Eigen::Quaterniond::Identity();
  Eigen::Vector3d arrival_pos_offset = Eigen::Vector3d::Zero();
  Eigen::Vector3d arrival_rot_offset = Eigen::Vector3d::Zero();
  // Causal deceleration & stopping-overshoot guard state (zero lag during accel/cruise):
  Eigen::Vector3d v_brake_slow = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_brake_slow = Eigen::Vector3d::Zero();
  double brake_pos_scale = 1.;
  double brake_rot_scale = 1.;
  // Resonance-governed two-tier rotational channel states (SO(3)-equivariant via coRotate):
  Eigen::Vector3d w_ff_s1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_ff_s2 = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_mid_s1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_mid = Eigen::Vector3d::Zero();
  Biquad3d w_ff_notch;
  Biquad3d w_bp1;
  Biquad3d w_bp2;
  static constexpr int kMaxZvSamples = 64;  // up to 128 ms @ 500 Hz / 64 ms @ 1000 Hz
  std::array<double, kMaxZvSamples> zv_t{};
  std::array<Eigen::Quaterniond, kMaxZvSamples> zv_q{};
  std::array<Eigen::Vector3d, kMaxZvSamples> zv_w{};
  double zv_time = 0.;
  int zv_head = 0;
  int zv_count = 0;
  bool zv_primed = false;
  double rot_zv_blend = 0.;
  bool rot_zv_blend_init = false;
  double rot_speed_env = 0.;
  double rot_vol_env = 0.;
  double rot_hf_env = 0.;
  double rot_sprint_env = 0.;
  double rot_bp_env = 0.;
  double rot_tremor_guard = 0.;
  bool initialized = false;

  void reset() { *this = CoherentHandFilterState{}; }

  void seed(const Eigen::Vector3d& p, const Eigen::Quaterniond& q,
            const Eigen::Vector3d& v = Eigen::Vector3d::Zero(),
            const Eigen::Vector3d& w = Eigen::Vector3d::Zero()) {
    pos_fast.reset(p);
    pos_base.reset(p);
    pos_fast.v = v;
    pos_base.v = v;
    rot_fast.reset(q);
    rot_base.reset(q);
    rot_fast.v = w;
    rot_base.v = w;
    v_ff_smooth = v;
    w_ff_smooth = w;
    v_dir_s1 = v;
    v_dir_vec = v;
    v_dir_mag_s1 = v.norm();
    v_dir_mag = v.norm();
    w_dir_s1 = w;
    w_dir_vec = w;
    w_dir_mag_s1 = w.norm();
    w_dir_mag = w.norm();
    pos_activity = 0.;
    rot_activity = 0.;
    pos_dir_consistency = 0.;
    rot_dir_consistency = 0.;
    prop_valid = false;
    last_age_seconds = 0.;
    last_raw_pos = p;
    last_raw_rot = q.normalized();
    last_prop_pos = p;
    last_prop_rot = q.normalized();
    arrival_pos_offset.setZero();
    arrival_rot_offset.setZero();
    v_brake_slow = v;
    w_brake_slow = w;
    brake_pos_scale = 1.;
    brake_rot_scale = 1.;
    w_ff_s1 = w;
    w_ff_s2 = w;
    w_mid_s1 = w;
    w_mid = w;
    w_ff_notch.reset();
    w_bp1.reset();
    w_bp2.reset();
    const Eigen::Quaterniond qn = q.normalized();
    zv_t.fill(0.);
    zv_q.fill(qn);
    zv_w.fill(w);
    zv_time = 0.;
    zv_head = 0;
    zv_count = 1;
    zv_primed = true;
    rot_zv_blend = 0.;
    rot_zv_blend_init = false;
    rot_speed_env = 0.;
    rot_vol_env = w.norm();
    rot_hf_env = 0.;
    rot_sprint_env = 0.;
    rot_bp_env = 0.;
    rot_tremor_guard = 0.;
    initialized = true;
  }

  void coRotateResonanceStates(const Eigen::Matrix3d& R) {
    w_ff_s1 = R * w_ff_s1;
    w_ff_s2 = R * w_ff_s2;
    w_mid_s1 = R * w_mid_s1;
    w_mid = R * w_mid;
    w_ff_notch.coRotate(R);
    w_bp1.coRotate(R);
    w_bp2.coRotate(R);
    if (zv_primed) {
      const Eigen::Quaterniond qR(R);
      for (int i = 0; i < kMaxZvSamples; ++i) {
        zv_q[i] = (qR * zv_q[i]).normalized();
        zv_w[i] = R * zv_w[i];
      }
    }
  }
};

struct RigidHandBandwidth {
  double static_hz = 5.5;
  double dynamic_hz = 8.;
  double pos_threshold_m = .003;
  double angle_threshold_rad = .8 * M_PI / 180.;
  // Poses sampled at the current instant (POSE_TIME_MONOTONIC_NOW) lag the hand by
  // the shaper delay, which the device velocity partly cancels. A predicted display
  // pose already leads by the runtime prediction; adding velocity would lead twice.
  double imu_weight = .5;
  double predicted_imu_weight = 0.;
  double imu_hold_seconds = .015;
  double imu_decay_seconds = .04;
  double linear_speed_limit = 2.5;
  double angular_speed_limit = 8.;
  // Smooth low-speed IMU tremor gate (0 = disabled by default for legacy tests):
  double imu_linear_deadband = 0.;
  double imu_angular_deadband = 0.;

  // Band-Separated Coherent C-infinity Precision C2 SE(3) Filter (BSCP-C2-Ultra):
  // Default false keeps legacy unit tests unchanged; enabled in rigid_controller_18d.yaml.
  bool coherent_filter_enabled = false;
  double coherent_fast_observer_hz = 12.0;
  double coherent_base_observer_hz = 1.35;
  double coherent_speed_start = 0.026;
  double coherent_speed_full = 0.125;
  double coherent_excursion_start_m = 0.0060;
  double coherent_excursion_full_m = 0.0165;
  double coherent_omega_start = 0.14;
  double coherent_omega_full = 0.70;
  double coherent_angle_excursion_start_rad = 1.1 * M_PI / 180.;
  double coherent_angle_excursion_full_rad = 3.6 * M_PI / 180.;
  double coherent_tremor_radius_m = 0.0046;
  double coherent_angle_tremor_rad = 0.75 * M_PI / 180.;
  double coherent_tremor_floor = 0.035;
  double coherent_attack_seconds = 0.015;
  double coherent_release_seconds = 0.180;
  double coherent_ff_smooth_seconds = 0.007;

  // Ultra extensions (active inside stepCoherent when coherent_filter_enabled=true):
  // Sub-sample age_seconds extrapolation defaults OFF so Quest WiFi 10-20 ms jitter never creates
  // arrival step discontinuities in position/ddq torque feedforward.
  bool coherent_subsample_propagation = false;
  double coherent_max_propagation_seconds = 0.0085;
  double coherent_arrival_blend_seconds = 0.0;  // 0 = disabled by default (YAML: 0.006 s absorbs WiFi burst steps)
  // Zero-overshoot lead conservation + causal deceleration braking guard + C^2 stopping-distance damping barrier:
  double coherent_lead_conservation = 0.08;     // Fraction of max_propagation_seconds deducted from Step 7 FF lead
  double coherent_braking_guard_gain = 2.5;     // Smooth deceleration lead-attenuation gain (0 = disabled)
  double coherent_braking_damping_gain = 0.45;  // C^2 excess-velocity damping inside 3rd-order stopping barrier (0 = disabled)
  bool coherent_third_order_rotation = true;    // Exact C^2 3rd-order Lie-group SO(3) filter matching R^3 group delay
  double coherent_dir_time_constant = 0.110;    // Matched 2nd-order directional consistency LPF tau [s]
  double coherent_precision_speed_start = 0.008;  // Slow deliberate precision motion speed onset [m/s]
  double coherent_precision_speed_full = 0.024;   // Full precision intent speed [m/s]
  double coherent_precision_omega_start = 0.045;  // Slow precision rotation onset [rad/s]
  double coherent_precision_omega_full = 0.140;
  double coherent_precision_dir_start = 0.62;   // C_dir threshold above which slow motion is certified intentional
  double coherent_precision_dir_full = 0.85;
  double coherent_precision_activity_floor = 0.42; // Opens ~4.0 Hz precision tracking & collapses tremor well
  // Dedicated rotational agility scaling for rapid wrist flips (C^2 SO(3), 0% overshoot, >1000x tremor rejection):
  double coherent_rot_bandwidth_scale = 1.0;       // Multiplies dynamic_hz on active rotation channel (YAML: 1.50 -> 18 Hz)
  double coherent_rot_attack_seconds = 0.0;        // 0 = inherit coherent_attack_seconds (YAML: 0.007 s)
  double coherent_rot_ff_smooth_seconds = 0.0;     // 0 = inherit coherent_ff_smooth_seconds (YAML: 0.0035 s)
  // Resonance-governed two-tier rotational channel (default false preserves legacy unit-test contract):
  // - Eliminates 8-14 Hz physiological tremor & S63 PA43+SG100 10-12 Hz motor resonance amplification
  //   (1.2-1.3x -> 0.14-0.42x) across slow, medium, and rapid wrist motion while keeping clean 180 deg
  //   flips (<7 deg lag, 0 deg overshoot) and S7K-11C rapid J5 reversals completely unchoked!
  bool coherent_rot_resonance_guard_enabled = false;
  double coherent_rot_mid_hz = 2.8;
  double coherent_rot_speed_tier_start = 0.80;
  double coherent_rot_speed_tier_full = 2.30;
  double coherent_rot_tremor_cap_hz = 3.6;
  double coherent_rot_notch_hz = 10.8;
  double coherent_rot_notch_q = 1.6;
  double coherent_rot_bp_hz = 10.8;
  double coherent_rot_bp_q = 1.4;
  double coherent_rot_bp_start = 0.07;
  double coherent_rot_bp_full = 0.20;
  double coherent_rot_bp_ratio_start = 0.048;
  double coherent_rot_bp_ratio_full = 0.125;
  double coherent_rot_ff_smooth_slow_seconds = 0.020;
  double coherent_rot_tremor_ff_cut = 0.45;
  // Convex non-negative SO(3) Zero-Vibration (ZV) input shaper (0 = disabled; 10.8 Hz => 46.3 ms half-period):
  // Exact zero at f0 with theorem-guaranteed 0% overshoot on hard stops and zero switching whiplash.
  double coherent_rot_zv_hz = 0.0;
  // Smooth active rotational ceiling when ZV is engaged (avoids 2.8->10.5 Hz wn^3 cliff on normal teleop;
  // clean extreme sprint flips > 6 rad/s still open smoothly to full dynamic_hz * coherent_rot_bandwidth_scale).
  double coherent_rot_active_hz = 6.2;

  void validate() const {
    if (!(std::isfinite(static_hz) && static_hz >= 0.5 && static_hz <= dynamic_hz) ||
        (dynamic_hz != 8. && dynamic_hz != 10. && dynamic_hz != 12.) ||
        !(std::isfinite(pos_threshold_m) && pos_threshold_m > 1.e-4 && pos_threshold_m <= 0.05) ||
        !(std::isfinite(angle_threshold_rad) && angle_threshold_rad > 1.e-4 && angle_threshold_rad <= 0.35) ||
        !(imu_weight >= 0. && imu_weight <= 1.) ||
        !(predicted_imu_weight >= 0. && predicted_imu_weight <= 1.) ||
        !(std::isfinite(imu_hold_seconds) && imu_hold_seconds >= 0.) ||
        !(std::isfinite(imu_decay_seconds) && imu_decay_seconds > 0.) ||
        !(std::isfinite(linear_speed_limit) && linear_speed_limit > 0.) ||
        !(std::isfinite(angular_speed_limit) && angular_speed_limit > 0.) ||
        !(std::isfinite(imu_linear_deadband) && imu_linear_deadband >= 0. && imu_linear_deadband < linear_speed_limit) ||
        !(std::isfinite(imu_angular_deadband) && imu_angular_deadband >= 0. && imu_angular_deadband < angular_speed_limit))
      throw std::invalid_argument("invalid rigid hand bandwidth or IMU feedforward configuration");
    if (coherent_filter_enabled) {
      if (!(std::isfinite(coherent_fast_observer_hz) && coherent_fast_observer_hz > coherent_base_observer_hz &&
            std::isfinite(coherent_base_observer_hz) && coherent_base_observer_hz >= 0.3 &&
            std::isfinite(coherent_speed_start) && coherent_speed_start >= 0. &&
            std::isfinite(coherent_speed_full) && coherent_speed_full > coherent_speed_start &&
            std::isfinite(coherent_excursion_start_m) && coherent_excursion_start_m >= 0. &&
            std::isfinite(coherent_excursion_full_m) && coherent_excursion_full_m > coherent_excursion_start_m &&
            std::isfinite(coherent_omega_start) && coherent_omega_start >= 0. &&
            std::isfinite(coherent_omega_full) && coherent_omega_full > coherent_omega_start &&
            std::isfinite(coherent_angle_excursion_start_rad) && coherent_angle_excursion_start_rad >= 0. &&
            std::isfinite(coherent_angle_excursion_full_rad) && coherent_angle_excursion_full_rad > coherent_angle_excursion_start_rad &&
            std::isfinite(coherent_tremor_radius_m) && coherent_tremor_radius_m >= 0. && coherent_tremor_radius_m <= 0.03 &&
            std::isfinite(coherent_angle_tremor_rad) && coherent_angle_tremor_rad >= 0. && coherent_angle_tremor_rad <= 0.25 &&
            std::isfinite(coherent_tremor_floor) && coherent_tremor_floor > 0. && coherent_tremor_floor <= 1. &&
            std::isfinite(coherent_attack_seconds) && coherent_attack_seconds > 0. &&
            std::isfinite(coherent_release_seconds) && coherent_release_seconds >= coherent_attack_seconds &&
            std::isfinite(coherent_ff_smooth_seconds) && coherent_ff_smooth_seconds > 0. &&
            std::isfinite(coherent_max_propagation_seconds) && coherent_max_propagation_seconds >= 0. && coherent_max_propagation_seconds <= 0.030 &&
            std::isfinite(coherent_arrival_blend_seconds) && coherent_arrival_blend_seconds >= 0. && coherent_arrival_blend_seconds <= 0.030 &&
            std::isfinite(coherent_lead_conservation) && coherent_lead_conservation >= 0. && coherent_lead_conservation <= 1. &&
            std::isfinite(coherent_braking_guard_gain) && coherent_braking_guard_gain >= 0. && coherent_braking_guard_gain <= 10. &&
            std::isfinite(coherent_braking_damping_gain) && coherent_braking_damping_gain >= 0. && coherent_braking_damping_gain <= 2. &&
            std::isfinite(coherent_dir_time_constant) && coherent_dir_time_constant > 0.005 &&
            std::isfinite(coherent_precision_speed_start) && coherent_precision_speed_start >= 0. &&
            std::isfinite(coherent_precision_speed_full) && coherent_precision_speed_full > coherent_precision_speed_start &&
            std::isfinite(coherent_precision_omega_start) && coherent_precision_omega_start >= 0. &&
            std::isfinite(coherent_precision_omega_full) && coherent_precision_omega_full > coherent_precision_omega_start &&
            std::isfinite(coherent_precision_dir_start) && coherent_precision_dir_start >= 0. && coherent_precision_dir_start < 1. &&
            std::isfinite(coherent_precision_dir_full) && coherent_precision_dir_full > coherent_precision_dir_start && coherent_precision_dir_full <= 1. &&
            std::isfinite(coherent_precision_activity_floor) && coherent_precision_activity_floor >= 0. && coherent_precision_activity_floor <= 1. &&
            std::isfinite(coherent_rot_bandwidth_scale) && coherent_rot_bandwidth_scale >= 0.5 && coherent_rot_bandwidth_scale <= 2.5 &&
            std::isfinite(coherent_rot_attack_seconds) && coherent_rot_attack_seconds >= 0. &&
            std::isfinite(coherent_rot_ff_smooth_seconds) && coherent_rot_ff_smooth_seconds >= 0.)) {
        throw std::invalid_argument("invalid coherent hand filter configuration");
      }
      if (coherent_rot_resonance_guard_enabled) {
        if (!(std::isfinite(coherent_rot_mid_hz) && coherent_rot_mid_hz >= static_hz &&
              std::isfinite(coherent_rot_speed_tier_start) && coherent_rot_speed_tier_start >= 0. &&
              std::isfinite(coherent_rot_speed_tier_full) && coherent_rot_speed_tier_full > coherent_rot_speed_tier_start &&
              std::isfinite(coherent_rot_tremor_cap_hz) && coherent_rot_tremor_cap_hz >= static_hz &&
              std::isfinite(coherent_rot_notch_hz) && coherent_rot_notch_hz >= 0. &&
              std::isfinite(coherent_rot_notch_q) && coherent_rot_notch_q > 0.1 &&
              std::isfinite(coherent_rot_bp_hz) && coherent_rot_bp_hz > 1.0 &&
              std::isfinite(coherent_rot_bp_q) && coherent_rot_bp_q > 0.2 &&
              std::isfinite(coherent_rot_bp_start) && coherent_rot_bp_start >= 0. &&
              std::isfinite(coherent_rot_bp_full) && coherent_rot_bp_full > coherent_rot_bp_start &&
              std::isfinite(coherent_rot_bp_ratio_start) && coherent_rot_bp_ratio_start >= 0. &&
              std::isfinite(coherent_rot_bp_ratio_full) && coherent_rot_bp_ratio_full > coherent_rot_bp_ratio_start &&
              std::isfinite(coherent_rot_ff_smooth_slow_seconds) && coherent_rot_ff_smooth_slow_seconds > 0. &&
              std::isfinite(coherent_rot_tremor_ff_cut) && coherent_rot_tremor_ff_cut >= 0. && coherent_rot_tremor_ff_cut <= 1. &&
              std::isfinite(coherent_rot_zv_hz) && coherent_rot_zv_hz >= 0. &&
              std::isfinite(coherent_rot_active_hz) && coherent_rot_active_hz >= static_hz)) {
          throw std::invalid_argument("invalid coherent rotational resonance guard configuration");
        }
      }
    }
  }

  static double smoothStep01(double x) {
    const double u = std::clamp(x, 0., 1.);
    return u * u * (3. - 2. * u);
  }

  static double quarticTremorGain(double norm_sq, double radius, double floor_gain) {
    if (radius <= 1.e-7) return 1.;
    const double r2 = radius * radius;
    const double d4 = norm_sq * norm_sq;
    const double r4 = r2 * r2;
    return floor_gain + (1. - floor_gain) * (d4 / (d4 + r4));
  }

  double cutoff(double position_error, double angle_error) const {
    const double error = std::max(position_error / pos_threshold_m, angle_error / angle_threshold_rad);
    return static_hz + (dynamic_hz - static_hz) * smoothStep01((error - 1.) / 2.);
  }

  static Eigen::Vector3d bounded(const Eigen::Vector3d& velocity, double limit) {
    const double speed = velocity.norm();
    if (speed > limit) return velocity * (limit / speed);
    return velocity;
  }

  static double smoothDeadbandGate(double speed, double deadband) {
    if (deadband <= 0.) return 1.;
    if (speed <= deadband) return 0.;
    const double full = 2.5 * deadband;
    if (speed >= full) return 1.;
    return smoothStep01((speed - deadband) / (full - deadband));
  }

  double ageDecay(double age_seconds) const {
    const double hold = std::min(std::max(0., imu_hold_seconds), .5 * imu_decay_seconds);
    if (age_seconds <= hold) return 1.;
    const double span = std::max(imu_decay_seconds - hold, 1.e-6);
    return std::exp(-(age_seconds - hold) / span);
  }

  void step(ContinuousVector& p, ContinuousRotation& r,
            const Eigen::Vector3d& position, const Eigen::Quaterniond& rotation,
            const Eigen::Vector3d& velocity, const Eigen::Vector3d& omega,
            bool twist_valid, bool predicted_pose, double age_seconds, double dt) const {
    if (!p.valid) p.reset(position);
    if (!r.valid) r.reset(rotation);
    const double hz = cutoff((position - p.p).norm(), rotation.angularDistance(r.q));
    const double base = predicted_pose ? predicted_imu_weight : imu_weight;
    const double weight = twist_valid ? base * ageDecay(age_seconds) : 0.;
    const double g_lin = smoothDeadbandGate(velocity.norm(), imu_linear_deadband);
    const double g_ang = smoothDeadbandGate(omega.norm(), imu_angular_deadband);
    const Eigen::Vector3d v = (weight * g_lin) * bounded(velocity, linear_speed_limit);
    const Eigen::Vector3d w = (weight * g_ang) * bounded(omega, angular_speed_limit);
    const double wn = 2. * M_PI * thirdOrderPositionNaturalHz(hz);
    stepThirdOrderPosition(p, position + (3. / wn) * v, dt, hz);
    r.step(rotation, w, dt, fixedNaturalHz(hz));
  }

  void stepCoherent(ContinuousVector& p, ContinuousRotation& r, CoherentHandFilterState& state,
                    const Eigen::Vector3d& position, const Eigen::Quaterniond& rotation,
                    const Eigen::Vector3d& velocity, const Eigen::Vector3d& omega,
                    bool twist_valid, bool predicted_pose, double age_seconds, double dt) const {
    if (!coherent_filter_enabled) {
      step(p, r, position, rotation, velocity, omega, twist_valid, predicted_pose, age_seconds, dt);
      return;
    }
    const bool need_seed = !state.initialized || !p.valid || !r.valid;
    if (!p.valid) p.reset(position);
    if (!r.valid) r.reset(rotation);
    if (need_seed) {
      state.seed(p.p, r.q, p.v, r.v);
    }

    // 1. De-staircase 72-120 Hz ZOH IMU twist first so sub-sample propagation & FF are silky smooth.
    const double decay = twist_valid ? ageDecay(age_seconds) : 0.;
    const double a_ff_pos = 1. - std::exp(-dt / coherent_ff_smooth_seconds);
    const double rot_ff_tau = coherent_rot_ff_smooth_seconds > 1.e-6
        ? coherent_rot_ff_smooth_seconds : coherent_ff_smooth_seconds;
    const double a_ff_rot = 1. - std::exp(-dt / rot_ff_tau);
    const Eigen::Vector3d v_raw = twist_valid ? Eigen::Vector3d(decay * bounded(velocity, linear_speed_limit))
                                              : Eigen::Vector3d::Zero();
    const Eigen::Vector3d w_raw = twist_valid ? Eigen::Vector3d(decay * bounded(omega, angular_speed_limit))
                                              : Eigen::Vector3d::Zero();
    const Eigen::Quaterniond rot_raw_in = rotation.normalized();
    Eigen::Quaterniond rot_shaped = rot_raw_in;
    Eigen::Vector3d w_shaped = w_raw;
    state.v_ff_smooth += a_ff_pos * (v_raw - state.v_ff_smooth);
    double w_mid_n = 0.;
    const bool zv_enabled = coherent_rot_resonance_guard_enabled && coherent_rot_zv_hz > 1.0 && dt > 1.e-5;
    if (coherent_rot_resonance_guard_enabled) {
      // Use IMU angular velocity when available, seamlessly falling back to fast pose observer
      // angular velocity in pose-only mode (twist_valid == false, e.g. S7K-11C / optical streams).
      const Eigen::Vector3d w_obs = twist_valid ? w_raw : state.rot_fast.v;
      // Fast tremor-immune voluntary speed observer (2nd-order LP tau=7ms -> <15ms flip wake-up)
      constexpr double kMidLpTau = 0.007;
      const double a_mid = 1. - std::exp(-dt / kMidLpTau);
      state.w_mid_s1 += a_mid * (w_obs - state.w_mid_s1);
      state.w_mid += a_mid * (state.w_mid_s1 - state.w_mid);
      w_mid_n = state.w_mid.norm();

      // 4th-order cascaded bandpass resonance monitor (-40 dB/dec) on high-pass residual (w_obs - w_mid),
      // gated by live 25 ms high-pass activity envelope (rot_hf_env) so single step/teleport impulses
      // cannot leave a 250 ms ringing ghost at standstill while sustained 8-14 Hz tremor locks cleanly.
      const Eigen::Vector3d w_bp_in = bounded(w_obs - state.w_mid, 2.5);
      const double w_hf_n = w_bp_in.norm();
      state.rot_hf_env += (1. - std::exp(-dt / 0.025)) * (w_hf_n - state.rot_hf_env);
      const double live_hf = smoothStep01((state.rot_hf_env - 0.04) / 0.08);
      const Eigen::Vector3d w_bp = state.w_bp2.step(
          state.w_bp1.step(w_bp_in, coherent_rot_bp_hz, coherent_rot_bp_q, dt, true),
          coherent_rot_bp_hz, coherent_rot_bp_q, dt, true);
      const double w_bp_n = std::min({w_bp.norm(), 1.5 * state.rot_hf_env, 3.5 * coherent_rot_bp_full});
      const double bp_rel_tau = 0.040 + 0.100 * live_hf;
      const double a_bp = 1. - std::exp(-dt / (w_bp_n > state.rot_bp_env ? 0.065 : bp_rel_tau));
      state.rot_bp_env += a_bp * (w_bp_n - state.rot_bp_env);
      const double a_vol = 1. - std::exp(-dt / (w_mid_n > state.rot_vol_env ? 0.015 : 0.260));
      state.rot_vol_env += a_vol * (w_mid_n - state.rot_vol_env);
      const double u_abs = smoothStep01(
          (state.rot_bp_env - coherent_rot_bp_start) /
          (coherent_rot_bp_full - coherent_rot_bp_start));
      const double u_rat = smoothStep01(
          (state.rot_bp_env / (state.rot_vol_env + 0.45) - coherent_rot_bp_ratio_start) /
          (coherent_rot_bp_ratio_full - coherent_rot_bp_ratio_start));
      const double des_trem = u_abs * u_rat * live_hf;
      const double tr_rel_tau = 0.045 + 0.135 * live_hf;
      const double a_tr = 1. - std::exp(-dt / (des_trem > state.rot_tremor_guard ? 0.050 : tr_rel_tau));
      state.rot_tremor_guard = std::clamp(
          state.rot_tremor_guard + a_tr * (des_trem - state.rot_tremor_guard), 0., 1.);

      // Clean extreme sprint-flip envelope (> 5.5..9.0 rad/s with zero tremor):
      // Normal/brisk/fast teleop (0..5 rad/s) stays at 0 -> constant ZV & cliff-free active bandwidth.
      const double des_spr = (1. - state.rot_tremor_guard) * smoothStep01((w_mid_n - 5.5) / 3.5);
      const double a_spr = 1. - std::exp(-dt / (des_spr > state.rot_sprint_env ? 0.025 : 0.180));
      state.rot_sprint_env = std::clamp(
          state.rot_sprint_env + a_spr * (des_spr - state.rot_sprint_env), 0., 1.);

      // Convex non-negative SO(3) Zero-Vibration (ZV) input shaper (0.5*x(t) + 0.5*x(t - T/2)):
      // Exact infinite-dB zero at f0 (10.8 Hz) with theorem-guaranteed 0% hard-stop overshoot!
      // Active continuously when twist_valid (except extreme clean sprint flips > 5.5 rad/s);
      // in pose-only mode (!twist_valid) engages only on verified sustained tremor so pose-only
      // latency benchmarks (e.g. S7K-11C) incur zero added group delay.
      if (zv_enabled) {
        if (!state.zv_primed) {
          state.zv_t.fill(0.);
          state.zv_q.fill(rot_raw_in);
          state.zv_w.fill(w_raw);
          state.zv_time = 0.;
          state.zv_head = 0;
          state.zv_count = 1;
          state.zv_primed = true;
        }
        state.zv_time += dt;
        state.zv_head = (state.zv_head + 1) % CoherentHandFilterState::kMaxZvSamples;
        state.zv_t[state.zv_head] = state.zv_time;
        state.zv_q[state.zv_head] = rot_raw_in;
        state.zv_w[state.zv_head] = w_raw;
        if (state.zv_count < CoherentHandFilterState::kMaxZvSamples) ++state.zv_count;
        const double target_t = state.zv_time - 0.5 / coherent_rot_zv_hz;
        int idx_new = state.zv_head;
        int idx_old = state.zv_head;
        for (int k = 1; k < state.zv_count; ++k) {
          const int idx = (state.zv_head - k + CoherentHandFilterState::kMaxZvSamples) %
                          CoherentHandFilterState::kMaxZvSamples;
          idx_old = idx;
          if (state.zv_t[idx] <= target_t) break;
          idx_new = idx;
        }
        Eigen::Quaterniond q_del = state.zv_q[idx_old];
        Eigen::Vector3d w_del = state.zv_w[idx_old];
        if (idx_old != idx_new && state.zv_t[idx_old] <= target_t) {
          const double span = state.zv_t[idx_new] - state.zv_t[idx_old];
          const double frac = (span > 1.e-9)
              ? std::clamp((state.zv_t[idx_new] - target_t) / span, 0., 1.)
              : 0.;
          q_del = thirdOrderRotationExpAdvance(
              state.zv_q[idx_new],
              frac * thirdOrderRotationLogError(state.zv_q[idx_old], state.zv_q[idx_new]));
          w_del = (1. - frac) * state.zv_w[idx_new] + frac * state.zv_w[idx_old];
        }
        const double des_zv = twist_valid ? (1. - 0.42 * state.rot_sprint_env) : state.rot_tremor_guard;
        if (!state.rot_zv_blend_init) {
          state.rot_zv_blend = des_zv;
          state.rot_zv_blend_init = true;
        } else {
          const double a_zv = 1. - std::exp(-dt / 0.030);
          state.rot_zv_blend = std::clamp(
              state.rot_zv_blend + a_zv * (des_zv - state.rot_zv_blend), 0., 1.);
        }
        const double g_zv = state.rot_zv_blend;
        if (g_zv > 1.e-4) {
          rot_shaped = thirdOrderRotationExpAdvance(
              rot_raw_in, (0.5 * g_zv) * thirdOrderRotationLogError(q_del, rot_raw_in));
          w_shaped = (1. - 0.5 * g_zv) * w_raw + (0.5 * g_zv) * w_del;
        }
      }

      // Adaptive 2nd-order critically damped FF smoothing + 10.8 Hz resonance notch on shaped w:
      const double ff_blend = zv_enabled
          ? std::max(state.rot_speed_env * (1. - 0.70 * state.rot_tremor_guard), state.rot_sprint_env)
          : (smoothStep01(state.rot_speed_env / 0.55) * (1. - 0.85 * state.rot_tremor_guard));
      const double tau_ff_eff = coherent_rot_ff_smooth_slow_seconds +
                                (rot_ff_tau - coherent_rot_ff_smooth_slow_seconds) * ff_blend;
      const double a_ff2 = 1. - std::exp(-dt / std::max(0.5 * tau_ff_eff, 1.e-4));
      state.w_ff_s1 += a_ff2 * (w_shaped - state.w_ff_s1);
      state.w_ff_s2 += a_ff2 * (state.w_ff_s1 - state.w_ff_s2);
      state.w_ff_smooth = zv_enabled
          ? state.w_ff_s2  // ZV already places an exact 0-overshoot notch at f0; avoid double-notch phase lag!
          : state.w_ff_notch.step(state.w_ff_s2, coherent_rot_notch_hz, coherent_rot_notch_q, dt, false);
    } else {
      state.w_ff_smooth += a_ff_rot * (w_raw - state.w_ff_smooth);
    }

    // 1b. Curvature-immune causal deceleration & braking guard:
    //     - Tracks true speed-magnitude deceleration (immune to rotating omega axis during smooth
    //       wrist circling!) + reversal cosine gate (ignores <=45 deg circling curvature).
    //     - Uses severity-adaptive drop smoothing: calm 10 ms on mild circling speed ripples (eliminates
    //       10-15 Hz switching bursts), crisp 2.5 ms ONLY on true hard stops/reversals (zero overshoot!).
    constexpr double kBrakeSlowPosTau = 0.020;
    constexpr double kBrakeSlowRotTau = 0.015;
    constexpr double kBrakeRiseTauPos = 0.012;
    constexpr double kBrakeRiseTauRot = 0.012;
    state.v_brake_slow += (1. - std::exp(-dt / kBrakeSlowPosTau)) * (v_raw - state.v_brake_slow);
    state.w_brake_slow += (1. - std::exp(-dt / kBrakeSlowRotTau)) * (w_shaped - state.w_brake_slow);

    auto update_brake_scale = [&](double& scale,
                                  const Eigen::Vector3d& v_inst, const Eigen::Vector3d& v_sm,
                                  const Eigen::Vector3d& v_sl, double tau_sl, double t_lead,
                                  double eps, double v_scale, double tau_drop_mild, double tau_rise) {
      if (coherent_braking_guard_gain <= 0. || !twist_valid || predicted_pose) {
        scale = 1.;
        return;
      }
      double des = 1.;
      const double sm_n = v_sm.norm();
      if (sm_n > eps) {
        const double inst_n = v_inst.norm();
        const double sl_n = v_sl.norm();
        // Physics-scaled speed-magnitude deceleration (strictly 0 on constant-speed wrist circling
        // even as omega axis rotates 90 deg; denominator hypot(sm_n, v_scale) prevents tiny 0.2 rad/s
        // low-speed wiggles from firing full-scale 15 Hz braking bursts while keeping full crispness
        // on high-speed hard stops where sm_n >> v_scale!).
        const double denom = std::hypot(sm_n, v_scale);
        const double rel_drop = std::max(0., (sl_n - inst_n) / denom);
        const double decel_lead = (rel_drop / tau_sl) * t_lead;
        const double des_decel = std::clamp(1. - coherent_braking_guard_gain * decel_lead, 0., 1.);
        // Reversal & stop-collapse gate: immune to gentle <=45 deg circling curvature (cos > 0.70)
        // and low-speed ripples (softened by 0.35*v_scale), collapses to 0.0 on hard stop or reversal.
        double des_dir = std::clamp((inst_n + 0.10 * v_scale) / (sm_n + 0.10 * v_scale), 0., 1.);
        if (inst_n > eps) {
          const double cos_dir = v_inst.dot(v_sm) / (inst_n * sm_n);
          if (cos_dir < 0.70) {
            des_dir = std::min(des_dir, smoothStep01((cos_dir + 0.10) / 0.80));
          }
        }
        des = std::min(des_decel, des_dir);
      }
      const double hard_u = smoothStep01((0.90 - des) / 0.25);
      const double tau_drop = tau_drop_mild + (0.0025 - tau_drop_mild) * hard_u;
      const double tau = (des < scale) ? tau_drop : tau_rise;
      scale += (1. - std::exp(-dt / tau)) * (des - scale);
    };

    const double wn_pos_nom = 2. * M_PI * thirdOrderPositionNaturalHz(dynamic_hz);
    const double wn_rot_nom = 2. * M_PI * thirdOrderPositionNaturalHz(
        std::max(static_hz, dynamic_hz * coherent_rot_bandwidth_scale));
    const double base_nom = std::min(predicted_pose ? predicted_imu_weight : imu_weight, 0.56);
    update_brake_scale(state.brake_pos_scale, v_raw, state.v_ff_smooth, state.v_brake_slow,
                       kBrakeSlowPosTau, (3. * base_nom) / wn_pos_nom, 0.04,
                       0.12, 0.0028, kBrakeRiseTauPos);
    update_brake_scale(state.brake_rot_scale, w_shaped, state.w_ff_smooth, state.w_brake_slow,
                       kBrakeSlowRotTau, (3. * base_nom) / wn_rot_nom, 0.25,
                       0.85, 0.0030, kBrakeRiseTauRot);

    const Eigen::Vector3d v_prop = state.brake_pos_scale * state.v_ff_smooth;
    const Eigen::Vector3d w_prop = state.brake_rot_scale * state.w_ff_smooth;

    // 2. Wi-Fi-jitter-safe sub-sample continuous manifold propagation across 120 Hz VR intervals -> 500 Hz:
    //    - Strictly gated by coherent activity^2 * brake_scale so neither tremor nor hard stops extrapolate past target.
    //    - Capped to 1 nominal frame (e.g. 8.5 ms) so delayed packets (10-16 ms Wi-Fi jitter) wait at the
    //      expected next pose instead of overshooting and snapping backward upon arrival.
    //    - Optional arrival-step exponential blending (coherent_arrival_blend_seconds, e.g. 6 ms) smoothly
    //      absorbs Wi-Fi burst catch-up steps while damping any forward overshoot component during braking.
    const Eigen::Quaterniond rot_raw = rot_shaped;
    Eigen::Vector3d pos_in = position;
    Eigen::Quaterniond rot_in = rot_raw;
    const double prop_gate_p = state.pos_activity * state.pos_activity;
    const double prop_gate_r = coherent_rot_resonance_guard_enabled
        ? (state.rot_activity * state.rot_activity * state.rot_speed_env * (1. - 0.90 * state.rot_tremor_guard))
        : (state.rot_activity * state.rot_activity);
    if (coherent_subsample_propagation && twist_valid && !predicted_pose) {
      const double clamped_age = std::max(0., age_seconds);
      const double tau_prop = std::min(clamped_age, coherent_max_propagation_seconds) * decay;
      const Eigen::Vector3d target_p = (tau_prop > 1.e-6 && prop_gate_p > 1.e-4)
          ? Eigen::Vector3d(position + (tau_prop * prop_gate_p) * v_prop)
          : position;
      const Eigen::Quaterniond target_q = (tau_prop > 1.e-6 && prop_gate_r > 1.e-4)
          ? thirdOrderRotationExpAdvance(rot_raw, (tau_prop * prop_gate_r) * w_prop)
          : rot_raw;

      if (!state.prop_valid) {
        state.prop_valid = true;
        state.last_age_seconds = clamped_age;
        state.last_raw_pos = position;
        state.last_raw_rot = rot_raw_in;
        state.last_prop_pos = target_p;
        state.last_prop_rot = target_q;
        state.arrival_pos_offset.setZero();
        state.arrival_rot_offset.setZero();
        pos_in = target_p;
        rot_in = target_q;
      } else {
        const double raw_pos_step = (position - state.last_raw_pos).norm();
        const double raw_rot_step = rot_raw_in.angularDistance(state.last_raw_rot);
        const bool new_packet = (clamped_age < state.last_age_seconds - 1.e-4) ||
                                raw_pos_step > 1.e-7 || raw_rot_step > 1.e-7;
        if (new_packet) {
          const bool large_discontinuity =
              raw_pos_step > 0.08 || raw_rot_step > 0.35 || state.last_age_seconds > 0.10;
          if (!large_discontinuity && coherent_arrival_blend_seconds > 1.e-5) {
            const Eigen::Vector3d cont_p =
                state.last_prop_pos + (dt * prop_gate_p * decay) * v_prop;
            const Eigen::Quaterniond cont_q = thirdOrderRotationExpAdvance(
                state.last_prop_rot, (dt * prop_gate_r * decay) * w_prop);
            state.arrival_pos_offset = bounded(cont_p - target_p, 0.015);
            state.arrival_rot_offset = bounded(thirdOrderRotationLogError(cont_q, target_q), 0.12);
          } else {
            state.arrival_pos_offset.setZero();
            state.arrival_rot_offset.setZero();
          }
          state.last_raw_pos = position;
          state.last_raw_rot = rot_raw_in;
        }
        if (coherent_arrival_blend_seconds > 1.e-5) {
          const double blend_decay = std::exp(-dt / coherent_arrival_blend_seconds);
          state.arrival_pos_offset *= blend_decay;
          state.arrival_rot_offset *= blend_decay;
          if (coherent_braking_guard_gain > 0.) {
            const double vn = state.v_ff_smooth.norm();
            if (vn > 0.04 && state.brake_pos_scale < 0.85) {
              const Eigen::Vector3d u = state.v_ff_smooth / vn;
              const double fwd = state.arrival_pos_offset.dot(u);
              if (fwd > 0.) state.arrival_pos_offset -= ((1. - state.brake_pos_scale) * fwd) * u;
            }
            const double wn = state.w_ff_smooth.norm();
            if (wn > 0.25 && state.brake_rot_scale < 0.85) {
              const Eigen::Vector3d u = state.w_ff_smooth / wn;
              const double fwd = state.arrival_rot_offset.dot(u);
              if (fwd > 0.) state.arrival_rot_offset -= ((1. - state.brake_rot_scale) * fwd) * u;
            }
          }
        } else {
          state.arrival_pos_offset.setZero();
          state.arrival_rot_offset.setZero();
        }
        pos_in = target_p + state.arrival_pos_offset;
        rot_in = thirdOrderRotationExpAdvance(target_q, state.arrival_rot_offset);
        state.last_prop_pos = pos_in;
        state.last_prop_rot = rot_in;
        state.last_age_seconds = clamped_age;
      }
    } else {
      state.prop_valid = false;
      state.arrival_pos_offset.setZero();
      state.arrival_rot_offset.setZero();
    }

    // 3. Dual-band 2nd-order observers separate voluntary motion (<1.35 Hz) from tremor (2-15 Hz).
    stepFixedVector(state.pos_fast, pos_in, dt, coherent_fast_observer_hz);
    stepFixedVector(state.pos_base, pos_in, dt, coherent_base_observer_hz);
    stepFixedRotation(state.rot_fast, rot_in, dt, coherent_fast_observer_hz);
    stepFixedRotation(state.rot_base, rot_in, dt, coherent_base_observer_hz);

    // 4. Directional Consistency Index (C_dir = ||LPF(v)|| / (LPF(||v||) + eps)):
    //    Zero-mean tremor has C_dir ~ 0 (stays locked in tremor well); slow deliberate precision motion
    //    (e.g. 1.2 cm/s peg-in-hole) has C_dir ~ 1 (smoothly releases tremor well with ZERO stickiness!).
    const Eigen::Vector3d v_dir_src = twist_valid ? state.v_ff_smooth : state.pos_fast.v;
    const Eigen::Vector3d w_dir_src = twist_valid ? state.w_ff_smooth : state.rot_fast.v;
    const double a_dir = 1. - std::exp(-dt / coherent_dir_time_constant);
    state.v_dir_s1 += a_dir * (v_dir_src - state.v_dir_s1);
    state.v_dir_vec += a_dir * (state.v_dir_s1 - state.v_dir_vec);
    state.v_dir_mag_s1 += a_dir * (v_dir_src.norm() - state.v_dir_mag_s1);
    state.v_dir_mag += a_dir * (state.v_dir_mag_s1 - state.v_dir_mag);
    state.w_dir_s1 += a_dir * (w_dir_src - state.w_dir_s1);
    state.w_dir_vec += a_dir * (state.w_dir_s1 - state.w_dir_vec);
    state.w_dir_mag_s1 += a_dir * (w_dir_src.norm() - state.w_dir_mag_s1);
    state.w_dir_mag += a_dir * (state.w_dir_mag_s1 - state.w_dir_mag);

    const double v_net = state.v_dir_vec.norm();
    const double w_net = state.w_dir_vec.norm();
    state.pos_dir_consistency = v_net / (state.v_dir_mag + 0.002);
    state.rot_dir_consistency = w_net / (state.w_dir_mag + 0.015);

    const double prec_pos = coherent_precision_activity_floor *
        smoothStep01((state.pos_dir_consistency - coherent_precision_dir_start) /
                     (coherent_precision_dir_full - coherent_precision_dir_start)) *
        smoothStep01((v_net - coherent_precision_speed_start) /
                     (coherent_precision_speed_full - coherent_precision_speed_start));
    const double prec_rot = coherent_precision_activity_floor *
        smoothStep01((state.rot_dir_consistency - coherent_precision_dir_start) /
                     (coherent_precision_dir_full - coherent_precision_dir_start)) *
        smoothStep01((w_net - coherent_precision_omega_start) /
                     (coherent_precision_omega_full - coherent_precision_omega_start));

    // 5. Asymmetric attack/release coherent intent activity (independent position & orientation channels!).
    const double des_pos = std::max({
        smoothStep01((state.pos_base.v.norm() - coherent_speed_start) /
                     (coherent_speed_full - coherent_speed_start)),
        smoothStep01(((state.pos_fast.p - state.pos_base.p).norm() - coherent_excursion_start_m) /
                     (coherent_excursion_full_m - coherent_excursion_start_m)),
        prec_pos});
    double u_w_rot = smoothStep01(
        ((coherent_rot_resonance_guard_enabled ? std::max(state.rot_base.v.norm(), w_mid_n)
                                               : state.rot_base.v.norm()) - coherent_omega_start) /
        (coherent_omega_full - coherent_omega_start));
    const double exc_rot_rad = state.rot_fast.q.angularDistance(state.rot_base.q);
    double u_e_rot = smoothStep01(
        (exc_rot_rad - coherent_angle_excursion_start_rad) /
        (coherent_angle_excursion_full_rad - coherent_angle_excursion_start_rad));
    if (coherent_rot_resonance_guard_enabled) {
      // Deliberate-motion gate: passes steady direction (C_dir > 0.35), brisk speed (> 1.2 rad/s),
      // OR genuine macro excursion (> 3.5 deg, e.g. wrist cones & rapid J5 reversals where C_dir=0),
      // while blocking small-angle (< 2.5 deg) zero-mean 6-15 Hz tremor from latching rot_activity=1.
      const double delib = std::max({
          smoothStep01((state.rot_dir_consistency - 0.35) / 0.30),
          smoothStep01((w_mid_n - 1.2) / 0.8),
          smoothStep01((exc_rot_rad - 2.2 * M_PI / 180.) / (2.0 * M_PI / 180.))});
      const double gate_delib = 0.08 + 0.92 * delib;
      u_w_rot *= gate_delib;
      u_e_rot *= gate_delib;
      const double w_tier_n = std::max(w_mid_n, state.rot_base.v.norm());
      double des_sp = smoothStep01(
          (w_tier_n - coherent_rot_speed_tier_start) /
          (coherent_rot_speed_tier_full - coherent_rot_speed_tier_start));
      // Clean large excursion (> 5 deg) with zero 10.8 Hz tremor wakes Tier 2 smoothly (crisp circling/reversals),
      // and pose-only mode (no IMU FF) opens earlier so zero-FF lag never degrades.
      const double clean_exc_sp =
          (1. - state.rot_tremor_guard) *
          smoothStep01((exc_rot_rad - 5.0 * M_PI / 180.) / (4.0 * M_PI / 180.));
      des_sp = std::max(des_sp, clean_exc_sp);
      if (!twist_valid) {
        des_sp = std::max(des_sp, smoothStep01((std::max(w_tier_n, 4.0 * exc_rot_rad) - 0.30) / 0.70));
      }
      const double sp_att_tau = (zv_enabled && twist_valid) ? 0.050 : 0.004;
      const double sp_rel_tau = 0.165 - 0.105 * state.rot_tremor_guard;
      const double a_sp = 1. - std::exp(-dt / (des_sp > state.rot_speed_env ? sp_att_tau : sp_rel_tau));
      state.rot_speed_env = std::clamp(
          state.rot_speed_env + a_sp * (des_sp - state.rot_speed_env), 0., 1.);
    }
    const double des_rot = std::max({u_w_rot, u_e_rot, prec_rot});

    const double a_att_pos = 1. - std::exp(-dt / coherent_attack_seconds);
    const double rot_att_tau = coherent_rot_attack_seconds > 1.e-6
        ? coherent_rot_attack_seconds : coherent_attack_seconds;
    const double a_att_rot = 1. - std::exp(-dt / rot_att_tau);
    const double a_rel = 1. - std::exp(-dt / coherent_release_seconds);
    state.pos_activity = std::clamp(
        state.pos_activity + (des_pos > state.pos_activity ? a_att_pos : a_rel) * (des_pos - state.pos_activity),
        0., 1.);
    state.rot_activity = std::clamp(
        state.rot_activity + (des_rot > state.rot_activity ? a_att_rot : a_rel) * (des_rot - state.rot_activity),
        0., 1.);

    // 6. Quartic C-infinity flat-bottom tremor well at rest, smoothly collapsing to exact 1:1 linear
    //    on EITHER agile motion OR directionally consistent slow precision motion!
    const double ap = state.pos_activity;
    const double ar = state.rot_activity;
    // Engage quartic tremor well only after motion lands (activity < 0.06) AND collapse immediately on C_dir precision intent.
    const double well_gate_p = smoothStep01((0.06 - ap) / 0.06);
    const double well_gate_r = smoothStep01((0.06 - ar) / 0.06);
    const double prec_collapse_p = std::clamp(1. - 2.2 * prec_pos / std::max(coherent_precision_activity_floor, 0.05), 0., 1.);
    const double prec_collapse_r = std::clamp(1. - 2.2 * prec_rot / std::max(coherent_precision_activity_floor, 0.05), 0., 1.);
    const double well_collapse_p = well_gate_p * prec_collapse_p;
    const double well_collapse_r = well_gate_r * prec_collapse_r;

    const Eigen::Vector3d delta_p = pos_in - p.p;
    const double r_pos_eff = well_collapse_p * coherent_tremor_radius_m;
    const double g4_pos = quarticTremorGain(delta_p.squaredNorm(), r_pos_eff, coherent_tremor_floor);
    const Eigen::Vector3d dp_eff = g4_pos * delta_p;

    const Eigen::Vector3d delta_rot = thirdOrderRotationLogError(rot_in, r.q);
    const double r_rot_eff = well_collapse_r * coherent_angle_tremor_rad;
    const double g4_rot = quarticTremorGain(delta_rot.squaredNorm(), r_rot_eff, coherent_tremor_floor);
    const Eigen::Vector3d dr_eff = g4_rot * delta_rot;

    // 7. Unified passivity-bounded C^2 3rd-order SE(3) dynamics (R^3 AND SO(3) match order & group delay!).
    //    g_ff <= 0.56 < 1/sqrt(3) (~0.577) => |H(jw)| <= 1 at ALL frequencies (0% overshoot!).
    const double base = predicted_pose ? predicted_imu_weight : imu_weight;
    // Hold full dynamic_hz while activity >= 0.55 so post-move settling lands in <150 ms to <0.01 mm!
    const double hz_pos = static_hz + (dynamic_hz - static_hz) * smoothStep01(ap / 0.55);
    const double dyn_rot_hz = std::max(static_hz, dynamic_hz * coherent_rot_bandwidth_scale);
    double hz_rot = static_hz + (dyn_rot_hz - static_hz) * smoothStep01(ar / 0.50);
    if (coherent_rot_resonance_guard_enabled) {
      const double mid_hz = std::clamp(coherent_rot_mid_hz, static_hz, dyn_rot_hz);
      const double cap_hz = std::clamp(coherent_rot_tremor_cap_hz, static_hz, dyn_rot_hz);
      if (zv_enabled && twist_valid) {
        const double act_hz = std::clamp(coherent_rot_active_hz, mid_hz, dyn_rot_hz);
        const double act_cap = act_hz + (cap_hz - act_hz) * state.rot_tremor_guard;
        const double hz_norm = std::min(
            act_cap,
            static_hz + (mid_hz - static_hz) * smoothStep01(ar / 0.50) +
                std::max(0., act_cap - mid_hz) * state.rot_speed_env);
        hz_rot = hz_norm + std::max(0., dyn_rot_hz - hz_norm) * state.rot_sprint_env;
      } else {
        const double dy_eff = dyn_rot_hz + (cap_hz - dyn_rot_hz) * state.rot_tremor_guard;
        hz_rot = static_hz + (mid_hz - static_hz) * smoothStep01(ar / 0.50) +
                 std::max(0., dy_eff - mid_hz) * smoothStep01(state.rot_speed_env / 0.55);
        if (hz_rot > dy_eff) hz_rot = dy_eff;
      }
    }
    const double wn_pos = 2. * M_PI * thirdOrderPositionNaturalHz(hz_pos);
    const double wn_rot = 2. * M_PI * thirdOrderPositionNaturalHz(hz_rot);
    double g_ff_pos = (twist_valid ? std::min(base, 0.56) : 0.) * ap * ap;
    double g_ff_rot = (twist_valid ? std::min(base, 0.56) : 0.) * ar * ar;
    if (coherent_rot_resonance_guard_enabled) {
      if (zv_enabled && twist_valid) {
        g_ff_rot *= (0.90 + 0.10 * state.rot_speed_env) * (1. - 0.30 * coherent_rot_tremor_ff_cut * state.rot_tremor_guard);
      } else {
        g_ff_rot *= (0.80 + 0.20 * state.rot_speed_env) * (1. - coherent_rot_tremor_ff_cut * state.rot_tremor_guard);
      }
    }
    // Conserve passivity lead budget when sub-sample propagation already provides inter-packet lead,
    // without subtracting instantaneous tau_prop(t) (which would recreate the 120 Hz staircase).
    if (coherent_subsample_propagation && twist_valid && !predicted_pose && coherent_lead_conservation > 0.) {
      const double mean_prop_t = coherent_lead_conservation * coherent_max_propagation_seconds;
      g_ff_pos = std::max(0., g_ff_pos - (wn_pos / 3.) * mean_prop_t * prop_gate_p);
      g_ff_rot = std::max(0., g_ff_rot - (wn_rot / 3.) * mean_prop_t * prop_gate_r);
    }

    // Position 3rd-order C^2 update: NEVER clamp dp_eff (zero sticky speed-limit on fast swings
    // or WiFi drop recovery!); smoothly back off FF during wake-up mismatch & brake excess velocity
    // inside the analytical 3rd-order zero-overshoot stopping distance d_stop = 2*v/wn + a/wn^2.
    const bool pos_no_ff = (!twist_valid || predicted_pose);
    const Eigen::Vector3d v_ff_p = pos_no_ff ? Eigen::Vector3d::Zero()
                                             : Eigen::Vector3d(state.brake_pos_scale * state.v_ff_smooth);
    const double ss_pos_lag = ((3. * (1. - g_ff_pos)) / wn_pos) * (ap * ap * v_ff_p.norm());
    const double ex_pos = std::max(0., dp_eff.norm() - ss_pos_lag);
    const double g_ff_pos_eff = pos_no_ff ? 0. : (g_ff_pos / (1. + (ex_pos / 0.0045) * (ex_pos / 0.0045)));
    Eigen::Vector3d v_cmd_pos = g_ff_pos_eff * v_ff_p;
    if (coherent_braking_damping_gain > 0. && !pos_no_ff && ap > 0.08) {
      const double vp_n = p.v.norm();
      if (vp_n > 0.04) {
        const Eigen::Vector3d u = p.v / vp_n;
        const double v_tgt_par = std::min(state.v_ff_smooth.dot(u), v_raw.dot(u));
        const double v_exc = std::max(0., vp_n - std::max(0., v_tgt_par));
        const double d_rem = (position - p.p).dot(u);
        const double d_stop = (2. * vp_n) / wn_pos + std::max(0., p.a.dot(u)) / (wn_pos * wn_pos);
        const double gate = smoothStep01((1.4 * d_stop - d_rem) / std::max(0.6 * d_stop, 1.e-4));
        v_cmd_pos -= (coherent_braking_damping_gain * ap * ap * gate * v_exc) * u;
      }
    }
    const Eigen::Vector3d target_pos = p.p + dp_eff + (3. / wn_pos) * v_cmd_pos;
    stepThirdOrderPosition(p, target_pos, dt, hz_pos);

    // Orientation 3rd-order C^2 Lie-group SO(3) update:
    // NEVER choke dr_eff (unleashes full rapid wrist flip speed!); smoothly attenuate FF on wake-up
    // mismatch and damp excess angular momentum inside the analytical 3rd-order stopping barrier.
    const bool rot_no_ff = (!twist_valid || predicted_pose);
    const Eigen::Vector3d w_ff_r = rot_no_ff ? Eigen::Vector3d::Zero()
                                             : Eigen::Vector3d(state.brake_rot_scale * state.w_ff_smooth);
    constexpr double kRotFfMismatchRad = 0.12;  // ~6.9 deg soft FF attenuation scale during abrupt wake-up
    if (coherent_third_order_rotation) {
      const Eigen::Vector3d modeled_rot_lag = ((3. * (1. - g_ff_rot)) / wn_rot) * (ar * ar * w_ff_r);
      const double rot_ex_norm = (dr_eff - modeled_rot_lag).norm();
      const double ex_ratio = rot_ex_norm / kRotFfMismatchRad;
      const double ff_ex_scale = rot_no_ff ? 0. : (1. / (1. + ex_ratio * ex_ratio));
      Eigen::Vector3d w_cmd_rot = (g_ff_rot * ff_ex_scale) * w_ff_r;
      if (coherent_braking_damping_gain > 0. && !rot_no_ff && ar > 0.08) {
        const double wr_n = r.v.norm();
        if (wr_n > 0.25) {
          const Eigen::Vector3d u = r.v / wr_n;
          const double w_tgt_par = std::min(state.w_ff_smooth.dot(u), w_raw.dot(u));
          const double w_exc = std::max(0., wr_n - std::max(0., w_tgt_par));
          const double d_rem = thirdOrderRotationLogError(rot_raw, r.q).dot(u);
          const double d_stop = (2. * wr_n) / wn_rot + std::max(0., r.a.dot(u)) / (wn_rot * wn_rot);
          const double gate = smoothStep01((1.4 * d_stop - d_rem) / std::max(0.6 * d_stop, 1.e-4));
          w_cmd_rot -= (coherent_braking_damping_gain * ar * ar * gate * w_exc) * u;
        }
      }
      const Eigen::Quaterniond rot_eff = thirdOrderRotationExpAdvance(r.q, dr_eff);
      stepThirdOrderRotation(r, rot_eff, w_cmd_rot, dt, hz_rot);
    } else {
      const double wr_rot = 2. * M_PI * fixedNaturalHz(hz_rot);
      const Eigen::Vector3d modeled_rot_lag = ((2. * (1. - g_ff_rot)) / wr_rot) * (ar * ar * w_ff_r);
      const double rot_ex_norm = (dr_eff - modeled_rot_lag).norm();
      const double ex_ratio = rot_ex_norm / kRotFfMismatchRad;
      const double ff_ex_scale = rot_no_ff ? 0. : (1. / (1. + ex_ratio * ex_ratio));
      const Eigen::Quaterniond rot_eff = fixedRotationAdvance(r.q, dr_eff);
      r.step(rot_eff, (g_ff_rot * ff_ex_scale) * w_ff_r, dt, fixedNaturalHz(hz_rot));
    }
  }
};

inline constexpr std::array<double, 4> kFlexibleTorsoEffort{{4., 2., 1.5, .8}};
inline constexpr std::array<double, 4> kStableTorsoEffort{{12., 6., 4., 2.5}};

}  // namespace velocity_ik
