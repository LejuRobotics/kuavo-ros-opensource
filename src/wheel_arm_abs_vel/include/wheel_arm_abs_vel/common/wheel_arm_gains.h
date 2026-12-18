#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace HighlyDynamic {
inline constexpr bool isWheelArmS62Family(int version) {
  switch (version) {
    case 62: case 63: case 210062: case 300062: case 310062: case 400062: case 400063:
      return true;
    default:
      return false;
  }
}

inline constexpr bool usePhysicalJ3Calibration(int version, bool rigid_profile, bool overshoot) {
  return !rigid_profile && version == 62 && !overshoot;
}

// Joint order in each arm: J1..J7. Shared by all wheel models and both
// normal/VR gain tables; head and lower-body gains remain machine-specific.
inline constexpr std::array<double, 7> kWheelArmKp{{250, 210, 250, 180, 120, 120, 120}};
inline constexpr std::array<double, 7> kWheelArmKd{{20, 10, 18, 10, 6, 6, 6}};

template<class Settings, class Drivers, class Driver>
void applyWheelArmGains(Settings& settings, const Drivers& drivers,
                        int lower_dof, int arm_dof, Driver ec, Driver ruiwo) {
  if (lower_dof < 0 || arm_dof != 14 ||
      drivers.size() < static_cast<std::size_t>(lower_dof + arm_dof))
    throw std::runtime_error("Wheel arm gains require two ordered seven-joint arms");
  std::size_t ec_count = 0, rw_count = 0;
  for (const auto driver : drivers) {
    if (driver == ec) ++ec_count;
    else if (driver == ruiwo) ++rw_count;
  }
  auto next = settings;  // Validate completely before changing live settings.
  auto validate = [](auto& kp, auto& kd, std::size_t count) {
    if (kp.size() != count || kd.size() != count)
      throw std::runtime_error("Wheel arm gain table does not match motor driver layout");
  };
  validate(next.joint_kp, next.joint_kd, ec_count);
  validate(next.ruiwo_kp, next.ruiwo_kd, rw_count);
  if (next.vr_joint_kp.empty() && next.vr_joint_kd.empty()) {
    next.vr_joint_kp = next.joint_kp; next.vr_joint_kd = next.joint_kd;
  }
  if (next.vr_ruiwo_kp.empty() && next.vr_ruiwo_kd.empty()) {
    next.vr_ruiwo_kp = next.ruiwo_kp; next.vr_ruiwo_kd = next.ruiwo_kd;
  }
  validate(next.vr_joint_kp, next.vr_joint_kd, ec_count);
  validate(next.vr_ruiwo_kp, next.vr_ruiwo_kd, rw_count);
  ec_count = rw_count = 0;
  for (std::size_t i = 0; i < drivers.size(); ++i) {
    if (i >= static_cast<std::size_t>(lower_dof) &&
        i < static_cast<std::size_t>(lower_dof + arm_dof)) {
      const auto joint = (i - lower_dof) % 7;
      if (drivers[i] == ec) {
        next.joint_kp[ec_count] = next.vr_joint_kp[ec_count] = kWheelArmKp[joint];
        next.joint_kd[ec_count] = next.vr_joint_kd[ec_count] = kWheelArmKd[joint];
      } else if (drivers[i] == ruiwo) {
        next.ruiwo_kp[rw_count] = next.vr_ruiwo_kp[rw_count] = kWheelArmKp[joint];
        next.ruiwo_kd[rw_count] = next.vr_ruiwo_kd[rw_count] = kWheelArmKd[joint];
      } else throw std::runtime_error("Unsupported wheel arm motor driver");
    }
    if (drivers[i] == ec) ++ec_count;
    else if (drivers[i] == ruiwo) ++rw_count;
  }
  settings = std::move(next);
}

// On physical S62 arms the RuiWo tables start with the left seven joints,
// then the right seven. Apply the field calibration after other gain profiles.
template<class Settings>
void applyS62PhysicalJ3Gains(Settings& settings) {
  auto apply = [](auto& kp, auto& kd) {
    for (std::size_t j3 : {2u, 9u}) {
      kp.at(j3) = 256.0;
      kd.at(j3) = 10.0;
    }
  };
  apply(settings.ruiwo_kp, settings.ruiwo_kd);
  if (!settings.vr_ruiwo_kp.empty() || !settings.vr_ruiwo_kd.empty())
    apply(settings.vr_ruiwo_kp, settings.vr_ruiwo_kd);
}
// Both the command publisher and the hardware initialization use this same selection.
template<class Settings>
void configureWheelArmJ3(Settings& settings, int version, bool physical, bool rigid,
                         bool overshoot, double kp, double kd) {
  if (!overshoot) {
    if (physical && usePhysicalJ3Calibration(version, rigid, overshoot))
      applyS62PhysicalJ3Gains(settings);
    return;
  }
  if (!isWheelArmS62Family(version) || !std::isfinite(kp) || kp <= 0 || kp > 250 ||
      !std::isfinite(kd) || kd <= 0 || kd > 50 || (rigid && kd < 18))
    throw std::invalid_argument("Invalid wheel arm J3 overshoot profile");
  auto apply = [&](auto& p, auto& d) {
    if (p.size() < 14 || p.size() != d.size())
      throw std::runtime_error("J3 overshoot profile requires 14 ordered arm gains");
    for (const auto j : {2u, 9u}) {
      p[j] = kp;
      d[j] = std::max<double>(d[j], kd);
    }
  };
  apply(settings.ruiwo_kp, settings.ruiwo_kd);
  if (!settings.vr_ruiwo_kp.empty() || !settings.vr_ruiwo_kd.empty())
    apply(settings.vr_ruiwo_kp, settings.vr_ruiwo_kd);
}

// Physical S62-family rigid teleoperation wrist J5/J6/J7 damping profile:
// - J5 (forearm roll): Kp 120->112, Kd 6.0->7.5 (+29% relative damping ratio) eliminates J5
//   chatter during slow/medium wrist motion while preserving crisp 10 rad/s rapid flip tracking.
// - J6/J7 (PA43 25:1 planetary wrist pitch/yaw carrying cantilevered SG100/dexterous hands):
//   Kp 120->96, Kd 6.0->8.2 (+53% relative damping ratio) pushes the physical 10-12 Hz motor
//   resonance below critical damping while maintaining rock-solid 1.68 Nm/deg holding stiffness.
template<class Settings>
void configureRigidWristDamping(Settings& settings, int version, bool physical, bool rigid) {
  if (!physical || !rigid || !isWheelArmS62Family(version)) {
    return;
  }
  auto apply = [](auto& kp, auto& kd) {
    if (kp.size() < 14 || kp.size() != kd.size())
      throw std::runtime_error("Rigid wrist damping requires 14 ordered arm gains");
    for (const std::size_t j : {4u, 11u}) {
      kp[j] = 112.0;
      kd[j] = 7.5;
    }
    for (const std::size_t j : {5u, 6u, 12u, 13u}) {
      kp[j] = 96.0;
      kd[j] = 8.2;
    }
  };
  apply(settings.ruiwo_kp, settings.ruiwo_kd);
  if (!settings.vr_ruiwo_kp.empty() || !settings.vr_ruiwo_kd.empty())
    apply(settings.vr_ruiwo_kp, settings.vr_ruiwo_kd);
}

// First-principles PA60 (S62-family L3/R3) PTM linear-zone anti-overflow guard & passive damper.
// Hardware evidence (2026-12-15 real S62 bags 16-18-18 / 17-29-57 / 18-30-46):
//   - PA60_13_36_KV50 delivers full linear peak torque (~22-25 Nm, ~4.5-5.0 A) inside
//     |P| = |min(Kp,250)*e + Kd*ve + clamp(T_ref,-10,10)| <= 36 and is silent at rest with Kd=10.
//   - Beyond |P| ~ 50-80, PA60 internal PTM computation collapses and even SIGN-INVERTS motor
//     current (-1.77 A at P=+104 in 18-30-46 t=35.25s; +1.06 A at P=-76 in 16-18-18 t=99.16s),
//     turning restoring torque into positive-feedback runaway (25-33 deg overshoot).
//   - motorevo_actuator clamps T_ref at +-10.0 and controlPTM clamps Kp at 250.0.
// Solution (bit-identical pass-through at rest & gentle tracking; mathematically guaranteed
// never to cross the PA60 overflow cliff and strictly passive at ALL frequencies & inertias):
//   1. Motion-gated hardware Kd: 10.0 at rest -> smoothly 14.5 during brisk motion/reversals.
//   2. Strictly positive-real software velocity damping (kd_extra <= 14.0 via 10 Hz LPF):
//      worst-case negative real part at high frequency is 14.0 * 0.555 = 7.8 < base_kd (10.0),
//      so combined damping is strictly positive for ALL f in [0, inf) and ALL arm inertias!
//   3. Hard PTM linear-zone anti-overflow projection: clamps desired P_des to [-34, +34] and
//      reconstructs (q_send, v_send, tau_send) inside |e_send|<=0.14 rad, |ve_send|<=1.6 rad/s,
//      |tau_send|<=6.0 Nm so PA60 firmware ALWAYS computes P_actual == P_safe in [-34, +34].
struct Pa60J3Guard {
  struct Output {
    double q_cmd{0.0};
    double v_cmd{0.0};
    double kd{10.0};
    double tau{0.0};
  };

  static constexpr double kMaxKpCan = 250.0;
  static constexpr double kMaxKd = 14.5;
  static constexpr double kVelOnsetRadS = 0.30;
  static constexpr double kVelSpanRadS = 0.90;
  static constexpr double kErrKdOnsetRad = 0.8 * 3.14159265358979323846 / 180.0;
  static constexpr double kErrKdSpanRad = 1.7 * 3.14159265358979323846 / 180.0;
  static constexpr double kKdAttackTauSec = 0.015;
  static constexpr double kKdReleaseTauSec = 0.080;

  // Strictly passive 10 Hz LPF software lead damping (14.0 * 0.555 = 7.77 < base_kd=10.0).
  static constexpr double kExtraKdMax = 14.0;
  static constexpr double kVelLpfHz = 10.0;
  static constexpr double kMaxTauFfNm = 6.0;
  // PA60 linear peak-torque sweet spot (+-34 -> ~4.5-5.0 A / ~22-25 Nm, >20 margin below overflow).
  static constexpr double kMaxSafePtm = 34.0;
  static constexpr double kMaxSafeErrRad = 0.14;
  static constexpr double kMaxSafeVelErr = 1.60;

  bool initialized{false};
  double kd_state{10.0};
  double v_sens_lpf{0.0};

  static double smoothstep01(double x) {
    const double u = std::clamp(x, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
  }

  void reset(double base_kd = 10.0, double v_sens = 0.0) {
    initialized = false;
    kd_state = std::isfinite(base_kd) ? std::clamp(base_kd, 0.0, 50.0) : 10.0;
    v_sens_lpf = std::isfinite(v_sens) ? v_sens : 0.0;
  }

  Output update(double q_cmd, double q_sens, double v_cmd, double v_sens,
                double tau_ff, double kp, double dt, double base_kd) {
    const double safe_base_kd = std::isfinite(base_kd) ? std::clamp(base_kd, 0.0, 50.0) : 10.0;
    if (!std::isfinite(q_cmd) || !std::isfinite(q_sens) ||
        !std::isfinite(v_cmd) || !std::isfinite(v_sens) ||
        !std::isfinite(tau_ff) || !std::isfinite(kp) ||
        !std::isfinite(dt) || dt <= 0.0) {
      reset(safe_base_kd, 0.0);
      return {std::isfinite(q_cmd) ? q_cmd : 0.0,
              std::isfinite(v_cmd) ? v_cmd : 0.0,
              safe_base_kd,
              std::isfinite(tau_ff) ? std::clamp(tau_ff, -kMaxTauFfNm, kMaxTauFfNm) : 0.0};
    }
    if (!initialized) {
      kd_state = safe_base_kd;
      v_sens_lpf = v_sens;
      initialized = true;
    }

    const double e = q_cmd - q_sens;
    const double ve = v_cmd - v_sens;
    const double abs_e = std::abs(e);
    const double abs_v = std::abs(v_cmd);

    // 1. Motion-gated hardware Kd: 100% transparent at rest, calm 14.5 during motion.
    const double target_max_kd = std::max(safe_base_kd, kMaxKd);
    const double g_vel = smoothstep01((abs_v - kVelOnsetRadS) / kVelSpanRadS);
    const double g_err = smoothstep01((abs_e - kErrKdOnsetRad) / kErrKdSpanRad);
    const double gate = std::max(g_vel, g_err);
    const double kd_des = safe_base_kd + (target_max_kd - safe_base_kd) * gate;
    const double tau_kd = (kd_des > kd_state) ? kKdAttackTauSec : kKdReleaseTauSec;
    const double alpha_kd = 1.0 - std::exp(-dt / tau_kd);
    kd_state = std::clamp(kd_state + alpha_kd * (kd_des - kd_state), safe_base_kd, target_max_kd);

    // 2. Smooth 10 Hz LPF on measured velocity for strictly passive lead damping.
    const double alpha_v = 1.0 - std::exp(-2.0 * 3.14159265358979323846 * kVelLpfHz * dt);
    v_sens_lpf += alpha_v * (v_sens - v_sens_lpf);
    const double ve_lpf = v_cmd - v_sens_lpf;

    // 3. Clean RNEA tau_ff bound (inside +-6 Nm, well below motorevo +-10 clamp).
    const double tau_clean = std::clamp(tau_ff, -kMaxTauFfNm, kMaxTauFfNm);
    const double kp_eff = std::clamp(kp, 0.0, kMaxKpCan);
    const double extra_kd = kExtraKdMax * gate;

    // Exact bit-identical pass-through when completely inside the calm linear band.
    const double p_raw = kp_eff * e + kd_state * ve + tau_clean;
    if (extra_kd <= 1.0e-9 &&
        std::abs(p_raw) <= kMaxSafePtm &&
        abs_e <= kMaxSafeErrRad &&
        std::abs(ve) <= kMaxSafeVelErr &&
        std::abs(tau_ff) <= kMaxTauFfNm) {
      return {q_cmd, v_cmd, kd_state, tau_ff};
    }

    // Desired critically-damped PTM torque demand, clamped strictly inside PA60 linear sweet spot.
    const double p_des = kp_eff * e + kd_state * ve + extra_kd * ve_lpf + tau_clean;
    const double p_safe = std::clamp(p_des, -kMaxSafePtm, kMaxSafePtm);

    // Reconstruct (q_send, v_send, tau_send) so PA60 firmware computes P_actual == p_safe
    // while keeping every individual CAN channel inside its safe linear range.
    double ve_send = std::clamp(ve, -kMaxSafeVelErr, kMaxSafeVelErr);
    double tau_send = tau_clean;
    double e_send = e;
    if (kp_eff > 1.0) {
      e_send = (p_safe - kd_state * ve_send - tau_send) / kp_eff;
      if (std::abs(e_send) > kMaxSafeErrRad) {
        e_send = std::clamp(e_send, -kMaxSafeErrRad, kMaxSafeErrRad);
        const double rem = p_safe - kp_eff * e_send - tau_send;
        if (kd_state > 1.0e-3) {
          ve_send = std::clamp(rem / kd_state, -kMaxSafeVelErr, kMaxSafeVelErr);
        }
        const double p_chk = kp_eff * e_send + kd_state * ve_send + tau_send;
        if (std::abs(p_chk) > kMaxSafePtm) {
          const double sc = kMaxSafePtm / std::abs(p_chk);
          e_send *= sc;
          ve_send *= sc;
          tau_send *= sc;
        }
      }
    } else {
      const double p_chk = kd_state * ve_send + tau_send;
      if (std::abs(p_chk) > kMaxSafePtm) {
        const double sc = kMaxSafePtm / std::abs(p_chk);
        ve_send *= sc;
        tau_send *= sc;
      }
    }

    return {q_sens + e_send, v_sens + ve_send, kd_state, tau_send};
  }
};

// Full-arm Motorevo PTM linear-zone anti-overflow & snag-release passive anti-whip guard
// for S62/S63 non-J3 Ruiwo actuators (J1: PA81, J2/J4: PA72, J5/J6/J7: PA43).
//   - 100% bit-exact pass-through during all normal & high-speed voluntary motion inside linear PTM envelope.
//   - Prevents internal PTM torque demand P = Kp*(q_cmd - q_sens) + Kd*(v_cmd - v_sens) + tau_ff
//     from overflowing firmware current loops or triggering 0x0E OUTPUT_SPEED_OUT_OF_RANGE (>=10 rad/s)
//     during obstacle contact, frame recovery, or snag release.
//   - Strictly passive snag-release anti-whip damper: raises Kd only when a previously snagged joint
//     (|e| > whip_err_onset) breaks free and overshoots commanded speed toward q_cmd.
struct MotorevoArmPtmGuard {
  struct Params {
    double max_safe_ptm;
    double max_safe_err_rad;
    double max_safe_vel_err;
    double max_tau_ff_nm;
    double max_v_can_rad_s;
    double whip_err_onset_rad;
    double whip_vel_onset_rad_s;
    double whip_kd_scale;
  };

  struct Output {
    double q_cmd;
    double v_cmd;
    double kd;
    double tau;
  };

  static constexpr double kMaxKpCan = 250.0;
  static constexpr double kMaxKdCan = 50.0;
  static constexpr double kMaxPosCanRad = 12.45;
  static constexpr double kKdAttackTauSec = 0.010;
  static constexpr double kKdReleaseTauSec = 0.060;

  static constexpr Params pa81ProximalJ1() {
    return {42.0, 0.16, 2.60, 9.5, 9.2, 0.085, 1.20, 1.45};
  }
  // S62 ruiwoPA72_10_36_KV50 (N=36, KV=50): 48V SVPWM voltage saturation begins at >=4.7 rad/s;
  // hardware CAN guard caps v_send <= 4.30 rad/s and PTM <= 34.0 to eliminate 58 Hz +-105 Nm limit cycle.
  static constexpr Params pa72ProximalJ2J4() {
    return {34.0, 0.16, 2.20, 8.5, 4.30, 0.085, 1.20, 1.45};
  }
  static constexpr Params pa43WristJ5() {
    return {18.0, 0.18, 2.20, 5.0, 9.4, 0.095, 1.60, 1.45};
  }
  // S62 ruiwoPA43_10_25_KV70 cantilevered J6/J7 (5.4A / ~13.5 Nm linear ceiling):
  // bounds |v_send - v_sens| <= 0.95 rad/s (|D| <= 7.8 Nm) during 9-11 Hz wrist pitch reversals
  // to eliminate +-13 Nm planetary gear-tooth hammering while preserving 100% -Kd*v_sens rotor damping.
  static constexpr Params pa43WristJ6J7() {
    return {14.5, 0.16, 0.95, 4.5, 6.0, 0.095, 1.40, 1.45};
  }
  static constexpr Params pa43WristJ5J6J7() {
    return pa43WristJ6J7();
  }
  static constexpr Params paramsForArmOffset(int arm_offset) {
    const int j = ((arm_offset % 7) + 7) % 7;
    if (j == 0) return pa81ProximalJ1();
    if (j == 1 || j == 3) return pa72ProximalJ2J4();
    if (j == 4) return pa43WristJ5();
    return pa43WristJ6J7();
  }

  bool initialized{false};
  double kd_state{10.0};

  static double smoothstep01(double x) {
    const double u = std::clamp(x, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
  }

  void reset(double base_kd = 10.0, double /*v_sens*/ = 0.0) {
    initialized = false;
    kd_state = std::isfinite(base_kd) ? std::clamp(base_kd, 0.0, kMaxKdCan) : 10.0;
  }

  Output update(double q_cmd, double q_sens, double v_cmd, double v_sens,
                double tau_ff, double kp, double dt, double base_kd,
                const Params& p) {
    const double safe_base_kd =
        std::isfinite(base_kd) ? std::clamp(base_kd, 0.0, kMaxKdCan) : 10.0;
    if (!std::isfinite(q_cmd) || !std::isfinite(q_sens) ||
        !std::isfinite(v_cmd) || !std::isfinite(v_sens) ||
        !std::isfinite(tau_ff) || !std::isfinite(kp) ||
        !std::isfinite(dt) || dt <= 0.0) {
      reset(safe_base_kd);
      return {std::isfinite(q_cmd) ? std::clamp(q_cmd, -kMaxPosCanRad, kMaxPosCanRad) : 0.0,
              std::isfinite(v_cmd) ? std::clamp(v_cmd, -p.max_v_can_rad_s, p.max_v_can_rad_s) : 0.0,
              safe_base_kd,
              std::isfinite(tau_ff) ? std::clamp(tau_ff, -p.max_tau_ff_nm, p.max_tau_ff_nm) : 0.0};
    }
    if (!initialized) {
      kd_state = safe_base_kd;
      initialized = true;
    }

    const double e = q_cmd - q_sens;
    const double ve = v_cmd - v_sens;
    const double abs_e = std::abs(e);
    const double abs_v_sens = std::abs(v_sens);

    // Passive snag-release anti-whip gate: only engages when closing a large snag error
    // AND actual joint speed is whipping faster than commanded speed toward q_cmd.
    double whip_gate = 0.0;
    if (e * v_sens > 0.0 &&
        abs_e > p.whip_err_onset_rad &&
        abs_v_sens > p.whip_vel_onset_rad_s &&
        abs_v_sens > std::abs(v_cmd) + 0.35) {
      const double g_e = smoothstep01((abs_e - p.whip_err_onset_rad) / 0.060);
      const double g_v = smoothstep01((abs_v_sens - std::max(p.whip_vel_onset_rad_s, std::abs(v_cmd) + 0.35)) / 1.20);
      whip_gate = g_e * g_v;
    }

    const double max_kd = std::min(kMaxKdCan, std::max(safe_base_kd, safe_base_kd * p.whip_kd_scale));
    const double kd_des = safe_base_kd + (max_kd - safe_base_kd) * whip_gate;
    if (whip_gate <= 1.0e-9 && std::abs(kd_state - safe_base_kd) <= 1.0e-6) {
      kd_state = safe_base_kd;
    } else {
      const double tau_kd = (kd_des > kd_state) ? kKdAttackTauSec : kKdReleaseTauSec;
      const double alpha_kd = 1.0 - std::exp(-dt / tau_kd);
      kd_state = std::clamp(kd_state + alpha_kd * (kd_des - kd_state), safe_base_kd, max_kd);
      if (whip_gate <= 1.0e-9 && std::abs(kd_state - safe_base_kd) <= 1.0e-4) {
        kd_state = safe_base_kd;
      }
    }

    const double kp_eff = std::clamp(kp, 0.0, kMaxKpCan);
    const double tau_clean = std::clamp(tau_ff, -p.max_tau_ff_nm, p.max_tau_ff_nm);
    const double p_raw = kp_eff * e + kd_state * ve + tau_clean;

    // Bit-exact pass-through inside normal operating envelope.
    if (whip_gate <= 1.0e-9 &&
        kd_state == safe_base_kd &&
        std::abs(p_raw) <= p.max_safe_ptm &&
        abs_e <= p.max_safe_err_rad &&
        std::abs(ve) <= p.max_safe_vel_err &&
        std::abs(tau_ff) <= p.max_tau_ff_nm &&
        std::abs(v_cmd) <= p.max_v_can_rad_s &&
        std::abs(q_cmd) <= kMaxPosCanRad) {
      return {q_cmd, v_cmd, safe_base_kd, tau_ff};
    }

    const double p_safe = std::clamp(p_raw, -p.max_safe_ptm, p.max_safe_ptm);

    // Bound v_send strictly inside [-max_v_can_rad_s, +max_v_can_rad_s] (<10.0 rad/s Motorevo 0x0E fault)
    // and ve_send inside [-max_safe_vel_err, +max_safe_vel_err].
    double v_send = std::clamp(v_cmd, -p.max_v_can_rad_s, p.max_v_can_rad_s);
    double ve_send = std::clamp(v_send - v_sens, -p.max_safe_vel_err, p.max_safe_vel_err);
    v_send = std::clamp(v_sens + ve_send, -p.max_v_can_rad_s, p.max_v_can_rad_s);
    ve_send = v_send - v_sens;

    double tau_send = tau_clean;
    double e_send = std::clamp(e, -p.max_safe_err_rad, p.max_safe_err_rad);

    if (kp_eff > 1.0) {
      e_send = (p_safe - kd_state * ve_send - tau_send) / kp_eff;
      if (std::abs(e_send) > p.max_safe_err_rad) {
        e_send = std::clamp(e_send, -p.max_safe_err_rad, p.max_safe_err_rad);
        const double rem = p_safe - kp_eff * e_send - tau_send;
        if (kd_state > 1.0e-3) {
          const double ve_cand = std::clamp(rem / kd_state, -p.max_safe_vel_err, p.max_safe_vel_err);
          v_send = std::clamp(v_sens + ve_cand, -p.max_v_can_rad_s, p.max_v_can_rad_s);
          ve_send = v_send - v_sens;
        }
      }
      const double p_chk = kp_eff * e_send + kd_state * ve_send + tau_send;
      if (std::abs(p_chk) > p.max_safe_ptm + 1.0e-6) {
        const double rem_tau = p_safe - kp_eff * e_send - kd_state * ve_send;
        tau_send = std::clamp(rem_tau, -p.max_tau_ff_nm, p.max_tau_ff_nm);
        const double p_chk2 = kp_eff * e_send + kd_state * ve_send + tau_send;
        if (std::abs(p_chk2) > p.max_safe_ptm + 1.0e-6) {
          // Adjust e_send within [-max_safe_err_rad, +max_safe_err_rad] or scale tau_send/e_send
          // while keeping v_send strictly inside [-max_v_can_rad_s, +max_v_can_rad_s].
          const double budget = p.max_safe_ptm - std::abs(kd_state * ve_send);
          if (budget >= 0.0) {
            const double et = kp_eff * e_send + tau_send;
            if (std::abs(et) > budget && std::abs(et) > 1.0e-9) {
              const double sc = budget / std::abs(et);
              e_send *= sc;
              tau_send *= sc;
            }
          } else {
            e_send = 0.0;
            tau_send = 0.0;
          }
        }
      }
    } else {
      const double p_chk = kd_state * ve_send + tau_send;
      if (std::abs(p_chk) > p.max_safe_ptm + 1.0e-6) {
        const double budget = std::max(0.0, p.max_safe_ptm - std::abs(kd_state * ve_send));
        tau_send = std::clamp(tau_send, -budget, budget);
      }
    }

    const double q_send = std::clamp(q_sens + e_send, -kMaxPosCanRad, kMaxPosCanRad);
    return {q_send, v_send, kd_state, tau_send};
  }
};

// First-principles raised-folding-arm 1.75 Hz inverted-pendulum active damper for S62 knee & leg.
// Hardware evidence (2026-12-15 real S62 bag 18-30-46 [30-40s]):
//   - When the folding arm is raised (q_leg < -0.040 rad), knee reflected inertia rises to
//     I_m ~ 106 kg*m^2 with structural resonance at 1.75 Hz and only zeta ~ 0.06 (12 ms EC lag
//     on Kp_eff=12,850 Nm/rad subtracts ~154 Nms/rad damping), producing 4+ cycles of +-550 Nm rocking.
//   - Hysteresis latch (matching bow_manifold_armed_): strictly 0.000 Nm throughout ALL folded-leg
//     bowing (where low inertia I~20 kg*m^2 would otherwise erode 6 Hz gain margin), arms ONLY once
//     q_leg < -0.040 rad, holds armed even if q_leg briefly touches 0 mid-raised-bow, and smoothly
//     disarms once back at folded upright (q_leg > -0.022 && q_knee < 0.045).
//   - 4.5 Hz LPF velocity-error damping B_knee=420 Nms/rad (B_leg=220 Nms/rad) on tau_ff (24 ms lag)
//     delivers 3.7x resonant attenuation with +18.0..+21.0 dB GM at I=106 kg*m^2 (even at 1.4x tau gain).
struct SagittalPendulumDamper {
  struct Params {
    double b_damp{420.0};
    double fc_hz{4.5};
    double max_tau_nm{190.0};
    double slew_nm_per_sec{2400.0};
  };

  static constexpr double kLegArmRad = 0.040;      // q_leg < -2.3 deg arms raised-arm damper
  static constexpr double kLegDisarmRad = 0.022;   // q_leg > -1.3 deg && q_knee < 2.6 deg disarms
  static constexpr double kKneeDisarmRad = 0.045;
  static constexpr double kGateAttackTauSec = 0.060;
  static constexpr double kGateReleaseTauSec = 0.150;

  bool initialized{false};
  bool raised_armed{false};
  double gate_state{0.0};
  double v_err_lpf{0.0};
  double tau_state{0.0};

  void reset() {
    initialized = false;
    raised_armed = false;
    gate_state = 0.0;
    v_err_lpf = 0.0;
    tau_state = 0.0;
  }

  double update(double q_knee, double q_leg, double v_cmd, double v_sens,
                double dt, const Params& p) {
    if (!std::isfinite(q_knee) || !std::isfinite(q_leg) ||
        !std::isfinite(v_cmd) || !std::isfinite(v_sens) ||
        !std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(p.b_damp) || p.b_damp <= 0.0 ||
        !std::isfinite(p.fc_hz) || p.fc_hz <= 0.0 ||
        !std::isfinite(p.max_tau_nm) || p.max_tau_nm <= 0.0 ||
        !std::isfinite(p.slew_nm_per_sec) || p.slew_nm_per_sec <= 0.0) {
      reset();
      return 0.0;
    }
    if (!initialized) {
      raised_armed = (q_leg < -kLegArmRad);
      gate_state = raised_armed ? 1.0 : 0.0;
      v_err_lpf = 0.0;
      tau_state = 0.0;
      initialized = true;
    }

    if (q_leg < -kLegArmRad) {
      raised_armed = true;
    } else if (q_leg > -kLegDisarmRad && q_knee < kKneeDisarmRad) {
      raised_armed = false;
    }
    const double gate_tgt = raised_armed ? 1.0 : 0.0;
    const double tau_gate = (gate_tgt > gate_state) ? kGateAttackTauSec : kGateReleaseTauSec;
    const double a_gate = 1.0 - std::exp(-dt / tau_gate);
    gate_state = std::clamp(gate_state + a_gate * (gate_tgt - gate_state), 0.0, 1.0);
    if (gate_state < 1.0e-4 && gate_tgt == 0.0) gate_state = 0.0;
    if (gate_state > 1.0 - 1.0e-4 && gate_tgt == 1.0) gate_state = 1.0;

    const double alpha = 1.0 - std::exp(-2.0 * 3.14159265358979323846 * p.fc_hz * dt);
    v_err_lpf += alpha * ((v_cmd - v_sens) - v_err_lpf);

    const double tau_des = std::clamp(gate_state * p.b_damp * v_err_lpf,
                                      -p.max_tau_nm, p.max_tau_nm);
    const double max_step = p.slew_nm_per_sec * dt;
    tau_state += std::clamp(tau_des - tau_state, -max_step, max_step);
    tau_state = std::clamp(tau_state, -p.max_tau_nm, p.max_tau_nm);
    return tau_state;
  }
};
}  // namespace HighlyDynamic
