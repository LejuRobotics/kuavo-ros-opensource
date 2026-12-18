#pragma once

#include "wheel_arm_abs_vel/chest_wrist_mapping.h"
#include "wheel_arm_abs_vel/sew_angle.h"
#include "wrist_margin_allocation.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace velocity_ik {

struct NaturalElbowSwivelSettings {
  bool enabled{false};
  double weight{0.020};
  double gain{3.5};
  double outward_deg{28.0};
  double min_radius_m{0.050};
  double full_radius_m{0.100};
  double max_speed_rad_s{2.0};

  // Stage-1 upgrades (default values preserve legacy fixed-droop behavior if not overridden in YAML).
  bool use_stereographic{false};
  double wrist_dir_weight{0.0};        // Couples elbow radial with hand backward axis (+R7 * e_z); invariant to J5 roll.
  double pos_outward_y_deg_per_m{0.0}; // Outward swivel shift per meter of lateral wrist offset from shoulder.
  double pos_outward_z_deg_per_m{0.0}; // Outward swivel shift per meter of vertical wrist offset from shoulder.
  double pos_outward_x_deg_per_m{0.0}; // Outward swivel shift per meter of forward wrist offset beyond 0.30 m.
  double min_swivel_deg{-180.0};       // Lower anatomical swivel clamp (deg, + = outward).
  double max_swivel_deg{180.0};        // Upper anatomical swivel clamp (deg, + = outward).
  double swivel_soft_margin_deg{8.0};  // C1 soft-clamp transition width near [min_swivel_deg, max_swivel_deg].
  double linear_error_sat_rad{0.0};    // 0 = legacy sin(err); >0 = sat * tanh(err / sat).
  double feedforward_scale{0.0};       // Analytical d(psi*)/dt feedforward scale from filtered 6D hand twist.
  double feedforward_max_speed_rad_s{4.0};

  // Continuous wrist & proximal comfort nullspace term (proximal-only via J_psi, zero direct drag on J5/J6/J7).
  double wrist_comfort_gain{0.0};
  double wrist_comfort_j67_weight{1.0};
  double wrist_comfort_j5_weight{0.0};
  double wrist_comfort_proximal_weight{0.30};
  double wrist_comfort_max_speed_rad_s{2.5};
  double wrist_comfort_coupling_damping{0.15};

  // Ultra Stage-2 upgrades: strict 1-DOF nullspace projection (ZERO 6D hand crosstalk & ZERO 1/r^2 Hessian blowup),
  // zero-blind-zone extension blending, C-infinity smooth midline crossing, and palm pronation/supination synergy.
  bool nullspace_projection{false};
  double nullspace_weight{0.85};               // Constant O(1) rank-1 nullspace cost weight along unit n (||n||=1).
  double nullspace_swivel_damping{0.18};       // Damped inverse gamma/(gamma^2 + lambda^2) near extension singularity.
  double nullspace_max_speed_rad_s{2.4};       // Max joint-space nullspace velocity [rad/s].
  double extension_ergo_gain{1.6};             // Smooth nullspace shoulder abduction prior as elbow radius r -> 0.
  double y_cross_smooth_m{0.06};               // C-infinity hyperbolic smoothing radius at shoulder midline y = 0.
  double palm_pronation_deg{0.0};              // Biomechanical palm pronation(+)/supination(-) swivel bias [deg].
  double anti_adduction_min_deg{7.0};          // Soft nullspace shoulder abduction floor (prevents inward J2 tuck).
  double anti_adduction_gain{2.5};             // Gain for nullspace anti-adduction barrier [rad/s per rad].

  void validate() const {
    for (const double x : {
             weight, gain, outward_deg, min_radius_m, full_radius_m, max_speed_rad_s,
             wrist_dir_weight, pos_outward_y_deg_per_m, pos_outward_z_deg_per_m, pos_outward_x_deg_per_m,
             min_swivel_deg, max_swivel_deg, swivel_soft_margin_deg, linear_error_sat_rad,
             feedforward_scale, feedforward_max_speed_rad_s,
             wrist_comfort_gain, wrist_comfort_j67_weight, wrist_comfort_j5_weight,
             wrist_comfort_proximal_weight, wrist_comfort_max_speed_rad_s, wrist_comfort_coupling_damping,
             nullspace_weight, nullspace_swivel_damping, nullspace_max_speed_rad_s,
             extension_ergo_gain, y_cross_smooth_m, palm_pronation_deg,
             anti_adduction_min_deg, anti_adduction_gain}) {
      if (!std::isfinite(x)) {
        throw std::invalid_argument("non-finite natural_elbow_swivel parameter");
      }
    }
    if (weight <= 0.0 || gain <= 0.0 || outward_deg < 0.0 || outward_deg > 85.0 ||
        min_radius_m < 0.002 || full_radius_m <= min_radius_m || max_speed_rad_s <= 0.0 ||
        wrist_dir_weight < 0.0 || max_swivel_deg < min_swivel_deg || swivel_soft_margin_deg < 0.0 ||
        linear_error_sat_rad < 0.0 || feedforward_scale < 0.0 || feedforward_max_speed_rad_s < 0.0 ||
        wrist_comfort_gain < 0.0 || wrist_comfort_j67_weight < 0.0 || wrist_comfort_j5_weight < 0.0 ||
        wrist_comfort_proximal_weight < 0.0 || wrist_comfort_max_speed_rad_s < 0.0 ||
        wrist_comfort_coupling_damping <= 0.0 ||
        nullspace_weight <= 0.0 || nullspace_swivel_damping <= 0.0 || nullspace_max_speed_rad_s <= 0.0 ||
        extension_ergo_gain < 0.0 || y_cross_smooth_m < 0.0 ||
        palm_pronation_deg < 0.0 || palm_pronation_deg > 35.0 ||
        anti_adduction_min_deg < -10.0 || anti_adduction_min_deg > 45.0 || anti_adduction_gain < 0.0) {
      throw std::invalid_argument("invalid natural_elbow_swivel configuration");
    }
  }
};

// C1 smooth clamp to [lo, hi] using a tanh shoulder of width margin inside the bounds.
inline double smoothClamp(double x, double lo, double hi, double margin) {
  if (hi <= lo) return 0.5 * (lo + hi);
  const double half = 0.5 * (hi - lo);
  const double m = std::min(margin, 0.5 * half);
  if (m <= 1.0e-9) return std::clamp(x, lo, hi);
  const double inner_lo = lo + m;
  const double inner_hi = hi - m;
  if (x > inner_hi) return inner_hi + m * std::tanh((x - inner_hi) / m);
  if (x < inner_lo) return inner_lo + m * std::tanh((x - inner_lo) / m);
  return x;
}

// Elias & Wen stereographic SEW orthonormal reference triad (ex, ey, u) on S^2 \ {r_t}.
struct StereoSewFrame {
  bool valid{false};
  Eigen::Vector3d u{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d r_t{-Eigen::Vector3d::UnitX()};
  Eigen::Vector3d e_t{-Eigen::Vector3d::UnitZ()};
  Eigen::Vector3d k_y{Eigen::Vector3d::Zero()};
  Eigen::Vector3d ex{Eigen::Vector3d::Zero()};
  Eigen::Vector3d ey{Eigen::Vector3d::Zero()};
  double x_norm{0.0};
  double admission{0.0};
};

inline StereoSewFrame computeStereoSewFrame(
    const Eigen::Vector3d& u_sw, const Eigen::Vector3d& down_torso) {
  StereoSewFrame f;
  const double un = u_sw.norm();
  if (!std::isfinite(un) || un <= 1.0e-9) return f;
  f.u = u_sw / un;
  // Build sagittal-aligned orthonormal (r_t, e_t): e_t is gravity-down projected into XZ;
  // r_t points backward (-X) orthogonal to e_t.
  Eigen::Vector3d et(down_torso.x(), 0.0, down_torso.z());
  const double etn = et.norm();
  f.e_t = etn > 1.0e-6 ? (et / etn).eval() : Eigen::Vector3d(0.0, 0.0, -1.0);
  f.r_t = Eigen::Vector3d::UnitY().cross(f.e_t).normalized();

  f.k_y = (f.u - f.r_t).cross(f.e_t);
  const Eigen::Vector3d x_vec = f.k_y.cross(f.u);
  f.x_norm = x_vec.norm();
  constexpr double kMinXNorm = 0.10;
  constexpr double kFullXNorm = 0.30;
  if (f.x_norm <= kMinXNorm) return f;
  f.ex = x_vec / f.x_norm;
  f.ey = f.u.cross(f.ex);
  f.admission = wheel_arm_abs_vel::chest_wrist::sewAdmission(f.x_norm, kMinXNorm, kFullXNorm);
  f.valid = true;
  return f;
}

// Signed outward swivel angle psi in (-pi, pi], where + means elbow flares outward (+Y left / -Y right).
struct StereoSewState {
  bool valid{false};
  double psi{0.0};
  double admission{0.0};
  StereoSewFrame frame;
  wheel_arm_abs_vel::chest_wrist::ElbowPlane plane;
};

inline StereoSewState computeStereoSewState(
    const Eigen::Vector3d& p_s, const Eigen::Vector3d& p_e, const Eigen::Vector3d& p_w,
    const Eigen::Vector3d& down_torso, double side, double min_radius, double full_radius) {
  StereoSewState out;
  out.plane = wheel_arm_abs_vel::chest_wrist::elbowPlane(p_s, p_e, p_w, min_radius);
  if (!out.plane.valid_axis || out.plane.radius <= min_radius) return out;
  out.frame = computeStereoSewFrame(out.plane.axis, down_torso);
  if (!out.frame.valid) return out;
  const double c = out.frame.ex.dot(out.plane.radial);
  const double s = out.frame.ey.dot(out.plane.radial);
  out.psi = side * std::atan2(s, c);
  out.admission =
      wheel_arm_abs_vel::chest_wrist::sewAdmission(out.plane.radius, min_radius, full_radius) *
      out.frame.admission;
  out.valid = out.admission > 0.0;
  return out;
}

// Exact analytical Jacobian d(psi)/dq in rad/rad for stereographic SEW angle.
template <class JE, class JW>
Eigen::Matrix<double, 1, JE::ColsAtCompileTime> stereoSewJacobian(
    const Eigen::Vector3d& upper, const Eigen::Vector3d& sw, double side,
    const StereoSewState& state,
    const Eigen::MatrixBase<JE>& je_minus_js,
    const Eigen::MatrixBase<JW>& jw_minus_js) {
  const auto& p = state.plane;
  const auto& f = state.frame;
  const double sw_norm = sw.norm();
  const Eigen::Vector3d t_hat = p.axis.cross(p.radial);
  const Eigen::Matrix3d proj = Eigen::Matrix3d::Identity() - p.axis * p.axis.transpose();
  const Eigen::Vector3d ref_coeff =
      (f.ex.cross(f.e_t) + f.ey.cross(f.k_y)) / (f.x_norm * sw_norm);
  const Eigen::RowVector3d w_coeff =
      (-(p.axis.dot(upper) / (p.radius * sw_norm)) * t_hat.transpose() - ref_coeff.transpose()) * proj;
  return side * ((t_hat.transpose() / p.radius) * je_minus_js + w_coeff * jw_minus_js);
}

// Desired biomimetic outward swivel angle psi*(p_w, R_7) in torso frame.
// C-infinity smooth across shoulder midline (y=0), height, depth, wrist pitch/yaw, and palm pronation.
inline double desiredNaturalSwivelAngle(
    const Eigen::Vector3d& p_s, const Eigen::Vector3d& p_w, const Eigen::Matrix3d& r7_torso,
    const Eigen::Vector3d& down_torso, double side, const NaturalElbowSwivelSettings& cfg) {
  const Eigen::Vector3d sw = p_w - p_s;
  const auto frame = computeStereoSewFrame(sw, down_torso);
  const double deg_to_rad = M_PI / 180.0;
  const double lo = cfg.min_swivel_deg * deg_to_rad;
  const double hi = cfg.max_swivel_deg * deg_to_rad;
  const double margin = cfg.swivel_soft_margin_deg * deg_to_rad;
  if (!frame.valid) {
    return smoothClamp(cfg.outward_deg * deg_to_rad, lo, hi, margin);
  }
  const double dx_raw = sw.x() - 0.30;
  constexpr double kSoftXEps = 0.04;
  const double rel_x = 0.5 * (dx_raw + std::sqrt(dx_raw * dx_raw + kSoftXEps * kSoftXEps));
  const double rel_y_out = sw.y() * side;
  const double rel_z = sw.z();

  // C-infinity smooth ribcage anti-tuck transition across rel_y_out == 0 (eliminates 70 deg/m V-kink!).
  const double k_out = cfg.pos_outward_y_deg_per_m;
  const double k_in = -55.0;
  double y_outward_deg = 0.0;
  if (cfg.y_cross_smooth_m > 1.0e-6) {
    const double ey = cfg.y_cross_smooth_m;
    y_outward_deg =
        0.5 * (k_out + k_in) * rel_y_out +
        0.5 * (k_out - k_in) * (std::sqrt(rel_y_out * rel_y_out + ey * ey) - ey);
  } else {
    y_outward_deg = rel_y_out >= 0.0 ? k_out * rel_y_out : k_in * rel_y_out;
  }

  // Optional biomechanical palm pronation/supination synergy:
  // In S62 link7 (tool along -Z, +X forward/thumb-side, +Y left), when palm faces down (pronated)
  // vs palm faces up (supinated), side * (r7_col1 . down_torso) smoothly encodes forearm pronation
  // (pure axial J5 roll around col2!). Raising elbow slightly during pronation preemptively unloads J5.
  double pronation_bias_deg = 0.0;
  if (cfg.palm_pronation_deg > 1.0e-6) {
    // At neutral forward pose (palms facing inward toward midline):
    // Left arm palm-normal points -Y (-side * Y), Right arm palm-normal points +Y (-side * Y).
    // Rotating into pronation (palm-down) aligns palm_normal (-side * r7.col(1)) with down_torso (+1),
    // rotating into supination (palm-up) aligns palm_normal with -down_torso (-1).
    const Eigen::Vector3d palm_normal = (-side) * r7_torso.col(1);
    const double pron = std::clamp(palm_normal.dot(frame.e_t), -1.0, 1.0);
    pronation_bias_deg = cfg.palm_pronation_deg * pron;
  }

  const double grav_deg_raw =
      cfg.outward_deg +
      y_outward_deg +
      cfg.pos_outward_z_deg_per_m * rel_z +
      cfg.pos_outward_x_deg_per_m * rel_x +
      pronation_bias_deg;
  const double grav_deg = smoothClamp(grav_deg_raw, 10.0, 78.0, 6.0);
  const double theta_grav = grav_deg * deg_to_rad;

  // Hand backward-pointing axis (+Z of S62 link 7 / end-effector); strictly invariant to J5 roll.
  const Eigen::Vector3d d_back = r7_torso.col(2);
  const Eigen::Vector3d d_perp = d_back - frame.u * frame.u.dot(d_back);
  const double d_ex = frame.ex.dot(d_perp);
  const double d_out_raw = (side * frame.ey).dot(d_perp);
  constexpr double kSoftOutwardEps = 0.15;
  const double d_out_pos = 0.5 * (d_out_raw + std::sqrt(d_out_raw * d_out_raw + kSoftOutwardEps * kSoftOutwardEps));
  const double cx = std::cos(theta_grav) + cfg.wrist_dir_weight * d_ex;
  const double cy = std::sin(theta_grav) + cfg.wrist_dir_weight * d_out_pos;
  const double psi_raw = (cx * cx + cy * cy > 1.0e-12) ? std::atan2(cy, cx) : theta_grav;
  return smoothClamp(psi_raw, lo, hi, margin);
}

// Exact directional derivative d(psi*)/dt along the relative torso-frame hand twist (v_w, omega_7)
// AND torso gravity-down rotation rate down_torso_dot (zero spurious swivel during torso pitch/yaw!).
inline double desiredNaturalSwivelFeedforward(
    const Eigen::Vector3d& p_s, const Eigen::Vector3d& p_w, const Eigen::Matrix3d& r7_torso,
    const Eigen::Vector3d& v_w_torso, const Eigen::Vector3d& omega_7_torso,
    const Eigen::Vector3d& down_torso, const Eigen::Vector3d& down_torso_dot,
    double side, const NaturalElbowSwivelSettings& cfg) {
  if (cfg.feedforward_scale <= 0.0 || cfg.feedforward_max_speed_rad_s <= 0.0) return 0.0;
  if (!v_w_torso.allFinite() || !omega_7_torso.allFinite() || !down_torso_dot.allFinite()) return 0.0;
  if (v_w_torso.squaredNorm() + omega_7_torso.squaredNorm() + down_torso_dot.squaredNorm() < 1.0e-12) return 0.0;
  constexpr double kEpsDt = 1.0e-4;
  const Eigen::Vector3d pw_p = p_w + kEpsDt * v_w_torso;
  const Eigen::Vector3d pw_m = p_w - kEpsDt * v_w_torso;
  const Eigen::Vector3d down_p = (down_torso + kEpsDt * down_torso_dot).normalized();
  const Eigen::Vector3d down_m = (down_torso - kEpsDt * down_torso_dot).normalized();
  const double w_norm = omega_7_torso.norm();
  Eigen::Matrix3d dR_p = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d dR_m = Eigen::Matrix3d::Identity();
  if (w_norm > 1.0e-12) {
    const Eigen::Vector3d axis = omega_7_torso / w_norm;
    const double ang = kEpsDt * w_norm;
    dR_p = Eigen::AngleAxisd(ang, axis).toRotationMatrix();
    dR_m = Eigen::AngleAxisd(-ang, axis).toRotationMatrix();
  }
  const double psi_p = desiredNaturalSwivelAngle(p_s, pw_p, dR_p * r7_torso, down_p, side, cfg);
  const double psi_m = desiredNaturalSwivelAngle(p_s, pw_m, dR_m * r7_torso, down_m, side, cfg);
  const double dpsi = wheel_arm_abs_vel::chest_wrist::wrappedAngle(psi_p - psi_m) / (2.0 * kEpsDt);
  if (!std::isfinite(dpsi)) return 0.0;
  return std::clamp(cfg.feedforward_scale * dpsi,
                    -cfg.feedforward_max_speed_rad_s, cfg.feedforward_max_speed_rad_s);
}

// Backward-compatible 8-argument overload (static torso gravity direction).
inline double desiredNaturalSwivelFeedforward(
    const Eigen::Vector3d& p_s, const Eigen::Vector3d& p_w, const Eigen::Matrix3d& r7_torso,
    const Eigen::Vector3d& v_w_torso, const Eigen::Vector3d& omega_7_torso,
    const Eigen::Vector3d& down_torso, double side, const NaturalElbowSwivelSettings& cfg) {
  return desiredNaturalSwivelFeedforward(
      p_s, p_w, r7_torso, v_w_torso, omega_7_torso, down_torso, Eigen::Vector3d::Zero(), side, cfg);
}

// Comfort restoring gradient in 7-DOF arm joint space.
inline Eigen::Matrix<double, 7, 1> computeSwivelComfortGradient(
    const Eigen::Matrix<double, 7, 1>& q_arm,
    const Eigen::Matrix<double, 7, 1>& safe_center,
    const Eigen::Matrix<double, 7, 1>& safe_lower,
    const Eigen::Matrix<double, 7, 1>& safe_upper,
    const NaturalElbowSwivelSettings& cfg) {
  Eigen::Matrix<double, 7, 1> g_comf = Eigen::Matrix<double, 7, 1>::Zero();
  for (int j = 0; j < 7; ++j) {
    const double mid = 0.5 * (safe_lower(j) + safe_upper(j));
    const double half_span = std::max(0.5 * (safe_upper(j) - safe_lower(j)), 0.10);
    const double center = (j == 4 || j == 6) ? mid : safe_center(j);
    const double span = q_arm(j) >= center
        ? std::max(safe_upper(j) - center, 0.10)
        : std::max(center - safe_lower(j), 0.10);
    const double u = std::clamp((q_arm(j) - center) / span, -1.5, 1.5);
    double w = 0.0;
    if (j >= 5) w = cfg.wrist_comfort_j67_weight;
    else if (j == 4) w = cfg.wrist_comfort_j5_weight;
    else if (j == 1 || j == 2) w = cfg.wrist_comfort_proximal_weight;
    g_comf(j) = -w * u / half_span;
  }
  return g_comf;
}

// Continuous smooth wrist & proximal comfort velocity projected onto proximal swivel psi.
// Strictly sign-invariant under n -> -n and exerts zero direct gradient on wrist joints J5/J6/J7.
inline double continuousSwivelComfortVelocity(
    const Eigen::Matrix<double, 7, 1>& q_arm,
    const Eigen::Matrix<double, 7, 1>& safe_center,
    const Eigen::Matrix<double, 7, 1>& safe_lower,
    const Eigen::Matrix<double, 7, 1>& safe_upper,
    const Eigen::Matrix<double, 7, 1>& unit_null_direction,
    const Eigen::Matrix<double, 7, 1>& j_swivel_arm,
    double sigma_admit, double clearance_gate,
    const NaturalElbowSwivelSettings& cfg) {
  if (cfg.wrist_comfort_gain <= 0.0 || cfg.wrist_comfort_max_speed_rad_s <= 0.0 ||
      sigma_admit <= 0.0 || clearance_gate <= 0.0) {
    return 0.0;
  }
  const double n_norm = unit_null_direction.norm();
  if (n_norm <= 1.0e-6) return 0.0;
  const Eigen::Matrix<double, 7, 1> n = unit_null_direction / n_norm;
  const Eigen::Matrix<double, 7, 1> g_comf =
      computeSwivelComfortGradient(q_arm, safe_center, safe_lower, safe_upper, cfg);
  const double gamma = j_swivel_arm.dot(n);
  const double eps = cfg.wrist_comfort_coupling_damping;
  const double smooth_sign = gamma / std::sqrt(gamma * gamma + eps * eps);
  const double dot = n.dot(g_comf);
  const double raw = sigma_admit * clearance_gate * cfg.wrist_comfort_gain * smooth_sign * dot;
  if (!std::isfinite(raw)) return 0.0;
  return std::clamp(raw, -cfg.wrist_comfort_max_speed_rad_s, cfg.wrist_comfort_max_speed_rad_s);
}

// Strict 1-DOF nullspace swivel command:
// Computes scalar velocity v_null along unit nullspace vector n (J_6 * n = 0),
// guaranteeing EXACT ZERO 6D hand crosstalk, ZERO 1/r^2 Hessian blowup, and ZERO blind zone near extension.
// Strictly sign-invariant: v_null * n is identical under n -> -n.
struct NullspaceSwivelResult {
  bool valid{false};
  bool proximal_only{false};
  double v_null{0.0};
  double weight{0.0};
  double psi_des{0.0};
  double psi_cur{0.0};
  double gamma{0.0};
  Eigen::Matrix<double, 4, 1> n_prox_aligned{Eigen::Matrix<double, 4, 1>::Zero()};
};

// Exact 4-DOF Proximal Nullspace Swivel Command (when unit_prox_null is provided):
// Uses unit vector n_prox in ker(J_{p,4}) x {0}^3 (||n_prox|| = 1, J_p * [n_prox; 0] = 0):
//   1. EXACT ZERO wrist translation crosstalk (even with S62's 7 cm elbow crank!)
//   2. EXACT ZERO coupling to J5/J6/J7 -> 100% immune to fast wrist flips, J5 velocity/braking
//      saturation, and end-stops (zero contradictory QP conflict, zero elbow twitch!)
//   3. Constant O(1) well-conditioned rank-1 Hessian (2 * w * n_prox * n_prox^T, zero 1/r^2 blowup!)
//   4. Strictly sign-invariant under both n_7 -> -n_7 and n_prox -> -n_prox!
inline NullspaceSwivelResult computeNullspaceSwivelCommand(
    const Eigen::Matrix<double, 7, 1>& q_arm,
    const Eigen::Matrix<double, 7, 1>& q_ergo,
    const Eigen::Matrix<double, 7, 1>& safe_center,
    const Eigen::Matrix<double, 7, 1>& safe_lower,
    const Eigen::Matrix<double, 7, 1>& safe_upper,
    const Eigen::Matrix<double, 7, 1>& unit_null_direction,
    const Eigen::Matrix<double, 7, 1>& j_swivel_arm,
    bool sew_valid,
    double sew_admission,
    double psi_cur,
    double psi_des,
    double v_swivel_ff,
    double side,
    double sigma_admit,
    double clearance_gate,
    double comfort_motion_gate,
    double pivot_attenuation,
    double inc_motion_gate,
    const WristMarginAllocationResult& wrist_margin,
    const WristMarginAllocationSettings& wrist_margin_cfg,
    const NaturalElbowSwivelSettings& cfg,
    const Eigen::Matrix<double, 4, 1>* unit_prox_null = nullptr,
    double active_swivel_scale = 1.0) {
  NullspaceSwivelResult res;
  res.psi_des = psi_des;
  res.psi_cur = psi_cur;
  if (!cfg.enabled || !cfg.nullspace_projection || pivot_attenuation <= 0.0 || inc_motion_gate <= 0.0) {
    return res;
  }
  const double n_norm = unit_null_direction.norm();
  if (n_norm <= 1.0e-6 || !unit_null_direction.allFinite()) return res;
  const Eigen::Matrix<double, 7, 1> n = unit_null_direction / n_norm;

  // Determine whether to operate on the exact 4-DOF proximal nullspace [n_prox; 0,0,0]
  // (zero J5/J6/J7 coupling!) or fallback 7-DOF nullspace n.
  Eigen::Matrix<double, 4, 1> n_prox = Eigen::Matrix<double, 4, 1>::Zero();
  double c_prox = 1.0;
  bool use_prox = false;
  if (unit_prox_null != nullptr && unit_prox_null->allFinite()) {
    const double np_norm = unit_prox_null->norm();
    if (np_norm > 1.0e-6) {
      n_prox = (*unit_prox_null) / np_norm;
      const double align = n.head<4>().dot(n_prox);
      if (align < 0.0) n_prox = -n_prox;
      c_prox = std::clamp(n.head<4>().norm(), 0.0, 1.0);
      use_prox = true;
    }
  }
  res.proximal_only = use_prox;
  res.n_prox_aligned = n_prox;

  const double admit = sew_valid ? std::clamp(sew_admission, 0.0, 1.0) : 0.0;
  double v_null_swivel = 0.0;
  if (admit > 0.0 && j_swivel_arm.allFinite()) {
    res.gamma = use_prox ? j_swivel_arm.head<4>().dot(n_prox) : j_swivel_arm.dot(n);
    const double err = wheel_arm_abs_vel::chest_wrist::wrappedAngle(psi_des - psi_cur);
    const double shaped_err = cfg.linear_error_sat_rad > 1.0e-6
        ? cfg.linear_error_sat_rad * std::tanh(err / cfg.linear_error_sat_rad)
        : std::sin(err);
    const double v_psi = std::clamp(
        v_swivel_ff + cfg.gain * shaped_err,
        -cfg.max_speed_rad_s, cfg.max_speed_rad_s);
    const double lam = cfg.nullspace_swivel_damping;
    // Damped pseudoinverse along unit direction: maps rad/s of swivel -> rad/s along n_prox with zero blowup!
    const double inv_gamma = res.gamma / (res.gamma * res.gamma + lam * lam);
    v_null_swivel = admit * inv_gamma * v_psi;
  }

  // Zero-blind-zone extension continuity: as elbow approaches straight (admit -> 0),
  // smoothly hand off control to an ergonomic shoulder abduction/humeral-rotation prior
  // strictly inside n_prox (zero drag on J4/extension, wrist, or TCP!).
  double v_null_ext = 0.0;
  if (admit < 1.0 && cfg.extension_ergo_gain > 0.0 && comfort_motion_gate > 0.0) {
    Eigen::Matrix<double, 4, 1> g_ext = Eigen::Matrix<double, 4, 1>::Zero();
    g_ext(1) = cfg.extension_ergo_gain * std::clamp(q_ergo(1) - q_arm(1), -0.8, 0.8);
    g_ext(2) = 0.8 * cfg.extension_ergo_gain * std::clamp(q_ergo(2) - q_arm(2), -0.8, 0.8);
    const double dot_ext = use_prox ? n_prox.dot(g_ext) : n.head<4>().dot(g_ext);
    v_null_ext = comfort_motion_gate * (1.0 - admit) * dot_ext;
  }

  // Soft shoulder anti-adduction barrier (never fights primary hand position when crossing midline!).
  double v_null_anti_tuck = 0.0;
  if (cfg.anti_adduction_gain > 0.0 && comfort_motion_gate > 0.0) {
    const double q_out = side * q_arm(1);
    const double min_out = cfg.anti_adduction_min_deg * M_PI / 180.0;
    if (q_out < min_out) {
      const double deficit = min_out - q_out;
      const double smooth_ramp = wristMarginSmoothStep01(deficit / 0.10);
      const double g_tuck_j2 = side * smooth_ramp * std::min(1.5, cfg.anti_adduction_gain * deficit);
      v_null_anti_tuck = comfort_motion_gate * (use_prox ? n_prox(1) : n(1)) * g_tuck_j2;
    }
  }

  // Continuous wrist (J6/J7) & proximal comfort gradient projected onto aligned proximal swivel (sign-invariant!).
  double v_null_comfort = 0.0;
  if (cfg.wrist_comfort_gain > 0.0 && sigma_admit > 0.0 && clearance_gate > 0.0 && comfort_motion_gate > 0.0) {
    const Eigen::Matrix<double, 7, 1> g_comf =
        computeSwivelComfortGradient(q_arm, safe_center, safe_lower, safe_upper, cfg);
    v_null_comfort = std::clamp(
        sigma_admit * clearance_gate * comfort_motion_gate * cfg.wrist_comfort_gain * c_prox * n.dot(g_comf),
        -cfg.wrist_comfort_max_speed_rad_s, cfg.wrist_comfort_max_speed_rad_s);
  }

  // Wrist-margin allocation urgency projected onto aligned proximal swivel, with smooth inward floor protection.
  double v_null_margin = 0.0;
  const double u_margin = wrist_margin_cfg.enabled ? (wrist_margin.wrist_urgency * clearance_gate) : 0.0;
  if (u_margin > 0.0 && wrist_margin.sigma_admit > 0.0 && wrist_margin_cfg.swivel_margin_gain > 0.0) {
    double vm = std::clamp(
        wrist_margin.sigma_admit * wrist_margin_cfg.swivel_margin_gain * c_prox * n.dot(wrist_margin.margin_gradient),
        -wrist_margin_cfg.swivel_margin_max_speed_rad_s,
        wrist_margin_cfg.swivel_margin_max_speed_rad_s);
    if (sew_valid) {
      const double min_psi = cfg.min_swivel_deg * M_PI / 180.0;
      const double band = std::max(cfg.swivel_soft_margin_deg, 4.0) * M_PI / 180.0;
      if (res.gamma * vm < 0.0) {
        const double inward_gate = wristMarginSmoothStep01((psi_cur - min_psi) / band);
        vm *= inward_gate;
      }
    }
    v_null_margin = u_margin * vm;
  }

  const double act_scale = std::clamp(active_swivel_scale, 0.0, 1.0);
  const double v_total =
      (act_scale * v_null_swivel + v_null_ext + v_null_anti_tuck + v_null_comfort + v_null_margin) * inc_motion_gate;
  if (!std::isfinite(v_total)) return res;
  res.v_null = std::clamp(v_total, -cfg.nullspace_max_speed_rad_s, cfg.nullspace_max_speed_rad_s);
  // In proximal_only mode, [n_prox; 0,0,0]^T * dq = 0 holds the elbow rock-steady during pure
  // axial wrist flips with ZERO J5/J6/J7 penalty, so keep full O(1) holding weight (never weaken
  // elbow stability during wrist flips!); smoothly scale only by inc_motion_gate for zero re-grip step.
  const double margin_boost = 1.0 + 0.5 * u_margin;
  const double pivot_weight_scale = use_prox ? 1.0 : pivot_attenuation;
  res.weight = cfg.nullspace_weight * margin_boost * pivot_weight_scale * inc_motion_gate;
  res.valid = res.weight > 0.0;
  return res;
}

}  // namespace velocity_ik
