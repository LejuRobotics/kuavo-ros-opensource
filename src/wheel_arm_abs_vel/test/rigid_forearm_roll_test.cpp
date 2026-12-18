#include "../velocity_ik/forearm_roll_task.h"
#include "../velocity_ik/wrist_margin_allocation.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

int main() {
  using namespace velocity_ik;
  ForearmRollSettings cfg;
  cfg.enabled = true;
  cfg.max_shoulder_roll_assist_rad_s = 0.35;
  cfg.saturated_roll_weight_scale = 0.15;
  cfg.position_limit_roll_assist_scale = 0.0;
  cfg.excess_deadband_rad_s = 0.30;
  cfg.weight_transition_rad_s = 1.0;
  cfg.j5_allocation_weight = 4.0;
  cfg.wrist_pivot_proximal_weight = 2.5;
  cfg.wrist_pivot_radius_m = 0.13;
  cfg.wrist_pivot_onset_rad_s = 0.90;
  cfg.wrist_quiet_speed_onset_m_s = 0.20;
  cfg.wrist_quiet_speed_full_m_s = 0.45;
  cfg.roll_pivot_radius_extension_m = 0.09;
  cfg.roll_catchup_j2_weight = 6.0;
  cfg.roll_catchup_onset_rad_s = 1.35;

  const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
  // 1. Unsaturated request stays untouched.
  const auto ok = forearmRollTask(Eigen::Vector3d(4.0, 1.0, -0.5), axis, -9.5, 9.5, 1.0, 1.0, cfg);
  assert(!ok.saturated && (ok.velocity - Eigen::Vector3d(4.0, 1.0, -0.5)).norm() < 1e-12);

  // 2. Speed-saturated request caps shoulder assist to max_shoulder_roll_assist_rad_s and preserves orthogonal axes.
  const auto sat = forearmRollTask(Eigen::Vector3d(15.0, 1.2, -0.7), axis, -9.5, 9.5, 1.0, 1.0, cfg);
  assert(sat.saturated);
  assert(std::abs(sat.velocity.x() - (9.5 + 0.35)) < 1e-9);
  assert(std::abs(sat.velocity.y() - 1.2) < 1e-12 && std::abs(sat.velocity.z() + 0.7) < 1e-12);
  assert(std::abs(sat.feasible_joint_speed - 9.5) < 1e-12);
  assert(std::abs(sat.sqrt_weight(0, 0) - std::sqrt(0.15)) < 1e-9);
  assert(std::abs(sat.sqrt_weight(1, 1) - 1.0) < 1e-12 && std::abs(sat.sqrt_weight(2, 2) - 1.0) < 1e-12);

  // 3. At J5 position limit (outward_scale == 0), assist drops to 0.0 so shoulder is NOT recruited.
  const auto pos_lim = forearmRollTask(Eigen::Vector3d(6.0, 0.0, 0.0), axis, -9.5, 0.0, 1.0, 0.0, cfg);
  assert(pos_lim.saturated && std::abs(pos_lim.velocity.x()) < 1e-12);
  assert(std::abs(pos_lim.feasible_joint_speed) < 1e-12);

  // 4. In-place wrist pivot activates proximal lock; fast translation releases it cleanly.
  const auto pivot = proximalRollWeights(Eigen::Vector3d(0.05, 0.0, 0.0), Eigen::Vector3d(10.0, 0.0, 0.0),
                                         Eigen::Vector3d::Zero(), axis, 4.0, cfg);
  assert(pivot.pivot > 2.4 && pivot.axial_pivot > 2.4 && pivot.shoulder_catchup > 5.9);

  const auto reach = proximalRollWeights(Eigen::Vector3d(0.90, 0.0, 0.0), Eigen::Vector3d(2.0, 0.0, 0.0),
                                         Eigen::Vector3d::Zero(), axis, 0.5, cfg);
  assert(reach.pivot == 0.0 && reach.axial_pivot == 0.0 && reach.shoulder_catchup == 0.0);

  // 5. Fast arm translation + fast wrist flip simultaneously releases proximal pivot brake via wrist_quiet_speed.
  const auto fast_combo = proximalRollWeights(Eigen::Vector3d(0.95, 0.0, 0.0), Eigen::Vector3d(15.0, 0.0, 0.0),
                                              Eigen::Vector3d::Zero(), axis, 4.0, cfg);
  assert(fast_combo.pivot == 0.0 && fast_combo.axial_pivot == 0.0 && fast_combo.shoulder_catchup > 5.9);

  // 6. Proximal-only swivel wrist-margin allocation: centered wrist leaves proximal lock & swivel untouched;
  //    saturated J6 releases proximal lock and drives proximal swivel J_psi (zero on J5/J6/J7) to unload J6.
  WristMarginAllocationSettings wm_cfg;
  wm_cfg.enabled = true;
  wm_cfg.validate();
  Eigen::Matrix<double, 7, 1> safe_c, safe_lo, safe_hi;
  safe_c << 0.262, 0.0, 0.0, -0.524, 0.0, 0.0, 0.0;
  safe_lo << -1.868, -0.279, -1.187, -2.199, -1.257, -1.047, -0.559;
  safe_hi << 0.532, 1.168, 0.368, -0.105, 1.257, 0.559, 0.559;  // S62 left arm (L6 upper = +32 deg)
  Eigen::Matrix<double, 7, 1> null_dir, j_swivel;
  null_dir << 0.10, -0.70, 0.35, 0.15, -0.20, -0.52, -0.20;
  null_dir.normalize();
  // Positive swivel opens elbow outward (+L2); strictly zero on wrist joints J5/J6/J7.
  j_swivel << 0.05, 0.90, -0.30, 0.0, 0.0, 0.0, 0.0;

  // 6a. Centered wrist + small non-axial error -> full proximal lock, zero wrist urgency & zero margin swivel.
  Eigen::Matrix<double, 7, 1> q_mid;
  q_mid << -0.1, 0.35, -0.2, -1.5, 0.1, 0.10, 0.05;
  const auto mid = computeWristMarginAllocation(q_mid, safe_c, safe_lo, safe_hi, null_dir, 0.12, 0.02, wm_cfg);
  assert(std::abs(mid.proximal_lock_scale - 1.0) < 1e-12);
  assert(mid.wrist_urgency == 0.0);
  assert(swivelWristMarginVelocity(j_swivel, mid, wm_cfg) == 0.0);

  // 6b. L6 pinned near +32 deg while L2 is flared out (+25 deg): proximal lock drops to 0,
  //     wrist urgency -> 1.0, and margin swivel velocity is negative (tucks L2 inward to unload L6).
  Eigen::Matrix<double, 7, 1> q_sat = q_mid;
  q_sat(1) = 0.43;   // L2 = +24.6 deg
  q_sat(5) = 0.555;  // L6 = +31.8 deg (upper_ratio < 0.01)
  const auto sat_wm = computeWristMarginAllocation(q_sat, safe_c, safe_lo, safe_hi, null_dir, 0.12, 0.02, wm_cfg);
  const double v_swivel_sat = swivelWristMarginVelocity(j_swivel, sat_wm, wm_cfg);
  assert(sat_wm.proximal_lock_scale == 0.0);
  assert(sat_wm.wrist_urgency > 0.99);
  assert(v_swivel_sat < -1.0);  // negative swivel tucks elbow inward

  // 6c. Sign-flip invariance of SVD null_direction: +n and -n produce identical swivel velocity.
  const auto sat_flip = computeWristMarginAllocation(q_sat, safe_c, safe_lo, safe_hi, -null_dir, 0.12, 0.02, wm_cfg);
  const double v_swivel_flip = swivelWristMarginVelocity(j_swivel, sat_flip, wm_cfg);
  assert(std::abs(v_swivel_flip - v_swivel_sat) < 1e-12);

  // 6d. Non-axial orientation error only releases proximal lock past emergency threshold (not normal 5-10 deg flip lag).
  const auto mid_lag = computeWristMarginAllocation(q_mid, safe_c, safe_lo, safe_hi, null_dir, 0.12, 0.12, wm_cfg);
  assert(std::abs(mid_lag.proximal_lock_scale - 1.0) < 1e-12);
  const auto err_rel = computeWristMarginAllocation(q_mid, safe_c, safe_lo, safe_hi, null_dir, 0.12, 0.55, wm_cfg);
  assert(err_rel.proximal_lock_scale == 0.0);

  // 6e. Singularity gate mutes swivel margin velocity when sigma_min <= onset.
  const auto sing = computeWristMarginAllocation(q_sat, safe_c, safe_lo, safe_hi, null_dir, 0.01, 0.02, wm_cfg);
  assert(swivelWristMarginVelocity(j_swivel, sing, wm_cfg) == 0.0);

  // 6f. Clearance gate smoothly backs off margin swivel near torso CBF while keeping large clearance at 1.0.
  assert(std::abs(wristMarginClearanceGate(0.060, wm_cfg) - 1.0) < 1e-12);
  assert(wristMarginClearanceGate(0.032, wm_cfg) > 0.2 && wristMarginClearanceGate(0.032, wm_cfg) < 0.8);
  assert(wristMarginClearanceGate(0.018, wm_cfg) == 0.0);
  assert(std::abs(wristMarginClearanceGate(std::numeric_limits<double>::infinity(), wm_cfg) - 1.0) < 1e-12);

  // 6g. Disabled config is an exact no-op.
  WristMarginAllocationSettings wm_off = wm_cfg;
  wm_off.enabled = false;
  const auto off_res = computeWristMarginAllocation(q_sat, safe_c, safe_lo, safe_hi, null_dir, 0.12, 0.55, wm_off);
  assert(off_res.proximal_lock_scale == 1.0 && off_res.wrist_urgency == 0.0);
  assert(swivelWristMarginVelocity(j_swivel, off_res, wm_off) == 0.0);
  assert(std::abs(wristMarginClearanceGate(0.010, wm_off) - 1.0) < 1e-12);

  // 7. Decoupled transient_roll_assist_rad_s: tiny shoulder assist when J5 is merely
  //    accelerating/braking (outward=1), calm full position-limit assist when at end-stop (outward=0).
  ForearmRollSettings dec_cfg = cfg;
  dec_cfg.max_shoulder_roll_assist_rad_s = 1.0;
  dec_cfg.transient_roll_assist_rad_s = 0.15;
  dec_cfg.position_limit_roll_assist_scale = 0.80;
  const auto tr_free = forearmRollTask(Eigen::Vector3d(10.0, 0.0, 0.0), axis, -2.0, 2.0, 1.0, 1.0, dec_cfg);
  const auto tr_stop = forearmRollTask(Eigen::Vector3d(10.0, 0.0, 0.0), axis, -2.0, 0.0, 1.0, 0.0, dec_cfg);
  assert(tr_free.saturated && std::abs(tr_free.velocity.x() - 2.15) < 1e-9);
  assert(tr_stop.saturated && std::abs(tr_stop.velocity.x() - 0.80) < 1e-9);

  std::cout << "rigid forearm_roll_task PASS: sat_vx=" << sat.velocity.x()
            << " pos_lim_vx=" << pos_lim.velocity.x()
            << " pivot=" << pivot.pivot << " reach=" << reach.pivot
            << " v_swivel_sat=" << v_swivel_sat << "\n";
}
