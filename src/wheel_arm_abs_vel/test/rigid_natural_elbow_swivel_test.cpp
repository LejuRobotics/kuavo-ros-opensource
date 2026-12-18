#include "../velocity_ik/natural_elbow_swivel.h"
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  using namespace velocity_ik;

  const Eigen::Vector3d down(0.0, 0.0, -1.0);
  const Eigen::Vector3d p_s(0.0, 0.2527, 0.227);

  // 1. Singularity-freedom of Stereographic SEW across forward, overhead (+Z),
  //    straight-down (-Z), and lateral (+Y) wrist directions.
  for (const Eigen::Vector3d& dir : {
           Eigen::Vector3d(1.0, 0.0, 0.0),
           Eigen::Vector3d(0.0, 0.0, 1.0),
           Eigen::Vector3d(0.0, 0.0, -1.0),
           Eigen::Vector3d(0.0, 1.0, 0.0),
           Eigen::Vector3d(0.5, 0.6, 0.62).normalized()}) {
    const auto f = computeStereoSewFrame(dir, down);
    assert(f.valid && f.admission > 0.99);
    assert(std::abs(f.ex.norm() - 1.0) < 1e-12);
    assert(std::abs(f.ey.norm() - 1.0) < 1e-12);
    assert(std::abs(f.ex.dot(f.u)) < 1e-12);
    assert(std::abs(f.ey.dot(f.u)) < 1e-12);
    assert(std::abs(f.ex.dot(f.ey)) < 1e-12);
  }
  // Verify anatomical conventions: forward -> ex=-Z, overhead -> ex=+X, hanging down -> ex=-X.
  assert((computeStereoSewFrame(Eigen::Vector3d(1, 0, 0), down).ex - Eigen::Vector3d(0, 0, -1)).norm() < 1e-12);
  assert((computeStereoSewFrame(Eigen::Vector3d(0, 0, 1), down).ex - Eigen::Vector3d(1, 0, 0)).norm() < 1e-12);
  assert((computeStereoSewFrame(Eigen::Vector3d(0, 0, -1), down).ex - Eigen::Vector3d(-1, 0, 0)).norm() < 1e-12);

  // 2. Exact finite-difference verification of stereoSewJacobian on both left (+1) and right (-1) arms!
  for (double side : {1.0, -1.0}) {
    const Eigen::Vector3d s(0.0, 0.2527 * side, 0.227);
    const Eigen::Vector3d w = s + Eigen::Vector3d(0.32, 0.08 * side, -0.09);
    const Eigen::Vector3d e = s + Eigen::Vector3d(0.11, 0.16 * side, -0.22);
    const auto st = computeStereoSewState(s, e, w, down, side, 0.05, 0.10);
    assert(st.valid);
    // Test Jacobian against central finite differences on all 6 coordinates of (e, w).
    Eigen::Matrix<double, 3, 6> Je = Eigen::Matrix<double, 3, 6>::Zero();
    Eigen::Matrix<double, 3, 6> Jw = Eigen::Matrix<double, 3, 6>::Zero();
    Je.leftCols<3>().setIdentity();
    Jw.rightCols<3>().setIdentity();
    const Eigen::Matrix<double, 1, 6> J_ana = stereoSewJacobian(e - s, w - s, side, st, Je, Jw);
    const double eps = 1.0e-6;
    for (int k = 0; k < 6; ++k) {
      Eigen::Vector3d ep = e, em = e, wp = w, wm = w;
      if (k < 3) {
        ep(k) += eps;
        em(k) -= eps;
      } else {
        wp(k - 3) += eps;
        wm(k - 3) -= eps;
      }
      const double psip = computeStereoSewState(s, ep, wp, down, side, 0.05, 0.10).psi;
      const double psim = computeStereoSewState(s, em, wm, down, side, 0.05, 0.10).psi;
      const double fd = wheel_arm_abs_vel::chest_wrist::wrappedAngle(psip - psim) / (2.0 * eps);
      assert(std::abs(J_ana(0, k) - fd) < 1.0e-6);
    }
  }

  // 3. Biomimetic desired swivel + wrist-roll invariance + analytical feedforward verification.
  NaturalElbowSwivelSettings cfg;
  cfg.enabled = true;
  cfg.use_stereographic = true;
  cfg.weight = 0.14;
  cfg.gain = 10.0;
  cfg.outward_deg = 38.0;
  cfg.max_speed_rad_s = 4.2;
  cfg.wrist_dir_weight = 0.85;
  cfg.pos_outward_y_deg_per_m = 20.0;
  cfg.pos_outward_z_deg_per_m = -28.0;
  cfg.pos_outward_x_deg_per_m = -15.0;
  cfg.min_swivel_deg = 12.0;
  cfg.max_swivel_deg = 75.0;
  cfg.swivel_soft_margin_deg = 8.0;
  cfg.linear_error_sat_rad = 0.45;
  cfg.feedforward_scale = 1.0;
  cfg.feedforward_max_speed_rad_s = 4.0;
  cfg.wrist_comfort_gain = 2.2;
  cfg.validate();

  // S62 neutral forward pose: -Z points +X (forward), so +Z (d_back) points -X.
  const Eigen::Matrix3d R_fwd = Eigen::AngleAxisd(-0.5 * M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d p_w_mid = p_s + Eigen::Vector3d(0.32, 0.05, -0.05);
  const double psi_fwd = desiredNaturalSwivelAngle(p_s, p_w_mid, R_fwd, down, 1.0, cfg);

  // 3a. Pure J5 forearm roll (rotating around hand local Z axis = R_fwd.col(2)) MUST NOT change psi*
  //     and MUST produce zero feedforward!
  for (double roll : {-1.2, -0.6, 0.6, 1.2}) {
    const Eigen::Matrix3d R_rolled = R_fwd * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const double psi_rolled = desiredNaturalSwivelAngle(p_s, p_w_mid, R_rolled, down, 1.0, cfg);
    assert(std::abs(psi_rolled - psi_fwd) < 1.0e-12);
  }
  const Eigen::Vector3d omega_pure_roll = 8.0 * R_fwd.col(2);
  const double v_ff_roll = desiredNaturalSwivelFeedforward(
      p_s, p_w_mid, R_fwd, Eigen::Vector3d::Zero(), omega_pure_roll, down, 1.0, cfg);
  assert(std::abs(v_ff_roll) < 1.0e-9);

  // 3b. Pointing fingers inward (left arm fingers toward -Y -> +Z points +Y outward) raises psi* outward!
  const Eigen::Matrix3d R_inward = Eigen::AngleAxisd(-0.5 * M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
  // Verify -R_inward.col(2) points toward -Y (inward for left arm):
  // AngleAxis(-pi/2, X) maps +Z -> +Y, so -Z -> -Y (inward!) and +Z (d_back) -> +Y (outward!).
  assert(R_inward.col(2).y() > 0.99);
  const double psi_inward = desiredNaturalSwivelAngle(p_s, p_w_mid, R_inward, down, 1.0, cfg);
  assert(psi_inward > psi_fwd + 0.25);

  // 3c. Anatomical clamp keeps psi* strictly inside [min_swivel_deg, max_swivel_deg] even for extreme outward hand!
  const Eigen::Matrix3d R_extreme_out = Eigen::AngleAxisd(0.5 * M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const double psi_extreme = desiredNaturalSwivelAngle(p_s, p_w_mid, R_extreme_out, down, 1.0, cfg);
  assert(psi_extreme >= cfg.min_swivel_deg * M_PI / 180.0 - 1.0e-9);
  assert(psi_extreme <= cfg.max_swivel_deg * M_PI / 180.0 + 1.0e-9);

  // 3d. Non-axial wrist tilt produces nonzero, sign-correct feedforward aligned with psi* change!
  const Eigen::Vector3d omega_yaw(0.0, 0.0, -2.0);  // rotates fingers inward (-Y) -> raises psi*!
  const double v_ff_yaw = desiredNaturalSwivelFeedforward(
      p_s, p_w_mid, R_fwd, Eigen::Vector3d::Zero(), omega_yaw, down, 1.0, cfg);
  assert(v_ff_yaw > 0.15);

  // 3e. Stage-4 anti-tuck checks:
  //   - Reaching inward across the chest (rel_y_out < 0) with natural Quest wrist tilt (d_back inward)
  //     must NEVER pull the elbow inward;
  //   - Raising the hand higher (+Z) with positive pos_outward_z flares the elbow MORE outward.
  NaturalElbowSwivelSettings s4 = cfg;
  s4.outward_deg = 42.0;
  s4.min_radius_m = 0.020;
  s4.full_radius_m = 0.065;
  s4.wrist_dir_weight = 0.35;
  s4.pos_outward_y_deg_per_m = 15.0;
  s4.pos_outward_z_deg_per_m = 30.0;
  s4.pos_outward_x_deg_per_m = 0.0;
  s4.min_swivel_deg = 30.0;
  s4.validate();
  const Eigen::Vector3d p_w_across = p_s + Eigen::Vector3d(0.45, -0.15, 0.0);
  const Eigen::Matrix3d R_quest_inward_dback =
      Eigen::AngleAxisd(0.40, Eigen::Vector3d::UnitZ()).toRotationMatrix() * R_fwd;
  const double psi_across = desiredNaturalSwivelAngle(p_s, p_w_across, R_quest_inward_dback, down, 1.0, s4);
  assert(psi_across > 40.0 * M_PI / 180.0);
  const double psi_low = desiredNaturalSwivelAngle(p_s, p_s + Eigen::Vector3d(0.35, 0.0, -0.25), R_fwd, down, 1.0, s4);
  const double psi_high = desiredNaturalSwivelAngle(p_s, p_s + Eigen::Vector3d(0.35, 0.0, 0.10), R_fwd, down, 1.0, s4);
  assert(psi_high > psi_low + 6.0 * M_PI / 180.0);

  // 4. Continuous wrist comfort nullspace velocity is sign-invariant under n -> -n.
  Eigen::Matrix<double, 7, 1> q_arm, sc, slo, shi, null_dir, j_sw;
  sc << 0.262, 0.0, 0.0, -0.524, 0.0, 0.0, 0.0;
  slo << -1.868, -0.279, -1.187, -2.199, -1.257, -1.047, -0.559;
  shi << 0.532, 1.168, 0.368, -0.105, 1.257, 0.559, 0.559;
  q_arm << -0.2, 0.45, 0.1, -1.5, 0.3, 0.45, 0.2;
  null_dir << 0.06, 0.67, -0.76, -0.03, 0.81, 0.73, -0.34;
  null_dir.normalize();
  j_sw << 0.05, 0.90, -0.50, 0.0, 0.0, 0.0, 0.0;
  const double vc_pos = continuousSwivelComfortVelocity(q_arm, sc, slo, shi, null_dir, j_sw, 1.0, 1.0, cfg);
  const double vc_neg = continuousSwivelComfortVelocity(q_arm, sc, slo, shi, -null_dir, j_sw, 1.0, 1.0, cfg);
  assert(std::abs(vc_pos - vc_neg) < 1.0e-12);
  assert(vc_pos < -0.5);  // High +L6 & +L2 -> pushes swivel negative (tucking) to unload J6!

  // 5. Exact 4-DOF proximal nullspace [n_prox; 0,0,0] has ZERO J5/J6/J7 coupling, holds elbow
  //    at exact zero velocity during pure axial wrist flips, and is sign-invariant under n7 -> -n7 & n_prox -> -n_prox.
  NaturalElbowSwivelSettings ns_cfg = cfg;
  ns_cfg.nullspace_projection = true;
  ns_cfg.nullspace_weight = 2.2;
  ns_cfg.palm_pronation_deg = 0.0;
  ns_cfg.wrist_comfort_j5_weight = 0.0;
  ns_cfg.validate();
  WristMarginAllocationSettings wm_cfg;
  WristMarginAllocationResult wm_res;
  const Eigen::Matrix<double, 4, 1> n_prox_pos = null_dir.head<4>().normalized();
  const Eigen::Matrix<double, 4, 1> n_prox_neg = -n_prox_pos;
  const double psi_eq = 0.75;
  // Pure axial wrist flip at equilibrium: v_null == 0 and full holding weight stays active!
  const auto ns_hold = computeNullspaceSwivelCommand(
      q_arm, sc, sc, slo, shi, null_dir, j_sw, true, 1.0, psi_eq, psi_eq, 0.0, 1.0,
      1.0, 1.0, 0.0, 0.25, 1.0, wm_res, wm_cfg, ns_cfg, &n_prox_pos, 0.25);
  assert(ns_hold.valid && ns_hold.proximal_only);
  assert(std::abs(ns_hold.v_null) < 1.0e-12);
  assert(std::abs(ns_hold.weight - ns_cfg.nullspace_weight) < 1.0e-12);
  // Active swivel + J6/J7 comfort: strictly sign-invariant under n_7 -> -n_7 AND n_prox -> -n_prox!
  const auto ns_p = computeNullspaceSwivelCommand(
      q_arm, sc, sc, slo, shi, null_dir, j_sw, true, 1.0, psi_eq, psi_eq + 0.2, 0.3, 1.0,
      1.0, 1.0, 1.0, 1.0, 1.0, wm_res, wm_cfg, ns_cfg, &n_prox_pos, 1.0);
  const auto ns_n = computeNullspaceSwivelCommand(
      q_arm, sc, sc, slo, shi, -null_dir, j_sw, true, 1.0, psi_eq, psi_eq + 0.2, 0.3, 1.0,
      1.0, 1.0, 1.0, 1.0, 1.0, wm_res, wm_cfg, ns_cfg, &n_prox_neg, 1.0);
  const auto ns_m = computeNullspaceSwivelCommand(
      q_arm, sc, sc, slo, shi, null_dir, j_sw, true, 1.0, psi_eq, psi_eq + 0.2, 0.3, 1.0,
      1.0, 1.0, 1.0, 1.0, 1.0, wm_res, wm_cfg, ns_cfg, &n_prox_neg, 1.0);
  assert(ns_p.valid && ns_n.valid && ns_m.valid);
  assert((ns_p.v_null * ns_p.n_prox_aligned - ns_n.v_null * ns_n.n_prox_aligned).norm() < 1.0e-12);
  assert((ns_p.v_null * ns_p.n_prox_aligned - ns_m.v_null * ns_m.n_prox_aligned).norm() < 1.0e-12);

  std::cout << "rigid_natural_elbow_swivel_test PASS: psi_fwd=" << psi_fwd * 180.0 / M_PI
            << "deg psi_inward=" << psi_inward * 180.0 / M_PI
            << "deg v_ff_roll=" << v_ff_roll
            << " v_ff_yaw=" << v_ff_yaw
            << " vc=" << vc_pos << "\n";
  return 0;
}
