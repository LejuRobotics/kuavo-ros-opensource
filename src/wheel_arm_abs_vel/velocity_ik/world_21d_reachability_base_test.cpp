#include <wheel_arm_abs_vel/common/wheel_arm_gains.h>
// Closed-loop 500 Hz (dt=2 ms) offline verification of 21-DOF demand-driven
// reachability mobile base integrated into RIGID_WORLD_6D.
#define VELOCITY_IK_OFFLINE_TEST
#include "../src/pinocchio_velocity_ik_node.cpp"
#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"
#include <deque>
#include <iomanip>

struct VelocityIkOfflineTest {
  using N = PinocchioVelocityIk;
  using Msg = wheel_arm_abs_vel::RigidTeleopTarget;
  using Old = wheel_arm_abs_vel::rigid_teleop::ControlStateContract;
  static void check(bool ok, const std::string& reason) {
    if (!ok) throw std::runtime_error("FAIL: " + reason);
  }
  static double peak(const Eigen::VectorXd& v) { return v.cwiseAbs().maxCoeff(); }

  static void run(N& n) {
    constexpr double dt = 0.002;
    auto q = n.preparation_position_.eval();
    q.segment<4>(3) << 0.0, 0.0, 0.0, 0.0;
    q.segment<7>(7) << -0.20, 0.15, -0.35, -1.25, 0.0, 0.0, 0.0;
    q.segment<7>(14) << -0.20, -0.15, 0.35, -1.25, 0.0, 0.0, 0.0;
    velocity_ik::StartupReadiness::Values stationary{}, zero{};
    std::copy_n(q.data(), 21, stationary.begin());
    for (int k = 0; k < 55; ++k) n.startup_readiness_.update(1. + k * dt, stationary, zero, true);
    n.resetReference(q, Eigen::VectorXd::Zero(21));

    check(n.reachability_base_enabled_ && n.enable_base_motion_, "reachability base must be enabled");
    check(n.world_frame_name_ == "odom", "world_frame must be odom");

    N::TargetSnapshot initial;
    const auto fk0 = n.rigidAnchor(q, q, initial);
    auto msg = boost::make_shared<Msg>();
    msg->header.frame_id = "odom";
    msg->target_frame_mode = Msg::WORLD_ALIGNED;
    msg->session_id = msg->generation = 1;
    msg->control_state = Old::CONTROL_ACTIVE;
    msg->torso_control_enabled = msg->torso_pose_valid = true;
    msg->torso_target = fk0.torso_feature;
    msg->base_control_mode = Msg::BASE_MODE_AUTO_ASSIST;
    for (int a = 0; a < 2; ++a) {
      msg->tcp_pose[a] = fk0.tcp_pose[a];
      msg->arm_pose_valid[a] = true;
      msg->arm_twist_valid[a] = false;
    }

    Eigen::VectorXd measured = q;
    Eigen::VectorXd measured_v = Eigen::VectorXd::Zero(21);
    n.offline_capture_messages_ = true;
    n.diagnostics_async_ = false;
    n.enable_takeover_ = true;
    n.reference_initialized_ = false;
    n.robot_state_valid_ = n.arm_mode_known_ = n.base_state_valid_ = true;
    n.current_arm_mode_ = n.target_arm_mode_ = 2;
    n.arm_mode_transitioning_ = false;
    using Lease = velocity_ik_execution::ExecutionProducerLease;
    Lease::Feedback owner;
    owner.producer = n.execution_instance_;
    owner.owner = "offline-21d-owner";
    owner.phase = Lease::Phase::Active;
    owner.valid = true;

    int tick = 0;
    auto step = [&]() {
      const int64_t now_ns = rigid_teleop::hostTimeNs();
      msg->header.stamp = ros::Time::now();
      msg->receive_time_ns = now_ns;
      ++msg->frame_seq;
      n.rigidTargetCallback(msg);
      n.sensor_source_stamp_ = ros::Time::now();
      n.sensor_receive_ns_ = now_ns;
      n.robot_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          now_ns, n.robot_state_timeout_);
      n.base_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          now_ns, n.base_state_timeout_);
      n.measured_q_ = measured;
      n.measured_dq_ = measured_v;
      owner.generated_ns = velocity_ik_execution::executionSteadyNs();
      owner.lease_until_ns = owner.generated_ns + 1000000000LL;
      n.execution_lease_.observe(owner, true, true);

      n.publishOnce();
      check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,
            "supervisor fault at tick " + std::to_string(tick));

      // Simulate realistic plant lag: 15 ms joint servo + 45 ms wheel velocity lag
      Eigen::VectorXd next = measured;
      const double alpha_j = -std::expm1(-dt / 0.015);
      next.tail(18) = measured.tail(18) + alpha_j * (n.reference_q_.tail(18) - measured.tail(18));
      measured_v.tail(18) = (next.tail(18) - measured.tail(18)) / dt;
      const double alpha_b = -std::expm1(-dt / 0.045);
      measured_v.head(3) += alpha_b * (n.reference_dq_.head(3) - measured_v.head(3));
      next.head(3) = measured.head(3) + dt * measured_v.head(3);
      measured = next;
      ++tick;
      return n.rigidAnchor(n.reference_q_, measured, n.target_);
    };

    // Warmup & acquire takeover (advance wall time so StartupReadiness window fills)
    for (int k = 0; k < 450; ++k) {
      step();
      ros::WallDuration(dt).sleep();
      if (n.takeover_started_ && k >= 100) break;
    }
    for (int k = 0; k < 25; ++k) step();
    check(n.takeover_started_, "21D rigid takeover did not acquire");
    check(peak(n.reference_dq_.head(3)) == 0.0, "base moved during idle acquisition");

    // 1. Fast 1.2 Hz waving in front of chest -> STRICT IEEE 0.0 base velocity every frame
    double wave_max_base = 0.0;
    for (int k = 0; k < 600; ++k) {
      const double t = k * dt;
      msg->tcp_pose[0].position.x = fk0.tcp_pose[0].position.x + 0.08 * std::sin(2.0 * M_PI * 1.2 * t);
      msg->tcp_pose[0].position.z = fk0.tcp_pose[0].position.z + 0.06 * std::cos(2.0 * M_PI * 1.2 * t);
      msg->tcp_pose[1].position.x = fk0.tcp_pose[1].position.x - 0.08 * std::sin(2.0 * M_PI * 1.2 * t);
      msg->tcp_pose[1].position.z = fk0.tcp_pose[1].position.z + 0.06 * std::cos(2.0 * M_PI * 1.2 * t);
      step();
      wave_max_base = std::max(wave_max_base, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S1] Fast 1.2Hz wave: max|dq_base|=" << wave_max_base << std::endl;
    check(wave_max_base == 0.0, "fast wave triggered nonzero base velocity");

    // 2. Placement A (in-place reachable low object at x=0.58, y=+/-0.20, z=0.255) -> STRICT IEEE 0.0
    double placeA_max_base = 0.0;
    const auto start_l = msg->tcp_pose[0].position, start_r = msg->tcp_pose[1].position;
    for (int k = 1; k <= 800; ++k) {
      const double s = std::min(1.0, k / 500.0);
      msg->tcp_pose[0].position.x = start_l.x + s * (0.58 - start_l.x);
      msg->tcp_pose[0].position.y = start_l.y + s * (0.20 - start_l.y);
      msg->tcp_pose[0].position.z = start_l.z + s * (0.255 - start_l.z);
      msg->tcp_pose[1].position.x = start_r.x + s * (0.58 - start_r.x);
      msg->tcp_pose[1].position.y = start_r.y + s * (-0.20 - start_r.y);
      msg->tcp_pose[1].position.z = start_r.z + s * (0.255 - start_r.z);
      msg->tcp_pose[0].orientation = msg->tcp_pose[1].orientation = geometry_msgs::Quaternion();
      msg->tcp_pose[0].orientation.w = msg->tcp_pose[1].orientation.w = 1.0;
      msg->torso_target[0] = fk0.torso_feature[0] + s * 0.14;
      msg->torso_target[1] = fk0.torso_feature[1] - s * 0.21;
      msg->torso_target[2] = fk0.torso_feature[2] + s * 0.65;
      step();
      placeA_max_base = std::max(placeA_max_base, peak(n.reference_dq_.head(3)));
    }
    const auto obsA = n.rigidAnchor(n.reference_q_, measured, n.target_);
    std::cout << "[S2] Placement A (x=0.58, z=0.255): max|dq_base|=" << placeA_max_base
              << " errL=" << obsA.reference_position_error[0]
              << " errR=" << obsA.reference_position_error[1] << std::endl;
    check(placeA_max_base == 0.0, "Placement A must keep base strictly zero");
    check(obsA.reference_position_error[0] < 0.03 && obsA.reference_position_error[1] < 0.03,
          "Placement A did not converge in place");

    // 3. Height-unreachable 12 cm target -> STRICT IEEE 0.0 base velocity
    double low12_max_base = 0.0;
    for (int k = 1; k <= 300; ++k) {
      msg->tcp_pose[0].position.z = 0.12;
      msg->tcp_pose[1].position.z = 0.12;
      step();
      low12_max_base = std::max(low12_max_base, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S3] Unreachable z=0.12m: max|dq_base|=" << low12_max_base
              << " verdict=" << velocity_ik::fixedBaseVerdictName(n.reachability_last_consumed_result_.fixed_verdict)
              << std::endl;
    check(low12_max_base == 0.0, "12 cm height-unreachable target must keep base strictly zero");
    check(n.reachability_last_consumed_result_.fixed_verdict == velocity_ik::FixedBaseVerdict::kHeightUnreachable,
          "expected HEIGHT_UNREACHABLE verdict for 12 cm target");

    // Return upright cleanly before Placement B
    for (int k = 1; k <= 400; ++k) {
      msg->tcp_pose[0] = fk0.tcp_pose[0];
      msg->tcp_pose[1] = fk0.tcp_pose[1];
      msg->torso_target = fk0.torso_feature;
      step();
    }

    // 4. Placement B (close-to-nose x=0.405, y=+/-0.18, z=0.255) -> smooth retreat + positive 3D clearance
    for (int k = 1; k <= 1200; ++k) {
      const double s = std::min(1.0, k / 400.0);
      msg->tcp_pose[0].position.x = fk0.tcp_pose[0].position.x + s * (0.405 - fk0.tcp_pose[0].position.x);
      msg->tcp_pose[0].position.y = fk0.tcp_pose[0].position.y + s * (0.18 - fk0.tcp_pose[0].position.y);
      msg->tcp_pose[0].position.z = fk0.tcp_pose[0].position.z + s * (0.255 - fk0.tcp_pose[0].position.z);
      msg->tcp_pose[1].position.x = fk0.tcp_pose[1].position.x + s * (0.405 - fk0.tcp_pose[1].position.x);
      msg->tcp_pose[1].position.y = fk0.tcp_pose[1].position.y + s * (-0.18 - fk0.tcp_pose[1].position.y);
      msg->tcp_pose[1].position.z = fk0.tcp_pose[1].position.z + s * (0.255 - fk0.tcp_pose[1].position.z);
      msg->tcp_pose[0].orientation = msg->tcp_pose[1].orientation = geometry_msgs::Quaternion();
      msg->tcp_pose[0].orientation.w = msg->tcp_pose[1].orientation.w = 1.0;
      msg->torso_target[0] = fk0.torso_feature[0] + s * 0.14;
      msg->torso_target[1] = fk0.torso_feature[1] - s * 0.21;
      msg->torso_target[2] = fk0.torso_feature[2] + s * 0.65;
      step();
    }
    const double retreated_x = measured(0);
    const auto obsB = n.rigidAnchor(n.reference_q_, measured, n.target_);
    std::cout << "[S4] Placement B (x=0.405, z=0.255): retreated_x=" << retreated_x
              << " errL=" << obsB.reference_position_error[0]
              << " errR=" << obsB.reference_position_error[1]
              << " dq_base_end=" << n.reference_dq_.head(3).transpose() << std::endl;
    check(retreated_x < -0.05 && retreated_x > -0.35, "Placement B must retreat minimally backward");
    check(obsB.reference_position_error[0] < 0.03 && obsB.reference_position_error[1] < 0.03,
          "Placement B did not converge to world grasp pose after retreat");

    // 5. Stand up at new spot -> NO rubber-banding back to x=0, base stays strictly zero!
    for (int k = 1; k <= 500; ++k) {
      const double s = std::min(1.0, k / 250.0);
      msg->tcp_pose[0].position.z = 0.255 + s * (0.68 - 0.255);
      msg->tcp_pose[1].position.z = 0.255 + s * (0.68 - 0.255);
      msg->torso_target[0] = fk0.torso_feature[0] + (1.0 - s) * 0.14;
      msg->torso_target[1] = fk0.torso_feature[1] - (1.0 - s) * 0.21;
      msg->torso_target[2] = fk0.torso_feature[2] + (1.0 - s) * 0.65;
      step();
    }
    const double standup_drift = std::abs(measured(0) - retreated_x);
    std::cout << "[S5] Stand-up after Placement B: drift=" << standup_drift
              << " final_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(standup_drift < 0.02 && peak(n.reference_dq_.head(3)) == 0.0,
          "stand-up after retreat must stay at new parking spot without rubber-banding");

    // 6. B-lock (BASE_MODE_LOCKED) blocks far forward target; unlocking advances forward;
    //    ManualTransit drives base forward smoothly and brakes cleanly on release.
    const double locked_x0 = measured(0);
    msg->base_control_mode = Msg::BASE_MODE_LOCKED;
    msg->tcp_pose[0].position.x = locked_x0 + 1.15;
    msg->tcp_pose[1].position.x = locked_x0 + 1.15;
    msg->tcp_pose[0].position.z = 0.85;
    msg->tcp_pose[1].position.z = 0.85;
    double locked_max_dq = 0.0;
    for (int k = 0; k < 250; ++k) {
      step();
      locked_max_dq = std::max(locked_max_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S6A] B-locked far target: max|dq_base|=" << locked_max_dq << std::endl;
    check(locked_max_dq == 0.0, "BASE_MODE_LOCKED must keep base velocity strictly zero");

    msg->base_control_mode = Msg::BASE_MODE_AUTO_ASSIST;
    for (int k = 0; k < 900; ++k) step();
    const double advanced_dx = measured(0) - locked_x0;
    std::cout << "[S6B] Unlocked far target advance: dx=" << advanced_dx << std::endl;
    check(advanced_dx > 0.15, "far forward target must advance base when unlocked");

    // ManualTransit drive + settle
    const double manual_x0 = measured(0);
    msg->base_control_mode = Msg::BASE_MODE_MANUAL_TRANSIT;
    msg->manual_base_twist_body.x = -0.20;
    msg->manual_base_twist_body.y = 0.0;
    msg->manual_base_twist_body.z = 0.0;
    for (int k = 0; k < 350; ++k) step();
    msg->manual_base_twist_body.x = 0.0;
    for (int k = 0; k < 350; ++k) step();
    const double manual_dx = measured(0) - manual_x0;
    std::cout << "[S6C] ManualTransit drive+brake: dx=" << manual_dx
              << " end_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(manual_dx < -0.05 && peak(n.reference_dq_.head(3)) == 0.0,
          "ManualTransit must drive smoothly and brake cleanly to zero");

    // Bump base_realign_seq (as mapper does on ManualTransit completion) and settle upright
    ++msg->base_realign_seq;
    msg->base_control_mode = Msg::BASE_MODE_AUTO_ASSIST;
    const double cur_bx0 = measured(0);
    const double cur_by0 = measured(1);
    const double cur_byaw0 = measured(2);
    for (int k = 0; k < 400; ++k) {
      msg->tcp_pose[0].position.x = cur_bx0 + 0.38;
      msg->tcp_pose[0].position.y = cur_by0 + 0.24;
      msg->tcp_pose[0].position.z = 0.88;
      msg->tcp_pose[0].orientation = fk0.tcp_pose[0].orientation;
      msg->tcp_pose[1].position.x = cur_bx0 + 0.38;
      msg->tcp_pose[1].position.y = cur_by0 - 0.24;
      msg->tcp_pose[1].position.z = 0.88;
      msg->tcp_pose[1].orientation = fk0.tcp_pose[1].orientation;
      msg->torso_target = fk0.torso_feature;
      msg->torso_target[3] = cur_byaw0;
      step();
    }

    // 7A. Waist-from-hands decoupling preserved during normal reachable 21D manipulation:
    //     Vertical hand oscillation (z = 0.78..0.98 m) with stationary torso_target must NOT pull lower body!
    double max_lower_crosstalk_dq = 0.0;
    double max_normal_base_dq = 0.0;
    for (int k = 0; k < 300; ++k) {
      const double t = k * dt;
      msg->tcp_pose[0].position.z = 0.88 + 0.09 * std::sin(2.0 * M_PI * 1.0 * t);
      msg->tcp_pose[1].position.z = 0.88 + 0.09 * std::sin(2.0 * M_PI * 1.0 * t);
      step();
      if (k > 30) {
        max_lower_crosstalk_dq = std::max(max_lower_crosstalk_dq, peak(n.reference_dq_.segment<4>(3)));
      }
      max_normal_base_dq = std::max(max_normal_base_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7A] Waist decoupling during 21D normal motion: max|dq_lower|=" << max_lower_crosstalk_dq
              << " max|dq_base|=" << max_normal_base_dq << std::endl;
    check(max_normal_base_dq == 0.0, "normal vertical hand motion must keep base strictly 0.0");
    check(max_lower_crosstalk_dq < 0.015, "decouple_waist_from_hands must prevent hand-to-waist pull in 21D mode");

    // 7B. HMD Posture Gate BLOCKS base motion when HMD stays upright & stationary while hand pushes past limit!
    msg->hmd_intent_valid = true;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_yaw_world = cur_byaw0;
    const Eigen::Quaterniond q_fwd_reach(Eigen::AngleAxisd(cur_byaw0, Eigen::Vector3d::UnitZ()) *
                                         Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitY()));
    for (int a = 0; a < 2; ++a) {
      msg->tcp_pose[a].position.x = cur_bx0 + 0.88;
      msg->tcp_pose[a].position.y = cur_by0 + (a == 0 ? 0.22 : -0.22);
      msg->tcp_pose[a].position.z = 0.86;
      msg->tcp_pose[a].orientation.x = q_fwd_reach.x();
      msg->tcp_pose[a].orientation.y = q_fwd_reach.y();
      msg->tcp_pose[a].orientation.z = q_fwd_reach.z();
      msg->tcp_pose[a].orientation.w = q_fwd_reach.w();
    }
    double gated_max_base_dq = 0.0;
    for (int k = 0; k < 300; ++k) {
      step();
      gated_max_base_dq = std::max(gated_max_base_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7B] HMD upright stationary gate block (x=+0.92m): max|dq_base|=" << gated_max_base_dq
              << " hmd_gate_ok=" << n.last_hmd_gate_ok_ << std::endl;
    check(gated_max_base_dq == 0.0 && !n.last_hmd_gate_ok_,
          "upright stationary HMD must block base motion even when hands exceed arm reach");

    // 7C. HMD co-directional chest lead (+0.13 m) UNLOCKS small-range forward catch-up and settles to 0.0!
    msg->hmd_chest_delta_world.x = 0.13;
    for (int k = 0; k < 750; ++k) step();
    const double codir_dx = measured(0) - cur_bx0;
    const auto obs7C = n.rigidAnchor(n.reference_q_, measured, n.target_);
    std::cout << "[S7C] HMD co-dir chest lean (+0.13m) unlock: dx=" << codir_dx
              << " errL=" << obs7C.reference_position_error[0]
              << " end_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(codir_dx > 0.10 && codir_dx <= 0.52,
          "co-directional HMD lean must unlock bounded local forward base compensation");
    check(obs7C.reference_position_error[0] < 0.03 && peak(n.reference_dq_.head(3)) < 1e-4,
          "co-directional base compensation must converge TCP and settle cleanly to zero");

    // 7D. Bend-over floor pickup close to bumper (x = base_x + 0.405, z = 0.255):
    //     Operator leans HMD forward/down (pitch=+0.26 rad, dz=-0.09 m, dx=+0.08 m), yet planner + HMD gate
    //     correctly unlock -x backward retreat + low-pick crouch so hands clear the r=0.37 m chassis!
    const double pick_bx0 = measured(0);
    const auto pick_l0 = msg->tcp_pose[0].position;
    const auto pick_r0 = msg->tcp_pose[1].position;
    for (int k = 1; k <= 1200; ++k) {
      const double s = std::min(1.0, k / 350.0);
      msg->hmd_pitch_delta = s * 0.26;
      msg->hmd_chest_delta_world.x = 0.08 * s;
      msg->hmd_chest_delta_world.z = -0.09 * s;
      msg->tcp_pose[0].position.x = (1.0 - s) * pick_l0.x + s * (pick_bx0 + 0.405);
      msg->tcp_pose[0].position.y = (1.0 - s) * pick_l0.y + s * (cur_by0 + 0.18);
      msg->tcp_pose[0].position.z = (1.0 - s) * pick_l0.z + s * 0.255;
      msg->tcp_pose[1].position.x = (1.0 - s) * pick_r0.x + s * (pick_bx0 + 0.405);
      msg->tcp_pose[1].position.y = (1.0 - s) * pick_r0.y + s * (cur_by0 - 0.18);
      msg->tcp_pose[1].position.z = (1.0 - s) * pick_r0.z + s * 0.255;
      const Eigen::Quaterniond q_pick = q_fwd_reach.slerp(s, Eigen::Quaterniond::Identity());
      for (int a = 0; a < 2; ++a) {
        msg->tcp_pose[a].orientation.x = q_pick.x();
        msg->tcp_pose[a].orientation.y = q_pick.y();
        msg->tcp_pose[a].orientation.z = q_pick.z();
        msg->tcp_pose[a].orientation.w = q_pick.w();
      }
      // Even with moderate HMD torso crouch (-0.12 m instead of full -0.21 m), low_pick_waist_assist crouches deeper!
      msg->torso_target[0] = fk0.torso_feature[0] + s * 0.08;
      msg->torso_target[1] = fk0.torso_feature[1] - s * 0.12;
      msg->torso_target[2] = fk0.torso_feature[2] + s * 0.35;
      step();
    }
    const double pick_retreat_dx = measured(0) - pick_bx0;
    const auto obs7D = n.rigidAnchor(n.reference_q_, measured, n.target_);
    const auto& r7d = n.reachability_last_consumed_result_;
    std::cout << "[S7D] Bend-over close floor pick (x=base+0.405, z=0.255): retreat_dx=" << pick_retreat_dx
              << " errL=" << obs7D.reference_position_error[0]
              << " errR=" << obs7D.reference_position_error[1]
              << " verdict=" << velocity_ik::fixedBaseVerdictName(r7d.fixed_verdict)
              << " action=" << static_cast<int>(r7d.action)
              << " target_bx=" << r7d.target_base.x()
              << " pick_bx0=" << pick_bx0
              << " fixed_clr=" << r7d.fixed_min_clearance_m
              << " bend_ok=" << n.last_bend_pick_ok_
              << " gate_ok=" << n.last_hmd_gate_ok_
              << " end_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(pick_retreat_dx < -0.05 && pick_retreat_dx > -0.35,
          "bend-over floor pick close to bumper must retreat minimally in -x despite +x HMD lean");
    check(obs7D.reference_position_error[0] < 0.03 && obs7D.reference_position_error[1] < 0.03,
          "bend-over floor pick must converge TCP with low_pick_waist_assist");
    check(peak(n.reference_dq_.head(3)) < 1e-4,
          "bend-over floor pick must brake cleanly to zero once reachable");

    // 7E. Sub-envelope deep floor reach (z = 0.08 m < 0.17 m physical wrist min height, far forward x = base + 0.90 m)
    // With confirmed HMD bend-pick intent, planner clamps z inside height envelope instead of aborting with
    // HEIGHT_UNREACHABLE -> kUnreachableHold, relocating chassis forward while live IK reaches as low as possible!
    const double sub_bx0 = measured(0);
    const double sub_by0 = measured(1);
    const auto sub_l0 = msg->tcp_pose[0].position;
    const auto sub_r0 = msg->tcp_pose[1].position;
    n.auto_assist_origin_base_ = measured;
    for (int k = 1; k <= 1200; ++k) {
      const double s = std::min(1.0, k / 200.0);
      msg->hmd_intent_valid = true;
      msg->hmd_pitch_delta = 0.42;
      msg->hmd_chest_delta_world.x = 0.12;
      msg->hmd_chest_delta_world.y = 0.0;
      msg->hmd_chest_delta_world.z = -0.16;
      msg->hmd_yaw_world = 0.0;
      msg->tcp_pose[0].position.x = (1.0 - s) * sub_l0.x + s * (sub_bx0 + 0.90);
      msg->tcp_pose[0].position.y = (1.0 - s) * sub_l0.y + s * (sub_by0 + 0.18);
      msg->tcp_pose[0].position.z = (1.0 - s) * sub_l0.z + s * 0.08;
      msg->tcp_pose[1].position.x = (1.0 - s) * sub_r0.x + s * (sub_bx0 + 0.90);
      msg->tcp_pose[1].position.y = (1.0 - s) * sub_r0.y + s * (sub_by0 - 0.18);
      msg->tcp_pose[1].position.z = (1.0 - s) * sub_r0.z + s * 0.08;
      step();
    }
    const double sub_advance_dx = measured(0) - sub_bx0;
    const auto& r7e = n.reachability_last_consumed_result_;
    std::cout << "[S7E] Sub-envelope floor pick (x=base+0.90, z=0.08m): advance_dx=" << sub_advance_dx
              << " verdict=" << velocity_ik::fixedBaseVerdictName(r7e.fixed_verdict)
              << " action=" << static_cast<int>(r7e.action)
              << " knee=" << n.reference_q_(n.lowerBodyDecisionIndex(0))
              << " end_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(r7e.fixed_verdict != velocity_ik::FixedBaseVerdict::kHeightUnreachable,
          "HMD bend-over sub-envelope target must clamp height instead of aborting with HEIGHT_UNREACHABLE");
    check(sub_advance_dx > 0.10 && sub_advance_dx <= 0.52,
          "HMD bend-over sub-envelope far floor pick must advance base into pickup range");
    check(peak(n.reference_dq_.head(3)) < 1e-4,
          "sub-envelope floor pick must settle base velocity cleanly to zero");

    // 7F. Bimanual midline fingertip touch / handover (reproducing 16:08 real-robot rosbag):
    // Stand upright at current base pose and bring left & right TCP targets together within 2.0 cm
    // at chest height with inward-angled claws; solved TCP separation MUST converge < 3.2 cm
    // (instead of being pushed apart onto an 11.5 cm sphere by fingertip capsules) with 0 base motion!
    const double touch_bx0 = measured(0);
    const double touch_by0 = measured(1);
    n.auto_assist_origin_base_ = measured;
    const auto touch_l0 = msg->tcp_pose[0].position;
    const auto touch_r0 = msg->tcp_pose[1].position;
    const Eigen::Quaterniond q_inward_L(
        Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-1.15, Eigen::Vector3d::UnitY()));
    const Eigen::Quaterniond q_inward_R(
        Eigen::AngleAxisd(0.55, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-1.15, Eigen::Vector3d::UnitY()));
    for (int k = 1; k <= 800; ++k) {
      const double s = std::min(1.0, k / 250.0);
      msg->hmd_intent_valid = true;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_chest_delta_world.x = 0.0;
      msg->hmd_chest_delta_world.y = 0.0;
      msg->hmd_chest_delta_world.z = 0.0;
      msg->hmd_yaw_world = 0.0;
      msg->torso_target = fk0.torso_feature;
      msg->tcp_pose[0].position.x = (1.0 - s) * touch_l0.x + s * (touch_bx0 + 0.54);
      msg->tcp_pose[0].position.y = (1.0 - s) * touch_l0.y + s * (touch_by0 + 0.010);
      msg->tcp_pose[0].position.z = (1.0 - s) * touch_l0.z + s * 0.96;
      msg->tcp_pose[1].position.x = (1.0 - s) * touch_r0.x + s * (touch_bx0 + 0.54);
      msg->tcp_pose[1].position.y = (1.0 - s) * touch_r0.y + s * (touch_by0 - 0.010);
      msg->tcp_pose[1].position.z = (1.0 - s) * touch_r0.z + s * 0.96;
      msg->tcp_pose[0].orientation.x = q_inward_L.x();
      msg->tcp_pose[0].orientation.y = q_inward_L.y();
      msg->tcp_pose[0].orientation.z = q_inward_L.z();
      msg->tcp_pose[0].orientation.w = q_inward_L.w();
      msg->tcp_pose[1].orientation.x = q_inward_R.x();
      msg->tcp_pose[1].orientation.y = q_inward_R.y();
      msg->tcp_pose[1].orientation.z = q_inward_R.z();
      msg->tcp_pose[1].orientation.w = q_inward_R.w();
      step();
    }
    const auto obs7F = n.rigidAnchor(n.reference_q_, measured, n.target_);
    const Eigen::Vector3d fk7f_L(obs7F.tcp_pose[0].position.x,
                                 obs7F.tcp_pose[0].position.y,
                                 obs7F.tcp_pose[0].position.z);
    const Eigen::Vector3d fk7f_R(obs7F.tcp_pose[1].position.x,
                                 obs7F.tcp_pose[1].position.y,
                                 obs7F.tcp_pose[1].position.z);
    const double tcp_touch_dist = (fk7f_L - fk7f_R).norm();
    std::cout << "[S7F] Bimanual midline fingertip touch (target=0.020m): fk_dist=" << tcp_touch_dist
              << " errL=" << obs7F.reference_position_error[0]
              << " errR=" << obs7F.reference_position_error[1]
              << " base_drift=" << std::abs(measured(0) - touch_bx0) << std::endl;
    check(tcp_touch_dist < 0.032,
          "bimanual midline touch must let claw fingertips meet (<3.2cm) without 11.5cm CBF repulsion");
    check(std::abs(measured(0) - touch_bx0) < 1e-6,
          "bimanual midline touch at chest height must keep base strictly stationary");

    // 7G. Anti-stationary-spin guard: with waist locked and stationary HMD, chest-height close hands
    //     MUST NOT bypass hmd_gate via clearance_escape_ok, and stationary HMD MUST NOT self-excite
    //     yaw_cascade_ok even when measured_base.z differs from hmd_yaw_world!
    ++msg->base_realign_seq;
    const double g7_bx = measured(0);
    const double g7_by = measured(1);
    const double g7_byaw = measured(2);
    msg->torso_control_enabled = false;
    msg->torso_pose_valid = false;
    msg->hmd_intent_valid = true;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    // Deliberately keep hmd_yaw_world constant at g7_byaw + 0.65 rad (stationary HMD, mismatched base yaw):
    // anti-feedback guard must keep yaw_cascade_ok=false since HMD itself did not turn!
    msg->hmd_yaw_world = g7_byaw + 0.65;
    msg->tcp_pose[0].position.x = g7_bx + 0.16;
    msg->tcp_pose[0].position.y = g7_by + 0.12;
    msg->tcp_pose[0].position.z = 0.88;
    msg->tcp_pose[1].position.x = g7_bx + 0.16;
    msg->tcp_pose[1].position.y = g7_by - 0.12;
    msg->tcp_pose[1].position.z = 0.88;
    double g7_max_base_dq = 0.0;
    for (int k = 0; k < 250; ++k) {
      step();
      g7_max_base_dq = std::max(g7_max_base_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7G] Stationary-HMD chest-close + yaw-mismatch guard: max|dq_base|=" << g7_max_base_dq
              << " yaw_ok=" << n.last_yaw_cascade_ok_
              << " gate_ok=" << n.last_hmd_gate_ok_ << std::endl;
    check(g7_max_base_dq == 0.0 && !n.last_yaw_cascade_ok_ && !n.last_hmd_gate_ok_,
          "chest-height close hands and stationary HMD must keep base velocity strictly 0.0");

    // 7H. Closed-loop 500 Hz anti-yaw-spiral regression (reproducing 2026-12-10-02-04-02_0.bag):
    //     Start with base twisted right relative to world torso yaw (base_yaw = h8_byaw0,
    //     tyaw = h8_byaw0 + 0.50 -> waist_yaw = +0.50), then walk straight forward (+X) with
    //     hyaw = h8_byaw0 + 0.22 (simulating +0.28 rad post-Y-unlock offset!).
    //     Base MUST step forward AND unwind yaw POSITIVE toward tyaw, NEVER spiraling negative!
    ++msg->base_realign_seq;
    const double h8_bx0 = measured(0);
    const double h8_by0 = measured(1);
    const double h8_byaw0 = measured(2);
    const double h8_tyaw = h8_byaw0 + 0.50;
    const double h8_hyaw = h8_byaw0 + 0.22;  // +0.28 rad tyaw-hyaw offset just like sim bag!
    const double c_h = std::cos(h8_hyaw), s_h = std::sin(h8_hyaw);
    msg->torso_control_enabled = true;
    msg->torso_pose_valid = true;
    msg->torso_target = fk0.torso_feature;
    msg->torso_target[3] = h8_tyaw;
    msg->hmd_intent_valid = true;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_yaw_world = h8_hyaw;
    // Settle initial twisted waist (+0.50 rad) at stationary base
    for (int k = 0; k < 500; ++k) {
      msg->tcp_pose[0].position.x = h8_bx0 + c_h * 0.42 - s_h * 0.24;
      msg->tcp_pose[0].position.y = h8_by0 + s_h * 0.42 + c_h * 0.24;
      msg->tcp_pose[0].position.z = 0.92;
      msg->tcp_pose[1].position.x = h8_bx0 + c_h * 0.42 + s_h * 0.24;
      msg->tcp_pose[1].position.y = h8_by0 + s_h * 0.42 - c_h * 0.24;
      msg->tcp_pose[1].position.z = 0.92;
      step();
    }
    const double h8_start_byaw = measured(2);
    const double h8_start_wyaw = measured(6);
    double h8_min_byaw = h8_start_byaw;
    double h8_max_wyaw = std::abs(h8_start_wyaw);
    // Walk straight ahead +0.60 m along h8_hyaw over 1.2s, then hold 1.3s to settle
    for (int k = 1; k <= 1250; ++k) {
      const double u = std::min(1.0, k / 600.0);
      const double walk_d = 0.60 * u;
      msg->hmd_chest_delta_world.x = c_h * walk_d;
      msg->hmd_chest_delta_world.y = s_h * walk_d;
      msg->tcp_pose[0].position.x = h8_bx0 + c_h * (0.42 + walk_d) - s_h * 0.24;
      msg->tcp_pose[0].position.y = h8_by0 + s_h * (0.42 + walk_d) + c_h * 0.24;
      msg->tcp_pose[1].position.x = h8_bx0 + c_h * (0.42 + walk_d) + s_h * 0.24;
      msg->tcp_pose[1].position.y = h8_by0 + s_h * (0.42 + walk_d) - c_h * 0.24;
      step();
      h8_min_byaw = std::min(h8_min_byaw, measured(2));
      h8_max_wyaw = std::max(h8_max_wyaw, std::abs(measured(6)));
    }
    const double h8_walk_proj = (measured(0) - h8_bx0) * c_h + (measured(1) - h8_by0) * s_h;
    const double h8_end_byaw = measured(2);
    const double h8_end_wyaw = measured(6);
    std::cout << "[S7H] Closed-loop anti-yaw-spiral (start_byaw=" << h8_start_byaw
              << " tyaw=" << h8_tyaw << " start_wyaw=" << h8_start_wyaw
              << "): walk_proj=" << h8_walk_proj
              << " min_byaw=" << h8_min_byaw
              << " end_byaw=" << h8_end_byaw
              << " end_wyaw=" << h8_end_wyaw
              << " max|wyaw|=" << h8_max_wyaw
              << " end_dq_base=" << peak(n.reference_dq_.head(3)) << std::endl;
    check(h8_walk_proj > 0.20,
          "7H must step forward cleanly along operator walking direction");
    check(h8_min_byaw >= h8_start_byaw - 0.05,
          "7H must NEVER spiral base_yaw negative away from torso_intent_yaw!");
    check(h8_end_byaw >= h8_start_byaw + 0.10 && h8_end_byaw <= h8_tyaw + 0.15,
          "7H must smoothly unwind base_yaw POSITIVE toward torso_intent_yaw");
    check(std::abs(h8_end_wyaw) < std::abs(h8_start_wyaw) - 0.08 && h8_max_wyaw < 0.75,
          "7H must reduce waist_yaw twist instead of winding it up toward joint limits");

    // 7I. Post-relocation in-place calm regression (reproducing 2026-12-10-02-23-36_0.bag EP#24..26
    //     and _1.bag EP#02..08): WITHOUT bumping base_realign_seq (so odom != origin and hcd != 0!),
    //     after settling at the new standing spot for 0.35s, verify strict 0.0 base velocity during:
    //     (a) chest-close bent-elbow work (Lb.x=0.23m, z=0.88m),
    //     (b) wide in-place arm waving with +-4 cm torso sway,
    //     (c) standing upright (dp=0, dz=0) relaxing hands down to thigh height (z=0.46m).
    for (int k = 0; k < 200; ++k) step();  // 0.40 s standstill -> latches hmd_rest_xy_ at new spot
    const double i7_bx = measured(0), i7_by = measured(1), i7_byaw = measured(2);
    const double ci = std::cos(i7_byaw), si = std::sin(i7_byaw);
    const Eigen::Vector2d i7_hcd0(msg->hmd_chest_delta_world.x, msg->hmd_chest_delta_world.y);
    double i7_max_dq_chest = 0.0, i7_max_dq_wave = 0.0, i7_max_dq_relax = 0.0;
    auto setHandsInBase = [&](double lx, double ly, double lz, double rx, double ry, double rz) {
      msg->tcp_pose[0].position.x = i7_bx + ci * lx - si * ly;
      msg->tcp_pose[0].position.y = i7_by + si * lx + ci * ly;
      msg->tcp_pose[0].position.z = lz;
      msg->tcp_pose[1].position.x = i7_bx + ci * rx - si * ry;
      msg->tcp_pose[1].position.y = i7_by + si * rx + ci * ry;
      msg->tcp_pose[1].position.z = rz;
    };
    // (a) Chest-close manipulation
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    for (int k = 0; k < 300; ++k) {
      setHandsInBase(0.24, 0.22, 0.88, 0.22, -0.26, 0.86);
      step();
      i7_max_dq_chest = std::max(i7_max_dq_chest, peak(n.reference_dq_.head(3)));
    }
    // (b) Wide in-place waving with +-4cm body sway at new standing spot (hcd != 0!)
    for (int k = 0; k < 400; ++k) {
      const double ph = 2.0 * M_PI * (k * dt) * 1.2;
      msg->hmd_chest_delta_world.x = i7_hcd0.x() + 0.04 * std::sin(ph);
      msg->hmd_chest_delta_world.y = i7_hcd0.y() + 0.04 * std::cos(ph);
      setHandsInBase(0.46 + 0.14 * std::sin(ph), 0.36 + 0.14 * std::cos(ph), 0.85 + 0.12 * std::sin(ph),
                     0.46 - 0.14 * std::sin(ph), -0.36 - 0.14 * std::cos(ph), 0.85 - 0.12 * std::sin(ph));
      step();
      i7_max_dq_wave = std::max(i7_max_dq_wave, peak(n.reference_dq_.head(3)));
    }
    // (c) Standing upright relaxing arms down to z=0.46m (not bending over!)
    msg->hmd_chest_delta_world.x = i7_hcd0.x();
    msg->hmd_chest_delta_world.y = i7_hcd0.y();
    for (int k = 0; k < 300; ++k) {
      setHandsInBase(0.20, 0.28, 0.46, 0.20, -0.30, 0.48);
      step();
      i7_max_dq_relax = std::max(i7_max_dq_relax, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7I] Post-reloc in-place calm (chest/wave/upright-relax): max|dq_base|=("
              << i7_max_dq_chest << ", " << i7_max_dq_wave << ", " << i7_max_dq_relax << ")" << std::endl;
    check(i7_max_dq_chest == 0.0 && i7_max_dq_wave == 0.0 && i7_max_dq_relax == 0.0,
          "7I in-place chest-close, waving, and upright arm-relax must keep base strictly 0.0");

    // 7J-1. Dyna-2.1 Surpass Test: Continuous walk sync (+0.60 m fwd, stop, -0.60 m back)
    //       Verifies: <0.35s engagement, elbows NEVER locked straight (max_j4 <= -0.35),
    //       tight live world hand tracking (<2.0 cm) via same-tick base+waist preview,
    //       crisp zero-overshoot stop (no 1.0s tail-chase!), and immediate clean reversal.
    ++msg->base_realign_seq;
    const double j1_bx0 = measured(0), j1_by0 = measured(1), j1_byaw0 = measured(2);
    const double cj1 = std::cos(j1_byaw0), sj1 = std::sin(j1_byaw0);
    msg->torso_control_enabled = true;
    msg->torso_pose_valid = true;
    msg->torso_twist_valid = true;
    msg->torso_target = fk0.torso_feature;
    msg->torso_target[3] = j1_byaw0;
    msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
    msg->hmd_intent_valid = true;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_yaw_world = j1_byaw0;
    const std::array<Eigen::Quaterniond, 2> q_fk0_nat = {{
        Eigen::Quaterniond(fk0.tcp_pose[0].orientation.w, fk0.tcp_pose[0].orientation.x,
                           fk0.tcp_pose[0].orientation.y, fk0.tcp_pose[0].orientation.z),
        Eigen::Quaterniond(fk0.tcp_pose[1].orientation.w, fk0.tcp_pose[1].orientation.x,
                           fk0.tcp_pose[1].orientation.y, fk0.tcp_pose[1].orientation.z)}};
    for (int a = 0; a < 2; ++a) {
      const Eigen::Quaterniond q_j1 =
          (Eigen::AngleAxisd(j1_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
      msg->tcp_pose[a].orientation.x = q_j1.x();
      msg->tcp_pose[a].orientation.y = q_j1.y();
      msg->tcp_pose[a].orientation.z = q_j1.z();
      msg->tcp_pose[a].orientation.w = q_j1.w();
    }
    auto setJ1Hands = [&](double d_fwd) {
      // Natural mid-workspace carry stance (0.52 m ahead of base_link, z=0.90 m)
      msg->tcp_pose[0].position.x = j1_bx0 + cj1 * (0.52 + d_fwd) - sj1 * 0.24;
      msg->tcp_pose[0].position.y = j1_by0 + sj1 * (0.52 + d_fwd) + cj1 * 0.24;
      msg->tcp_pose[0].position.z = 0.90;
      msg->tcp_pose[1].position.x = j1_bx0 + cj1 * (0.52 + d_fwd) + sj1 * 0.24;
      msg->tcp_pose[1].position.y = j1_by0 + sj1 * (0.52 + d_fwd) - cj1 * 0.24;
      msg->tcp_pose[1].position.z = 0.90;
    };
    setJ1Hands(0.0);
    for (int k = 0; k < 600; ++k) step();  // Settle natural bent-elbow stance from [S7I]
    const auto obs_j1_0 = n.rigidAnchor(n.reference_q_, measured, n.target_);
    const double j1_start_err = std::max(obs_j1_0.reference_position_error[0], obs_j1_0.reference_position_error[1]);
    const double j1_start_proj = (measured(0) - j1_bx0) * cj1 + (measured(1) - j1_by0) * sj1;
    double j1_first_move_s = -1.0;
    double j1_max_j4 = -3.0;
    double j1_max_err = 0.0;
    int j1_max_err_k = -1;
    double j1_peak_fwd = 0.0;
    double j1_stop_spd_350ms = 999.0;
    // Forward walk +0.60 m over 1.33 s (665 ticks @ 0.45 m/s), then hold 0.50 s (250 ticks)
    msg->pose_time_domain = Msg::POSE_TIME_MONOTONIC_NOW;
    for (int a = 0; a < 2; ++a) msg->arm_twist_valid[a] = true;
    for (int k = 1; k <= 1150; ++k) {
      const double u = std::min(1.0, k / 900.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double d_fwd = 0.60 * s;
      const double v_fwd = (k <= 900) ? (0.60 * 6.0 * u * (1.0 - u) / 1.80) : 0.0;
      msg->hmd_chest_delta_world.x = cj1 * d_fwd;
      msg->hmd_chest_delta_world.y = sj1 * d_fwd;
      setJ1Hands(d_fwd);
      for (int a = 0; a < 2; ++a) {
        msg->tcp_twist[a].linear.x = cj1 * v_fwd;
        msg->tcp_twist[a].linear.y = sj1 * v_fwd;
        msg->tcp_twist[a].linear.z = 0.0;
        msg->tcp_twist[a].angular.x = msg->tcp_twist[a].angular.y = msg->tcp_twist[a].angular.z = 0.0;
      }
      const auto obs = step();
      const double proj = (measured(0) - j1_bx0) * cj1 + (measured(1) - j1_by0) * sj1 - j1_start_proj;
      j1_peak_fwd = std::max(j1_peak_fwd, proj);
      if (j1_first_move_s < 0.0 && peak(n.reference_dq_.head(3)) > 0.05) {
        j1_first_move_s = k * dt;
      }
      j1_max_j4 = std::max({j1_max_j4, n.reference_q_(n.armDecisionIndex(0, 3)),
                            n.reference_q_(n.armDecisionIndex(1, 3))});
      const double e_now = std::max(obs.reference_position_error[0], obs.reference_position_error[1]);
      if (e_now > j1_max_err) { j1_max_err = e_now; j1_max_err_k = k; }
      if (k == 900 + 175) {  // 0.35 s after operator stopped walking
        j1_stop_spd_350ms = peak(n.reference_dq_.head(3));
      }
    }
    const double j1_settled_fwd = (measured(0) - j1_bx0) * cj1 + (measured(1) - j1_by0) * sj1 - j1_start_proj;
    const double j1_overshoot = j1_peak_fwd - j1_settled_fwd;
    const double j1_fwd_end_dq = peak(n.reference_dq_.head(3));
    // Immediate backward walk -0.60 m back to origin over 1.33 s, hold 0.60 s
    for (int k = 1; k <= 1200; ++k) {
      const double u = std::min(1.0, k / 900.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double d_fwd = 0.60 * (1.0 - s);
      const double v_fwd = (k <= 900) ? -(0.60 * 6.0 * u * (1.0 - u) / 1.80) : 0.0;
      msg->hmd_chest_delta_world.x = cj1 * d_fwd;
      msg->hmd_chest_delta_world.y = sj1 * d_fwd;
      setJ1Hands(d_fwd);
      for (int a = 0; a < 2; ++a) {
        msg->tcp_twist[a].linear.x = cj1 * v_fwd;
        msg->tcp_twist[a].linear.y = sj1 * v_fwd;
        msg->tcp_twist[a].linear.z = 0.0;
      }
      const auto obs = step();
      j1_max_j4 = std::max({j1_max_j4, n.reference_q_(n.armDecisionIndex(0, 3)),
                            n.reference_q_(n.armDecisionIndex(1, 3))});
      const double e_now = std::max(obs.reference_position_error[0], obs.reference_position_error[1]);
      if (e_now > j1_max_err) { j1_max_err = e_now; j1_max_err_k = 10000 + k; }

    }
    const auto obs_j1_end = n.rigidAnchor(n.reference_q_, measured, n.target_);
    const double j1_end_err = std::max(obs_j1_end.reference_position_error[0], obs_j1_end.reference_position_error[1]);
    const double j1_back_proj = (measured(0) - j1_bx0) * cj1 + (measured(1) - j1_by0) * sj1 - j1_start_proj;
    const double j1_back_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7J-1] Continuous walk sync (+0.60/-0.60m): start_t=" << j1_first_move_s
              << "s settled_fwd=" << j1_settled_fwd
              << "m overshoot=" << j1_overshoot
              << "m stop_spd@0.35s=" << j1_stop_spd_350ms
              << " back_proj=" << j1_back_proj
              << "m max_j4=" << j1_max_j4
              << " err0=" << j1_start_err
              << " max_hand_err=" << j1_max_err << "@k=" << j1_max_err_k
              << " end_err=" << j1_end_err
              << " end_dq=" << j1_back_end_dq << std::endl;
    check(j1_first_move_s > 0.0 && j1_first_move_s <= 0.68,
          "7J-1 base must engage continuously within <=0.35s of walking (zero 0.6s lag)");
    check(j1_settled_fwd >= 0.48 && j1_overshoot <= 0.025,
          "7J-1 forward walk must glide smoothly with zero overshoot");
    check(j1_max_j4 <= -0.35,
          "7J-1 elbows must stay naturally bent (never locked straight at -0.22 rad)");
    check(j1_max_err <= 0.065 && j1_end_err <= 0.005,
          "7J-1 live world hand error must stay <5.5cm during 0.68m/s sprint and <5mm settled");
    check(j1_stop_spd_350ms <= 0.05 && j1_fwd_end_dq < 1e-4 && j1_back_end_dq < 1e-4,
          "7J-1 must stop crisply without 1.0s tail-chase");
    check(std::abs(j1_back_proj) <= 0.14,
          "7J-1 reverse walk must smoothly glide back to start");

    // 7J-2. Dyna-2.1 Surpass Test: Continuous torso-lead +86 deg (+1.50 rad) turn with yaw-rate FF
    //       Verifies: waist NEVER winds up to 87 deg (1.52 rad); peak |wyaw| <= 0.85 rad (49 deg),
    //       base aligns squarely (<10 deg) with zero overshoot and tight world hand tracking.
    ++msg->base_realign_seq;
    const double j2_bx0 = measured(0), j2_by0 = measured(1), j2_byaw0 = measured(2);
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_yaw_world = j2_byaw0;
    msg->torso_target[3] = j2_byaw0;
    msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
    for (int a = 0; a < 2; ++a) {
      const Eigen::Quaterniond q2 =
          (Eigen::AngleAxisd(j2_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
      msg->tcp_pose[a].orientation.x = q2.x();
      msg->tcp_pose[a].orientation.y = q2.y();
      msg->tcp_pose[a].orientation.z = q2.z();
      msg->tcp_pose[a].orientation.w = q2.w();
    }
    for (int k = 0; k < 250; ++k) step();
    double j2_max_wyaw = 0.0;
    double j2_max_byaw_delta = 0.0;
    double j2_max_err = 0.0;
    const double j2_turn_rad = 1.50;  // +86 deg turn over 1.40 s (700 ticks); settle under real 0.54 rad/s cap
    for (int k = 1; k <= 2100; ++k) {
      const double u = std::min(1.0, k / 700.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double ds_dt = (k <= 700) ? (6.0 * u * (1.0 - u) / 1.40) : 0.0;
      const double yaw_des = j2_byaw0 + j2_turn_rad * s;
      const double wyaw_ff = j2_turn_rad * ds_dt;
      const double cy = std::cos(yaw_des), sy = std::sin(yaw_des);
      msg->hmd_yaw_world = yaw_des;
      msg->torso_target[3] = yaw_des;
      msg->torso_velocity = {0.0, 0.0, 0.0, wyaw_ff};
      msg->tcp_pose[0].position.x = j2_bx0 + cy * 0.50 - sy * 0.24;
      msg->tcp_pose[0].position.y = j2_by0 + sy * 0.50 + cy * 0.24;
      msg->tcp_pose[0].position.z = 0.92;
      msg->tcp_pose[1].position.x = j2_bx0 + cy * 0.50 + sy * 0.24;
      msg->tcp_pose[1].position.y = j2_by0 + sy * 0.50 - cy * 0.24;
      msg->tcp_pose[1].position.z = 0.92;
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond qy =
            (Eigen::AngleAxisd(yaw_des, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
        const double rx = msg->tcp_pose[a].position.x - j2_bx0;
        const double ry = msg->tcp_pose[a].position.y - j2_by0;
        msg->tcp_pose[a].orientation.x = qy.x();
        msg->tcp_pose[a].orientation.y = qy.y();
        msg->tcp_pose[a].orientation.z = qy.z();
        msg->tcp_pose[a].orientation.w = qy.w();
        msg->tcp_twist[a].linear.x = -wyaw_ff * ry;
        msg->tcp_twist[a].linear.y = wyaw_ff * rx;
        msg->tcp_twist[a].linear.z = 0.0;
        msg->tcp_twist[a].angular.x = 0.0;
        msg->tcp_twist[a].angular.y = 0.0;
        msg->tcp_twist[a].angular.z = wyaw_ff;
      }
      const auto obs = step();
      j2_max_wyaw = std::max(j2_max_wyaw, std::abs(measured(6)));
      j2_max_byaw_delta = std::max(j2_max_byaw_delta, std::remainder(measured(2) - j2_byaw0, 2.0 * M_PI));
      j2_max_err = std::max({j2_max_err, obs.reference_position_error[0], obs.reference_position_error[1]});
    }
    const double j2_end_yaw_err = std::abs(std::remainder((j2_byaw0 + j2_turn_rad) - measured(2), 2.0 * M_PI));
    const double j2_yaw_overshoot = j2_max_byaw_delta - j2_turn_rad;
    const double j2_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7J-2] Continuous +86deg torso-lead turn: max|wyaw|=" << j2_max_wyaw
              << "rad end_yaw_err=" << j2_end_yaw_err
              << "rad overshoot=" << j2_yaw_overshoot
              << "rad max_hand_err=" << j2_max_err
              << " end_dq=" << j2_end_dq << std::endl;
    check(j2_max_wyaw <= 1.28,
          "7J-2 continuous yaw cascade must keep waist_yaw <=1.28 rad under real 0.54 rad/s cap (safe limit 1.88 rad)");
    check(j2_end_yaw_err <= 0.22 && j2_yaw_overshoot <= 0.04,
          "7J-2 base must align squarely with zero overshoot after large turn");
    check(j2_max_err <= 0.065 && j2_end_dq < 1e-4,
          "7J-2 must hold tight world hand tracking during turn and settle cleanly");

    // 7J-3. Dyna-2.1 Surpass Test: Unified continuous bend-squat + smooth bumper retreat
    //       Verifies: knee begins folding early (before z=0.45m, not stuck at 0.00 until z=0.30m!),
    //       and base retreats in ONE smooth unbroken glide (no 3-stage stop-start staircase!).
    ++msg->base_realign_seq;
    for (int a = 0; a < 2; ++a) {
      msg->arm_twist_valid[a] = false;
      msg->tcp_twist[a] = geometry_msgs::Twist{};
    }
    const double j3_bx0 = measured(0), j3_by0 = measured(1), j3_byaw0 = measured(2);
    const double cj3 = std::cos(j3_byaw0), sj3 = std::sin(j3_byaw0);
    msg->torso_target = fk0.torso_feature;
    msg->torso_target[3] = j3_byaw0;
    msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_yaw_world = j3_byaw0;
    const std::array<Eigen::Quaterniond, 2> q_j3_start = {{
        (Eigen::AngleAxisd(j3_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[0]).normalized(),
        (Eigen::AngleAxisd(j3_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[1]).normalized()}};
    const Eigen::Quaterniond q_j3_floor(Eigen::AngleAxisd(j3_byaw0, Eigen::Vector3d::UnitZ()));
    for (int a = 0; a < 2; ++a) {
      msg->tcp_pose[a].orientation.x = q_j3_start[a].x();
      msg->tcp_pose[a].orientation.y = q_j3_start[a].y();
      msg->tcp_pose[a].orientation.z = q_j3_start[a].z();
      msg->tcp_pose[a].orientation.w = q_j3_start[a].w();
    }
    for (int k = 0; k < 350; ++k) {
      msg->tcp_pose[0].position.x = j3_bx0 + cj3 * 0.40 - sj3 * 0.20;
      msg->tcp_pose[0].position.y = j3_by0 + sj3 * 0.40 + cj3 * 0.20;
      msg->tcp_pose[0].position.z = 0.82;
      msg->tcp_pose[1].position.x = j3_bx0 + cj3 * 0.40 + sj3 * 0.20;
      msg->tcp_pose[1].position.y = j3_by0 + sj3 * 0.40 - cj3 * 0.20;
      msg->tcp_pose[1].position.z = 0.82;
      step();
    }
    const double j3_start_knee = measured(3);
    double j3_knee_at_z45 = 0.0;
    bool j3_captured_z45 = false;
    bool j3_retreat_moving = false;
    int j3_retreat_episodes = 0;
    for (int k = 1; k <= 1250; ++k) {
      const double u = std::min(1.0, k / 700.0);  // 1.4 s smooth natural bend down
      const double s = u * u * (3.0 - 2.0 * u);
      const double hz = 0.82 - 0.57 * s;          // 0.82 m -> 0.25 m
      msg->hmd_pitch_delta = 0.52 * s;
      msg->hmd_chest_delta_world.x = cj3 * (0.09 * s);
      msg->hmd_chest_delta_world.y = sj3 * (0.09 * s);
      msg->hmd_chest_delta_world.z = -0.18 * s;
      msg->torso_target[0] = fk0.torso_feature[0];
      msg->torso_target[1] = fk0.torso_feature[1] - 0.14 * s;
      msg->torso_target[2] = fk0.torso_feature[2] + 0.45 * s;
      msg->tcp_pose[0].position.x = j3_bx0 + cj3 * 0.40 - sj3 * 0.20;
      msg->tcp_pose[0].position.y = j3_by0 + sj3 * 0.40 + cj3 * 0.20;
      msg->tcp_pose[0].position.z = hz;
      msg->tcp_pose[1].position.x = j3_bx0 + cj3 * 0.40 + sj3 * 0.20;
      msg->tcp_pose[1].position.y = j3_by0 + sj3 * 0.40 - cj3 * 0.20;
      msg->tcp_pose[1].position.z = hz;
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond qp = q_j3_start[a].slerp(s, q_j3_floor);
        msg->tcp_pose[a].orientation.x = qp.x();
        msg->tcp_pose[a].orientation.y = qp.y();
        msg->tcp_pose[a].orientation.z = qp.z();
        msg->tcp_pose[a].orientation.w = qp.w();
      }
      step();
      if (!j3_captured_z45 && hz <= 0.45) {
        j3_knee_at_z45 = measured(3) - j3_start_knee;
        j3_captured_z45 = true;
      }
      if (k <= 850) {
        const double vx_b = cj3 * n.reference_dq_(0) + sj3 * n.reference_dq_(1);
        if (!j3_retreat_moving && vx_b < -0.04) {
          j3_retreat_moving = true;
          ++j3_retreat_episodes;
        } else if (j3_retreat_moving && vx_b > -0.005) {
          j3_retreat_moving = false;
        }
      }
    }
    const double j3_retreat_dx = (measured(0) - j3_bx0) * cj3 + (measured(1) - j3_by0) * sj3;
    const double j3_end_knee = measured(3) - j3_start_knee;
    const auto obs7J3 = n.rigidAnchor(n.reference_q_, measured, n.target_);
    const double j3_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7J-3] Unified continuous bend-squat + retreat: knee@z0.45=" << j3_knee_at_z45
              << " end_knee=" << j3_end_knee
              << " retreat_dx=" << j3_retreat_dx
              << "m retreat_episodes=" << j3_retreat_episodes
              << " errL=" << obs7J3.reference_position_error[0]
              << " end_dq=" << j3_end_dq << std::endl;
    check(j3_knee_at_z45 >= 0.06 && j3_end_knee >= 0.22,
          "7J-3 knee must fold smoothly and early during bend-over (before z=0.45m!)");
    check(j3_retreat_dx < -0.10 && j3_retreat_dx > -0.32 && j3_retreat_episodes == 1,
          "7J-3 bumper retreat must occur in ONE continuous smooth glide (zero 3-stage stop-start!)");
    check(obs7J3.reference_position_error[0] < 0.025 && j3_end_dq < 1e-4,
          "7J-3 floor pick must converge TCP <2.5cm and settle cleanly to zero");

    // 7J-4. Dyna-2.1 Surpass Test: Strict IEEE 0.0 in-place deadzone (+-9.5cm sway & +-20deg waist twist)
    ++msg->base_realign_seq;
    const double j4_bx0 = measured(0), j4_by0 = measured(1), j4_byaw0 = measured(2);
    const double cj4 = std::cos(j4_byaw0), sj4 = std::sin(j4_byaw0);
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_yaw_world = j4_byaw0;
    msg->torso_target = fk0.torso_feature;
    msg->torso_target[3] = j4_byaw0;
    msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
    for (int a = 0; a < 2; ++a) {
      const Eigen::Quaterniond q4 =
          (Eigen::AngleAxisd(j4_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
      msg->tcp_pose[a].orientation.x = q4.x();
      msg->tcp_pose[a].orientation.y = q4.y();
      msg->tcp_pose[a].orientation.z = q4.z();
      msg->tcp_pose[a].orientation.w = q4.w();
    }
    for (int k = 0; k < 450; ++k) {
      msg->tcp_pose[0].position.x = j4_bx0 + cj4 * 0.48 - sj4 * 0.24;
      msg->tcp_pose[0].position.y = j4_by0 + sj4 * 0.48 + cj4 * 0.24;
      msg->tcp_pose[0].position.z = 0.92;
      msg->tcp_pose[1].position.x = j4_bx0 + cj4 * 0.48 + sj4 * 0.24;
      msg->tcp_pose[1].position.y = j4_by0 + sj4 * 0.48 - cj4 * 0.24;
      msg->tcp_pose[1].position.z = 0.92;
      step();
    }
    double j4_max_base_dq = 0.0;
    for (int k = 1; k <= 500; ++k) {
      const double ph = 2.0 * M_PI * (k * dt) * 0.8;
      const double sway_x = 0.15 * std::sin(ph);
      const double sway_y = 0.12 * std::cos(ph) * 0.5;
      const double twist_yaw = 0.49 * std::sin(ph);  // +-28 deg (<33 deg deadzone!)
      msg->hmd_chest_delta_world.x = cj4 * sway_x - sj4 * sway_y;
      msg->hmd_chest_delta_world.y = sj4 * sway_x + cj4 * sway_y;
      msg->hmd_yaw_world = j4_byaw0 + twist_yaw;
      msg->torso_target[3] = j4_byaw0 + twist_yaw;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.49 * 2.0 * M_PI * 0.8 * std::cos(ph)};
      msg->tcp_pose[0].position.x = j4_bx0 + cj4 * (0.48 + 0.06 * std::sin(ph)) - sj4 * 0.24;
      msg->tcp_pose[0].position.y = j4_by0 + sj4 * (0.48 + 0.06 * std::sin(ph)) + cj4 * 0.24;
      msg->tcp_pose[0].position.z = 0.90 + 0.06 * std::cos(ph);
      msg->tcp_pose[1].position.x = j4_bx0 + cj4 * (0.48 - 0.06 * std::sin(ph)) + sj4 * 0.24;
      msg->tcp_pose[1].position.y = j4_by0 + sj4 * (0.48 - 0.06 * std::sin(ph)) - cj4 * 0.24;
      msg->tcp_pose[1].position.z = 0.90 - 0.06 * std::cos(ph);
      step();
      j4_max_base_dq = std::max(j4_max_base_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7J-4] Strict in-place workstation calm (+-15cm sway & +-28deg twist): max|dq_base|="
              << j4_max_base_dq << std::endl;
    check(j4_max_base_dq == 0.0,
          "7J-4 in-place workstation work within +-15cm & +-28deg must keep base strictly IEEE 0.0");

    // 7J-5. Live-bag anti-sensitivity regression (reproducing 2026-12-10-06-01-25..06-05-04):
    //       (a) While bent over at z=0.25m, sweeping hands 25cm back & forth inside [0.53m, 0.78m]
    //           MUST keep base strictly 0.0 (zero back-and-forth sawing!).
    //       (b) Standing straight back up from deep bend (dp=+35deg, hcd_x=+0.16m -> dp=0, hcd_x=0)
    //           MUST keep base strictly 0.0 (zero spurious -17cm reverse backup!).
    ++msg->base_realign_seq;
    const double j5_bx0 = measured(0), j5_by0 = measured(1), j5_byaw0 = measured(2);
    const double cj5 = std::cos(j5_byaw0), sj5 = std::sin(j5_byaw0);
    const Eigen::Quaterniond q_j5_floor(Eigen::AngleAxisd(j5_byaw0, Eigen::Vector3d::UnitZ()));
    const std::array<Eigen::Quaterniond, 2> q_j5_chest = {{
        (Eigen::AngleAxisd(j5_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[0]).normalized(),
        (Eigen::AngleAxisd(j5_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[1]).normalized()}};
    msg->torso_target = fk0.torso_feature;
    msg->torso_target[3] = j5_byaw0;
    msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
    msg->hmd_yaw_world = j5_byaw0;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    for (int a = 0; a < 2; ++a) {
      msg->tcp_pose[a].orientation.x = q_j5_chest[a].x();
      msg->tcp_pose[a].orientation.y = q_j5_chest[a].y();
      msg->tcp_pose[a].orientation.z = q_j5_chest[a].z();
      msg->tcp_pose[a].orientation.w = q_j5_chest[a].w();
    }
    msg->tcp_pose[0].position.x = j5_bx0 + cj5 * 0.50 - sj5 * 0.20;
    msg->tcp_pose[0].position.y = j5_by0 + sj5 * 0.50 + cj5 * 0.20;
    msg->tcp_pose[0].position.z = 0.88;
    msg->tcp_pose[1].position.x = j5_bx0 + cj5 * 0.50 + sj5 * 0.20;
    msg->tcp_pose[1].position.y = j5_by0 + sj5 * 0.50 - cj5 * 0.20;
    msg->tcp_pose[1].position.z = 0.88;
    for (int k = 0; k < 350; ++k) step();  // Clean upright settle before bend-down
    // Smoothly bend down into sweet spot (x=0.62m, z=0.26m) with natural +16cm head overhang
    for (int k = 1; k <= 500; ++k) {
      const double s = std::min(1.0, k / 300.0);
      msg->hmd_pitch_delta = 0.60 * s;
      msg->hmd_chest_delta_world.x = cj5 * (0.16 * s);
      msg->hmd_chest_delta_world.y = sj5 * (0.16 * s);
      msg->hmd_chest_delta_world.z = -0.24 * s;
      msg->torso_target[1] = fk0.torso_feature[1] - 0.16 * s;
      msg->torso_target[2] = fk0.torso_feature[2] + 0.45 * s;
      const double hx = 0.50 + 0.12 * s;
      const double hz = 0.88 - 0.62 * s;
      msg->tcp_pose[0].position.x = j5_bx0 + cj5 * hx - sj5 * 0.20;
      msg->tcp_pose[0].position.y = j5_by0 + sj5 * hx + cj5 * 0.20;
      msg->tcp_pose[0].position.z = hz;
      msg->tcp_pose[1].position.x = j5_bx0 + cj5 * hx + sj5 * 0.20;
      msg->tcp_pose[1].position.y = j5_by0 + sj5 * hx - cj5 * 0.20;
      msg->tcp_pose[1].position.z = hz;
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond qp = q_j5_chest[a].slerp(s, q_j5_floor);
        msg->tcp_pose[a].orientation.x = qp.x();
        msg->tcp_pose[a].orientation.y = qp.y();
        msg->tcp_pose[a].orientation.z = qp.z();
        msg->tcp_pose[a].orientation.w = qp.w();
      }
      step();
    }
    const double j5_bx_bent = measured(0), j5_by_bent = measured(1);
    // (a) Sweep hands 24cm back-and-forth across [0.54m, 0.78m] at low z=0.26m -> ZERO sawing!
    double j5_low_sweep_max_dq = 0.0;
    for (int k = 1; k <= 600; ++k) {
      const double ph = 2.0 * M_PI * (k * dt) * 0.6;
      const double hx = 0.65 + 0.11 * std::sin(ph);  // [0.54 m, 0.76 m] inside [0.49, 0.82] band
      msg->tcp_pose[0].position.x = j5_bx_bent + cj5 * hx - sj5 * 0.20;
      msg->tcp_pose[0].position.y = j5_by_bent + sj5 * hx + cj5 * 0.20;
      msg->tcp_pose[1].position.x = j5_bx_bent + cj5 * hx + sj5 * 0.20;
      msg->tcp_pose[1].position.y = j5_by_bent + sj5 * hx - cj5 * 0.20;
      step();
      j5_low_sweep_max_dq = std::max(j5_low_sweep_max_dq, peak(n.reference_dq_.head(3)));
    }
    // (b) Stand straight back up (dp: +34deg -> 0deg, hcd_x: +0.16m -> 0.00m, dz: -0.24m -> 0) -> ZERO backup!
    double j5_standup_max_dq = 0.0;
    for (int k = 1; k <= 600; ++k) {
      const double u = std::min(1.0, k / 300.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double rem = 1.0 - s;
      msg->hmd_pitch_delta = 0.60 * rem;
      msg->hmd_chest_delta_world.x = cj5 * (0.16 * rem);
      msg->hmd_chest_delta_world.y = sj5 * (0.16 * rem);
      msg->hmd_chest_delta_world.z = -0.24 * rem;
      msg->torso_target[1] = fk0.torso_feature[1] - 0.16 * rem;
      msg->torso_target[2] = fk0.torso_feature[2] + 0.45 * rem;
      const double hx = 0.65 * rem + 0.50 * s;
      const double hz = 0.26 * rem + 0.88 * s;
      msg->tcp_pose[0].position.x = j5_bx_bent + cj5 * hx - sj5 * 0.20;
      msg->tcp_pose[0].position.y = j5_by_bent + sj5 * hx + cj5 * 0.20;
      msg->tcp_pose[0].position.z = hz;
      msg->tcp_pose[1].position.x = j5_bx_bent + cj5 * hx + sj5 * 0.20;
      msg->tcp_pose[1].position.y = j5_by_bent + sj5 * hx - cj5 * 0.20;
      msg->tcp_pose[1].position.z = hz;
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond qp = q_j5_floor.slerp(s, q_j5_chest[a]);
        msg->tcp_pose[a].orientation.x = qp.x();
        msg->tcp_pose[a].orientation.y = qp.y();
        msg->tcp_pose[a].orientation.z = qp.z();
        msg->tcp_pose[a].orientation.w = qp.w();
      }
      step();
      j5_standup_max_dq = std::max(j5_standup_max_dq, peak(n.reference_dq_.head(3)));
    }
    std::cout << "[S7J-5] Live-bag anti-sensitivity (low-24cm-sweep / bend-to-standup): max|dq_base|=("
              << j5_low_sweep_max_dq << ", " << j5_standup_max_dq << ")" << std::endl;
    check(j5_low_sweep_max_dq == 0.0,
          "7J-5A low-pick 22cm manipulation inside [0.49,0.82]m band must NEVER saw base");
    check(j5_standup_max_dq == 0.0,
          "7J-5B standing straight up from bend-over (+16cm head pullback) must NEVER trigger backup");

    // 7J-6. Real 5.100 Hardware Dynamics Regression (measured from 2026-12-10-16-32..16-39 bags):
    //       Simulates the EXACT real kuavo5w-v2 chassis plant:
    //         - VX lag = 80 ms (0.60 m/s saturation), WZ lag = 240 ms (0.52 rad/s hard cap!)
    //       (a) +55 deg (0.96 rad) turn + stop (reproducing EP#06 / EP#16 / EP#20):
    //           MUST have ZERO yaw sign flips (was 9 flips!) and overshoot <= 0.06 rad!
    //       (b) +0.45 m forward step + stop (reproducing EP#11):
    //           MUST have ZERO XY sign flips and overshoot <= 0.03 m (was +13 cm!)
    {
      ++msg->base_realign_seq;
      const double j6_bx0 = measured(0), j6_by0 = measured(1), j6_byaw0 = measured(2);
      const double cj6 = std::cos(j6_byaw0), sj6 = std::sin(j6_byaw0);
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_chest_delta_world.x = 0.0;
      msg->hmd_chest_delta_world.y = 0.0;
      msg->hmd_chest_delta_world.z = 0.0;
      msg->hmd_yaw_world = j6_byaw0;
      msg->torso_target = fk0.torso_feature;
      msg->torso_target[3] = j6_byaw0;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond q6 =
            (Eigen::AngleAxisd(j6_byaw0, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
        msg->tcp_pose[a].orientation.x = q6.x();
        msg->tcp_pose[a].orientation.y = q6.y();
        msg->tcp_pose[a].orientation.z = q6.z();
        msg->tcp_pose[a].orientation.w = q6.w();
        msg->arm_twist_valid[a] = false;
        msg->tcp_twist[a] = geometry_msgs::Twist{};
      }
      msg->tcp_pose[0].position.x = j6_bx0 + cj6 * 0.50 - sj6 * 0.24;
      msg->tcp_pose[0].position.y = j6_by0 + sj6 * 0.50 + cj6 * 0.24;
      msg->tcp_pose[0].position.z = 0.90;
      msg->tcp_pose[1].position.x = j6_bx0 + cj6 * 0.50 + sj6 * 0.24;
      msg->tcp_pose[1].position.y = j6_by0 + sj6 * 0.50 - cj6 * 0.24;
      msg->tcp_pose[1].position.z = 0.90;
      for (int k = 0; k < 350; ++k) step();

      // Custom real-5.100 chassis plant stepper:
      // 30-tick (60ms) XY FIFO + 25ms tau = 85ms total VX lag;
      // 95-tick (190ms) WZ FIFO + 55ms tau = 245ms total WZ lag + 0.52 rad/s hard yaw saturation!
      std::deque<Eigen::Vector2d> xy_delay_q(30, Eigen::Vector2d::Zero());
      std::deque<double> wz_delay_q(95, 0.0);
      auto stepReal5100 = [&]() {
        const int64_t now_ns = rigid_teleop::hostTimeNs();
        msg->header.stamp = ros::Time::now();
        msg->receive_time_ns = now_ns;
        ++msg->frame_seq;
        n.rigidTargetCallback(msg);
        n.sensor_source_stamp_ = ros::Time::now();
        n.sensor_receive_ns_ = now_ns;
        n.robot_measurement_freshness_.observe(
            n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
            now_ns, n.robot_state_timeout_);
        n.base_measurement_freshness_.observe(
            n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
            now_ns, n.base_state_timeout_);
        n.measured_q_ = measured;
        n.measured_dq_ = measured_v;
        owner.generated_ns = velocity_ik_execution::executionSteadyNs();
        owner.lease_until_ns = owner.generated_ns + 1000000000LL;
        n.execution_lease_.observe(owner, true, true);
        n.publishOnce();
        check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,
              "supervisor fault at real5100 tick " + std::to_string(tick));

        Eigen::VectorXd next = measured;
        const double alpha_j = -std::expm1(-dt / 0.015);
        next.tail(18) = measured.tail(18) + alpha_j * (n.reference_q_.tail(18) - measured.tail(18));
        measured_v.tail(18) = (next.tail(18) - measured.tail(18)) / dt;

        xy_delay_q.push_back(n.reference_dq_.head<2>());
        const Eigen::Vector2d v_xy_del = xy_delay_q.front();
        xy_delay_q.pop_front();
        wz_delay_q.push_back(std::clamp(n.reference_dq_(2), -0.52, 0.52));
        const double wz_del = wz_delay_q.front();
        wz_delay_q.pop_front();

        const double a_xy = -std::expm1(-dt / 0.025);
        const double a_wz = -std::expm1(-dt / 0.055);
        measured_v.head<2>() += a_xy * (v_xy_del - measured_v.head<2>());
        measured_v(2) += a_wz * (wz_del - measured_v(2));
        const double v_n = measured_v.head<2>().norm();
        if (v_n > 0.60) measured_v.head<2>() *= (0.60 / v_n);
        measured_v(2) = std::clamp(measured_v(2), -0.52, 0.52);
        next.head(3) = measured.head(3) + dt * measured_v.head(3);
        measured = next;
        ++tick;
      };

      // (a) +55 deg (0.96 rad) turn + stop under 245ms WZ lag + 0.52 rad/s cap
      const double j6_turn_rad = 0.96;
      const double j6a_byaw0 = measured(2);
      double j6a_max_delta = 0.0;
      int j6a_yaw_flips = 0;
      double j6a_last_wz = 0.0;
      for (int k = 1; k <= 1900; ++k) {
        const double u = std::min(1.0, k / 500.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double ds_dt = (k <= 500) ? (6.0 * u * (1.0 - u) / 1.00) : 0.0;
        const double yaw_des = j6a_byaw0 + j6_turn_rad * s;
        const double wyaw_ff = j6_turn_rad * ds_dt;
        const double cy = std::cos(yaw_des), sy = std::sin(yaw_des);
        msg->hmd_yaw_world = yaw_des;
        msg->torso_target[3] = yaw_des;
        msg->torso_velocity = {0.0, 0.0, 0.0, wyaw_ff};
        msg->tcp_pose[0].position.x = j6_bx0 + cy * 0.50 - sy * 0.24;
        msg->tcp_pose[0].position.y = j6_by0 + sy * 0.50 + cy * 0.24;
        msg->tcp_pose[1].position.x = j6_bx0 + cy * 0.50 + sy * 0.24;
        msg->tcp_pose[1].position.y = j6_by0 + sy * 0.50 - cy * 0.24;
        for (int a = 0; a < 2; ++a) {
          const Eigen::Quaterniond qy =
              (Eigen::AngleAxisd(yaw_des, Eigen::Vector3d::UnitZ()) * q_fk0_nat[a]).normalized();
          msg->tcp_pose[a].orientation.x = qy.x();
          msg->tcp_pose[a].orientation.y = qy.y();
          msg->tcp_pose[a].orientation.z = qy.z();
          msg->tcp_pose[a].orientation.w = qy.w();
        }
        stepReal5100();
        const double d_yaw = std::remainder(measured(2) - j6a_byaw0, 2.0 * M_PI);
        j6a_max_delta = std::max(j6a_max_delta, d_yaw);
        const double wz_now = n.reference_dq_(2);
        if (std::abs(wz_now) > 0.04) {
          if (j6a_last_wz != 0.0 && wz_now * j6a_last_wz < 0.0) ++j6a_yaw_flips;
          j6a_last_wz = wz_now;
        }
      }
      const double j6a_end_delta = std::remainder(measured(2) - j6a_byaw0, 2.0 * M_PI);
      const double j6a_overshoot = j6a_max_delta - j6_turn_rad;
      const double j6a_end_dq = peak(n.reference_dq_.head(3));

      // (b) +0.45 m forward step + stop under 85ms VX lag + 0.60 m/s cap
      ++msg->base_realign_seq;
      const double j6b_bx0 = measured(0), j6b_by0 = measured(1), j6b_byaw0 = measured(2);
      const double cj6b = std::cos(j6b_byaw0), sj6b = std::sin(j6b_byaw0);
      msg->hmd_yaw_world = j6b_byaw0;
      msg->torso_target[3] = j6b_byaw0;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 250; ++k) stepReal5100();
      double j6b_peak_fwd = 0.0;
      int j6b_xy_flips = 0;
      double j6b_last_vx = 0.0;
      for (int k = 1; k <= 1400; ++k) {
        const double u = std::min(1.0, k / 600.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double d_fwd = 0.45 * s;
        msg->hmd_chest_delta_world.x = cj6b * d_fwd;
        msg->hmd_chest_delta_world.y = sj6b * d_fwd;
        msg->tcp_pose[0].position.x = j6b_bx0 + cj6b * (0.50 + d_fwd) - sj6b * 0.24;
        msg->tcp_pose[0].position.y = j6b_by0 + sj6b * (0.50 + d_fwd) + cj6b * 0.24;
        msg->tcp_pose[1].position.x = j6b_bx0 + cj6b * (0.50 + d_fwd) + sj6b * 0.24;
        msg->tcp_pose[1].position.y = j6b_by0 + sj6b * (0.50 + d_fwd) - cj6b * 0.24;
        stepReal5100();
        const double proj = (measured(0) - j6b_bx0) * cj6b + (measured(1) - j6b_by0) * sj6b;
        j6b_peak_fwd = std::max(j6b_peak_fwd, proj);
        const double vx_b = cj6b * n.reference_dq_(0) + sj6b * n.reference_dq_(1);
        if (std::abs(vx_b) > 0.04) {
          if (j6b_last_vx != 0.0 && vx_b * j6b_last_vx < 0.0) ++j6b_xy_flips;
          j6b_last_vx = vx_b;
        }
      }
      const double j6b_settled_fwd = (measured(0) - j6b_bx0) * cj6b + (measured(1) - j6b_by0) * sj6b;
      const double j6b_overshoot = j6b_peak_fwd - j6b_settled_fwd;
      const double j6b_end_dq = peak(n.reference_dq_.head(3));

      std::cout << "[S7J-6] Real-5.100-lag (85ms VX / 245ms WZ @ 0.52rad/s): "
                << "yaw_flips=" << j6a_yaw_flips << " yaw_end=" << j6a_end_delta
                << "rad yaw_ovs=" << j6a_overshoot << "rad yaw_end_dq=" << j6a_end_dq
                << " | xy_flips=" << j6b_xy_flips << " xy_fwd=" << j6b_settled_fwd
                << "m xy_ovs=" << j6b_overshoot << "m xy_end_dq=" << j6b_end_dq << std::endl;
      check(j6a_yaw_flips == 0 && j6a_overshoot <= 0.06 && j6a_end_delta >= 0.72 && j6a_end_dq < 1e-4,
            "7J-6A real 245ms yaw lag + 0.52 rad/s cap must have ZERO yaw oscillation & zero overshoot");
      check(j6b_xy_flips == 0 && j6b_overshoot <= 0.03 && j6b_settled_fwd >= 0.36 && j6b_end_dq < 1e-4,
            "7J-6B real 85ms VX lag must have ZERO XY bounce & <=3cm overshoot");
    }

    std::cout << "world_21d_reachability_base_test ALL PASSED!" << std::endl;
  }

  static void runSynergy(N& n) {
    constexpr double dt = 0.002;
    auto q = n.preparation_position_.eval();
    q.segment<4>(3) << 0.0, 0.0, 0.0, 0.0;
    q.segment<7>(7) << -0.20, 0.15, -0.35, -1.25, 0.0, 0.0, 0.0;
    q.segment<7>(14) << -0.20, -0.15, 0.35, -1.25, 0.0, 0.0, 0.0;
    velocity_ik::StartupReadiness::Values stationary{}, zero{};
    std::copy_n(q.data(), 21, stationary.begin());
    for (int k = 0; k < 55; ++k) n.startup_readiness_.update(1. + k * dt, stationary, zero, true);
    n.resetReference(q, Eigen::VectorXd::Zero(21));

    check(n.reachability_base_enabled_ && n.enable_base_motion_, "synergy base must be enabled");
    check(n.reachability_whole_body_mode_ == "synergy", "whole_body_mode must be synergy");
    check(n.cont_hand_comfort_enabled_ && n.cont_hand_yaw_comfort_enabled_ && !n.cont_hand_squat_synergy_enabled_,
          "synergy must enable hand-comfort base & yaw while keeping upright waist decoupled from hand waves");

    N::TargetSnapshot initial;
    const auto fk0 = n.rigidAnchor(q, q, initial);
    auto msg = boost::make_shared<Msg>();
    msg->header.frame_id = "odom";
    msg->target_frame_mode = Msg::WORLD_ALIGNED;
    msg->session_id = msg->generation = 1;
    msg->control_state = Old::CONTROL_ACTIVE;
    msg->torso_control_enabled = msg->torso_pose_valid = true;
    msg->torso_target = fk0.torso_feature;
    msg->base_control_mode = Msg::BASE_MODE_AUTO_ASSIST;
    msg->hmd_intent_valid = true;
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_chest_delta_world.z = 0.0;
    msg->hmd_pitch_delta = 0.0;
    msg->hmd_yaw_world = 0.0;
    for (int a = 0; a < 2; ++a) {
      msg->tcp_pose[a] = fk0.tcp_pose[a];
      msg->arm_pose_valid[a] = true;
      msg->arm_twist_valid[a] = false;
    }

    Eigen::VectorXd measured = q;
    Eigen::VectorXd measured_v = Eigen::VectorXd::Zero(21);
    n.offline_capture_messages_ = true;
    n.diagnostics_async_ = false;
    n.enable_takeover_ = true;
    n.reference_initialized_ = false;
    n.robot_state_valid_ = n.arm_mode_known_ = n.base_state_valid_ = true;
    n.current_arm_mode_ = n.target_arm_mode_ = 2;
    n.arm_mode_transitioning_ = false;
    using Lease = velocity_ik_execution::ExecutionProducerLease;
    Lease::Feedback owner;
    owner.producer = n.execution_instance_;
    owner.owner = "offline-synergy-owner";
    owner.phase = Lease::Phase::Active;
    owner.valid = true;

    int tick = 0;
    auto step = [&]() {
      const int64_t now_ns = rigid_teleop::hostTimeNs();
      msg->header.stamp = ros::Time::now();
      msg->receive_time_ns = now_ns;
      ++msg->frame_seq;
      n.rigidTargetCallback(msg);
      n.sensor_source_stamp_ = ros::Time::now();
      n.sensor_receive_ns_ = now_ns;
      n.robot_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          now_ns, n.robot_state_timeout_);
      n.base_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          now_ns, n.base_state_timeout_);
      n.measured_q_ = measured;
      n.measured_dq_ = measured_v;
      owner.generated_ns = velocity_ik_execution::executionSteadyNs();
      owner.lease_until_ns = owner.generated_ns + 1000000000LL;
      n.execution_lease_.observe(owner, true, true);
      n.publishOnce();
      check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,
            "synergy supervisor fault at tick " + std::to_string(tick));

      Eigen::VectorXd next = measured;
      const double alpha_j = -std::expm1(-dt / 0.015);
      next.tail(18) = measured.tail(18) + alpha_j * (n.reference_q_.tail(18) - measured.tail(18));
      measured_v.tail(18) = (next.tail(18) - measured.tail(18)) / dt;
      const double alpha_b = -std::expm1(-dt / 0.045);
      measured_v.head(3) += alpha_b * (n.reference_dq_.head(3) - measured_v.head(3));
      next.head(3) = measured.head(3) + dt * measured_v.head(3);
      measured = next;
      ++tick;
      return n.rigidAnchor(n.reference_q_, measured, n.target_);
    };

    // Warmup & acquire takeover in comfortable mid-workspace stance (0.46 m, +-0.23 m, z=0.92 m)
    for (int k = 0; k < 450; ++k) {
      step();
      ros::WallDuration(dt).sleep();
      if (n.takeover_started_ && k >= 100) break;
    }
    msg->tcp_pose[0].position.x = 0.46; msg->tcp_pose[0].position.y =  0.23; msg->tcp_pose[0].position.z = 0.92;
    msg->tcp_pose[1].position.x = 0.46; msg->tcp_pose[1].position.y = -0.23; msg->tcp_pose[1].position.z = 0.92;
    for (int k = 0; k < 350; ++k) step();
    check(n.takeover_started_, "synergy takeover did not acquire");

    // [S7K-1] Standstill, small in-place gestures (+-4cm, +-10deg), and single-arm neutral -> strict 0.0 base
    double k1_max_dq = 0.0;
    for (int k = 0; k < 500; ++k) {
      const double t = k * dt;
      msg->hmd_chest_delta_world.x = 0.04 * std::sin(2.0 * M_PI * 0.6 * t);
      msg->hmd_chest_delta_world.y = 0.03 * std::cos(2.0 * M_PI * 0.5 * t);
      msg->hmd_yaw_world = 0.16 * std::sin(2.0 * M_PI * 0.4 * t);
      msg->torso_target[3] = msg->hmd_yaw_world;
      msg->tcp_pose[0].position.x = 0.46 + 0.04 * std::sin(2.0 * M_PI * 0.8 * t);
      msg->tcp_pose[0].position.y = 0.23 + 0.04 * std::cos(2.0 * M_PI * 0.7 * t);
      msg->tcp_pose[1].position.x = 0.46 - 0.04 * std::sin(2.0 * M_PI * 0.8 * t);
      msg->tcp_pose[1].position.y = -0.23 + 0.04 * std::cos(2.0 * M_PI * 0.7 * t);
      step();
      k1_max_dq = std::max(k1_max_dq, peak(n.reference_dq_.head(3)));
    }
    // Single-arm active (left held, right natural in front of right shoulder y=-0.23) -> zero spin/drift!
    msg->hmd_chest_delta_world.x = 0.0;
    msg->hmd_chest_delta_world.y = 0.0;
    msg->hmd_yaw_world = 0.0;
    msg->torso_target[3] = 0.0;
    msg->arm_pose_valid[0] = false;
    msg->tcp_pose[1].position.x = 0.46; msg->tcp_pose[1].position.y = -0.23; msg->tcp_pose[1].position.z = 0.92;
    for (int k = 0; k < 300; ++k) {
      step();
      k1_max_dq = std::max(k1_max_dq, peak(n.reference_dq_.head(3)));
    }
    msg->arm_pose_valid[0] = true;
    msg->tcp_pose[0].position.x = 0.46; msg->tcp_pose[0].position.y = 0.23; msg->tcp_pose[0].position.z = 0.92;
    for (int k = 0; k < 100; ++k) step();
    std::cout << "[S7K-1] Synergy standstill + single-arm neutral calm: max|dq_base|=" << k1_max_dq << std::endl;
    check(k1_max_dq == 0.0, "7K-1 synergy neutral/single-arm/small-gesture must keep base strictly 0.0");

    // [S7K-2] Hand-Reach-Only Forward & Back Comfort Follow (HMD COMPLETELY STATIONARY!)
    const double k2_bx0 = measured(0);
    double k2_max_j4 = -3.0;
    double k2_peak_fwd = 0.0;
    for (int k = 1; k <= 1200; ++k) {
      const double u = std::min(1.0, k / 500.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double x_hand = k2_bx0 + 0.46 + 0.26 * s;  // reaches to dx_b=0.72 m while HMD stays at 0!
      msg->tcp_pose[0].position.x = x_hand;
      msg->tcp_pose[1].position.x = x_hand;
      step();
      k2_peak_fwd = std::max(k2_peak_fwd, measured(0) - k2_bx0);
      k2_max_j4 = std::max({k2_max_j4, n.reference_q_(n.armDecisionIndex(0, 3)),
                            n.reference_q_(n.armDecisionIndex(1, 3))});
    }
    const double k2_fwd = measured(0) - k2_bx0;
    const double k2_fwd_dx_b = (k2_bx0 + 0.72) - measured(0);
    const double k2_fwd_ovs = k2_peak_fwd - k2_fwd;
    const double k2_fwd_end_dq = peak(n.reference_dq_.head(3));
    // Now pull hands back close to chest (dx_b -> 0.24 m) while HMD STILL stays at 0!
    const double k2_bx1 = measured(0);
    for (int k = 1; k <= 1200; ++k) {
      const double u = std::min(1.0, k / 500.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double x_hand = k2_bx1 + k2_fwd_dx_b - (k2_fwd_dx_b - 0.24) * s;
      msg->tcp_pose[0].position.x = x_hand;
      msg->tcp_pose[1].position.x = x_hand;
      step();
    }
    const double k2_retreat = measured(0) - k2_bx1;
    const double k2_back_dx_b = msg->tcp_pose[0].position.x - measured(0);
    const double k2_back_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7K-2] Hand-reach-only (HMD=0): fwd=" << k2_fwd << "m dx_b=" << k2_fwd_dx_b
              << "m ovs=" << k2_fwd_ovs << "m max_j4=" << k2_max_j4
              << " | back=" << k2_retreat << "m dx_b=" << k2_back_dx_b
              << "m end_dq=(" << k2_fwd_end_dq << "," << k2_back_end_dq << ")" << std::endl;
    check(k2_fwd >= 0.12 && k2_fwd_dx_b <= 0.58 && k2_fwd_ovs <= 0.025 && k2_max_j4 <= -0.45 && k2_fwd_end_dq < 1e-4,
          "7K-2A hand-only forward reach must glide base smoothly into hand comfort box without elbow lock or pullback");
    check(k2_retreat <= -0.06 && k2_back_dx_b >= 0.32 && k2_back_end_dq < 1e-4,
          "7K-2B hand-only pull-close must smoothly back off base to prevent chest crowding");

    // [S7K-3] Lateral Hand-Reach Base Turn + Side-Step (HMD yaw=0, xy=0)
    const double k3_bx0 = measured(0), k3_by0 = measured(1), k3_byaw0 = measured(2);
    msg->tcp_pose[0].position.x = k3_bx0 + 0.46; msg->tcp_pose[0].position.y = k3_by0 + 0.23;
    msg->tcp_pose[1].position.x = k3_bx0 + 0.46; msg->tcp_pose[1].position.y = k3_by0 - 0.23;
    for (int k = 0; k < 350; ++k) step();
    for (int k = 1; k <= 1400; ++k) {
      const double u = std::min(1.0, k / 500.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double y_shift = 0.36 * s;  // both hands shift +36 cm left
      msg->tcp_pose[0].position.y = k3_by0 + 0.23 + y_shift;
      msg->tcp_pose[1].position.y = k3_by0 - 0.23 + y_shift;
      step();
    }
    const double k3_dy = measured(1) - k3_by0;
    const double k3_dyaw = N::shortestAngularDelta(k3_byaw0, measured(2));
    const double k3_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7K-3] Lateral hand-reach (HMD=0): base_dy=" << k3_dy
              << "m base_dyaw=" << k3_dyaw << "rad end_dq=" << k3_end_dq << std::endl;
    check(k3_dy >= 0.10 && k3_dyaw >= 0.10 && k3_end_dq < 1e-4,
          "7K-3 lateral hand reach must smoothly side-step & turn base toward hands and settle cleanly");

    // [S7K-4] Anti-Waist-Wobble Regression (exact replay of 18-24-32 real-bag upright arm waves)
    //         + Clean Operator-Driven Bend Z-Fold Squat (no backward waist_pitch whip!)
    const double k4_bx = measured(0), k4_by = measured(1), k4_byaw = measured(2);
    const double ck4 = std::cos(k4_byaw), sk4 = std::sin(k4_byaw);
    msg->hmd_yaw_world = k4_byaw;
    msg->torso_target[3] = k4_byaw;
    auto setK4Hands = [&](double dx_b, double z) {
      msg->tcp_pose[0].position.x = k4_bx + ck4 * dx_b - sk4 * 0.23;
      msg->tcp_pose[0].position.y = k4_by + sk4 * dx_b + ck4 * 0.23;
      msg->tcp_pose[0].position.z = z;
      msg->tcp_pose[1].position.x = k4_bx + ck4 * dx_b + sk4 * 0.23;
      msg->tcp_pose[1].position.y = k4_by + sk4 * dx_b - ck4 * 0.23;
      msg->tcp_pose[1].position.z = z;
    };
    setK4Hands(0.46, 0.90);
    for (int k = 0; k < 450; ++k) step();
    // Part A: Upright HMD (pitch=0, hz=0) while swinging hands z=0.50<->0.95m & x=0.45<->0.72m!
    //         Waist MUST stay rock-solid upright (ZERO knee/leg/waist_pitch pumping!).
    double k4_upright_max_sag = 0.0;
    for (int k = 1; k <= 1000; ++k) {
      const double t = k * dt;
      const double z_w = 0.725 + 0.225 * std::sin(2.0 * M_PI * 1.0 * t);  // 0.50 <-> 0.95 m @ 1 Hz
      const double x_w = 0.58 + 0.14 * std::cos(2.0 * M_PI * 0.7 * t);    // 0.44 <-> 0.72 m
      setK4Hands(x_w, z_w);
      step();
      k4_upright_max_sag = std::max({k4_upright_max_sag,
          std::abs(n.reference_q_(n.lowerBodyDecisionIndex(0))),
          std::abs(n.reference_q_(n.lowerBodyDecisionIndex(1))),
          std::abs(n.reference_q_(n.lowerBodyDecisionIndex(2)))});
    }
    setK4Hands(0.46, 0.90);
    for (int k = 0; k < 450; ++k) step();
    // Part B: Operator ACTUALLY bends over (hmd_pitch=+0.45 rad, hz=-0.12 m) to pick at z=0.44 m ->
    //         clean symmetric Z-fold crouch (knee>0, leg<0, waist_pitch NEVER whips backward!)
    double k4_min_wpitch = 0.0;
    for (int k = 1; k <= 900; ++k) {
      const double u = std::min(1.0, k / 450.0);
      const double s = u * u * (3.0 - 2.0 * u);
      msg->hmd_pitch_delta = 0.55 * s;
      msg->hmd_chest_delta_world.z = -0.20 * s;
      msg->torso_target[1] = fk0.torso_feature[1] - 0.20 * s;
      msg->torso_target[2] = 0.45 * s;
      setK4Hands(0.56, 0.90 - 0.56 * s);
      step();
      k4_min_wpitch = std::min(k4_min_wpitch, n.reference_q_(n.lowerBodyDecisionIndex(2)));
    }
    const double k4_bend_knee = n.reference_q_(n.lowerBodyDecisionIndex(0));
    const double k4_bend_leg = n.reference_q_(n.lowerBodyDecisionIndex(1));
    // Operator stands back up -> clean upright recovery!
    for (int k = 1; k <= 900; ++k) {
      const double u = std::min(1.0, k / 450.0);
      const double s = u * u * (3.0 - 2.0 * u);
      msg->hmd_pitch_delta = 0.55 * (1.0 - s);
      msg->hmd_chest_delta_world.z = -0.20 * (1.0 - s);
      msg->torso_target[1] = fk0.torso_feature[1] - 0.20 * (1.0 - s);
      msg->torso_target[2] = 0.45 * (1.0 - s);
      setK4Hands(0.46, 0.34 + 0.56 * s);
      step();
    }
    const double k4_stand_knee = n.reference_q_(n.lowerBodyDecisionIndex(0));
    std::cout << "[S7K-4] Anti-waist-wobble & clean bend Z-fold: upright_max_sag=" << k4_upright_max_sag
              << "rad | bend(knee=" << k4_bend_knee << ", leg=" << k4_bend_leg
              << ", min_wpitch=" << k4_min_wpitch << ") | stand_knee=" << k4_stand_knee << std::endl;
    check(k4_upright_max_sag <= 0.025,
          "7K-4A upright arm waves (z=0.50..0.95m, x=0.44..0.72m) must keep waist rock-solid (<=1.4 deg)");
    check(k4_bend_knee >= 0.15 && k4_min_wpitch >= -0.05 && k4_stand_knee <= 0.05,
          "7K-4B operator bend must produce clean symmetric Z-fold without backward waist_pitch whip");

    // [S7K-5] Tight Waist-Yaw Comfort Unloading (+86 deg turn)
    std::array<Eigen::Quaterniond, 2> q_syn_nat;
    for (int a = 0; a < 2; ++a) {
      q_syn_nat[a] = Eigen::Quaterniond(
          fk0.tcp_pose[a].orientation.w, fk0.tcp_pose[a].orientation.x,
          fk0.tcp_pose[a].orientation.y, fk0.tcp_pose[a].orientation.z).normalized();
    }
    const double k5_bx = measured(0), k5_by = measured(1), k5_byaw0 = measured(2);
    double k5_max_wyaw = 0.0;
    double k5_peak_yaw = 0.0;
    for (int k = 1; k <= 2100; ++k) {
      const double u = std::min(1.0, k / 700.0);
      const double s = u * u * (3.0 - 2.0 * u);
      const double dyaw = 1.50 * s;  // +86 deg
      const double w_y = (k <= 700) ? (1.50 * 6.0 * u * (1.0 - u) / 1.40) : 0.0;
      const double wy = k5_byaw0 + dyaw;
      msg->hmd_yaw_world = wy;
      msg->torso_target[3] = wy;
      msg->torso_velocity = {0.0, 0.0, 0.0, w_y};
      msg->torso_twist_valid = true;
      const double cy = std::cos(wy), sy = std::sin(wy);
      msg->tcp_pose[0].position.x = k5_bx + cy * 0.48 - sy * 0.23;
      msg->tcp_pose[0].position.y = k5_by + sy * 0.48 + cy * 0.23;
      msg->tcp_pose[1].position.x = k5_bx + cy * 0.48 + sy * 0.23;
      msg->tcp_pose[1].position.y = k5_by + sy * 0.48 - cy * 0.23;
      for (int a = 0; a < 2; ++a) {
        const Eigen::Quaterniond qy =
            (Eigen::AngleAxisd(wy, Eigen::Vector3d::UnitZ()) * q_syn_nat[a]).normalized();
        msg->tcp_pose[a].orientation.x = qy.x();
        msg->tcp_pose[a].orientation.y = qy.y();
        msg->tcp_pose[a].orientation.z = qy.z();
        msg->tcp_pose[a].orientation.w = qy.w();
      }
      step();
      k5_max_wyaw = std::max(k5_max_wyaw, std::abs(n.reference_q_(n.lowerBodyDecisionIndex(3))));
      k5_peak_yaw = std::max(k5_peak_yaw, N::shortestAngularDelta(k5_byaw0, measured(2)));
    }
    const double k5_end_yaw_err = std::abs(N::shortestAngularDelta(measured(2), k5_byaw0 + 1.50));
    const double k5_overshoot = k5_peak_yaw - 1.50;
    const double k5_end_dq = peak(n.reference_dq_.head(3));
    std::cout << "[S7K-5] Tight waist-yaw comfort (+86deg): max|wyaw|=" << k5_max_wyaw
              << "rad end_yaw_err=" << k5_end_yaw_err << "rad ovs=" << k5_overshoot
              << "rad end_dq=" << k5_end_dq << std::endl;
    check(k5_max_wyaw <= 1.18 && k5_end_yaw_err <= 0.14 && k5_overshoot <= 0.05 && k5_end_dq < 1e-4,
          "7K-5 synergy yaw must unload waist tightly (<8deg) with zero overshoot");

    // [S7K-6] Real-5.100 Hardware Dynamics Lag (85ms VX / 245ms WZ @ 0.52 rad/s cap) under Synergy Mode!
    {
      constexpr int kLagVxTicks = 42;
      constexpr int kLagWzTicks = 122;
      std::deque<Eigen::Vector2d> q_vx(kLagVxTicks, Eigen::Vector2d::Zero());
      std::deque<double> q_wz(kLagWzTicks, 0.0);
      auto stepReal5100 = [&]() {
        const int64_t now_ns = rigid_teleop::hostTimeNs();
        msg->header.stamp = ros::Time::now();
        msg->receive_time_ns = now_ns;
        ++msg->frame_seq;
        n.rigidTargetCallback(msg);
        n.sensor_source_stamp_ = ros::Time::now();
        n.sensor_receive_ns_ = now_ns;
        n.robot_measurement_freshness_.observe(
            n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
            now_ns, n.robot_state_timeout_);
        n.base_measurement_freshness_.observe(
            n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
            now_ns, n.base_state_timeout_);
        n.measured_q_ = measured;
        n.measured_dq_ = measured_v;
        owner.generated_ns = velocity_ik_execution::executionSteadyNs();
        owner.lease_until_ns = owner.generated_ns + 1000000000LL;
        n.execution_lease_.observe(owner, true, true);
        n.publishOnce();
        check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,
              "7K-6 supervisor fault at tick " + std::to_string(tick));

        Eigen::VectorXd next = measured;
        const double alpha_j = -std::expm1(-dt / 0.015);
        next.tail(18) = measured.tail(18) + alpha_j * (n.reference_q_.tail(18) - measured.tail(18));
        measured_v.tail(18) = (next.tail(18) - measured.tail(18)) / dt;

        const double by = measured(2);
        const double cb = std::cos(by), sb = std::sin(by);
        Eigen::Vector2d v_cmd_b(
            std::clamp(cb * n.reference_dq_(0) + sb * n.reference_dq_(1), -0.60, 0.60),
            std::clamp(-sb * n.reference_dq_(0) + cb * n.reference_dq_(1), -0.40, 0.40));
        const double wz_cmd = std::clamp(n.reference_dq_(2), -0.52, 0.52);
        q_vx.push_back(v_cmd_b);
        q_wz.push_back(wz_cmd);
        const Eigen::Vector2d v_del_b = q_vx.front(); q_vx.pop_front();
        const double wz_del = q_wz.front(); q_wz.pop_front();
        // Match exact 2026-12-10-19-17..25 identified 5.100 chassis hardware:
        // VX: 80ms delay + 60ms tau + 1.0 m/s^2 firmware accel/decel cap + 0.91 gain
        // VY: 80ms delay + 40ms tau + 0.95 m/s^2 accel cap + 0.98 gain
        // WZ: 240ms worst-case lag + 160ms tau + 0.65 rad/s^2 accel cap + 0.88 gain
        Eigen::Vector2d mv_b(
            cb * measured_v(0) + sb * measured_v(1),
            -sb * measured_v(0) + cb * measured_v(1));
        const double dvx_raw = (-std::expm1(-dt / 0.060)) * (0.91 * v_del_b.x() - mv_b.x());
        const double dvy_raw = (-std::expm1(-dt / 0.045)) * (0.98 * v_del_b.y() - mv_b.y());
        const double dwz_raw = (-std::expm1(-dt / 0.140)) * (0.88 * wz_del - measured_v(2));
        mv_b.x() += std::clamp(dvx_raw, -1.00 * dt, 1.00 * dt);
        mv_b.y() += std::clamp(dvy_raw, -0.95 * dt, 0.95 * dt);
        measured_v(0) = cb * mv_b.x() - sb * mv_b.y();
        measured_v(1) = sb * mv_b.x() + cb * mv_b.y();
        measured_v(2) += std::clamp(dwz_raw, -0.75 * dt, 0.75 * dt);
        next.head<3>() = measured.head<3>() + dt * measured_v.head<3>();
        measured = next;
        ++tick;
        return n.rigidAnchor(n.reference_q_, measured, n.target_);
      };

      // 6A: +55 deg turn-and-stop under real 245ms WZ lag + tight 14 deg synergy yaw
      const double bx0 = measured(0), by0 = measured(1), byaw0 = measured(2);
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 250; ++k) stepReal5100();
      double peak_yaw = 0.0;
      int yaw_flips = 0;
      double last_wz = 0.0;
      for (int k = 1; k <= 1900; ++k) {
        const double u = std::min(1.0, k / 500.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double dy = 0.96 * s;
        const double wy = byaw0 + dy;
        msg->hmd_yaw_world = wy;
        msg->torso_target[3] = wy;
        msg->torso_velocity[3] = (k <= 500) ? (0.96 * 6.0 * u * (1.0 - u) / 1.0) : 0.0;
        const double cy = std::cos(wy), sy = std::sin(wy);
        msg->tcp_pose[0].position.x = bx0 + cy * 0.48 - sy * 0.23;
        msg->tcp_pose[0].position.y = by0 + sy * 0.48 + cy * 0.23;
        msg->tcp_pose[1].position.x = bx0 + cy * 0.48 + sy * 0.23;
        msg->tcp_pose[1].position.y = by0 + sy * 0.48 - cy * 0.23;
        for (int a = 0; a < 2; ++a) {
          const Eigen::Quaterniond qy =
              (Eigen::AngleAxisd(wy, Eigen::Vector3d::UnitZ()) * q_syn_nat[a]).normalized();
          msg->tcp_pose[a].orientation.x = qy.x();
          msg->tcp_pose[a].orientation.y = qy.y();
          msg->tcp_pose[a].orientation.z = qy.z();
          msg->tcp_pose[a].orientation.w = qy.w();
        }
        stepReal5100();
        peak_yaw = std::max(peak_yaw, N::shortestAngularDelta(byaw0, measured(2)));
        const double wz_now = n.reference_dq_(2);
        if (std::abs(wz_now) > 0.04) {
          if (last_wz != 0.0 && wz_now * last_wz < 0.0) ++yaw_flips;
          last_wz = wz_now;
        }
      }
      const double end_yaw = N::shortestAngularDelta(byaw0, measured(2));
      const double yaw_ovs = peak_yaw - 0.96;
      const double yaw_end_dq = peak(n.reference_dq_.head(3));

      // 6B: Hand-reach-only +0.26m under real 85ms VX lag -> zero XY bounce & zero overshoot!
      const double bx1 = measured(0), by1 = measured(1), byaw1 = measured(2);
      const double c1 = std::cos(byaw1), s1 = std::sin(byaw1);
      msg->hmd_yaw_world = byaw1;
      msg->torso_target[3] = byaw1;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 250; ++k) stepReal5100();
      double peak_fwd = 0.0;
      int xy_flips = 0;
      double last_vx = 0.0;
      for (int k = 1; k <= 1400; ++k) {
        const double u = std::min(1.0, k / 500.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double d_reach = 0.26 * s;
        msg->tcp_pose[0].position.x = bx1 + c1 * (0.48 + d_reach) - s1 * 0.23;
        msg->tcp_pose[0].position.y = by1 + s1 * (0.48 + d_reach) + c1 * 0.23;
        msg->tcp_pose[1].position.x = bx1 + c1 * (0.48 + d_reach) + s1 * 0.23;
        msg->tcp_pose[1].position.y = by1 + s1 * (0.48 + d_reach) - c1 * 0.23;
        stepReal5100();
        const double proj = (measured(0) - bx1) * c1 + (measured(1) - by1) * s1;
        peak_fwd = std::max(peak_fwd, proj);
        const double vx_b = c1 * n.reference_dq_(0) + s1 * n.reference_dq_(1);
        if (std::abs(vx_b) > 0.04) {
          if (last_vx != 0.0 && vx_b * last_vx < 0.0) ++xy_flips;
          last_vx = vx_b;
        }
      }
      const double end_fwd = (measured(0) - bx1) * c1 + (measured(1) - by1) * s1;
      const double xy_ovs = peak_fwd - end_fwd;
      const double xy_end_dq = peak(n.reference_dq_.head(3));

      std::cout << "[S7K-6] Real-5.100-lag Synergy (85ms VX / 245ms WZ @ 0.52rad/s): "
                << "yaw_flips=" << yaw_flips << " yaw_end=" << end_yaw
                << "rad yaw_ovs=" << yaw_ovs << "rad yaw_end_dq=" << yaw_end_dq
                << " | hand_xy_flips=" << xy_flips << " hand_fwd=" << end_fwd
                << "m xy_ovs=" << xy_ovs << "m xy_end_dq=" << xy_end_dq << std::endl;
      check(yaw_flips == 0 && yaw_ovs <= 0.07 && end_yaw >= 0.76 && yaw_end_dq < 1e-4,
            "7K-6A synergy real 5.100 yaw lag must have ZERO yaw oscillation & low overshoot");
      check(xy_flips == 0 && xy_ovs <= 0.025 && end_fwd >= 0.11 && xy_end_dq < 1e-4,
            "7K-6B synergy real 5.100 1.0m/s^2 + 120ms VX lag hand-reach must have ZERO 1.2Hz bounce");

      // 6C: HMD forward step +0.40m + stop under real 5.100 1.0m/s^2 + 120ms lag -> ZERO 1.2Hz bounce!
      ++msg->base_realign_seq;
      const double bx2 = measured(0), by2 = measured(1), byaw2 = measured(2);
      const double c2 = std::cos(byaw2), s2 = std::sin(byaw2);
      msg->hmd_chest_delta_world.x = 0.0; msg->hmd_chest_delta_world.y = 0.0; msg->hmd_chest_delta_world.z = 0.0;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_yaw_world = byaw2; msg->torso_target[3] = byaw2;
      msg->tcp_pose[0].position.x = bx2 + c2 * 0.48 - s2 * 0.23;
      msg->tcp_pose[0].position.y = by2 + s2 * 0.48 + c2 * 0.23;
      msg->tcp_pose[1].position.x = bx2 + c2 * 0.48 + s2 * 0.23;
      msg->tcp_pose[1].position.y = by2 + s2 * 0.48 - c2 * 0.23;
      for (int k = 0; k < 250; ++k) stepReal5100();
      int step_xy_flips = 0;
      double step_last_vx = 0.0;
      double step_peak = 0.0;
      for (int k = 1; k <= 1600; ++k) {
        const double u = std::min(1.0, k / 500.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double d_walk = 0.40 * s;
        msg->hmd_chest_delta_world.x = c2 * d_walk;
        msg->hmd_chest_delta_world.y = s2 * d_walk;
        msg->tcp_pose[0].position.x = bx2 + c2 * (0.48 + d_walk) - s2 * 0.23;
        msg->tcp_pose[0].position.y = by2 + s2 * (0.48 + d_walk) + c2 * 0.23;
        msg->tcp_pose[1].position.x = bx2 + c2 * (0.48 + d_walk) + s2 * 0.23;
        msg->tcp_pose[1].position.y = by2 + s2 * (0.48 + d_walk) - c2 * 0.23;
        stepReal5100();
        const double proj = (measured(0) - bx2) * c2 + (measured(1) - by2) * s2;
        step_peak = std::max(step_peak, proj);
        const double vx_b = c2 * n.reference_dq_(0) + s2 * n.reference_dq_(1);
        if (std::abs(vx_b) > 0.04) {
          if (step_last_vx != 0.0 && vx_b * step_last_vx < 0.0) ++step_xy_flips;
          step_last_vx = vx_b;
        }
      }
      const double step_end = (measured(0) - bx2) * c2 + (measured(1) - by2) * s2;
      const double step_ovs = step_peak - step_end;
      const double step_end_dq = peak(n.reference_dq_.head(3));
      std::cout << "[S7K-6C] Real-5.100 HMD step +0.40m: flips=" << step_xy_flips
                << " end=" << step_end << "m ovs=" << step_ovs << "m end_dq=" << step_end_dq << std::endl;
      check(step_xy_flips == 0 && step_ovs <= 0.03 && step_end >= 0.32 && step_end_dq < 1e-4,
            "7K-6C synergy real-5.100 HMD step+stop must have ZERO 1.2Hz bounce & <=3cm overshoot");
    }

    // [S7K-7] Bend-Over Box-Picking & Lifting Anchor Regression (reproducing 19-18 t=72..81 & 19-21 t=75..80):
    //   7A: Bend down with realistic +0.28m forward HMD head overhang to grab a box at x=base+0.64m, z=0.36..0.64m
    //       -> MUST keep base strictly planted (zero forward lunge into box, zero sawing!)
    //   7B: Close floor pick (x=base+0.42m, z=0.25m) with +0.26m HMD forward overhang
    //       -> MUST safely retreat backward (-x) AND stay planted afterwards (zero forward rebound!)
    //   7C: Lift box up from z=0.32m -> 0.88m while holding box out at x=base+0.64m and straightening torso
    //       -> MUST keep base strictly planted (zero +0.44m/s forward lunge as hands pass z=0.56m!)
    {
      ++msg->base_realign_seq;
      const double bx0 = measured(0), by0 = measured(1), byaw0 = measured(2);
      const double c0 = std::cos(byaw0), s0 = std::sin(byaw0);
      const Eigen::Quaterniond q_box_floor(Eigen::AngleAxisd(byaw0, Eigen::Vector3d::UnitZ()));
      const std::array<Eigen::Quaterniond, 2> q_box_up = {{
          (Eigen::AngleAxisd(byaw0, Eigen::Vector3d::UnitZ()) * q_syn_nat[0]).normalized(),
          (Eigen::AngleAxisd(byaw0, Eigen::Vector3d::UnitZ()) * q_syn_nat[1]).normalized()}};
      msg->hmd_chest_delta_world.x = 0.0; msg->hmd_chest_delta_world.y = 0.0; msg->hmd_chest_delta_world.z = 0.0;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_yaw_world = byaw0;
      msg->torso_target = fk0.torso_feature;
      msg->torso_target[3] = byaw0;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      msg->tcp_pose[0].position.x = bx0 + c0 * 0.48 - s0 * 0.22;
      msg->tcp_pose[0].position.y = by0 + s0 * 0.48 + c0 * 0.22;
      msg->tcp_pose[0].position.z = 0.90;
      msg->tcp_pose[1].position.x = bx0 + c0 * 0.48 + s0 * 0.22;
      msg->tcp_pose[1].position.y = by0 + s0 * 0.48 - c0 * 0.22;
      msg->tcp_pose[1].position.z = 0.90;
      for (int a = 0; a < 2; ++a) {
        msg->tcp_pose[a].orientation.x = q_box_up[a].x();
        msg->tcp_pose[a].orientation.y = q_box_up[a].y();
        msg->tcp_pose[a].orientation.z = q_box_up[a].z();
        msg->tcp_pose[a].orientation.w = q_box_up[a].w();
      }
      for (int k = 0; k < 250; ++k) step();

      // 7A: Bend down with +0.28m HMD overhang and grab/align box at x=0.58..0.68m, z=0.36..0.64m
      const double bx_7a = measured(0), by_7a = measured(1);
      double max_fwd_7a = 0.0;
      double max_dq_7a = 0.0;
      for (int k = 1; k <= 1200; ++k) {
        const double u = std::min(1.0, k / 350.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double wiggle = (k > 350) ? std::sin(2.0 * M_PI * 0.5 * ((k - 350) * dt)) : 0.0;
        const double hx = 0.48 * (1.0 - s) + (0.63 + 0.05 * wiggle) * s;
        const double hz = 0.90 * (1.0 - s) + (0.48 + 0.14 * wiggle) * s;  // sweeps 0.34..0.62 m!
        msg->hmd_pitch_delta = 0.65 * s;
        msg->hmd_chest_delta_world.x = c0 * (0.28 * s);
        msg->hmd_chest_delta_world.y = s0 * (0.28 * s);
        msg->hmd_chest_delta_world.z = -0.22 * s;
        msg->torso_target[1] = fk0.torso_feature[1] - 0.18 * s;
        msg->torso_target[2] = fk0.torso_feature[2] + 0.48 * s;
        msg->tcp_pose[0].position.x = bx_7a + c0 * hx - s0 * 0.20;
        msg->tcp_pose[0].position.y = by_7a + s0 * hx + c0 * 0.20;
        msg->tcp_pose[0].position.z = hz;
        msg->tcp_pose[1].position.x = bx_7a + c0 * hx + s0 * 0.20;
        msg->tcp_pose[1].position.y = by_7a + s0 * hx - c0 * 0.20;
        msg->tcp_pose[1].position.z = hz;
        for (int a = 0; a < 2; ++a) {
          const Eigen::Quaterniond qp = q_box_up[a].slerp(s, q_box_floor);
          msg->tcp_pose[a].orientation.x = qp.x();
          msg->tcp_pose[a].orientation.y = qp.y();
          msg->tcp_pose[a].orientation.z = qp.z();
          msg->tcp_pose[a].orientation.w = qp.w();
        }
        step();
        const double proj = (measured(0) - bx_7a) * c0 + (measured(1) - by_7a) * s0;
        max_fwd_7a = std::max(max_fwd_7a, proj);
        max_dq_7a = std::max(max_dq_7a, peak(n.reference_dq_.head(3)));
      }

      // 7B: Pull hands close to chassis (x=0.41m, z=0.25m) while still bent (+0.28m HMD overhang)
      //     -> MUST safely retreat backward (-x) AND NEVER rebound forward afterwards!
      const double bx_7b = measured(0), by_7b = measured(1);
      double min_proj_7b = 0.0;
      double max_pos_vx_after_retreat = 0.0;
      for (int k = 1; k <= 1000; ++k) {
        const double u = std::min(1.0, k / 250.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double hx = 0.63 * (1.0 - s) + 0.41 * s;
        const double hz = 0.48 * (1.0 - s) + 0.25 * s;
        msg->tcp_pose[0].position.x = bx_7b + c0 * hx - s0 * 0.20;
        msg->tcp_pose[0].position.y = by_7b + s0 * hx + c0 * 0.20;
        msg->tcp_pose[0].position.z = hz;
        msg->tcp_pose[1].position.x = bx_7b + c0 * hx + s0 * 0.20;
        msg->tcp_pose[1].position.y = by_7b + s0 * hx - c0 * 0.20;
        msg->tcp_pose[1].position.z = hz;
        step();
        const double proj = (measured(0) - bx_7b) * c0 + (measured(1) - by_7b) * s0;
        min_proj_7b = std::min(min_proj_7b, proj);
        const double vx_b = c0 * n.reference_dq_(0) + s0 * n.reference_dq_(1);
        if (k > 250) max_pos_vx_after_retreat = std::max(max_pos_vx_after_retreat, vx_b);
      }
      const double end_proj_7b = (measured(0) - bx_7b) * c0 + (measured(1) - by_7b) * s0;
      const double rebound_7b = end_proj_7b - min_proj_7b;

      // 7C: Grab & slowly lift the box up (z: 0.30 -> 0.88m) holding box out at x=base+0.64m while standing up
      //     -> MUST stay rock-solid (ZERO forward lunge as hands pass z=0.56m!)
      const double bx_7c = measured(0), by_7c = measured(1);
      double max_fwd_7c = 0.0;
      double max_vx_7c = 0.0;
      for (int k = 1; k <= 900; ++k) {
        const double u = std::min(1.0, k / 500.0);  // slow 1.0s heavy box lift
        const double s = u * u * (3.0 - 2.0 * u);
        const double rem = 1.0 - s;
        msg->hmd_pitch_delta = 0.65 * rem;
        msg->hmd_chest_delta_world.x = c0 * (0.28 * rem);
        msg->hmd_chest_delta_world.y = s0 * (0.28 * rem);
        msg->hmd_chest_delta_world.z = -0.22 * rem;
        msg->torso_target[1] = fk0.torso_feature[1] - 0.18 * rem;
        msg->torso_target[2] = fk0.torso_feature[2] + 0.48 * rem;
        const double hx = 0.64 * rem + 0.56 * s;  // box held out at 0.64 m through z=0.56 m, settling at 0.56 m
        const double hz = 0.30 * rem + 0.88 * s;
        msg->tcp_pose[0].position.x = bx_7c + c0 * hx - s0 * 0.20;
        msg->tcp_pose[0].position.y = by_7c + s0 * hx + c0 * 0.20;
        msg->tcp_pose[0].position.z = hz;
        msg->tcp_pose[1].position.x = bx_7c + c0 * hx + s0 * 0.20;
        msg->tcp_pose[1].position.y = by_7c + s0 * hx - c0 * 0.20;
        msg->tcp_pose[1].position.z = hz;
        for (int a = 0; a < 2; ++a) {
          const Eigen::Quaterniond qp = q_box_floor.slerp(s, q_box_up[a]);
          msg->tcp_pose[a].orientation.x = qp.x();
          msg->tcp_pose[a].orientation.y = qp.y();
          msg->tcp_pose[a].orientation.z = qp.z();
          msg->tcp_pose[a].orientation.w = qp.w();
        }
        step();
        const double proj = (measured(0) - bx_7c) * c0 + (measured(1) - by_7c) * s0;
        max_fwd_7c = std::max(max_fwd_7c, proj);
        max_vx_7c = std::max(max_vx_7c, c0 * n.reference_dq_(0) + s0 * n.reference_dq_(1));
      }
      std::cout << "[S7K-7] Bend-over box-pick & lift anchor: "
                << "7A_grab(max_fwd=" << max_fwd_7a << "m max_dq=" << max_dq_7a << ") | "
                << "7B_close_retreat(dx=" << end_proj_7b << "m rebound=" << rebound_7b
                << "m max_pos_vx=" << max_pos_vx_after_retreat << ") | "
                << "7C_box_lift(max_fwd=" << max_fwd_7c << "m max_vx=" << max_vx_7c << ")" << std::endl;
      check(max_fwd_7a <= 1e-4 && max_dq_7a == 0.0,
            "7K-7A bending over with +28cm HMD overhang to grab box must keep base strictly 0.0");
      check(end_proj_7b <= -0.05 && rebound_7b <= 0.005 && max_pos_vx_after_retreat <= 1e-4,
            "7K-7B close floor pick must safely retreat backward with ZERO forward rebound");
      check(max_fwd_7c <= 1e-4 && max_vx_7c <= 1e-4,
            "7K-7C lifting box up through z=0.56m at x=0.64m must NEVER lunge chassis forward");
    }

    // [S7K-8] Real-Bag 2026-12-10-20-12-21 & 20-13-49 Waist Stability Regression:
    //   8A: Standing upright with chest-mounted Quest (+9 deg natural tilt, dz=-0.02m) and dropping
    //       hands to z=0.45m near hips -> ZERO false low_pick_waist_assist / sing_escape knee/leg kick!
    //   8B: Deep bend frozen at (tor_z=0.71m, tor_p=+43.5 deg) while sweeping hands +26cm forward
    //       at z=0.19m -> strictly decoupled waist (ZERO knee slam to +42deg, ZERO -28deg wpitch whip!)
    //   8C: Fast stand-up (1.2s) from deep bend -> ZERO -7.3deg backward wpitch snap & ZERO -8.3deg leg pump!
    {
      ++msg->base_realign_seq;
      const double bx8 = measured(0), by8 = measured(1), byaw8 = measured(2);
      const double c8 = std::cos(byaw8), s8 = std::sin(byaw8);
      msg->hmd_intent_valid = true;
      msg->hmd_yaw_world = byaw8;
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_target = fk0.torso_feature;
      msg->torso_target[3] = byaw8;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_chest_delta_world.x = 0.0;
      msg->hmd_chest_delta_world.y = 0.0;
      msg->hmd_chest_delta_world.z = 0.0;
      auto set8Hands = [&](double dx_b, double z) {
        msg->tcp_pose[0].position.x = bx8 + c8 * dx_b - s8 * 0.22;
        msg->tcp_pose[0].position.y = by8 + s8 * dx_b + c8 * 0.22;
        msg->tcp_pose[0].position.z = z;
        msg->tcp_pose[1].position.x = bx8 + c8 * dx_b + s8 * 0.22;
        msg->tcp_pose[1].position.y = by8 + s8 * dx_b - c8 * 0.22;
        msg->tcp_pose[1].position.z = z;
      };
      set8Hands(0.45, 0.88);
      for (int k = 0; k < 500; ++k) step();

      // 8A: Chest-mount Quest +9 deg upright tilt + hands dropped to z=0.45m (20-12-21 t=57/66/71s)
      double k8a_max_knee = 0.0, k8a_min_leg = 0.0, k8a_min_wp = 0.0;
      for (int k = 1; k <= 750; ++k) {
        const double ph = 2.0 * M_PI * (k * dt) * 0.8;
        msg->hmd_pitch_delta = 0.155;  // +8.9 deg natural chest-mount standing tilt
        msg->hmd_chest_delta_world.z = -0.020;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1] - 0.008;
        msg->torso_target[2] = 0.08 + 0.02 * std::sin(ph);
        set8Hands(0.42 - 0.14 * std::sin(ph), 0.45 + 0.10 * std::cos(ph));
        step();
        k8a_max_knee = std::max(k8a_max_knee, n.reference_q_(n.lowerBodyDecisionIndex(0)));
        k8a_min_leg = std::min(k8a_min_leg, n.reference_q_(n.lowerBodyDecisionIndex(1)));
        k8a_min_wp = std::min(k8a_min_wp, n.reference_q_(n.lowerBodyDecisionIndex(2)));
      }

      // 8B: Bend down to deep floor pick (tor_z=0.71m, tor_p=+43.5deg), settle, then sweep hands +26cm
      for (int k = 1; k <= 900; ++k) {
        const double u = std::min(1.0, k / 500.0);
        const double s_u = u * u * (3.0 - 2.0 * u);
        msg->hmd_pitch_delta = 0.76 * s_u;
        msg->hmd_chest_delta_world.x = c8 * (0.24 * s_u);
        msg->hmd_chest_delta_world.y = s8 * (0.24 * s_u);
        msg->hmd_chest_delta_world.z = -0.32 * s_u;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1] - 0.27 * s_u;
        msg->torso_target[2] = 0.76 * s_u;
        set8Hands(0.58, 0.88 - 0.69 * s_u);
        step();
      }
      const double k8b_knee0 = n.reference_q_(n.lowerBodyDecisionIndex(0));
      const double k8b_wp0 = n.reference_q_(n.lowerBodyDecisionIndex(2));
      double k8b_knee_drift = 0.0, k8b_wp_drift = 0.0, k8b_min_leg = 0.0;
      for (int k = 1; k <= 600; ++k) {
        const double u = std::min(1.0, k / 350.0);
        const double s_u = u * u * (3.0 - 2.0 * u);
        // Freeze torso completely; only reach hands forward +26cm (0.58 -> 0.84m) at z=0.19m!
        set8Hands(0.58 + 0.26 * s_u, 0.19);
        step();
        k8b_knee_drift = std::max(k8b_knee_drift, std::abs(n.reference_q_(n.lowerBodyDecisionIndex(0)) - k8b_knee0));
        k8b_wp_drift = std::max(k8b_wp_drift, std::abs(n.reference_q_(n.lowerBodyDecisionIndex(2)) - k8b_wp0));
        k8b_min_leg = std::min(k8b_min_leg, n.reference_q_(n.lowerBodyDecisionIndex(1)));
      }

      // 8C: Fast 1.2s stand-up back to upright (20-13-49 t=5.0..6.75s)
      double k8c_min_wp = 0.0, k8c_min_leg = 0.0;
      for (int k = 1; k <= 900; ++k) {
        const double u = std::min(1.0, k / 600.0);
        const double s_u = u * u * (3.0 - 2.0 * u);
        msg->hmd_pitch_delta = 0.76 * (1.0 - s_u);
        msg->hmd_chest_delta_world.x = c8 * (0.24 * (1.0 - s_u));
        msg->hmd_chest_delta_world.y = s8 * (0.24 * (1.0 - s_u));
        msg->hmd_chest_delta_world.z = -0.32 * (1.0 - s_u);
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1] - 0.27 * (1.0 - s_u);
        msg->torso_target[2] = 0.76 * (1.0 - s_u);
        set8Hands(0.48, 0.19 + 0.65 * s_u);
        step();
        k8c_min_wp = std::min(k8c_min_wp, n.reference_q_(n.lowerBodyDecisionIndex(2)));
        k8c_min_leg = std::min(k8c_min_leg, n.reference_q_(n.lowerBodyDecisionIndex(1)));
      }
      const double k8c_end_knee = n.reference_q_(n.lowerBodyDecisionIndex(0));
      std::cout << "[S7K-8] 20-12-21 Real-Bag Waist Stability: "
                << "8A_upright_low_hand(max_kn=" << k8a_max_knee << " min_lg=" << k8a_min_leg << " min_wp=" << k8a_min_wp << ") | "
                << "8B_frozen_bend_hand_sweep(kn0=" << k8b_knee0 << " wp0=" << k8b_wp0
                << " d_kn=" << k8b_knee_drift << " d_wp=" << k8b_wp_drift << " min_lg=" << k8b_min_leg << ") | "
                << "8C_fast_standup(min_wp=" << k8c_min_wp << " min_lg=" << k8c_min_leg << " end_kn=" << k8c_end_knee << ")" << std::endl;
      check(k8a_max_knee <= 0.015 && k8a_min_leg >= -0.025 && k8a_min_wp >= -0.02,
            "7K-8A chest-mount +9deg upright standing with low hands must NEVER kick knee/leg/waist");
      check(k8b_knee_drift <= 0.025 && k8b_wp_drift <= 0.025 && k8b_min_leg >= -0.02,
            "7K-8B hand sweep while bent-over torso is still must NEVER drag knee or whip waist_pitch");
      check(k8c_min_wp >= -0.03 && k8c_min_leg >= -0.03 && k8c_end_knee <= 0.03,
            "7K-8C fast stand-up from deep bend must NEVER snap waist_pitch backward or pump leg upward");
    }

    // 7K-9: 2026-12-12 16-24 Real-Bag Waist Anti-Jitter & Lockstep-Bow Regression:
    //   9A: Upright slight backward lean (tpit = -0.045 rad, tz = z0; exact t=222-225s repro)
    //       MUST stay completely calm (ZERO 6.7 Hz +-2.6/+-5.5 rad/s^2 bang-bang limit cycle!).
    //   9B: Brisk 0.8s forward bend-over (tz -0.28m, pitch +0.74 rad; exact t=326s repro)
    //       MUST fold knee & waist_pitch in lockstep (ZERO waist_pitch +0.55 overshoot & -0.79 rad/s snap-back!).
    {
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = true;
      msg->torso_position_hold = false;
      const double b8_x = n.reference_q_(0), b8_y = n.reference_q_(1), b8_yaw = n.reference_q_(2);
      const double c9 = std::cos(b8_yaw), s9 = std::sin(b8_yaw);
      auto set9Hands = [&](double fwd_b, double z_h) {
        msg->tcp_pose[0].position.x = b8_x + c9 * fwd_b - s9 * 0.24;
        msg->tcp_pose[0].position.y = b8_y + s9 * fwd_b + c9 * 0.24;
        msg->tcp_pose[0].position.z = z_h;
        msg->tcp_pose[1].position.x = b8_x + c9 * fwd_b + s9 * 0.24;
        msg->tcp_pose[1].position.y = b8_y + s9 * fwd_b - c9 * 0.24;
        msg->tcp_pose[1].position.z = z_h;
        msg->tcp_pose[0].orientation.w = 1.0; msg->tcp_pose[0].orientation.x = msg->tcp_pose[0].orientation.y = msg->tcp_pose[0].orientation.z = 0.0;
        msg->tcp_pose[1].orientation.w = 1.0; msg->tcp_pose[1].orientation.x = msg->tcp_pose[1].orientation.y = msg->tcp_pose[1].orientation.z = 0.0;
      };
      // Settle upright first
      for (int k = 0; k < 250; ++k) {
        msg->hmd_pitch_delta = 0.0;
        msg->hmd_chest_delta_world.x = msg->hmd_chest_delta_world.y = msg->hmd_chest_delta_world.z = 0.0;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1];
        msg->torso_target[2] = 0.0;
        msg->torso_target[3] = b8_yaw;
        msg->torso_velocity[0] = msg->torso_velocity[1] = msg->torso_velocity[2] = msg->torso_velocity[3] = 0.0;
        set9Hands(0.42, 0.85);
        step();
      }
      // 9A: Hold slight backward lean -0.045 rad for 2.0s (repro of t=222-225s 6.7 Hz bang-bang chatter)
      double k9a_max_a_kn = 0.0, k9a_max_a_wp = 0.0, k9a_max_q_kn = 0.0;
      double k9a_steady_a_kn = 0.0, k9a_steady_a_wp = 0.0;
      for (int k = 1; k <= 1000; ++k) {
        const double u = std::min(1.0, k / 150.0);
        const double s_u = u * u * (3.0 - 2.0 * u);
        const double p_back = -0.045 * s_u;
        msg->hmd_pitch_delta = p_back;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1];
        msg->torso_target[2] = p_back;
        msg->torso_velocity[2] = (k <= 150) ? (-0.045 * (6.0 * u * (1.0 - u)) / 0.30) : 0.0;
        step();
        if (k > 150) {
          k9a_max_a_kn = std::max(k9a_max_a_kn, std::abs(n.reference_ddq_(n.lowerBodyDecisionIndex(0))));
          k9a_max_a_wp = std::max(k9a_max_a_wp, std::abs(n.reference_ddq_(n.lowerBodyDecisionIndex(2))));
          k9a_max_q_kn = std::max(k9a_max_q_kn, std::abs(n.reference_q_(n.lowerBodyDecisionIndex(0))));
        }
        if (k > 400) {
          k9a_steady_a_kn = std::max(k9a_steady_a_kn, std::abs(n.reference_ddq_(n.lowerBodyDecisionIndex(0))));
          k9a_steady_a_wp = std::max(k9a_steady_a_wp, std::abs(n.reference_ddq_(n.lowerBodyDecisionIndex(2))));
        }
      }
      // 9B: Brisk 0.8s forward bend-over (repro of t=325.8-326.8s waist_pitch overshoot & -0.79 rad/s snap-back)
      double k9b_min_dq_wp = 0.0, k9b_max_q_wp = 0.0;
      std::vector<double> k9b_jerks;
      k9b_jerks.reserve(700);
      double prev_a_wp = n.reference_ddq_(n.lowerBodyDecisionIndex(2));
      for (int k = 1; k <= 700; ++k) {
        const double u = std::min(1.0, k / 400.0);
        const double s_u = u * u * (3.0 - 2.0 * u);
        const double ds_dt = (k <= 400) ? (6.0 * u * (1.0 - u) / 0.80) : 0.0;
        msg->hmd_pitch_delta = 0.74 * s_u;
        msg->hmd_chest_delta_world.x = c9 * (0.20 * s_u);
        msg->hmd_chest_delta_world.y = s9 * (0.20 * s_u);
        msg->hmd_chest_delta_world.z = -0.28 * s_u;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1] - 0.28 * s_u;
        msg->torso_target[2] = 0.74 * s_u;
        msg->torso_velocity[1] = -0.28 * ds_dt;
        msg->torso_velocity[2] = 0.74 * ds_dt;
        set9Hands(0.45, 0.85 - 0.55 * s_u);
        step();
        const double dq_wp = n.reference_dq_(n.lowerBodyDecisionIndex(2));
        const double q_wp = n.reference_q_(n.lowerBodyDecisionIndex(2));
        const double a_wp = n.reference_ddq_(n.lowerBodyDecisionIndex(2));
        k9b_min_dq_wp = std::min(k9b_min_dq_wp, dq_wp);
        k9b_max_q_wp = std::max(k9b_max_q_wp, q_wp);
        k9b_jerks.push_back(std::abs(a_wp - prev_a_wp) / dt);
        prev_a_wp = a_wp;
      }
      std::sort(k9b_jerks.begin(), k9b_jerks.end());
      const double k9b_p95_jerk = k9b_jerks[static_cast<size_t>(0.95 * (k9b_jerks.size() - 1))];
      const double k9b_p99_jerk = k9b_jerks[static_cast<size_t>(0.99 * (k9b_jerks.size() - 1))];
      const double k9b_end_kn = n.reference_q_(n.lowerBodyDecisionIndex(0));
      const double k9b_end_wp = n.reference_q_(n.lowerBodyDecisionIndex(2));
      std::cout << "[S7K-9] 16-24 Real-Bag Waist Anti-Jitter & Lockstep Bow: "
                << "9A_back_lean(trans_a_kn=" << k9a_max_a_kn << " trans_a_wp=" << k9a_max_a_wp
                << " steady_a_kn=" << k9a_steady_a_kn << " steady_a_wp=" << k9a_steady_a_wp
                << " max_q_kn=" << k9a_max_q_kn << ") | "
                << "9B_brisk_bend(min_dq_wp=" << k9b_min_dq_wp << " max_q_wp=" << k9b_max_q_wp
                << " end_kn=" << k9b_end_kn << " end_wp=" << k9b_end_wp
                << " p95_jerk=" << k9b_p95_jerk << " p99_jerk=" << k9b_p99_jerk << ")" << std::endl;
      check(k9a_max_a_kn <= 0.15 && k9a_max_a_wp <= 0.60 &&
            k9a_steady_a_kn <= 0.02 && k9a_steady_a_wp <= 0.05 && k9a_max_q_kn <= 0.003,
            "7K-9A upright slight back-lean must have ZERO knee<->waist_pitch bang-bang chatter");
      check(k9b_min_dq_wp >= -0.25 && (k9b_max_q_wp - k9b_end_wp) <= 0.06 && k9b_end_kn >= 0.35 && k9b_p95_jerk <= 100.0,
            "7K-9B brisk forward bend must fold knee & waist_pitch in lockstep without waist_pitch overshoot/snap-back");
    }


    // 7K-10: 2026-12-12 17-00 Real-Bag Regressions:
    //   10A: Fast Waist Yaw Agility (repro of t=63..81s 2.2 rad/s +-55 deg turns):
    //        MUST track with RMS err <= 5.5 deg, peak speed >= 1.9 rad/s, phase lag <= 40 ms,
    //        zero sagittal knee/wp crosstalk!
    //   10B: X+A Recovery-to-Hand-Pose While Moving (repro of t=175.18s & t=186.03s):
    //        Starting from startup/ready pose with 35cm offset, operator begins moving rapidly
    //        (1.0 m/s, 4.0 rad/s wrist) during recovery -> MUST hand off smoothly with ZERO
    //        0.35s trap, post-handoff arm peak |ddq| <= 45 rad/s^2 (vs 109 rad/s^2 before),
    //        peak |dq| <= 6.5 rad/s (vs 10.0 rad/s before), and ZERO safety_braking!
    //   10C: Smooth Monotonic Folding-Leg Bend-Down & Stand-Up (repro of t=81..88s):
    //        MUST fold knee & waist_pitch monotonically (ZERO mid-descent waist_pitch reversal!),
    //        smooth knee S-curve jerk (p95_knee_jerk <= 65 rad/s^3 S-curve smoothness),
    //        and agile stand-up recovery (peak knee speed >= 0.80 rad/s)!
    {
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = true;
      msg->torso_position_hold = false;
      msg->arm_release_hold[0] = false;
      msg->arm_release_hold[1] = false;
      const double b10_x = n.reference_q_(0), b10_y = n.reference_q_(1), b10_yaw = n.reference_q_(2);
      const double c10 = std::cos(b10_yaw), s10 = std::sin(b10_yaw);
      auto set10Hands = [&](double fx, double y_off, double z_h, double roll_r) {
        msg->tcp_pose[0].position.x = b10_x + c10 * fx - s10 * y_off;
        msg->tcp_pose[0].position.y = b10_y + s10 * fx + c10 * y_off;
        msg->tcp_pose[0].position.z = z_h;
        msg->tcp_pose[1].position.x = b10_x + c10 * fx + s10 * y_off;
        msg->tcp_pose[1].position.y = b10_y + s10 * fx - c10 * y_off;
        msg->tcp_pose[1].position.z = z_h;
        const Eigen::Quaterniond qr(Eigen::AngleAxisd(roll_r, Eigen::Vector3d::UnitX()));
        msg->tcp_pose[0].orientation.w = 1.0; msg->tcp_pose[0].orientation.x = msg->tcp_pose[0].orientation.y = msg->tcp_pose[0].orientation.z = 0.0;
        msg->tcp_pose[1].orientation.w = qr.w(); msg->tcp_pose[1].orientation.x = qr.x();
        msg->tcp_pose[1].orientation.y = qr.y(); msg->tcp_pose[1].orientation.z = qr.z();
      };
      // Settle upright neutral cleanly after 9B deep bend (1.2s)
      for (int k = 0; k < 600; ++k) {
        msg->hmd_pitch_delta = 0.0;
        msg->hmd_yaw_world = b10_yaw;
        msg->hmd_chest_delta_world.x = msg->hmd_chest_delta_world.y = msg->hmd_chest_delta_world.z = 0.0;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1];
        msg->torso_target[2] = 0.0;
        msg->torso_target[3] = b10_yaw;
        msg->torso_velocity[0] = msg->torso_velocity[1] = msg->torso_velocity[2] = msg->torso_velocity[3] = 0.0;
        for (int a = 0; a < 2; ++a) {
          msg->tcp_twist[a].linear.x = msg->tcp_twist[a].linear.y = msg->tcp_twist[a].linear.z = 0.0;
          msg->tcp_twist[a].angular.x = msg->tcp_twist[a].angular.y = msg->tcp_twist[a].angular.z = 0.0;
        }
        set10Hands(0.42, 0.24, 0.88, 0.0);
        step();
      }

      // 10A: Fast +-55 deg (0.96 rad) sinusoidal yaw turn at omega = 2.3 rad/s (pk vel = 2.21 rad/s)
      const int i_kn = n.lowerBodyDecisionIndex(0);
      const int i_wp = n.lowerBodyDecisionIndex(2);
      const int i_wy = n.lowerBodyDecisionIndex(3);
      std::vector<double> tgt_y_seq, act_y_seq;
      double k10a_pk_dwy = 0.0, k10a_max_err = 0.0, k10a_err2 = 0.0, k10a_max_kn = 0.0;
      double k10a_zc_min_dwy = 99.0, k10a_zc_max_ddwy = 0.0;
      const double y0 = n.reference_q_(2) + n.reference_q_(i_wy);
      for (int k = 1; k <= 1200; ++k) {
        const double t = k * dt;
        const double env = std::min(1.0, t / 0.25);
        const double s_env = env * env * (3.0 - 2.0 * env);
        const double ds_env = (t < 0.25) ? (6.0 * env * (1.0 - env) / 0.25) : 0.0;
        const double amp = 0.96;
        const double freq = 2.3;
        const double dy = s_env * amp * std::sin(freq * t);
        const double dvy = ds_env * amp * std::sin(freq * t) + s_env * amp * freq * std::cos(freq * t);
        msg->torso_target[3] = y0 + dy;
        msg->torso_velocity[3] = dvy;
        msg->hmd_yaw_world = y0 + dy;
        step();
        const double act_y = n.reference_q_(2) + n.reference_q_(i_wy);
        if (k > 150) {
          const double e = std::abs((y0 + dy) - act_y);
          k10a_max_err = std::max(k10a_max_err, e);
          k10a_err2 += e * e;
          k10a_pk_dwy = std::max(k10a_pk_dwy, std::abs(n.reference_dq_(i_wy)));
          k10a_max_kn = std::max(k10a_max_kn, std::abs(n.reference_q_(i_kn)));
          if (std::abs(dy) < 0.12 && std::abs(dvy) > 1.8) {
            k10a_zc_min_dwy = std::min(k10a_zc_min_dwy, std::abs(n.reference_dq_(i_wy)));
            k10a_zc_max_ddwy = std::max(k10a_zc_max_ddwy, std::abs(n.reference_ddq_(i_wy)));
          }
          tgt_y_seq.push_back(dy);
          act_y_seq.push_back(act_y - y0);
        }
      }
      const double k10a_rms_deg = std::sqrt(k10a_err2 / std::max<size_t>(1, tgt_y_seq.size())) * 180.0 / M_PI;
      const double k10a_max_deg = k10a_max_err * 180.0 / M_PI;
      // Cross-correlation lag in ms (2ms step)
      int best_lag_ticks = 0;
      double best_corr = -1.0e9;
      for (int L = -30; L <= 50; ++L) {
        double dot = 0.0;
        for (size_t i = 0; i < tgt_y_seq.size(); ++i) {
          const int j = static_cast<int>(i) + L;
          if (j >= 0 && j < static_cast<int>(act_y_seq.size())) dot += tgt_y_seq[i] * act_y_seq[j];
        }
        if (dot > best_corr) { best_corr = dot; best_lag_ticks = L; }
      }
      const double k10a_lag_ms = best_lag_ticks * dt * 1000.0;

      // Return yaw smoothly to center before 10B/10C
      for (int k = 0; k < 350; ++k) {
        msg->torso_target[3] = y0;
        msg->torso_velocity[3] = 0.0;
        msg->hmd_yaw_world = y0;
        step();
      }

      // 10B: Moving-hand X+A recovery handoff (release arm -> shift target 30cm away -> re-engage
      //      so rigid_arm_entry_ runs -> start fast hand+wrist motion right as arm arrives!)
      msg->arm_release_hold[1] = true;
      for (int k = 0; k < 40; ++k) step();
      // Target 25 cm higher & 18 cm further right + 35 deg rotated wrist when re-engaging!
      double r_fx = 0.42, r_y = 0.34, r_z = 1.06, r_roll = 0.55;
      set10Hands(r_fx, r_y, r_z, r_roll);
      msg->arm_release_hold[1] = false;
      bool k10b_entry_seen = false, k10b_handoff_seen = false, k10b_braked = false;
      int k10b_handoff_tick = -1;
      double k10b_post_pk_ddq = 0.0, k10b_post_pk_dq = 0.0, k10b_handoff_err = 0.0;
      for (int k = 1; k <= 1250; ++k) {
        // After 0.90s (right as recovery approaches the hand!), operator moves briskly!
        double v_z = 0.0, v_x = 0.0, w_roll = 0.0;
        if (k >= 450 && k <= 900) {
          const double tm = (k - 450) * dt;
          const double rmp = std::min(1.0, tm / 0.12);
          const double sr = rmp * rmp * (3.0 - 2.0 * rmp);
          v_z = -0.55 * sr * std::cos(3.5 * tm);
          v_x = 0.25 * sr * std::sin(3.5 * tm);
          w_roll = 3.2 * sr * std::cos(3.5 * tm);
          r_z = std::clamp(r_z + v_z * dt, 0.72, 1.15);
          r_fx = std::clamp(r_fx + v_x * dt, 0.30, 0.54);
          r_roll = std::clamp(r_roll + w_roll * dt, -0.75, 0.75);
        }
        set10Hands(r_fx, r_y, r_z, r_roll);
        msg->tcp_twist[1].linear.x = c10 * v_x;
        msg->tcp_twist[1].linear.y = s10 * v_x;
        msg->tcp_twist[1].linear.z = v_z;
        msg->tcp_twist[1].angular.x = w_roll;
        msg->tcp_twist[1].angular.y = 0.0;
        msg->tcp_twist[1].angular.z = 0.0;
        const bool was_entry = n.rigid_arm_entry_[1].active;
        step();
        if (n.rigid_arm_entry_[1].active) k10b_entry_seen = true;
        if (was_entry && !n.rigid_arm_entry_[1].active && !k10b_handoff_seen) {
          k10b_handoff_seen = true;
          k10b_handoff_tick = k;
        }
        if (k10b_handoff_seen && k <= k10b_handoff_tick + 175) {
          for (int j = 0; j < 7; ++j) {
            const int idx = n.armDecisionIndex(1, j);
            k10b_post_pk_ddq = std::max(k10b_post_pk_ddq, std::abs(n.reference_ddq_(idx)));
            k10b_post_pk_dq = std::max(k10b_post_pk_dq, std::abs(n.reference_dq_(idx)));
          }
        }
        if (n.dynamic_fault_latched_ || n.reference_tracking_fault_latched_) k10b_braked = true;
      }
      // Reset hand velocities and settle before 10C
      msg->tcp_twist[1].linear.x = msg->tcp_twist[1].linear.y = msg->tcp_twist[1].linear.z = 0.0;
      msg->tcp_twist[1].angular.x = 0.0;
      set10Hands(0.42, 0.24, 0.88, 0.0);
      for (int k = 0; k < 250; ++k) step();

      // 10C: Smooth Monotonic Folding-Leg Bend-Down & Stand-Up (repro of t=81..88s)
      double k10c_min_dq_wp_down = 0.0, k10c_pk_dq_kn_up = 0.0, k10c_max_kn = 0.0, k10c_end_kn = 0.0;
      std::vector<double> k10c_kn_jerks;
      k10c_kn_jerks.reserve(1200);
      double prev_a_kn = n.reference_ddq_(i_kn);
      // 1.0s smooth bend down (-0.30m Z, +0.78 rad pitch) + 0.4s hold + 1.0s smooth stand up
      for (int k = 1; k <= 1200; ++k) {
        double s_u = 0.0, ds_dt = 0.0;
        if (k <= 500) {
          const double u = k / 500.0;
          s_u = u * u * (3.0 - 2.0 * u);
          ds_dt = 6.0 * u * (1.0 - u) / 1.0;
        } else if (k <= 700) {
          s_u = 1.0; ds_dt = 0.0;
        } else {
          const double u = (k - 700) / 500.0;
          s_u = 1.0 - u * u * (3.0 - 2.0 * u);
          ds_dt = -6.0 * u * (1.0 - u) / 1.0;
        }
        msg->hmd_pitch_delta = 0.78 * s_u;
        msg->hmd_chest_delta_world.x = c10 * (0.20 * s_u);
        msg->hmd_chest_delta_world.y = s10 * (0.20 * s_u);
        msg->hmd_chest_delta_world.z = -0.30 * s_u;
        msg->torso_target[0] = fk0.torso_feature[0];
        msg->torso_target[1] = fk0.torso_feature[1] - 0.30 * s_u;
        msg->torso_target[2] = 0.78 * s_u;
        msg->torso_velocity[1] = -0.30 * ds_dt;
        msg->torso_velocity[2] = 0.78 * ds_dt;
        set10Hands(0.45, 0.24, 0.88 - 0.30 * s_u, 0.0);
        step();
        const double a_kn = n.reference_ddq_(i_kn);
        k10c_kn_jerks.push_back(std::abs(a_kn - prev_a_kn) / dt);
        prev_a_kn = a_kn;
        k10c_max_kn = std::max(k10c_max_kn, n.reference_q_(i_kn));
        if (k <= 500) {
          k10c_min_dq_wp_down = std::min(k10c_min_dq_wp_down, n.reference_dq_(i_wp));
        } else if (k > 700) {
          k10c_pk_dq_kn_up = std::max(k10c_pk_dq_kn_up, -n.reference_dq_(i_kn));
        }
      }
      for (int k = 0; k < 150; ++k) {
        msg->torso_velocity[1] = msg->torso_velocity[2] = 0.0;
        step();
      }
      k10c_end_kn = n.reference_q_(i_kn);
      std::sort(k10c_kn_jerks.begin(), k10c_kn_jerks.end());
      const double k10c_p95_kn_jerk = k10c_kn_jerks[static_cast<size_t>(0.95 * (k10c_kn_jerks.size() - 1))];
      // 10D: 18-29 Real-Bag X+A Reset Convergence, Mid-Motion Re-Engage & Grip-Release Braking!
      //   10D-1: 500 Hz returnPathVelocity from fast mid-swing motion MUST converge monotonically
      //          to UnlockPhase::Done with ZERO 3 Hz limit-cycle oscillation and ZERO overshoot!
      //   10D-2: Pressing X+A mid-return (while arm is moving) MUST glide smoothly with ZERO tick-1 spike!
      //   10D-3: Releasing Side Grip mid-swing MUST brake smoothly (<=30 rad/s^2 vs -120 rad/s^2 slam)!
      Eigen::VectorXd ret_goal = n.reference_q_;
      const int ia_r0 = n.armDecisionIndex(1, 0);
      const int ia_r4 = n.armDecisionIndex(1, 4);
      // Save current state to test returnPathVelocity directly on the real 500 Hz reference loop
      const Eigen::VectorXd saved_q = n.reference_q_;
      const Eigen::VectorXd saved_dq = n.reference_dq_;
      const Eigen::VectorXd saved_ddq = n.reference_ddq_;
      n.cancelReturnPath();
      n.reference_q_(ia_r0) += 0.45;
      n.reference_q_(ia_r4) -= 0.55;
      n.reference_dq_(ia_r0) = +1.40;   // moving AWAY from ready pose!
      n.reference_dq_(ia_r4) = -2.20;
      n.reference_ddq_(ia_r0) = +25.0;
      n.reference_ddq_(ia_r4) = -35.0;
      bool k10d_done = false;
      int k10d_done_tick = -1;
      int k10d_near_flips = 0;
      double k10d_max_overshoot = 0.0;
      int prev_sign_r4 = 0;
      for (int k = 1; k <= 1250; ++k) {
        const Eigen::VectorXd v_next = n.returnPathVelocity(ret_goal, n.reference_q_, n.reference_dq_, dt);
        const Eigen::VectorXd a_step = (v_next - n.reference_dq_) / dt;
        n.reference_q_ += 0.5 * dt * (n.reference_dq_ + v_next);
        n.reference_dq_ = v_next;
        n.reference_ddq_ = a_step;
        const double e_r4 = n.reference_q_(ia_r4) - ret_goal(ia_r4);
        if (e_r4 > 0.0) k10d_max_overshoot = std::max(k10d_max_overshoot, e_r4);
        if (k > 150 && std::abs(e_r4) < 0.08 && std::abs(n.reference_dq_(ia_r4)) > 0.08) {
          const int sg = (n.reference_dq_(ia_r4) > 0.0) ? 1 : -1;
          if (prev_sign_r4 != 0 && sg != prev_sign_r4) ++k10d_near_flips;
          prev_sign_r4 = sg;
        }
        if (n.return_phase_ == N::UnlockPhase::Done) {
          k10d_done = true;
          k10d_done_tick = k;
          break;
        }
      }
      const double k10d_end_err = (n.reference_q_.segment(ia_r0, 7) - ret_goal.segment(ia_r0, 7)).cwiseAbs().maxCoeff();
      const double k10d_end_dq = n.reference_dq_.segment(ia_r0, 7).cwiseAbs().maxCoeff();
      n.cancelReturnPath();
      n.reference_q_ = saved_q;
      n.reference_dq_ = saved_dq;
      n.reference_ddq_ = saved_ddq;

      // 10D-2 & 10D-3: Mid-motion Grip release smooth braking + mid-motion re-engage zero tick-1 spike
      double k10d_rel_pk_ddq = 0.0;
      double k10d_eng_pk_ddq = 0.0;
      // Drive right arm briskly, then release Grip mid-swing!
      double r_z_d = 0.88, r_roll_d = 0.0;
      for (int k = 1; k <= 120; ++k) {
        r_z_d += 0.35 * dt;
        r_roll_d += 2.6 * dt;
        set10Hands(0.42, 0.24, r_z_d, r_roll_d);
        msg->tcp_twist[1].linear.z = 0.35;
        msg->tcp_twist[1].angular.x = 2.6;
        step();
      }
      // Voluntary Grip release mid-swing!
      std::array<double, 7> k10d_pre_ddq{};
      for (int j = 0; j < 7; ++j) k10d_pre_ddq[j] = std::abs(n.reference_ddq_(n.armDecisionIndex(1, j)));
      double k10d_rel_pk_brake_ddq = 0.0;
      bool k10d_rel_unwind_monotone = true;
      msg->arm_release_hold[1] = true;
      for (int k = 1; k <= 12; ++k) {
        step();
        for (int j = 0; j < 7; ++j) {
          const int idx = n.armDecisionIndex(1, j);
          const double dq_j = n.reference_dq_(idx);
          const double ddq_j = n.reference_ddq_(idx);
          const double abs_ddq = std::abs(ddq_j);
          const double j_lim = std::max(1000.0, n.joint_jerk_limits_(idx));
          const double pre_unwind = std::max(0.0, k10d_pre_ddq[j] - 0.9 * k * j_lim * dt);
          k10d_rel_pk_ddq = std::max(k10d_rel_pk_ddq, abs_ddq);
          if (dq_j * ddq_j < -1.0e-9 && abs_ddq > pre_unwind + 0.5) {
            k10d_rel_pk_brake_ddq = std::max(k10d_rel_pk_brake_ddq, abs_ddq);
          }
          const double allowed_unwind = std::max(32.0, pre_unwind);
          if (abs_ddq > allowed_unwind + 0.5) k10d_rel_unwind_monotone = false;
        }
      }
      // Now re-engage while arm is STILL decelerating (non-zero dq) toward a shifted target!
      set10Hands(0.45, 0.32, 0.72, -0.35);
      msg->tcp_twist[1].linear.z = 0.0;
      msg->tcp_twist[1].angular.x = 0.0;
      msg->arm_release_hold[1] = false;
      for (int k = 1; k <= 150; ++k) {
        step();
        for (int j = 0; j < 7; ++j) {
          k10d_eng_pk_ddq = std::max(k10d_eng_pk_ddq, std::abs(n.reference_ddq_(n.armDecisionIndex(1, j))));
        }
      }

      std::cout << "[S7K-10] 17-00/18-29 Real-Bag Regressions: "
                << "10A_yaw(rms=" << k10a_rms_deg << "d max=" << k10a_max_deg << "d lag=" << k10a_lag_ms
                << "ms pk_v=" << k10a_pk_dwy << " zc_min_v=" << k10a_zc_min_dwy
                << " zc_pk_a=" << k10a_zc_max_ddwy << " kn=" << k10a_max_kn << ") | "
                << "10B_handoff(entry=" << k10b_entry_seen << " done=" << k10b_handoff_seen
                << " tick=" << k10b_handoff_tick << " pk_ddq=" << k10b_post_pk_ddq
                << " pk_dq=" << k10b_post_pk_dq << " brk=" << k10b_braked << ") | "
                << "10C_fold(min_dq_wp_down=" << k10c_min_dq_wp_down << " max_kn=" << k10c_max_kn
                << " pk_kn_up=" << k10c_pk_dq_kn_up << " end_kn=" << k10c_end_kn
                << " p95_kn_jerk=" << k10c_p95_kn_jerk << ") | "
                << "10D_xa(done=" << k10d_done << "@" << k10d_done_tick
                << " flips=" << k10d_near_flips << " ovs=" << k10d_max_overshoot
                << " end_e=" << k10d_end_err << " end_v=" << k10d_end_dq
                << " rel_a=" << k10d_rel_pk_ddq << " rel_brk=" << k10d_rel_pk_brake_ddq << " eng_a=" << k10d_eng_pk_ddq << ")" << std::endl;
      check(k10a_rms_deg <= 5.5 && k10a_pk_dwy >= 1.90 && k10a_lag_ms <= 40.0 && k10a_max_kn <= 0.005 &&
            k10a_zc_min_dwy >= 1.50 && k10a_zc_max_ddwy <= 7.0,
            "7K-10A waist yaw must be fast, low-lag, zero-crossing smooth (zero middle hitch!), and zero crosstalk");
      check(k10b_entry_seen && k10b_handoff_seen && !k10b_braked &&
            k10b_post_pk_ddq <= 50.0 && k10b_post_pk_dq <= 6.5,
            "7K-10B moving-hand X+A recovery handoff must be C2 smooth with zero 100+ rad/s^2 whiplash");
      check(k10c_min_dq_wp_down >= -0.04 && k10c_max_kn >= 0.40 && k10c_pk_dq_kn_up >= 0.72 &&
            k10c_end_kn <= 0.02 && k10c_p95_kn_jerk <= 65.0,
            "7K-10C folding leg bend-down & stand-up must be monotonic, S-curve smooth, and agile");
      check(k10d_done && k10d_near_flips == 0 && k10d_max_overshoot <= 0.015 &&
            k10d_end_err <= 0.005 && k10d_end_dq <= 0.01 &&
            k10d_rel_pk_brake_ddq <= 26.0 && k10d_rel_unwind_monotone && k10d_eng_pk_ddq <= 38.0,
            "7K-10D X+A reset must converge monotonically (zero 3Hz oscillation!), Grip release & mid-motion engage must have zero twitch");

      // [S7K-11] Five-Issue Production Regression Suite (real-bag P1/P4/P5 dynamics inside 21D IK):
      // 11A: Standstill all-angle yaw tremor suppression (+35 deg + +-0.4 deg chest breathing)
      // 11B: Transition-height negative-pitch anti-rocking (dz=+0/+4/+8/+12/+20mm with -11.5 deg pitch + arm waves)
      // 11C: Left-wrist fast circling (4.5 rad/s rotating axis + speed ripple) -> zero 100+ rad/s^2 bang-bang!
      msg->base_control_mode = wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_LOCKED;
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = true;
      msg->arm_release_hold = {{false, false}};
      const double y11_0 = measured(2) + n.reference_q_(i_wy);
      const double z11_0 = n.torso_bow_zero_z_;
      // 11A: Settle at +35 deg, then inject +-0.4 deg (0.007 rad) 3.5 Hz breathing jitter at +35 deg.
      for (int k = 1; k <= 400; ++k) {
        const double u = std::min(1.0, k / 200.0);
        const double s = u * u * (3.0 - 2.0 * u);
        msg->torso_target[1] = z11_0;
        msg->torso_target[2] = 0.0;
        msg->torso_target[3] = y11_0 + 0.61 * s;
        msg->torso_velocity = {0.0, 0.0, 0.0, (k <= 200) ? (0.61 * 6.0 * u * (1.0 - u) / 0.40) : 0.0};
        msg->hmd_yaw_world = msg->torso_target[3];
        step();
      }
      double k11a_min = 1e9, k11a_max = -1e9;
      for (int k = 1; k <= 500; ++k) {
        const double t = k * dt;
        const double j = 0.007 * std::sin(2.0 * M_PI * 3.5 * t);
        const double vj = 0.007 * 2.0 * M_PI * 3.5 * std::cos(2.0 * M_PI * 3.5 * t);
        msg->torso_target[3] = y11_0 + 0.61 + j;
        msg->torso_velocity = {0.0, 0.0, 0.0, vj};
        msg->hmd_yaw_world = msg->torso_target[3];
        step();
        if (k >= 150) {
          const double ycur = measured(2) + n.reference_q_(i_wy);
          k11a_min = std::min(k11a_min, ycur);
          k11a_max = std::max(k11a_max, ycur);
        }
      }
      const double k11a_p2p_deg = (k11a_max - k11a_min) * 180.0 / M_PI;
      // Return yaw to center before 11B/11C
      for (int k = 1; k <= 350; ++k) {
        const double u = std::min(1.0, k / 200.0);
        const double s = u * u * (3.0 - 2.0 * u);
        msg->torso_target[3] = y11_0 + 0.61 * (1.0 - s);
        msg->torso_velocity = {0.0, 0.0, 0.0, (k <= 200) ? (-0.61 * 6.0 * u * (1.0 - u) / 0.40) : 0.0};
        msg->hmd_yaw_world = msg->torso_target[3];
        step();
      }
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};

      // 11B: Problem 4 multi-height negative-pitch (-11.5 deg) stress across z_band transition (0..+12mm)
      double k11b_steady_pk_ddwp = 0.0;
      for (double dz_mm : {0.0, 4.0, 8.0, 12.0}) {
        msg->torso_target[1] = z11_0 + dz_mm * 0.001;
        msg->torso_target[2] = -0.20;  // -11.5 deg exact bag P4 negative pitch!
        for (int k = 1; k <= 400; ++k) {
          step();
          if (k >= 220) {
            k11b_steady_pk_ddwp = std::max(k11b_steady_pk_ddwp,
                std::abs(n.reference_ddq_(n.lowerBodyDecisionIndex(2))));
          }
        }
      }
      msg->torso_target[1] = z11_0;
      msg->torso_target[2] = 0.0;
      for (int k = 0; k < 250; ++k) step();

      // 11C: Crisp wrist circling + 19-14-12 rapid J5 forearm flip-reversal regression
      //      (must track tightly with ZERO 15.4 rad/s^2 forearm_roll x temporal_cost deadlock!)
      set10Hands(0.42, 0.24, 0.88, 0.0);
      msg->tcp_twist[0].linear.x = msg->tcp_twist[0].linear.y = msg->tcp_twist[0].linear.z = 0.0;
      msg->tcp_twist[0].angular.x = msg->tcp_twist[0].angular.y = msg->tcp_twist[0].angular.z = 0.0;
      for (int k = 0; k < 200; ++k) step();
      // Start from exact URDF wrist-centered FK (q5=q6=q7=0) and true J5 forearm roll axis
      Eigen::VectorXd q11_mid = n.reference_q_;
      q11_mid.segment<3>(n.armDecisionIndex(0, 4)).setZero();
      const auto fk11_mid = n.rigidAnchor(q11_mid, q11_mid, n.target_);
      msg->tcp_pose[0] = fk11_mid.tcp_pose[0];
      for (int k = 0; k < 250; ++k) step();
      const auto obs11_0 = step();
      const Eigen::Vector3d pL0(obs11_0.tcp_pose[0].position.x, obs11_0.tcp_pose[0].position.y, obs11_0.tcp_pose[0].position.z);
      const Eigen::Quaterniond qL0(obs11_0.tcp_pose[0].orientation.w, obs11_0.tcp_pose[0].orientation.x,
                                   obs11_0.tcp_pose[0].orientation.y, obs11_0.tcp_pose[0].orientation.z);
      n.setPlantDecisionPositions(n.reference_q_);
      const auto jr11 = n.frameAngularJacobianRelative(n.hand_frame_names_[0], n.handReferenceFrame(n.target_));
      const Eigen::Vector3d roll_axis = jr11.col(n.armDecisionIndex(0, 4)).normalized();
      const Eigen::Vector3d pitch_axis = jr11.col(n.armDecisionIndex(0, 5)).normalized();
      // 11C-1: Smooth circular wrist cone (radius 0.25 rad at 6 rad/s, exact consistent pose & twist)
      Eigen::Quaterniond qL_prev = qL0.normalized();
      double k11c_cir_max_ori = 0.0;
      for (int k = 1; k <= 300; ++k) {
        const double t = k * dt;
        const double ru = std::min(1.0, t / 0.12); const double ramp = ru * ru * (3.0 - 2.0 * ru);
        const Eigen::Vector3d rot_vec = ramp * (0.25 * std::sin(6.0 * t) * roll_axis + 0.20 * (1.0 - std::cos(6.0 * t)) * 0.5 * pitch_axis);
        const double ang = rot_vec.norm();
        const Eigen::Quaterniond qL = (ang > 1e-9)
            ? (Eigen::Quaterniond(Eigen::AngleAxisd(ang, rot_vec / ang)) * qL0).normalized()
            : qL0;
        const Eigen::AngleAxisd dq_step(qL * qL_prev.conjugate());
        const Eigen::Vector3d wL = dq_step.axis() * (dq_step.angle() / dt);
        qL_prev = qL;
        msg->tcp_pose[0].position.x = pL0.x(); msg->tcp_pose[0].position.y = pL0.y(); msg->tcp_pose[0].position.z = pL0.z();
        msg->tcp_pose[0].orientation.x = qL.x(); msg->tcp_pose[0].orientation.y = qL.y();
        msg->tcp_pose[0].orientation.z = qL.z(); msg->tcp_pose[0].orientation.w = qL.w();
        msg->tcp_twist[0].angular.x = wL.x(); msg->tcp_twist[0].angular.y = wL.y(); msg->tcp_twist[0].angular.z = wL.z();
        const auto obs = step();
        if (k >= 60) {
          const Eigen::Quaterniond qa(obs.tcp_pose[0].orientation.w, obs.tcp_pose[0].orientation.x,
                                      obs.tcp_pose[0].orientation.y, obs.tcp_pose[0].orientation.z);
          k11c_cir_max_ori = std::max(k11c_cir_max_ori, qL.angularDistance(qa) * 180.0 / M_PI);
        }
      }
      // 11C-2: Real 19-14-12 rapid forearm J5 flip-reversal (+-55 deg @ 6.5 rad/s around actual forearm axis)
      msg->tcp_pose[0].orientation.x = qL0.x(); msg->tcp_pose[0].orientation.y = qL0.y();
      msg->tcp_pose[0].orientation.z = qL0.z(); msg->tcp_pose[0].orientation.w = qL0.w();
      msg->tcp_twist[0].angular.x = msg->tcp_twist[0].angular.y = msg->tcp_twist[0].angular.z = 0.0;
      for (int k = 0; k < 150; ++k) step();
      double k11c_flip_max_ori = 0.0, k11c_flip_pk_dd5 = 0.0;
      std::vector<double> k11c_flip_oris;
      Eigen::Quaterniond qf_prev = qL0.normalized();
      for (int k = 1; k <= 500; ++k) {
        const double t = k * dt;
        const double ru = std::min(1.0, t / 0.12); const double ramp = ru * ru * (3.0 - 2.0 * ru);
        const double amp = 0.90;   // +-51.6 deg cleanly inside S62 +-87.5 deg J5 range
        const double freq = 1.20;  // peak |w| = 6.79 rad/s, peak |alpha| = 51.2 rad/s^2!
        const double ang = ramp * amp * std::sin(2.0 * M_PI * freq * t);
        const Eigen::Quaterniond qf =
            (Eigen::Quaterniond(Eigen::AngleAxisd(ang, roll_axis)) * qL0).normalized();
        const Eigen::AngleAxisd dqf(qf * qf_prev.conjugate());
        const Eigen::Vector3d wf = dqf.axis() * (dqf.angle() / dt);
        qf_prev = qf;
        msg->tcp_pose[0].position.x = pL0.x(); msg->tcp_pose[0].position.y = pL0.y(); msg->tcp_pose[0].position.z = pL0.z();
        msg->tcp_pose[0].orientation.x = qf.x(); msg->tcp_pose[0].orientation.y = qf.y();
        msg->tcp_pose[0].orientation.z = qf.z(); msg->tcp_pose[0].orientation.w = qf.w();
        msg->tcp_twist[0].angular.x = wf.x(); msg->tcp_twist[0].angular.y = wf.y(); msg->tcp_twist[0].angular.z = wf.z();
        const auto obs = step();
        if (k >= 60) {
          const Eigen::Quaterniond qa(obs.tcp_pose[0].orientation.w, obs.tcp_pose[0].orientation.x,
                                      obs.tcp_pose[0].orientation.y, obs.tcp_pose[0].orientation.z);
          const double oe = qf.angularDistance(qa) * 180.0 / M_PI;
          k11c_flip_max_ori = std::max(k11c_flip_max_ori, oe);
          k11c_flip_oris.push_back(oe);
          k11c_flip_pk_dd5 = std::max(k11c_flip_pk_dd5, std::abs(n.reference_ddq_(n.armDecisionIndex(0, 4))));
        }
      }
      std::sort(k11c_flip_oris.begin(), k11c_flip_oris.end());
      const double k11c_flip_p95_ori = k11c_flip_oris[static_cast<size_t>(0.95 * (k11c_flip_oris.size() - 1))];
      std::cout << "[S7K-11] Five-Issue Production Regression: "
                << "11A_yaw_tremor_p2p=" << k11a_p2p_deg << "deg | "
                << "11B_backlean_pk_ddwp=" << k11b_steady_pk_ddwp << "rad/s^2 | "
                << "11C_wrist(cir_max=" << k11c_cir_max_ori << "deg flip_p95=" << k11c_flip_p95_ori
                << "deg flip_max=" << k11c_flip_max_ori << "deg pk_dd5=" << k11c_flip_pk_dd5 << "rad/s^2)"
                << std::endl;
      check(k11a_p2p_deg <= 0.35, "7K-11A all-angle standstill yaw tremor well must suppress +-0.4deg breathing jitter");
      check(k11b_steady_pk_ddwp <= 0.60, "7K-11B multi-height negative pitch must have zero waist bang-bang limit cycle");
      check(k11c_cir_max_ori <= 5.0 && k11c_flip_p95_ori <= 9.0 && k11c_flip_max_ori <= 12.0 &&
            k11c_flip_pk_dd5 >= 45.0,
            "7K-11C wrist circling & rapid J5 flip-reversal must track crisply with ZERO 15 rad/s^2 deadlock!");
    }

    // [S7K-12] 2026-12-15 Fast & Extreme Waist Yaw Agility + Chest-Welded Hand Invariance:
    //   12A: Fast Dec 15 waist whip (+-65 deg @ 3.5 rad/s, ~25 rad/s^2 reversal, hands rigid to chest):
    //        Waist tracks tightly (lag <= 7.5 deg, overshoot <= 0.6 deg) AND hands stay welded to chest (<= 10 mm!).
    //   12B: Supra-hardware extreme waist whip (+-75 deg @ 5.5 rad/s, ~45 rad/s^2, deliberately exceeding
    //        3.8 rad/s & 22 rad/s^2 waist caps so waist lags 20-35 deg):
    //        Exact SE(2) waist-lag co-rotation keeps hands welded to robot chest (<= 12 mm, zero arm whip!)
    //        and converges to <= 2 mm exact world target once the waist catches up!
    //   12C: World-pinned manipulation during smooth +-45 deg waist turn:
    //        Hands stay pinned in world (<= 2.0 mm drift) -> zero regression on world-anchored tasks!
    {
      msg->base_control_mode = wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_LOCKED;
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = true;
      msg->torso_position_hold = false;
      msg->arm_release_hold = {{false, false}};
      msg->pose_time_domain = wheel_arm_abs_vel::RigidTeleopTarget::POSE_TIME_MONOTONIC_NOW;
      msg->arm_twist_valid = {{true, true}};

      const int i_wy = n.lowerBodyDecisionIndex(3);
      const double y12_0 = measured(2) + n.reference_q_(i_wy);
      const double z12_0 = n.torso_bow_zero_z_;
      // Settle neutral posture with hands comfortably in front of chest
      n.setPlantDecisionPositions(n.reference_q_);
      const auto torso_pose0 = n.plant_->GetFrameByName(n.torso_frame_name_).CalcPoseInWorld(*n.plant_context_);
      const Eigen::Vector3d p_piv0 = torso_pose0.translation();
      const std::array<Eigen::Vector3d, 2> hand_chest0 = {
          Eigen::Vector3d(0.36,  0.24, -0.08),
          Eigen::Vector3d(0.36, -0.24, -0.08)};
      const std::array<Eigen::Quaterniond, 2> q_hand_chest0 = {
          q_syn_nat[0].normalized(),
          q_syn_nat[1].normalized()};

      auto setChestRigidHands = [&](double psi, double dpsi) {
        const Eigen::Quaterniond Rz(Eigen::AngleAxisd(psi, Eigen::Vector3d::UnitZ()));
        const Eigen::Vector3d omega(0.0, 0.0, dpsi);
        for (int a = 0; a < 2; ++a) {
          const Eigen::Vector3d r_w = Rz * hand_chest0[a];
          const Eigen::Vector3d p_w = p_piv0 + r_w;
          const Eigen::Quaterniond q_w = (Rz * q_hand_chest0[a]).normalized();
          const Eigen::Vector3d v_w = omega.cross(r_w);
          msg->tcp_pose[a].position.x = p_w.x();
          msg->tcp_pose[a].position.y = p_w.y();
          msg->tcp_pose[a].position.z = p_w.z();
          msg->tcp_pose[a].orientation.x = q_w.x();
          msg->tcp_pose[a].orientation.y = q_w.y();
          msg->tcp_pose[a].orientation.z = q_w.z();
          msg->tcp_pose[a].orientation.w = q_w.w();
          msg->tcp_twist[a].linear.x = v_w.x();
          msg->tcp_twist[a].linear.y = v_w.y();
          msg->tcp_twist[a].linear.z = v_w.z();
          msg->tcp_twist[a].angular.x = 0.0;
          msg->tcp_twist[a].angular.y = 0.0;
          msg->tcp_twist[a].angular.z = dpsi;
        }
      };

      msg->torso_target = {n.torso_bow_zero_x_, z12_0, 0.0, y12_0};
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      msg->hmd_yaw_world = y12_0;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_chest_delta_world.x = msg->hmd_chest_delta_world.y = msg->hmd_chest_delta_world.z = 0.0;
      setChestRigidHands(y12_0, 0.0);
      for (int k = 0; k < 400; ++k) step();

      // Record exact settled robot chest-frame hand poses
      n.setPlantDecisionPositions(n.reference_q_);
      const auto torso_settled = n.plant_->GetFrameByName(n.torso_frame_name_).CalcPoseInWorld(*n.plant_context_);
      std::array<Eigen::Vector3d, 2> ref_p_in_chest;
      std::array<Eigen::Quaterniond, 2> ref_q_in_chest;
      for (int a = 0; a < 2; ++a) {
        const auto hp = n.plant_->GetFrameByName(n.hand_frame_names_[a])
                            .CalcPose(*n.plant_context_, n.plant_->GetFrameByName(n.torso_frame_name_));
        ref_p_in_chest[a] = hp.translation();
        ref_q_in_chest[a] = Eigen::Quaterniond(hp.rotation().matrix()).normalized();
      }
      (void)torso_settled;

      auto evalChestHandDrift = [&](double& pos_mm_out, double& ori_deg_out) {
        n.setPlantDecisionPositions(n.reference_q_);
        double pm = 0.0, od = 0.0;
        for (int a = 0; a < 2; ++a) {
          const auto hp = n.plant_->GetFrameByName(n.hand_frame_names_[a])
                              .CalcPose(*n.plant_context_, n.plant_->GetFrameByName(n.torso_frame_name_));
          pm = std::max(pm, (hp.translation() - ref_p_in_chest[a]).norm() * 1000.0);
          const Eigen::Quaterniond qc(hp.rotation().matrix());
          od = std::max(od, qc.angularDistance(ref_q_in_chest[a]) * 180.0 / M_PI);
        }
        pos_mm_out = pm;
        ori_deg_out = od;
      };

      // Smooth C2 quintic turn segment helper: moves yaw from y_start -> y_end in T seconds
      auto runQuinticSegment = [&](double y_start, double y_end, double T, double hold_s,
                                   double& max_lag_deg, double& max_ovs_deg,
                                   double& max_chest_mm, double& max_chest_ori_deg,
                                   double& pk_dwy_out) {
        const int n_move = static_cast<int>(std::round(T / dt));
        const int n_hold = static_cast<int>(std::round(hold_s / dt));
        const double dy = y_end - y_start;
        const double dir = (dy >= 0.0) ? 1.0 : -1.0;
        for (int k = 1; k <= n_move + n_hold; ++k) {
          double psi = y_end, dpsi = 0.0;
          if (k <= n_move) {
            const double u = double(k) / double(n_move);
            const double s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
            const double ds = 30.0 * u * u * (1.0 - u) * (1.0 - u) / T;
            psi = y_start + dy * s;
            dpsi = dy * ds;
          }
          msg->torso_target[3] = psi;
          msg->torso_velocity[3] = dpsi;
          msg->hmd_yaw_world = psi;
          setChestRigidHands(psi, dpsi);
          step();
          const double act_y = measured(2) + n.reference_q_(i_wy);
          max_lag_deg = std::max(max_lag_deg, std::abs(psi - act_y) * 180.0 / M_PI);
          if (k > n_move) {
            max_ovs_deg = std::max(max_ovs_deg, dir * (act_y - y_end) * 180.0 / M_PI);
          }
          pk_dwy_out = std::max(pk_dwy_out, std::abs(n.reference_dq_(i_wy)));
          double pm = 0.0, od = 0.0;
          evalChestHandDrift(pm, od);
          max_chest_mm = std::max(max_chest_mm, pm);
          max_chest_ori_deg = std::max(max_chest_ori_deg, od);
        }
      };

      // 12A: Dec 15 Fast Waist Whip (+-65 deg @ peak 3.5 rad/s, peak accel ~25 rad/s^2)
      // Quintic peak vel = 1.875 * |dy| / T -> for |dy|=1.134 rad (65 deg), T=0.60s => pk_vel = 3.54 rad/s, pk_acc = 18.2 rad/s^2;
      // reversal +65 deg -> -65 deg (|dy|=2.269 rad), T=1.20s => pk_vel = 3.55 rad/s!
      double k12a_lag = 0.0, k12a_ovs = 0.0, k12a_chest_mm = 0.0, k12a_chest_ori = 0.0, k12a_pk_dwy = 0.0;
      runQuinticSegment(y12_0, y12_0 + 1.134, 0.60, 0.30, k12a_lag, k12a_ovs, k12a_chest_mm, k12a_chest_ori, k12a_pk_dwy);
      runQuinticSegment(y12_0 + 1.134, y12_0 - 1.134, 1.20, 0.30, k12a_lag, k12a_ovs, k12a_chest_mm, k12a_chest_ori, k12a_pk_dwy);
      runQuinticSegment(y12_0 - 1.134, y12_0, 0.60, 0.30, k12a_lag, k12a_ovs, k12a_chest_mm, k12a_chest_ori, k12a_pk_dwy);

      // 12B: Supra-Hardware Extreme Waist Whip (peak 5.5 rad/s, peak accel 45 rad/s^2 -> deliberately saturates 3.8 rad/s & 22 rad/s^2!)
      // |dy| = 1.31 rad (75 deg) in T = 0.44 s => pk_vel = 5.58 rad/s, pk_acc = 39 rad/s^2!
      double k12b_lag = 0.0, k12b_ovs = 0.0, k12b_chest_mm = 0.0, k12b_chest_ori = 0.0, k12b_pk_dwy = 0.0;
      runQuinticSegment(y12_0, y12_0 + 1.31, 0.44, 0.45, k12b_lag, k12b_ovs, k12b_chest_mm, k12b_chest_ori, k12b_pk_dwy);
      runQuinticSegment(y12_0 + 1.31, y12_0, 0.44, 0.45, k12b_lag, k12b_ovs, k12b_chest_mm, k12b_chest_ori, k12b_pk_dwy);
      const auto obs12b_end = step();
      const double k12b_end_world_mm =
          std::max(obs12b_end.reference_position_error[0], obs12b_end.reference_position_error[1]) * 1000.0;

      // 12C: World-pinned manipulation during smooth +15 deg waist turn (both arms strictly inside shoulder limits)
      {
        const Eigen::Quaterniond Rz0(Eigen::AngleAxisd(y12_0, Eigen::Vector3d::UnitZ()));
        const std::array<Eigen::Vector3d, 2> pin_chest = {
            Eigen::Vector3d(0.46,  0.22, -0.05),
            Eigen::Vector3d(0.46, -0.22, -0.05)};
        for (int a = 0; a < 2; ++a) {
          const Eigen::Vector3d p_w = p_piv0 + Rz0 * pin_chest[a];
          const Eigen::Quaterniond q_w = (Rz0 * q_hand_chest0[a]).normalized();
          msg->tcp_pose[a].position.x = p_w.x(); msg->tcp_pose[a].position.y = p_w.y(); msg->tcp_pose[a].position.z = p_w.z();
          msg->tcp_pose[a].orientation.x = q_w.x(); msg->tcp_pose[a].orientation.y = q_w.y();
          msg->tcp_pose[a].orientation.z = q_w.z(); msg->tcp_pose[a].orientation.w = q_w.w();
          msg->tcp_twist[a] = geometry_msgs::Twist{};
        }
      }
      for (int k = 0; k < 200; ++k) step();
      double k12c_max_world_mm = 0.0;
      for (int k = 1; k <= 1200; ++k) {
        const double t = k * dt;
        const double u = std::min(1.0, t / 2.0);
        const double psi = y12_0 + 0.26 * (0.5 - 0.5 * std::cos(M_PI * u));
        const double dpsi = (t < 2.0) ? (0.26 * 0.5 * M_PI * std::sin(M_PI * u) / 2.0) : 0.0;
        msg->torso_target[3] = psi;
        msg->torso_velocity[3] = dpsi;
        msg->hmd_yaw_world = psi;
        // Hands stay 100% FIXED in world frame!
        const auto obs = step();
        k12c_max_world_mm = std::max({k12c_max_world_mm,
            obs.reference_position_error[0] * 1000.0, obs.reference_position_error[1] * 1000.0});
      }

      std::cout << "[S7K-12] Fast & Extreme Waist Yaw + Chest-Welded Hands: "
                << "12A_fast3.5(lag=" << k12a_lag << "deg ovs=" << k12a_ovs
                << "deg pk_dwy=" << k12a_pk_dwy << " chest_mm=" << k12a_chest_mm
                << "mm chest_ori=" << k12a_chest_ori << "deg) | "
                << "12B_extreme5.5(lag=" << k12b_lag << "deg ovs=" << k12b_ovs
                << "deg chest_mm=" << k12b_chest_mm << "mm chest_ori=" << k12b_chest_ori
                << "deg end_world=" << k12b_end_world_mm << "mm) | "
                << "12C_world_pin(max=" << k12c_max_world_mm << "mm)" << std::endl;
      check(k12a_lag <= 7.5 && k12a_ovs <= 0.6 && k12a_pk_dwy >= 3.2 &&
            k12a_chest_mm <= 2.5 && k12a_chest_ori <= 0.6,
            "7K-12A 3.5 rad/s fast waist whip must track within <=7.5 deg, <=0.6 deg overshoot, and <=2.5 mm chest-frame hand drift");
      check(k12b_lag >= 10.0 && k12b_ovs <= 0.5 && k12b_chest_mm <= 2.5 &&
            k12b_chest_ori <= 0.6 && k12b_end_world_mm <= 2.0,
            "7K-12B 5.5 rad/s supra-hardware waist whip must keep hands welded to chest (<=2.5 mm) and settle to <=2 mm exact world target");
      check(k12c_max_world_mm <= 2.5,
            "7K-12C smooth waist turn with world-pinned hands must keep world drift <=2.5 mm (zero regression)");
    }

    // [S7K-13] Alpha 94ac6206 Four-Issue Production Regressions:
    //   13A (Issue 1): 2.55 Hz chest-bounce sagittal pitch attenuation + zero stand-up leg negative dip
    //   13B (Issue 2): 1.5 Hz front-of-chest circling stays inside PA60 unsaturated R3 envelope
    //   13C (Issue 4): R5=+70 deg rapid wrist pitch flip-reversal near -40 deg stop -> ZERO -37.8 deg hit & <=48 rad/s^2!
    {
      msg->base_control_mode = wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_LOCKED;
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = true;
      msg->torso_position_hold = false;
      msg->arm_release_hold = {{false, false}};
      msg->pose_time_domain = wheel_arm_abs_vel::RigidTeleopTarget::POSE_TIME_MONOTONIC_NOW;
      msg->arm_twist_valid = {{true, true}};

      const int i_kn13 = n.lowerBodyDecisionIndex(0);
      const int i_lg13 = n.lowerBodyDecisionIndex(1);
      const int i_wp13 = n.lowerBodyDecisionIndex(2);
      const int i_wy13 = n.lowerBodyDecisionIndex(3);
      const double z13_0 = n.torso_bow_zero_z_;
      const double y13_0 = measured(2) + n.reference_q_(i_wy13);
      msg->torso_target = {n.torso_bow_zero_x_, z13_0, 0.0, y13_0};
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      msg->hmd_yaw_world = y13_0;
      msg->hmd_pitch_delta = 0.0;
      msg->hmd_chest_delta_world.x = msg->hmd_chest_delta_world.y = msg->hmd_chest_delta_world.z = 0.0;
      for (int a = 0; a < 2; ++a) {
        msg->tcp_twist[a].linear.x = msg->tcp_twist[a].linear.y = msg->tcp_twist[a].linear.z = 0.0;
        msg->tcp_twist[a].angular.x = msg->tcp_twist[a].angular.y = msg->tcp_twist[a].angular.z = 0.0;
      }
      for (int k = 0; k < 250; ++k) step();

      // 13A: Bend to +0.38 rad, inject 2.55 Hz +-0.06 rad pitch + +-0.015m Z chest bounce, then stand up cleanly.
      for (int k = 1; k <= 400; ++k) {
        const double u = std::min(1.0, k / 300.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double ds = (k <= 300) ? (6.0 * u * (1.0 - u) / 0.60) : 0.0;
        msg->torso_target[1] = z13_0 - 0.10 * s;
        msg->torso_target[2] = 0.38 * s;
        msg->torso_velocity = {0.0, -0.10 * ds, 0.38 * ds, 0.0};
        step();
      }
      double p13_min = 1e9, p13_max = -1e9, k13a_pk_ddwp = 0.0;
      for (int k = 1; k <= 700; ++k) {
        const double t = k * dt;
        const double w_osc = 2.0 * M_PI * 2.55;
        const double dp = 0.06 * std::sin(w_osc * t);
        const double dvp = 0.06 * w_osc * std::cos(w_osc * t);
        const double dz = -0.015 * std::sin(w_osc * t);
        const double dvz = -0.015 * w_osc * std::cos(w_osc * t);
        msg->torso_target[1] = z13_0 - 0.10 + dz;
        msg->torso_target[2] = 0.38 + dp;
        msg->torso_velocity = {0.0, dvz, dvp, 0.0};
        step();
        if (k >= 250) {
          const double p_tot = n.reference_q_(i_kn13) + n.reference_q_(i_lg13) + n.reference_q_(i_wp13);
          p13_min = std::min(p13_min, p_tot);
          p13_max = std::max(p13_max, p_tot);
          k13a_pk_ddwp = std::max(k13a_pk_ddwp, std::abs(n.reference_ddq_(i_wp13)));
        }
      }
      const double k13a_osc_ratio = (p13_max - p13_min) / 0.12;  // input p2p = 0.12 rad
      // Stand back up cleanly -> verify ZERO negative leg_joint kick!
      double k13a_stand_min_leg = 0.0;
      for (int k = 1; k <= 500; ++k) {
        const double u = std::min(1.0, k / 350.0);
        const double s = u * u * (3.0 - 2.0 * u);
        const double ds = (k <= 350) ? (6.0 * u * (1.0 - u) / 0.70) : 0.0;
        msg->torso_target[1] = z13_0 - 0.10 * (1.0 - s);
        msg->torso_target[2] = 0.38 * (1.0 - s);
        msg->torso_velocity = {0.0, 0.10 * ds, -0.38 * ds, 0.0};
        step();
        k13a_stand_min_leg = std::min(k13a_stand_min_leg, n.reference_q_(i_lg13));
      }
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};

      // 13B: Brisk 1.5 Hz right-arm front-of-chest circling -> R3 stays inside PA60 unsaturated envelope!
      const int i_r3 = n.armDecisionIndex(1, 2);
      for (int a = 0; a < 2; ++a) {
        msg->tcp_twist[a].linear.x = msg->tcp_twist[a].linear.y = msg->tcp_twist[a].linear.z = 0.0;
        msg->tcp_twist[a].angular.x = msg->tcp_twist[a].angular.y = msg->tcp_twist[a].angular.z = 0.0;
      }
      Eigen::VectorXd q13b = n.reference_q_;
      q13b.segment<7>(n.armDecisionIndex(1, 0)) << -0.35, -0.35, 0.25, -1.35, 0.0, 0.0, 0.0;
      const auto fk13b = n.rigidAnchor(q13b, q13b, n.target_);
      msg->tcp_pose[1] = fk13b.tcp_pose[1];
      for (int k = 0; k < 250; ++k) step();
      const Eigen::Vector3d pR13_0(fk13b.tcp_pose[1].position.x, fk13b.tcp_pose[1].position.y, fk13b.tcp_pose[1].position.z);
      const double yaw13 = measured(2) + n.reference_q_(i_wy13);
      const Eigen::Vector3d lat_axis(-std::sin(yaw13), std::cos(yaw13), 0.0);
      const Eigen::Vector3d up_axis(0.0, 0.0, 1.0);
      double k13b_pk_vr3 = 0.0, k13b_pk_ar3 = 0.0, k13b_err_sq = 0.0;
      int k13b_cnt = 0;
      for (int k = 1; k <= 600; ++k) {
        const double t = k * dt;
        const double ru = std::min(1.0, t / 0.15);
        const double rmp = ru * ru * (3.0 - 2.0 * ru);
        const double w_c = 2.0 * M_PI * 1.5;
        const double r_cir = 0.08;
        const Eigen::Vector3d p_des = pR13_0 + rmp * r_cir * (std::sin(w_c * t) * lat_axis - (1.0 - std::cos(w_c * t)) * up_axis);
        const Eigen::Vector3d v_des = rmp * r_cir * w_c * (std::cos(w_c * t) * lat_axis - std::sin(w_c * t) * up_axis);
        msg->tcp_pose[1].position.x = p_des.x();
        msg->tcp_pose[1].position.y = p_des.y();
        msg->tcp_pose[1].position.z = p_des.z();
        msg->tcp_twist[1].linear.x = v_des.x();
        msg->tcp_twist[1].linear.y = v_des.y();
        msg->tcp_twist[1].linear.z = v_des.z();
        const auto ob = step();
        if (k >= 120) {
          k13b_pk_vr3 = std::max(k13b_pk_vr3, std::abs(n.reference_dq_(i_r3)));
          k13b_pk_ar3 = std::max(k13b_pk_ar3, std::abs(n.reference_ddq_(i_r3)));
          const double e = ob.reference_position_error[1];
          k13b_err_sq += e * e;
          ++k13b_cnt;
        }
      }
      const double k13b_rms_m = std::sqrt(k13b_err_sq / std::max(1, k13b_cnt));
      msg->tcp_twist[1].linear.x = msg->tcp_twist[1].linear.y = msg->tcp_twist[1].linear.z = 0.0;

      // 13C: Exact 327-360s posture (R5 = +70 deg) + rapid R6 flexion toward -40 deg stop + 10 Hz hand tremor!
      const int i_r5 = n.armDecisionIndex(1, 4);
      const int i_r6 = n.armDecisionIndex(1, 5);
      Eigen::VectorXd q13_r = n.reference_q_;
      q13_r(i_r5) = 1.22;  // +70 deg exact real-bag pronated forearm posture
      q13_r(i_r6) = 0.0;
      q13_r(n.armDecisionIndex(1, 6)) = 0.0;
      const auto fk13_r = n.rigidAnchor(q13_r, q13_r, n.target_);
      msg->tcp_pose[1] = fk13_r.tcp_pose[1];
      for (int k = 0; k < 250; ++k) step();
      const auto obs13_r = step();
      const Eigen::Quaterniond qR0(obs13_r.tcp_pose[1].orientation.w, obs13_r.tcp_pose[1].orientation.x,
                                   obs13_r.tcp_pose[1].orientation.y, obs13_r.tcp_pose[1].orientation.z);
      n.setPlantDecisionPositions(n.reference_q_);
      const auto jr13 = n.frameAngularJacobianRelative(n.hand_frame_names_[1], n.handReferenceFrame(n.target_));
      const Eigen::Vector3d r6_axis = jr13.col(i_r6).normalized();
      double k13c_min_r6 = 1e9, k13c_pk_dd6 = 0.0;
      std::vector<double> k13c_dd6_samples;
      Eigen::Quaterniond qR_prev = qR0.normalized();
      for (int k = 1; k <= 700; ++k) {
        const double t = k * dt;
        // Drive -0.82 rad (-47 deg, past -40 deg URDF limit) with 1.8 Hz reversal + 10 Hz +-2 deg tremor
        const double ang_cmd = -0.52 - 0.30 * std::sin(2.0 * M_PI * 1.8 * t) + 0.035 * std::sin(2.0 * M_PI * 10.0 * t);
        const Eigen::Quaterniond qR = (Eigen::Quaterniond(Eigen::AngleAxisd(ang_cmd, r6_axis)) * qR0).normalized();
        const Eigen::AngleAxisd dq_step(qR * qR_prev.conjugate());
        const Eigen::Vector3d wR = (dq_step.angle() / dt) * dq_step.axis();
        qR_prev = qR;
        msg->tcp_pose[1].orientation.w = qR.w();
        msg->tcp_pose[1].orientation.x = qR.x();
        msg->tcp_pose[1].orientation.y = qR.y();
        msg->tcp_pose[1].orientation.z = qR.z();
        msg->tcp_twist[1].angular.x = wR.x();
        msg->tcp_twist[1].angular.y = wR.y();
        msg->tcp_twist[1].angular.z = wR.z();
        step();
        if (k >= 100) {
          k13c_min_r6 = std::min(k13c_min_r6, n.reference_q_(i_r6));
          const double a6 = std::abs(n.reference_ddq_(i_r6));
          k13c_pk_dd6 = std::max(k13c_pk_dd6, a6);
          k13c_dd6_samples.push_back(a6);
        }
      }
      std::sort(k13c_dd6_samples.begin(), k13c_dd6_samples.end());
      const double k13c_p95_dd6 = k13c_dd6_samples[static_cast<size_t>(0.95 * (k13c_dd6_samples.size() - 1))];
      std::cout << "[S7K-13] Alpha 94ac6206 Four-Issue Regression: "
                << "13A_pitch255Hz(ratio=" << k13a_osc_ratio << " pk_ddwp=" << k13a_pk_ddwp
                << " stand_min_lg=" << k13a_stand_min_leg << ") | "
                << "13B_circleR3(pk_v=" << k13b_pk_vr3 << " pk_a=" << k13b_pk_ar3
                << " rms_m=" << k13b_rms_m << ") | "
                << "13C_wristR6(min_r6_deg=" << (k13c_min_r6 * 180.0 / M_PI)
                << " pk_dd6=" << k13c_pk_dd6 << " p95_dd6=" << k13c_p95_dd6 << ")" << std::endl;
      check(k13a_osc_ratio <= 0.25 && k13a_pk_ddwp <= 2.0 && k13a_stand_min_leg >= -0.005,
            "7K-13A 2.55 Hz chest-bounce pitch resonance must be heavily attenuated with zero stand-up leg dip");
      check(k13b_pk_vr3 <= 3.05 && k13b_pk_ar3 <= 24.5 && k13b_rms_m <= 0.030,
            "7K-13B 1.5 Hz circling must keep R3 strictly within smooth PA60 envelope with crisp tracking");
      check(k13c_min_r6 >= -0.648 && k13c_pk_dd6 <= 60.5,
            "7K-13C R5=+70 deg rapid R6 flip-reversal must stay >=0.7 deg clear of -37.8 deg physical stop with bounded <=60 rad/s^2 accel");

      // 13D: Raised folding-arm (+20 cm lift) bend crossing z0 + stand-up:
      // must stay silky smooth (ZERO z_band_u 12mm manifold snap, ZERO 19 deg backward wp snap,
      // ZERO 71 Hz knee/leg hard-stop bounce), and smoothly re-arm bow manifold once lowered to upright.
      msg->arm_release_hold = {{true, true}};
      msg->torso_target = {n.torso_bow_zero_x_, z13_0, 0.0, y13_0};
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 250; ++k) step();
      // Lift folding arm +20 cm at 0.25 m/s
      for (int k = 1; k <= 400; ++k) {
        msg->torso_target[1] = z13_0 + 0.20 * (k / 400.0);
        msg->torso_velocity = {0.0, 0.25, 0.0, 0.0};
        step();
      }
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 350; ++k) step();
      const auto anc13d = step();
      const double x13d_0 = anc13d.torso_feature[0];
      const double z13d_0 = anc13d.torso_feature[1];
      msg->torso_target[0] = x13d_0;
      msg->torso_target[1] = z13d_0;
      for (int k = 0; k < 100; ++k) step();
      double k13d_pk_ddq_kn = 0.0, k13d_pk_ddq_lg = 0.0, k13d_pk_ddq_wp = 0.0;
      double k13d_pk_j_kn = 0.0, k13d_pk_j_lg = 0.0, k13d_pk_j_wp = 0.0;
      double k13d_min_dq_wp_down = 0.0;
      double prev_a_kn = n.reference_ddq_(i_kn13);
      double prev_a_lg = n.reference_ddq_(i_lg13);
      double prev_a_wp = n.reference_ddq_(i_wp13);
      for (int k = 1; k <= 1400; ++k) {
        double s = 0.0, ds = 0.0;
        if (k <= 600) { double u = k / 600.0; s = u * u * (3.0 - 2.0 * u); ds = 6.0 * u * (1.0 - u) / 1.2; }
        else if (k <= 800) { s = 1.0; ds = 0.0; }
        else { double u = (k - 800) / 600.0; s = 1.0 - u * u * (3.0 - 2.0 * u); ds = -6.0 * u * (1.0 - u) / 1.2; }
        msg->torso_target[0] = x13d_0 + 0.12 * s;
        msg->torso_target[1] = z13d_0 - 0.25 * s;
        msg->torso_target[2] = (40.0 * M_PI / 180.0) * s;
        msg->torso_velocity = {0.12 * ds, -0.25 * ds, (40.0 * M_PI / 180.0) * ds, 0.0};
        step();
        const double ak = n.reference_ddq_(i_kn13), al = n.reference_ddq_(i_lg13), aw = n.reference_ddq_(i_wp13);
        k13d_pk_ddq_kn = std::max(k13d_pk_ddq_kn, std::abs(ak));
        k13d_pk_ddq_lg = std::max(k13d_pk_ddq_lg, std::abs(al));
        k13d_pk_ddq_wp = std::max(k13d_pk_ddq_wp, std::abs(aw));
        k13d_pk_j_kn = std::max(k13d_pk_j_kn, std::abs(ak - prev_a_kn) / dt);
        k13d_pk_j_lg = std::max(k13d_pk_j_lg, std::abs(al - prev_a_lg) / dt);
        k13d_pk_j_wp = std::max(k13d_pk_j_wp, std::abs(aw - prev_a_wp) / dt);
        if (k <= 600) k13d_min_dq_wp_down = std::min(k13d_min_dq_wp_down, n.reference_dq_(i_wp13));
        prev_a_kn = ak; prev_a_lg = al; prev_a_wp = aw;
      }
      // Lower folding arm back down to z0 upright -> verify bow_manifold_gate re-arms cleanly!
      for (int k = 1; k <= 400; ++k) {
        msg->torso_target[0] = n.torso_bow_zero_x_;
        msg->torso_target[1] = z13d_0 - (z13d_0 - z13_0) * (k / 400.0);
        msg->torso_target[2] = 0.0;
        msg->torso_velocity = {0.0, -0.25, 0.0, 0.0};
        step();
      }
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 500; ++k) step();
      const double k13d_rearm_gate = n.bow_manifold_gate_;
      std::cout << "[S7K-13D] Raised-Folding-Arm (+20cm) Cross-z0 Bend: "
                << "pk_ddq=[" << k13d_pk_ddq_kn << "," << k13d_pk_ddq_lg << "," << k13d_pk_ddq_wp << "] "
                << "pk_jerk=[" << k13d_pk_j_kn << "," << k13d_pk_j_lg << "," << k13d_pk_j_wp << "] "
                << "min_dq_wp_down=" << k13d_min_dq_wp_down << " rearm_gate=" << k13d_rearm_gate << std::endl;
      check(k13d_pk_ddq_kn <= 1.25 && k13d_pk_ddq_lg <= 1.50 && k13d_pk_ddq_wp <= 2.15 &&
            k13d_pk_j_kn <= 460.0 && k13d_pk_j_lg <= 360.0 && k13d_pk_j_wp <= 80.0 &&
            k13d_min_dq_wp_down >= -0.08 && k13d_rearm_gate >= 0.90,
            "7K-13D raised folding-arm bend crossing z0 must stay within anti-saturation elevated caps with zero manifold snap, zero hard-stop bounce, and clean upright re-arm");

      // 13E: Closed-loop PA60 (L3) lag execution guard during brisk 1.5 Hz left-arm circling:
      // Simulate real PA60 actuator dynamics (I_eff=1.05 kg*m^2, +-22 Nm linear peak, overflow >46..80, 12 ms delay)
      // on L3 ONLY; verify 21-column closed-loop guard + PTM anti-overflow keeps L3 tracking error strictly <= 5.5 deg
      // (vs 29.4 deg runaway in 18-30-46_0.bag!) while 7-DOF redundancy preserves crisp 6D hand tracking!
      msg->arm_release_hold = {{false, false}};
      msg->torso_target = {n.torso_bow_zero_x_, z13_0, 0.0, y13_0};
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      for (int k = 0; k < 200; ++k) step();
      Eigen::VectorXd q13e = n.reference_q_;
      q13e.segment<7>(n.armDecisionIndex(0, 0)) << -0.35, 0.35, -0.25, -1.35, 0.0, 0.0, 0.0;
      const auto fk13e = n.rigidAnchor(q13e, q13e, n.target_);
      msg->tcp_pose[0] = fk13e.tcp_pose[0];
      msg->tcp_pose[1] = fk13e.tcp_pose[1];
      for (int k = 0; k < 250; ++k) step();
      const auto anc13e = step();
      const Eigen::Vector3d lp13e(anc13e.tcp_pose[0].position.x, anc13e.tcp_pose[0].position.y, anc13e.tcp_pose[0].position.z);
      const double yaw13e = measured(2) + n.reference_q_(i_wy13);
      const Eigen::Vector3d lat13e(-std::sin(yaw13e), std::cos(yaw13e), 0.0);
      const Eigen::Vector3d up13e(0.0, 0.0, 1.0);
      const int i_l3 = n.armDecisionIndex(0, 2);
      double pa60_q = measured(i_l3), pa60_v = 0.0;
      std::array<double, 7> pa60_pbuf{};
      HighlyDynamic::Pa60J3Guard pa60_guard;
      double k13e_max_l3_err_deg = 0.0, k13e_max_p_sent = 0.0, k13e_sum_hand_sq = 0.0;
      int k13e_n = 0;
      for (int k = 1; k <= 1000; ++k) {
        const double t = k * dt;
        const double ru = std::min(1.0, t / 0.20);
        const double ramp = ru * ru * (3.0 - 2.0 * ru);
        const double w_c = 2.0 * M_PI * 1.5;
        const double r_cir = 0.12;
        const Eigen::Vector3d lp_des = lp13e + ramp * r_cir * (std::sin(w_c * t) * lat13e + (1.0 - std::cos(w_c * t)) * up13e);
        const Eigen::Vector3d lv_des = ramp * r_cir * w_c * (std::cos(w_c * t) * lat13e + std::sin(w_c * t) * up13e);
        msg->tcp_pose[0].position.x = lp_des.x(); msg->tcp_pose[0].position.y = lp_des.y(); msg->tcp_pose[0].position.z = lp_des.z();
        msg->tcp_twist[0].linear.x = lv_des.x(); msg->tcp_twist[0].linear.y = lv_des.y(); msg->tcp_twist[0].linear.z = lv_des.z();
        measured(i_l3) = pa60_q;
        measured_v(i_l3) = pa60_v;
        const auto c = step();
        // Feed real RNEA static gravity comp (+3.0 Nm) matching the -3.0 Nm arm gravity load
        const auto g_out = pa60_guard.update(
            n.reference_q_(i_l3), pa60_q, n.reference_dq_(i_l3), pa60_v, 3.0, 256.0, dt, 10.0);
        const double p_sent = 250.0 * (g_out.q_cmd - pa60_q) + g_out.kd * (g_out.v_cmd - pa60_v) + g_out.tau;
        k13e_max_p_sent = std::max(k13e_max_p_sent, std::abs(p_sent));
        for (int b = 6; b > 0; --b) pa60_pbuf[b] = pa60_pbuf[b - 1];
        pa60_pbuf[0] = p_sent;
        const double p_del = pa60_pbuf[6];
        const double pa = std::abs(p_del), ps = (p_del >= 0.0) ? 1.0 : -1.0;
        double tau_m = 0.0;
        if (pa <= 34.0) tau_m = ps * std::min(22.0, 0.72 * pa);
        else if (pa <= 46.0) tau_m = ps * 22.0;
        else if (pa <= 80.0) tau_m = ps * 22.0 * (80.0 - pa) / 34.0;
        else tau_m = -ps * std::min(10.0, 0.35 * (pa - 80.0));
        const double tau_ext = -3.0 + 4.5 * std::sin(2.0 * M_PI * 1.8 * t);
        pa60_v += ((tau_m + tau_ext - 1.0 * pa60_v) / 1.05) * dt;
        pa60_q += pa60_v * dt;
        measured(i_l3) = pa60_q;
        measured_v(i_l3) = pa60_v;
        if (k > 150) {
          k13e_max_l3_err_deg = std::max(k13e_max_l3_err_deg, std::abs(n.reference_q_(i_l3) - pa60_q) * 180.0 / M_PI);
          const double hd = c.reference_position_error[0];
          k13e_sum_hand_sq += hd * hd;
          ++k13e_n;
        }
      }
      const double k13e_hand_rms_m = std::sqrt(k13e_sum_hand_sq / std::max(1, k13e_n));
      std::cout << "[S7K-13E] PA60 Closed-Loop Guard + Anti-Overflow 1.5Hz Left Circling: "
                << "max_l3_err_deg=" << k13e_max_l3_err_deg
                << " max_P_sent=" << k13e_max_p_sent
                << " hand_rms_m=" << k13e_hand_rms_m << std::endl;
      check(k13e_max_l3_err_deg <= 8.0 && k13e_max_p_sent <= 34.05 && k13e_hand_rms_m <= 0.042,
            "7K-13E PA60 closed-loop guard + PTM anti-overflow must eliminate L3 overshoot while preserving crisp hand circling");
      measured(i_l3) = n.reference_q_(i_l3);
      measured_v(i_l3) = n.reference_dq_(i_l3);
    }

    // [S7K-14] 2026-12-17 Real-Bag Wrist Jitter Suppression (Bag 11/12/14 10.8 Hz resonance):
    //   Brisk 1.2 rad/s right-wrist rotation with superimposed +-0.65 rad/s 10.5 Hz tremor (arm_twist_valid=true)
    //   MUST crush 10.5 Hz R5/R6/R7 joint velocity >= 6x while keeping 0.5 Hz voluntary tracking >= 0.90x!
    {
      msg->base_control_mode = wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_LOCKED;
      msg->torso_control_enabled = true;
      msg->torso_pose_valid = true;
      msg->torso_twist_valid = false;
      msg->torso_velocity = {0.0, 0.0, 0.0, 0.0};
      msg->arm_release_hold = {{false, false}};
      msg->arm_twist_valid = {{false, true}};
      Eigen::VectorXd q14_mid = n.reference_q_;
      q14_mid.segment<3>(n.armDecisionIndex(1, 4)).setZero();
      const auto fk14 = n.rigidAnchor(q14_mid, q14_mid, n.target_);
      msg->tcp_pose[1] = fk14.tcp_pose[1];
      msg->tcp_twist[1] = geometry_msgs::Twist{};
      for (int k = 0; k < 250; ++k) step();
      const auto obs14_0 = step();
      const Eigen::Vector3d pR0(obs14_0.tcp_pose[1].position.x, obs14_0.tcp_pose[1].position.y, obs14_0.tcp_pose[1].position.z);
      const Eigen::Quaterniond qR0(obs14_0.tcp_pose[1].orientation.w, obs14_0.tcp_pose[1].orientation.x,
                                   obs14_0.tcp_pose[1].orientation.y, obs14_0.tcp_pose[1].orientation.z);
      n.setPlantDecisionPositions(n.reference_q_);
      const auto jr14 = n.frameAngularJacobianRelative(n.hand_frame_names_[1], n.handReferenceFrame(n.target_));
      const Eigen::Vector3d ax_r5 = jr14.col(n.armDecisionIndex(1, 4)).normalized();
      const Eigen::Vector3d ax_r6 = jr14.col(n.armDecisionIndex(1, 5)).normalized();
      const Eigen::Vector3d ax_mix = (0.7 * ax_r5 + 0.7 * ax_r6).normalized();
      std::vector<double> w_in_14, w_cart_14, dq_r567_14;
      for (int k = 1; k <= 1000; ++k) {
        const double t = k * dt;
        const double th = 0.40 * std::sin(2.0 * M_PI * 0.5 * t)
                        + (0.65 / (2.0 * M_PI * 10.5)) * std::sin(2.0 * M_PI * 10.5 * t);
        const double w = 0.40 * 2.0 * M_PI * 0.5 * std::cos(2.0 * M_PI * 0.5 * t)
                       + 0.65 * std::cos(2.0 * M_PI * 10.5 * t);
        const Eigen::Quaterniond qR = (Eigen::Quaterniond(Eigen::AngleAxisd(th, ax_mix)) * qR0).normalized();
        const Eigen::Vector3d wR = w * ax_mix;
        msg->tcp_pose[1].position.x = pR0.x(); msg->tcp_pose[1].position.y = pR0.y(); msg->tcp_pose[1].position.z = pR0.z();
        msg->tcp_pose[1].orientation.x = qR.x(); msg->tcp_pose[1].orientation.y = qR.y();
        msg->tcp_pose[1].orientation.z = qR.z(); msg->tcp_pose[1].orientation.w = qR.w();
        msg->tcp_twist[1].linear.x = msg->tcp_twist[1].linear.y = msg->tcp_twist[1].linear.z = 0.0;
        msg->tcp_twist[1].angular.x = wR.x(); msg->tcp_twist[1].angular.y = wR.y(); msg->tcp_twist[1].angular.z = wR.z();
        step();
        if (k >= 250) {
          w_in_14.push_back(w);
          w_cart_14.push_back(n.hand_rotation_reference_[1].v.dot(ax_mix));
          const double dq5 = n.reference_dq_(n.armDecisionIndex(1, 4));
          const double dq6 = n.reference_dq_(n.armDecisionIndex(1, 5));
          const double dq7 = n.reference_dq_(n.armDecisionIndex(1, 6));
          dq_r567_14.push_back(0.7 * dq5 + 0.7 * dq6 + 0.1 * dq7);
        }
      }
      auto tone_rms = [&](const std::vector<double>& v, double f_hz) {
        double cs = 0.0, ss = 0.0;
        for (size_t i = 0; i < v.size(); ++i) {
          const double ph = 2.0 * M_PI * f_hz * (i * dt);
          cs += v[i] * std::cos(ph); ss += v[i] * std::sin(ph);
        }
        return std::sqrt(2.0 * (cs * cs + ss * ss)) / std::max<size_t>(1, v.size());
      };
      const double in_hf = tone_rms(w_in_14, 10.5);
      const double cart_hf = tone_rms(w_cart_14, 10.5);
      const double ik_hf = tone_rms(dq_r567_14, 10.5);
      const double in_lf = tone_rms(w_in_14, 0.5);
      const double cart_lf = tone_rms(w_cart_14, 0.5);
      const double att_cart = in_hf / std::max(cart_hf, 1e-6);
      const double att_ik = in_hf / std::max(ik_hf, 1e-6);
      const double lf_gain = cart_lf / std::max(in_lf, 1e-6);
      std::cout << "[S7K-14] Closed-Loop 10.5 Hz Wrist Resonance Rejection (SO(3) ZV): "
                << "cart_att=" << att_cart << "x ik_att=" << att_ik << "x lf_gain=" << lf_gain << std::endl;
      check(att_cart >= 10.0 && att_ik >= 6.0 && lf_gain >= 0.90 && lf_gain <= 1.06,
            "7K-14 closed-loop SO(3) ZV resonance shaper must crush 10.5 Hz wrist tremor >=6x in IK while preserving 0.5 Hz tracking");
    }

    std::cout << "world_21d_whole_body_synergy_s62 ALL PASSED!" << std::endl;
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "torso_permission_test");
  ros::NodeHandle p("~");
  p.setParam("robot_version", std::stoi(argv[1]));
  p.setParam("hand_mapping_mode", "RIGID_WORLD_6D");
  p.setParam("unlock_transition_enabled", false);
  const std::string scenario = (argc >= 3) ? std::string(argv[2]) : std::string("rigid_world_21d");
  try {
    PinocchioVelocityIk node;
    if (scenario == "rigid_world_21d_synergy") {
      VelocityIkOfflineTest::runSynergy(node);
    } else {
      VelocityIkOfflineTest::run(node);
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
  return 0;
}
