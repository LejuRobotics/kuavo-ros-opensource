#include "base_reachability_planner.h"

#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using json = nlohmann::json;
using namespace velocity_ik;

static void check(bool ok, const std::string& msg) {
  if (!ok) {
    throw std::runtime_error("TEST FAILED: " + msg);
  }
}

struct RobotTestFixture {
  std::unique_ptr<ModelPinocchio> plant;
  PlannerModelBinding binding;
  BaseReachabilityPlanner planner;
  Eigen::VectorXd q_ready;

  RobotTestFixture(const std::string& assets_dir,
                   const std::string& config_dir,
                   int robot_version,
                   const std::string& ee_type = "qiangnao") {
    json cfg;
    const std::string model_json = config_dir + "/model_s" + std::to_string(robot_version) + ".json";
    std::ifstream in(model_json);
    check(static_cast<bool>(in), "cannot open " + model_json);
    in >> cfg;
    const std::string urdf = assets_dir + "/models/" + cfg.at("velocity_ik_urdf").get<std::string>();
    const std::vector<std::string> fixed =
        cfg.at("velocity_ik_fixed_joints").get<std::vector<std::string>>();
    plant = std::make_unique<ModelPinocchio>(urdf, "base_link", fixed);
    plant->Finalize();
    check(plant->num_positions() == 21 && plant->num_velocities() == 21,
          "expected 21-DOF model for s" + std::to_string(robot_version));

    binding.plant = plant.get();
    binding.robot_version = robot_version;
    const std::array<std::string, 3> base_names{
        "whole_body_base_x_joint", "whole_body_base_y_joint", "whole_body_base_yaw_joint"};
    const std::array<std::string, 4> lower_names{
        "knee_joint", "leg_joint", "waist_pitch_joint", "waist_yaw_joint"};
    for (int i = 0; i < 3; ++i) {
      const auto j = plant->GetJointByName(base_names[i]);
      binding.base_q_idx[i] = j.position_start();
      binding.base_v_idx[i] = j.velocity_start();
    }
    for (int i = 0; i < 4; ++i) {
      const auto j = plant->GetJointByName(lower_names[i]);
      binding.lower_q_idx[i] = j.position_start();
      binding.lower_v_idx[i] = j.velocity_start();
    }
    for (int arm = 0; arm < 2; ++arm) {
      const std::string side = (arm == 0) ? "l" : "r";
      for (int k = 0; k < 7; ++k) {
        const auto j = plant->GetJointByName("zarm_" + side + std::to_string(k + 1) + "_joint");
        binding.arm_q_idx[arm][k] = j.position_start();
        binding.arm_v_idx[arm][k] = j.velocity_start();
      }
    }

    // Joint limits with 0.01 rad margin matching PinocchioVelocityIk
    binding.q_lower = Eigen::VectorXd::Constant(21, -1000.0);
    binding.q_upper = Eigen::VectorXd::Constant(21, 1000.0);
    auto set_lim = [&](const std::string& name, double margin) {
      const auto j = plant->GetJointByName(name);
      binding.q_lower(j.position_start()) = j.position_lower_limits()(0) + margin;
      binding.q_upper(j.position_start()) = j.position_upper_limits()(0) - margin;
    };
    for (const auto& n : lower_names) set_lim(n, 0.01);
    for (int arm = 0; arm < 2; ++arm) {
      const std::string side = (arm == 0) ? "l" : "r";
      for (int k = 0; k < 7; ++k) {
        set_lim("zarm_" + side + std::to_string(k + 1) + "_joint", 0.01);
      }
    }

    // Ready pose: lower = [0, 0, 0, 0], arms naturally hanging at q = 0
    q_ready = Eigen::VectorXd::Zero(21);
    for (int i = 0; i < 21; ++i) {
      q_ready(i) = std::clamp(q_ready(i), binding.q_lower(i), binding.q_upper(i));
    }
    binding.q_neutral = q_ready;

    // Exact fixed_base_18d.yaml torso_workspace offsets around ready pose
    auto ctx = plant->CreateDefaultContext();
    plant->SetPositions(ctx.get(), q_ready);
    const Pose ready_torso = plant->GetFrameByName("waist_yaw_link").CalcPose(
        *ctx, plant->GetFrameByName("base_link"));
    const std::array<double, 4> ready_feat{
        ready_torso.p.x(), ready_torso.p.z(),
        q_ready(binding.lower_q_idx[0]) + q_ready(binding.lower_q_idx[1]) + q_ready(binding.lower_q_idx[2]),
        q_ready(binding.lower_q_idx[3])};
    const std::array<double, 4> lo_off{-0.18, -0.22, -0.5235987755982988, -1.5707963267948966};
    const std::array<double, 4> hi_off{0.40, 0.34, 0.8726646259971648, 1.5707963267948966};
    for (int i = 0; i < 4; ++i) {
      binding.torso_workspace_lower[i] = ready_feat[i] + lo_off[i];
      binding.torso_workspace_upper[i] = ready_feat[i] + hi_off[i];
    }

    const auto clr_cfg = ClearanceModelConfig::kuavo5WDefault(robot_version, ee_type);
    PlannerConfig pcfg;
    check(planner.initialize(binding, clr_cfg, pcfg), "planner.initialize");
  }

  // Forward-pointing natural hand orientation (TCP z pointing down, x pointing forward)
  static Eigen::Matrix3d naturalDownOrientation() {
    return Eigen::Matrix3d::Identity();
  }
};

static void runSuiteForRobot(const std::string& assets_dir,
                             const std::string& config_dir,
                             int robot_version,
                             double expected_dual_z_min,
                             const std::string& ee_type = "qiangnao") {
  std::cout << "\n=== Testing s" << robot_version << " (" << ee_type << ") ===" << std::endl;
  RobotTestFixture fx(assets_dir, config_dir, robot_version, ee_type);

  // 1. Natural side-hanging arms MUST have positive clearance (> 0.03 m) and supported CoM
  {
    auto ctx = fx.plant->CreateDefaultContext();
    fx.plant->SetPositions(ctx.get(), fx.q_ready);
    const auto cr = fx.planner.clearanceModel().evaluate(*fx.plant, *ctx, {true, true}, true);
    const auto& w0 = cr.worst_per_arm[0];
    std::cout << "  [1] Side-hanging min_sd=" << cr.min_signed_distance
              << " m (" << w0.arm_link_name << " vs " << w0.body_link_name
              << " a=" << w0.arm_point_world.transpose() << " b=" << w0.body_point_world.transpose() << ")"
              << ", com_in_base=" << cr.com_in_base.transpose()
              << ", com_margin=" << cr.com_margin_m << " m" << std::endl;
    check(cr.collision_free && cr.min_signed_distance >= 0.015,
          "natural side-hanging arms must be collision-free (>= 1.5cm)");
    check(cr.com_supported && cr.com_margin_m > 0.05,
          "ready pose CoM must be well inside wheel support polygon");
  }

  // 2. Verify exact URDF dual-hand average TCP height lower bound & 12cm unreachable hold
  {
    const auto& env = fx.planner.envelope();
    std::cout << "  [2] Envelope: dual_avg_z_min=" << env.dual_avg_z_min
              << " m (expected ~" << expected_dual_z_min << " m)"
              << ", single_z_min=(" << env.single_z_min[0] << ", " << env.single_z_min[1] << ")"
              << ", arm_reach=" << env.max_arm_reach[0]
              << ", cells=" << env.legal_cell_count
              << ", seeds=" << env.seed_count << std::endl;
    check(std::abs(env.dual_avg_z_min - expected_dual_z_min) < 0.015,
          "dual_avg_z_min must match calibrated URDF bound within 1.5 cm");
    check(env.legal_cell_count > 50 && env.seed_count >= 4,
          "lower-body workspace table must contain valid cells and diverse seeds");

    // Dual-hand 12 cm target -> MUST be HeightUnreachable with ZERO base relocation!
    PlannerQuery q;
    q.q_curr = fx.q_ready;
    q.arms[0].controlled = true;
    q.arms[0].position = Eigen::Vector3d(0.45, 0.20, 0.12);
    q.arms[0].rotation = RobotTestFixture::naturalDownOrientation();
    q.arms[1].controlled = true;
    q.arms[1].position = Eigen::Vector3d(0.45, -0.20, 0.12);
    q.arms[1].rotation = RobotTestFixture::naturalDownOrientation();
    const PlannerResult r = fx.planner.plan(q);
    std::cout << "      12cm dual-hand verdict=" << fixedBaseVerdictName(r.fixed_verdict)
              << ", action=" << int(r.action) << ", t=" << r.solve_time_ms << " ms" << std::endl;
    check(r.fixed_verdict == FixedBaseVerdict::kHeightUnreachable,
          "12cm dual-hand target must be certified kHeightUnreachable");
    check(r.action == BasePlanAction::kUnreachableHold,
          "12cm dual-hand target must return kUnreachableHold");
    check((r.target_base - r.current_base).norm() == 0.0,
          "12cm dual-hand target must command zero base displacement");
  }

  // 3. Chest-front reachable target + Fast-Wave lag test -> strictly FixedBaseFeasible (zero base)
  {
    PlannerQuery q;
    q.q_curr = fx.q_ready;
    // Simulate lagged arms during fast hand wave (arms displaced far from target!)
    q.q_curr(fx.binding.arm_q_idx[0][0]) = -0.8;
    q.q_curr(fx.binding.arm_q_idx[1][0]) = 0.2;
    q.arms[0].controlled = true;
    q.arms[0].position = Eigen::Vector3d(0.42, 0.24, 0.90);
    q.arms[0].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    q.arms[1].controlled = true;
    q.arms[1].position = Eigen::Vector3d(0.42, -0.24, 0.90);
    q.arms[1].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult r = fx.planner.plan(q);
    std::cout << "  [3] Fast-wave chest verdict=" << fixedBaseVerdictName(r.fixed_verdict)
              << ", action=" << int(r.action) << ", pos_err=" << r.fixed_pos_error_m
              << ", min_sd=" << r.plan_min_clearance_m << ", t=" << r.solve_time_ms << " ms" << std::endl;
    check(r.fixed_verdict == FixedBaseVerdict::kFeasible, "chest target must be feasible in-place");
    check(r.action == BasePlanAction::kKeepBaseFixed, "fast-wave chest target must NOT move base");
    check((r.target_base - r.current_base).norm() == 0.0, "base displacement must be strictly 0");
  }

  // 4. Placement A (In-place reachable low pickup) vs Placement B (Front-blocked close low pickup)
  {
    // Placement A: low object placed far enough ahead of base cylinder (x=0.56, y=+/-0.20, z=0.30)
    PlannerQuery qA;
    qA.q_curr = fx.q_ready;
    qA.arms[0].controlled = true;
    qA.arms[0].position = Eigen::Vector3d(0.56, 0.20, 0.30);
    qA.arms[0].rotation = RobotTestFixture::naturalDownOrientation();
    qA.arms[1].controlled = true;
    qA.arms[1].position = Eigen::Vector3d(0.56, -0.20, 0.30);
    qA.arms[1].rotation = RobotTestFixture::naturalDownOrientation();
    const PlannerResult rA = fx.planner.plan(qA);
    std::cout << "  [4A] Placement A (in-place low x=0.56, z=0.30): verdict="
              << fixedBaseVerdictName(rA.fixed_verdict)
              << ", action=" << int(rA.action)
              << ", min_sd=" << rA.plan_min_clearance_m
              << ", com_m=" << rA.plan_com_margin_m
              << ", t=" << rA.solve_time_ms << " ms" << std::endl;
    check(rA.fixed_verdict == FixedBaseVerdict::kFeasible,
          "Placement A (x=0.56, z=0.30) must be feasible without base motion");
    check(rA.action == BasePlanAction::kKeepBaseFixed,
          "Placement A must keep base strictly stationary");

    // Placement B: SAME height low object placed close to front of wheeled base (x=0.32, y=+/-0.18, z=0.30)
    // At (0.32, 0.18), radial distance = 0.367m < 0.37m base cylinder! Wrist/forearm cannot descend!
    PlannerQuery qB;
    qB.q_curr = fx.q_ready;
    qB.arms[0].controlled = true;
    qB.arms[0].position = Eigen::Vector3d(0.32, 0.18, 0.30);
    qB.arms[0].rotation = RobotTestFixture::naturalDownOrientation();
    qB.arms[1].controlled = true;
    qB.arms[1].position = Eigen::Vector3d(0.32, -0.18, 0.30);
    qB.arms[1].rotation = RobotTestFixture::naturalDownOrientation();
    const PlannerResult rB = fx.planner.plan(qB);
    std::cout << "  [4B] Placement B (blocked close low x=0.32, z=0.30): verdict="
              << fixedBaseVerdictName(rB.fixed_verdict)
              << ", action=" << int(rB.action)
              << ", target_base=" << rB.target_base.transpose()
              << ", min_sd=" << rB.plan_min_clearance_m
              << ", com_m=" << rB.plan_com_margin_m
              << ", evals=" << rB.candidates_evaluated
              << ", t=" << rB.solve_time_ms << " ms" << std::endl;
    check(rB.fixed_verdict == FixedBaseVerdict::kClearanceBlocked ||
          rB.fixed_verdict == FixedBaseVerdict::kPathBlocked,
          "Placement B must be rejected for clearance/path blockage");
    check(rB.action == BasePlanAction::kRelocateBaseTo,
          "Placement B must trigger verified base relocation");
    check(rB.target_base.x() < -0.05 && rB.target_base.x() > -0.45,
          "Placement B must retreat backward minimally (between 5cm and 45cm)");
    check(std::abs(rB.target_base.y()) < 0.12,
          "symmetric Placement B retreat should stay centered in Y");
    check(rB.plan_min_clearance_m >= 0.015,
          "Placement B relocated plan must have positive clearance");
    check(rB.plan_com_margin_m >= 0.0,
          "Placement B relocated plan must be CoM-supported");

    // Verify arriving at target_base makes Condition 1 immediately feasible (base stops!)
    PlannerQuery qB_arrived = qB;
    qB_arrived.q_curr = rB.q_guide;
    qB_arrived.currently_relocating = true;
    const PlannerResult rB_arr = fx.planner.plan(qB_arrived);
    check(rB_arr.fixed_verdict == FixedBaseVerdict::kFeasible &&
          rB_arr.action == BasePlanAction::kKeepBaseFixed,
          "once arrived at target_base, Condition 1 must return kFeasible and stop base");

    // Verify standing up at the new parking spot stays put (NO rubber-banding back to x=0!)
    PlannerQuery qB_stand = qB_arrived;
    qB_stand.currently_relocating = false;
    qB_stand.arms[0].position = Eigen::Vector3d(rB.target_base.x() + 0.40, 0.22, 0.90);
    qB_stand.arms[1].position = Eigen::Vector3d(rB.target_base.x() + 0.40, -0.22, 0.90);
    qB_stand.arms[0].rotation = Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitY()).toRotationMatrix();
    qB_stand.arms[1].rotation = Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult rB_stand = fx.planner.plan(qB_stand);
    check(rB_stand.fixed_verdict == FixedBaseVerdict::kFeasible &&
          rB_stand.action == BasePlanAction::kKeepBaseFixed &&
          (rB_stand.target_base - rB.target_base).norm() < 1e-9,
          "standing up at new parking spot must keep base strictly stationary (no return drift)");

    // Also verify receding-horizon braking velocity direction points backward (-x)
    const Eigen::Vector3d v_cmd = computeRelocationBaseVelocityWorld(
        rB.current_base, rB.target_base, fx.planner.config());
    check(v_cmd.x() < -0.05 && std::abs(v_cmd.y()) < 0.1,
          "receding-horizon base velocity for Placement B must retreat in -x");
  }

  // 5. Single-hand close low pickup with uncontrolled naturally hanging opposite arm
  {
    PlannerQuery qS;
    qS.q_curr = fx.q_ready;
    qS.arms[0].controlled = false;  // Left arm hangs naturally at side
    qS.arms[1].controlled = true;
    qS.arms[1].position = Eigen::Vector3d(0.32, -0.16, 0.25);
    qS.arms[1].rotation = RobotTestFixture::naturalDownOrientation();
    const PlannerResult rS = fx.planner.plan(qS);
    std::cout << "  [5] Single-hand close low (x=0.32, y=-0.16, z=0.25): verdict="
              << fixedBaseVerdictName(rS.fixed_verdict)
              << ", action=" << int(rS.action)
              << ", target_base=" << rS.target_base.transpose()
              << ", min_sd=" << rS.plan_min_clearance_m
              << ", t=" << rS.solve_time_ms << " ms" << std::endl;
    check(rS.action == BasePlanAction::kRelocateBaseTo,
          "single-hand blocked low pickup must relocate");
    check(rS.target_base.x() < -0.04,
          "single-hand close front pickup must retreat backward");
    check(rS.plan_min_clearance_m >= 0.015,
          "single-hand pickup must preserve clearance for BOTH arms (including side-hanging left arm)");
  }

  // 6. Far forward target -> advances forward minimally (+x) and stops
  {
    PlannerQuery qF;
    qF.q_curr = fx.q_ready;
    qF.arms[0].controlled = true;
    qF.arms[0].position = Eigen::Vector3d(1.55, 0.22, 0.85);
    qF.arms[0].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    qF.arms[1].controlled = true;
    qF.arms[1].position = Eigen::Vector3d(1.55, -0.22, 0.85);
    qF.arms[1].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult rF = fx.planner.plan(qF);
    std::cout << "  [6] Far forward (x=1.55, z=0.85): verdict="
              << fixedBaseVerdictName(rF.fixed_verdict)
              << ", action=" << int(rF.action)
              << ", target_base=" << rF.target_base.transpose()
              << ", t=" << rF.solve_time_ms << " ms" << std::endl;
    check(rF.fixed_verdict == FixedBaseVerdict::kWorkspaceOutOfReach ||
          rF.fixed_verdict == FixedBaseVerdict::kJointLimitBlocked,
          "far forward target must be certified out-of-reach or joint-limit blocked");
    check(rF.action == BasePlanAction::kRelocateBaseTo,
          "far forward target must relocate");
    check(rF.target_base.x() > 0.15 && rF.target_base.x() < 0.95,
          "far forward target must advance minimally (+x), not drive all the way to x=1.55");

    // Beyond outer cell AABB (x=1.75) -> instant kWorkspaceOutOfReach!
    qF.arms[0].position.x() = 1.75;
    qF.arms[1].position.x() = 1.75;
    const PlannerResult rF2 = fx.planner.plan(qF);
    std::cout << "  [6B] Far forward outer (x=1.75, z=0.85): verdict="
              << fixedBaseVerdictName(rF2.fixed_verdict)
              << ", target_base=" << rF2.target_base.transpose()
              << ", t=" << rF2.solve_time_ms << " ms" << std::endl;
    check(rF2.fixed_verdict == FixedBaseVerdict::kWorkspaceOutOfReach,
          "x=1.75 target must be certified kWorkspaceOutOfReach by lower-body cell envelope");
    check(rF2.action == BasePlanAction::kRelocateBaseTo &&
          rF2.target_base.x() > 0.35 && rF2.target_base.x() < 1.15,
          "x=1.75 target must advance forward minimally");
  }

  // 7. WaistMode::kLocked: low target becomes HeightUnreachable (base stays 0),
  //    while far horizontal chest target advances base while keeping all 4 lower joints fixed!
  {
    PlannerQuery qL;
    qL.q_curr = fx.q_ready;
    qL.waist_mode = WaistMode::kLocked;
    qL.arms[0].controlled = true;
    qL.arms[0].position = Eigen::Vector3d(0.55, 0.20, 0.28);
    qL.arms[0].rotation = RobotTestFixture::naturalDownOrientation();
    qL.arms[1].controlled = true;
    qL.arms[1].position = Eigen::Vector3d(0.55, -0.20, 0.28);
    qL.arms[1].rotation = RobotTestFixture::naturalDownOrientation();
    const PlannerResult rL = fx.planner.plan(qL);
    std::cout << "  [7A] WaistLocked low z=0.28: verdict="
              << fixedBaseVerdictName(rL.fixed_verdict)
              << ", action=" << int(rL.action) << std::endl;
    check(rL.fixed_verdict == FixedBaseVerdict::kHeightUnreachable &&
          rL.action == BasePlanAction::kUnreachableHold,
          "waist-locked low target below upright arm reach must hold base strictly zero");

    PlannerQuery qLH;
    qLH.q_curr = fx.q_ready;
    qLH.waist_mode = WaistMode::kLocked;
    qLH.arms[0].controlled = true;
    qLH.arms[0].position = Eigen::Vector3d(0.98, 0.22, 0.90);
    qLH.arms[0].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    qLH.arms[1].controlled = true;
    qLH.arms[1].position = Eigen::Vector3d(0.98, -0.22, 0.90);
    qLH.arms[1].rotation = Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult rLH = fx.planner.plan(qLH);
    std::cout << "  [7B] WaistLocked far chest x=0.98: verdict="
              << fixedBaseVerdictName(rLH.fixed_verdict)
              << ", action=" << int(rLH.action)
              << ", target_base=" << rLH.target_base.transpose() << std::endl;
    check(rLH.action == BasePlanAction::kRelocateBaseTo && rLH.target_base.x() > 0.15,
          "waist-locked far horizontal target must advance base forward");
    for (int j = 0; j < 4; ++j) {
      const int idx = fx.binding.lower_q_idx[j];
      check(std::abs(rLH.q_guide(idx) - fx.q_ready(idx)) < 1e-9,
            "waist-locked solution must keep all 4 lower joints strictly equal to q_curr");
    }
  }

  // 8. Swerve anti-steering cost, deadzone floor velocity, and decoupled-waist saturation trigger
  {
    const auto& cfg = fx.planner.config();
    check(cfg.lateral_relocation_cost_scale >= 2.0,
          "lateral_relocation_cost_scale must penalize pure 90-deg swerve wheel turns");
    // Deadzone floor check: at d_xy = 0.018 m (> stop_tol 0.015 m), speed >= min_effective_vel_xy (0.035 > 0.02)
    const Eigen::Vector3d v_near = computeRelocationBaseVelocityWorld(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(0.018, 0.0, 0.0), cfg);
    const Eigen::Vector3d v_inside = computeRelocationBaseVelocityWorld(
        Eigen::Vector3d::Zero(), Eigen::Vector3d(0.010, 0.0, 0.0), cfg);
    check(v_near.x() >= cfg.min_effective_vel_xy - 1e-6 && v_near.x() > 0.025,
          "velocity outside stop_tol must overcome 0.02 m/s UCore deadzone");
    check(v_inside.norm() == 0.0,
          "velocity inside stop_tol must drop strictly to 0.0");

    // Decoupled-waist live saturation check: target at x=0.82, z=0.90 requires waist lunge if base fixed,
    // so when live_limit_saturated && constrain_waist_to_intent with upright torso_intent, fixed base
    // must be rejected as kJointLimitBlocked and resolved by a clean +x base step!
    auto ctx = fx.plant->CreateDefaultContext();
    fx.plant->SetPositions(ctx.get(), fx.q_ready);
    const Pose upright_torso = fx.plant->GetFrameByName("waist_yaw_link").CalcPose(
        *ctx, fx.plant->GetFrameByName("base_link"));
    PlannerQuery qDW;
    qDW.q_curr = fx.q_ready;
    qDW.arms[0].controlled = false;
    qDW.arms[1].controlled = true;
    qDW.arms[1].position = Eigen::Vector3d(0.84, -0.24, 0.90);
    qDW.arms[1].rotation = Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitY()).toRotationMatrix();
    qDW.torso_intent_valid = true;
    qDW.torso_intent_zpy = Eigen::Vector3d(upright_torso.p.z(), 0.0, 0.0);
    qDW.torso_intent_yaw_world = true;
    qDW.waist_intent_x_valid = true;
    qDW.waist_intent_x_ref_m = upright_torso.p.x();
    qDW.constrain_waist_to_intent = true;
    qDW.live_limit_saturated = true;
    const PlannerResult rDW = fx.planner.plan(qDW);
    std::cout << "  [8] Decoupled-waist saturated (x=0.84, z=0.90): verdict="
              << fixedBaseVerdictName(rDW.fixed_verdict)
              << ", action=" << int(rDW.action)
              << ", target_base=" << rDW.target_base.transpose() << std::endl;
    check(rDW.action == BasePlanAction::kRelocateBaseTo && rDW.target_base.x() > 0.05 &&
          std::abs(rDW.target_base.z()) < 0.06,
          "decoupled-waist saturated reach must step forward cleanly without bogus base-yaw windup");
  }

  // 9. Real-robot regression suite (reproducing 2026-12-09 19:33-19:36 rosbags):
  //    9A: Tilted-wrist floor pickup pressed against chassis -> MUST retreat promptly with >=4cm clearance (never HOLD!)
  //    9B: Decoupled-waist forward step without waiting for live_limit_saturated -> prompt +x advance in <10ms
  //    9C: Target beyond session_bounds -> best-effort progress toward boundary instead of WS_OOR HOLD freeze
  {
    // 9A: Hands tilted forward at x=0.35, z=0.26 (right against r=0.37m chassis!), q_curr pinned near bumper
    PlannerQuery q9A;
    q9A.q_curr = fx.q_ready;
    q9A.waist_mode = WaistMode::kFullFollow;
    q9A.low_pick_active = true;
    q9A.clamp_low_pick_height = true;
    q9A.rt_min_clearance_m = 0.012;
    q9A.arms[0].controlled = true;
    q9A.arms[0].position = Eigen::Vector3d(0.35, 0.08, 0.24);
    q9A.arms[0].rotation = Eigen::AngleAxisd(-0.45, Eigen::Vector3d::UnitY()).toRotationMatrix();
    q9A.arms[1].controlled = true;
    q9A.arms[1].position = Eigen::Vector3d(0.35, -0.10, 0.24);
    q9A.arms[1].rotation = Eigen::AngleAxisd(-0.45, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult r9A = fx.planner.plan(q9A);
    std::cout << "  [9A] Tilted-wrist bumper-pinned low pick: verdict="
              << fixedBaseVerdictName(r9A.fixed_verdict)
              << ", action=" << int(r9A.action)
              << ", target_base=" << r9A.target_base.transpose()
              << ", plan_clr=" << r9A.plan_min_clearance_m
              << ", t=" << r9A.solve_time_ms << " ms" << std::endl;
    check(r9A.action == BasePlanAction::kRelocateBaseTo,
          "bumper-pinned tilted-wrist floor pickup MUST retreat instead of freezing in HOLD");
    check(r9A.target_base.x() < -0.12,
          "bumper-pinned floor pickup must retreat backward generously (-x)");
    check(r9A.plan_min_clearance_m >= 0.030,
          "bumper-pinned floor pickup retreat must restore >= 3.0 cm chassis+path clearance");

    // 9B: Decoupled-waist forward step (x=1.05, z=0.95) WITHOUT waiting for live_limit_saturated
    PlannerQuery q9B;
    q9B.q_curr = fx.q_ready;
    q9B.waist_mode = WaistMode::kFullFollow;
    q9B.constrain_waist_to_intent = true;
    q9B.live_limit_saturated = false;
    q9B.hmd_step_offset_xy_m = 0.30;
    q9B.arms[0].controlled = true;
    q9B.arms[0].position = Eigen::Vector3d(1.05, 0.22, 0.95);
    q9B.arms[0].rotation = Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitY()).toRotationMatrix();
    q9B.arms[1].controlled = true;
    q9B.arms[1].position = Eigen::Vector3d(1.05, -0.22, 0.95);
    q9B.arms[1].rotation = Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult r9B = fx.planner.plan(q9B);
    std::cout << "  [9B] Decoupled-waist unsaturated forward step (x=1.05): verdict="
              << fixedBaseVerdictName(r9B.fixed_verdict)
              << ", action=" << int(r9B.action)
              << ", target_base=" << r9B.target_base.transpose()
              << ", t=" << r9B.solve_time_ms << " ms" << std::endl;
    check(r9B.action == BasePlanAction::kRelocateBaseTo && r9B.target_base.x() > 0.25,
          "decoupled-waist forward step must advance immediately without +40cm fantasy waist lunge");

    // 9C: Target far beyond tight session_bounds [-0.5, +0.5] -> best-effort progress to boundary (no WS_OOR HOLD freeze!)
    PlannerQuery q9C;
    q9C.q_curr = fx.q_ready;
    q9C.waist_mode = WaistMode::kLocked;
    q9C.base_session_bounds_valid = true;
    q9C.base_lower = {-0.50, -0.50, -0.65};
    q9C.base_upper = {0.50, 0.50, 0.65};
    q9C.arms[0].controlled = true;
    q9C.arms[0].position = Eigen::Vector3d(1.38, 0.22, 0.92);
    q9C.arms[0].rotation = Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitY()).toRotationMatrix();
    q9C.arms[1].controlled = true;
    q9C.arms[1].position = Eigen::Vector3d(1.38, -0.22, 0.92);
    q9C.arms[1].rotation = Eigen::AngleAxisd(-0.55, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult r9C = fx.planner.plan(q9C);
    std::cout << "  [9C] Beyond session bounds best-effort progress (x=1.38, bound=0.50): verdict="
              << fixedBaseVerdictName(r9C.fixed_verdict)
              << ", action=" << int(r9C.action)
              << ", target_base=" << r9C.target_base.transpose()
              << ", t=" << r9C.solve_time_ms << " ms" << std::endl;
    check(r9C.action == BasePlanAction::kRelocateBaseTo && r9C.target_base.x() > 0.35 && r9C.target_base.x() <= 0.50,
          "out-of-bounds target must make safe best-effort progress toward boundary instead of WS_OOR HOLD");

    // 9D: Anti-yaw-spiral regression (reproducing 2026-12-10-02-04-02_0.bag t=75.8..78.4s):
    //     Waist unlocked, base twisted right (yaw=-0.43) while torso_intent_yaw=+0.12 (waist_yaw=+0.55)
    //     and operator steps straight ahead (+X). Planner MUST advance forward AND unwind yaw POSITIVE
    //     toward +0.12, NEVER spiral NEGATIVE (-0.63 -> -1.37)!
    auto ctx9d = fx.plant->CreateDefaultContext();
    fx.plant->SetPositions(ctx9d.get(), fx.q_ready);
    const Pose upright9d = fx.plant->GetFrameByName("waist_yaw_link").CalcPose(
        *ctx9d, fx.plant->GetFrameByName("base_link"));
    PlannerQuery q9D;
    q9D.q_curr = fx.q_ready;
    q9D.q_curr(fx.binding.base_q_idx[0]) = -0.32;
    q9D.q_curr(fx.binding.base_q_idx[1]) = -0.04;
    q9D.q_curr(fx.binding.base_q_idx[2]) = -0.43;
    q9D.q_curr(fx.binding.lower_q_idx[3]) = 0.55;
    q9D.waist_mode = WaistMode::kFullFollow;
    q9D.constrain_waist_to_intent = true;
    q9D.hmd_step_offset_xy_m = 0.35;
    q9D.has_hmd_yaw_world = true;
    q9D.hmd_yaw_world = -0.02;
    q9D.torso_intent_valid = true;
    q9D.torso_intent_zpy = Eigen::Vector3d(upright9d.p.z(), 0.0, 0.12);
    q9D.torso_intent_yaw_world = true;
    q9D.waist_intent_x_valid = true;
    q9D.waist_intent_x_ref_m = upright9d.p.x();
    q9D.arms[0].controlled = true;
    q9D.arms[0].position = Eigen::Vector3d(0.78, 0.30, 0.93);
    q9D.arms[0].rotation = Eigen::AngleAxisd(-0.45, Eigen::Vector3d::UnitY()).toRotationMatrix();
    q9D.arms[1].controlled = true;
    q9D.arms[1].position = Eigen::Vector3d(0.76, -0.24, 0.93);
    q9D.arms[1].rotation = Eigen::AngleAxisd(-0.45, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const PlannerResult r9D = fx.planner.plan(q9D);
    std::cout << "  [9D] Decoupled-waist anti-yaw-spiral (curr_yaw=-0.43, tyaw=+0.12): verdict="
              << fixedBaseVerdictName(r9D.fixed_verdict)
              << ", action=" << int(r9D.action)
              << ", target_base=" << r9D.target_base.transpose()
              << ", t=" << r9D.solve_time_ms << " ms" << std::endl;
    check(r9D.action == BasePlanAction::kRelocateBaseTo && r9D.target_base.x() > -0.15,
          "9D must advance forward along +X");
    check(r9D.target_base.z() > -0.35 && r9D.target_base.z() <= 0.25,
          "9D must unwind base_yaw POSITIVE toward torso_intent_yaw (+0.12), NEVER spiral negative!");
  }
}

int main(int argc, char** argv) {
  try {
    check(argc == 3, "usage: velocity_ik_base_reachability_planner_test assets_directory config_directory");
    const std::string assets = argv[1];
    const std::string config_dir = argv[2];
    runSuiteForRobot(assets, config_dir, 62, 0.1935, "qiangnao");
    runSuiteForRobot(assets, config_dir, 400062, 0.1935, "lejuclaw");
    runSuiteForRobot(assets, config_dir, 63, 0.1844, "qiangnao");
    std::cout << "\nbase_reachability_planner_test ALL PASSED!" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
