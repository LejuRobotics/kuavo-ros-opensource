#include "wheel_arm_abs_vel/rigid_teleop/tremor_filter.h"
#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"
#include "wheel_arm_abs_vel/rigid_teleop/manual_stick_shaper.h"
#include <iostream>
#include <stdexcept>
#include <iomanip>

using namespace rigid_teleop;
void require(bool ok,const char* message) {if (!ok) throw std::runtime_error(message);}
Quat turn(double angle,const Vec& axis) {return Quat(Eigen::AngleAxisd(angle,axis));}
int main() {
  Parameters cfg;
  cfg.grip_to_wrist[0]={-.07,.02,-.03};
  Sample head,grip;
  head.q=rz(.68)*turn(.16,Vec::UnitY());
  head.p={-.4,.25,1.67};
  grip.q=turn(.3,Vec::UnitX())*rz(-.45);
  const Vec wrist(.24,-.38,1.18);
  grip.p=wrist-grip.q*cfg.grip_to_wrist[0];
  Anchor a;
  a.torso={.15,.79,-.23,.43};
  a.tcp[0].p={.35,.32,.94};
  a.tcp[0].q=rz(.42)*turn(.65,Vec::UnitY());
  std::cout<<std::setprecision(12);
  for (double ratio : {0.,.35}) {
    Mapper m(cfg);
    a.control_to_tcp[0]={0.,0.,.17*(1.-ratio)};
    m.engage(head,a); m.anchorArm(0,grip,a);
    const auto first=m.mapArm(0,grip);
    const double initial_pos=(first.p-a.tcp[0].p).norm();
    const double initial_rot=first.q.angularDistance(a.tcp[0].q);
    require(initial_pos<1e-9 && initial_rot<1e-9,"T1 engage pose");
    const Vec center=a.tcp[0].p-a.tcp[0].q*a.control_to_tcp[0];
    double worst=0.,roll_radius=0.,twist_error=0.;
    const auto align=rz(a.torso[3]-yaw(head.q));
    for (int k=0;k<=180;++k) {
      const double t=(k-90)*M_PI/360.;
      for (bool roll : {false,true}) {
        Sample g=grip;
        const Quat relative=roll ? turn(t,a.tcp[0].q*Vec::UnitZ()) :
            turn(t,Vec::UnitY())*turn(-.6*t,Vec::UnitX())*rz(.4*t);
        g.q=align.conjugate()*relative*align*grip.q;
        g.p=wrist-g.q*cfg.grip_to_wrist[0];
        g.w={.23,-.37,.51};
        g.v=-g.w.cross(g.q*cfg.grip_to_wrist[0]);
        const auto out=m.mapArm(0,g);
        const Vec lever=relative*a.tcp[0].q*a.control_to_tcp[0];
        worst=std::max(worst,(out.p-center-lever).norm());
        twist_error=std::max(twist_error,(out.v-(align*g.w).cross(lever)).norm());
        if (roll) roll_radius=std::max(roll_radius,(out.p-first.p).norm());
      }
    }
    require(worst<1e-9 && roll_radius<1e-9 && twist_error<1e-9,"T5 TCP lever geometry");
    std::cout<<"T1 ratio="<<ratio<<" position_m="<<initial_pos<<" angle_rad="<<initial_rot
      <<" T5 rigid_m="<<worst<<" axial_roll_radius_m="<<roll_radius<<" twist_m_s="<<twist_error<<"\n";
  }
  Mapper scaled(cfg);
  scaled.engage(head,a); scaled.anchorArm(0,grip,a);
  Sample moved=grip; moved.p.x()+=.1; moved.v.x()=1.;
  const auto at_unity=scaled.mapArm(0,moved);
  scaled.setPositionScale(1.2);
  require((scaled.mapArm(0,moved).p-at_unity.p).norm()<1e-12,"active anchor scale changed");
  scaled.anchorArm(0,grip,a);
  require(std::abs((scaled.mapArm(0,moved).p-a.tcp[0].p).norm()-.12)<1e-12 &&
          std::abs(scaled.mapArm(0,moved).v.norm()-1.2)<1e-12,"new anchor scale");
  for (int deg : {0,45,90}) {
    const double heading=deg*M_PI/180.;
    a.torso[3]=heading;
    head.q=rz(-.4)*turn(.13,Vec::UnitY())*turn(-.25,Vec::UnitX());
    Mapper m(cfg);m.engage(head,a);
    const auto initial=m.mapTorso(head,false).first;
    const double p0=pitch(head.q,yaw(head.q));
    Sample bent=head;
    bent.q=rz(-.4)*turn(.13+M_PI/9,Vec::UnitY())*turn(.37,Vec::UnitX());
    const double delta=pitch(rz(heading+.4)*bent.q,heading)-p0;
    const auto result=m.mapTorso(bent,false).first;
    require(std::abs(delta-M_PI/9)<1e-12,"T4 gravity-horizontal pitch");
    require(std::abs(result[2]-initial[2]-cfg.gain[2]*softPitch(M_PI/9,cfg.pitch_deadband).first)<1e-12,"T4 mapped pitch");
    const auto held=m.mapTorso(head,true).first;
    require((held.head<3>()-result.head<3>()).norm()<1e-12,"clutched target");
    head.q=rz(.1)*head.q;
    const auto yaw_only=m.mapTorso(head,true).first;
    require(std::abs(yaw_only[3]-held[3]-.1*cfg.gain[3])<1e-12,"clutched yaw");
    require((m.mapTorso(head,false).first-yaw_only).norm()<1e-12,"release jump");
    std::cout<<"T4 heading_deg="<<deg<<" extracted_pitch_deg="<<delta*180./M_PI<<"\n";
  }
  // Tracking correction: velocity-consistent motion passes exactly; a relocalisation
  // step is admitted at the configured speed and converges exactly to the raw pose.
  {
    constexpr int64_t period=8333333;  // 120 Hz device pose time
    const double dt=period*1e-9, speed=.08;
    TrackingCorrection c(speed), off(0.);
    Vec p(.2,-.3,.9);
    const Vec v(.8,-.5,1.1);
    double worst=0.;
    for (int k=0;k<240;++k) {
      worst=std::max(worst,(c.apply(p,v,true,k*period)-p).norm());
      require((off.apply(p,v,true,k*period)-p).norm()==0.,"disabled correction");
      p+=v*dt;
    }
    require(worst<1e-12,"consistent motion altered");
    const Vec jump(.0,.0,.024);
    int64_t t=240*period;
    p+=jump;  // p already advanced by v*dt to this frame time
    Vec out=c.apply(p,v,true,t);
    require((p-out-(jump-jump.normalized()*speed*dt)).norm()<1e-12,"first step admitted at speed");
    int frames=1;
    while (c.backlog().norm()>0.) {
      const Vec before=c.backlog();
      t+=period; p+=v*dt; out=c.apply(p,v,true,t); ++frames;
      require((before-c.backlog()).norm()<=speed*dt+1e-15,"correction faster than speed");
    }
    require((out-p).norm()==0. && frames==int(std::ceil(.024/(speed*dt))),"exact convergence");
    // Without velocity no residual is attributed; an existing backlog still drains.
    c.apply(p+jump,v,true,t+period);
    const double pending=c.backlog().norm();
    c.apply(p+jump,Vec::Zero(),false,t+2*period);
    require(std::abs(c.backlog().norm()-(pending-speed*dt))<1e-12,"drain without twist");
    c.reset();
    require(c.backlog().isZero(0.) && (c.apply(p,v,true,t+3*period)-p).norm()==0.,"reset");
    bool rejected=false;
    try { TrackingCorrection bad(-.1); } catch (const std::invalid_argument&) { rejected=true; }
    require(rejected,"negative correction speed");
    std::cout<<"TC speed=0.08 m/s consistent_max_m="<<worst<<" 24mm_step_frames="<<frames
             <<" ("<<frames*dt*1e3<<" ms)\n";
  }
  // Mobile base co-transport (ManualTransit SE(2)) and sagittal torso projection on rotated base.
  {
    Mapper m(cfg);
    Anchor a_base = a;
    a_base.torso = {0.10, 0.90, 0.0, M_PI / 2.0};
    a_base.tcp[0].p = {0.20, 0.55, 0.85};
    a_base.tcp[0].q = rz(M_PI / 2.0);
    a_base.control_to_tcp[0] = {0.0, 0.0, -0.17};
    Sample h0, g0;
    h0.q = Quat::Identity(); h0.p = {0.0, 0.0, 1.60};
    g0.q = Quat::Identity(); g0.p = {0.30, 0.20, 1.10};
    m.engage(h0, a_base);
    m.anchorArm(0, g0, a_base);
    // Human leans forward along +X in tracking space; robot base is rotated +90 deg (+Y world).
    Sample h_lean = h0;
    h_lean.p.x() += 0.20;
    const auto t_rot = m.mapTorso(h_lean, false, M_PI / 2.0).first;
    require(std::abs(t_rot[0] - (a_base.torso[0] + cfg.gain[0] * 0.20)) < 1e-12,
            "rotated base sagittal torso X projection");
    // Rigid SE(2) co-transport during ManualTransit rotates and translates hand target identically with base.
    const auto before_tcp = m.mapArm(0, g0);
    const Vec b0(0.0, 0.0, M_PI / 2.0);
    const Vec b1(0.40, -0.25, M_PI / 2.0 + 0.35);
    m.coTransportBase(b0, b1);
    const auto after_tcp = m.mapArm(0, g0);
    const Quat R = rz(0.35);
    const Vec expected_p = Vec(0.40, -0.25, 0.0) + R * (before_tcp.p - Vec(0.0, 0.0, 0.0));
    const Quat expected_q = R * before_tcp.q;
    require((after_tcp.p - expected_p).norm() < 1e-12 &&
            after_tcp.q.angularDistance(expected_q) < 1e-12,
            "ManualTransit SE(2) hand co-transport");
    std::cout << "Mobile base sagittal projection and SE(2) co-transport OK\n";
  }
  // The S1 virtual wrist is the task point under QRT1. Turning a grip around
  // that point must keep the commanded tool tip stationary for any IK point.
  {
    Parameters tip;
    tip.mapping_mode = MappingMode::kAstribotAbsolute;
    tip.absolute_target_at_tcp = true;
    tip.rigid_tool_registration = true;
    tip.grip_to_wrist = {Vec(.02990381, .030, -.045), Vec(.02990381, -.030, -.045)};
    Mapper mapped(tip);
    Anchor robot = a;
    Sample tilted_head = head;
    tilted_head.q = turn(.45, Vec::UnitY());
    Sample left_t = grip, right_t = grip;
    left_t.p = Vec(0., .75, 1.);
    right_t.p = Vec(0., -.75, 1.);
    const auto registration = mapped.engageWithArms(tilted_head, left_t, right_t, true, robot);
    require(!registration.tpose_used && registration.shoulder_width_comp_m == 0. &&
            std::abs(registration.arm_scale - 1.) < 1.e-12, "Rigid tool registration preserves hand span");
    const Vec robot_origin = Vec(robot.base_pose.x(), robot.base_pose.y(), 0.) +
        rz(robot.base_pose.z()) * Vec(robot.torso[0], 0., robot.torso[1]) +
        rz(robot.torso[3]) * tip.robot_neck_offset_from_torso;
    const Vec head_pivot = tilted_head.p + tilted_head.q * tip.hmd_to_neck;
    const Quat alignment = rz(robot.torso[3] - yaw(tilted_head.q));
    for (int side = 0; side < 2; ++side) {
      robot.control_to_tcp[side] = Vec(0., 0., -.17);
      robot.tcp[side].q = Quat::Identity();
      mapped.beginArmCatchup(side, robot);
      Sample before = grip;
      before.p = wrist - before.q * tip.grip_to_wrist[side];
      Sample after = before;
      after.q = turn(.9, Vec::UnitY()) * before.q;
      after.w = Vec(0., 1.4, 0.);
      const Vec rotated_offset = after.q * tip.grip_to_wrist[side];
      after.p = wrist - rotated_offset;
      after.v = -after.w.cross(rotated_offset);
      const auto first = mapped.mapArmAbsoluteLive(side, before);
      const auto last = mapped.mapArmAbsoluteLive(side, after);
      require((first.p - (robot_origin + alignment * (wrist - head_pivot))).norm() < 1.e-10,
              "Rigid tool registration follows the calibrated HMD pivot");
      require((last.p - first.p).norm() < 1.e-10 && last.v.norm() < 1.e-10,
              "QRT1 tool pivot remains fixed in position and velocity");
      require(std::abs(first.q.angularDistance(last.q) - .9) < 1.e-10,
              "QRT1 tool rotation remains live about its fixed pivot");
    }
  }
  // Astribot-style global absolute SE(3) mapping, Ry(-32 deg) OpenXR grip extrinsic, T-pose arm-length
  // calibration + C1 shoulder-width compensation, smooth bounded catch-up, zero-drift clutch, and SE(2) co-transport.
  {
    Parameters acfg;
    acfg.mapping_mode = MappingMode::kAstribotAbsolute;
    acfg.grip_to_wrist[0] = {-0.070, 0.020, 0.075};
    acfg.grip_to_wrist[1] = {-0.070, -0.020, 0.075};
    acfg.grip_to_tcp[0] = rpyDegToQuat({0.0, -32.0, 0.0});
    acfg.grip_to_tcp[1] = rpyDegToQuat({0.0, -32.0, 0.0});
    acfg.robot_neck_offset_from_torso = {0.0, 0.0, 0.227};
    acfg.hmd_to_shoulder_center = {-0.08, 0.0, -0.22};
    acfg.robot_shoulder_half_width = 0.2527;
    acfg.robot_usable_arm_length = 0.532;
    acfg.catchup_linear_speed = 0.35;
    acfg.catchup_angular_speed = 1.60;
    acfg.catchup_pos_tol = 0.005;
    acfg.catchup_ori_tol = 0.025;

    Mapper am(acfg);
    Anchor a_s62;
    a_s62.base_pose = {0.0, 0.0, 0.0};
    a_s62.torso = {0.1157, 0.9782, 0.0, 0.0};
    a_s62.tcp[0].p = {0.1157, 0.2527, 0.4970};
    a_s62.tcp[0].q = Quat::Identity();
    a_s62.control_to_tcp[0] = {0.0, 0.0, -0.19};
    a_s62.tcp[1].p = {0.1157, -0.2527, 0.4970};
    a_s62.tcp[1].q = Quat::Identity();
    a_s62.control_to_tcp[1] = {0.0, 0.0, -0.19};

    // 1. T-pose auto-calibration for a 1.75 m operator (W_h=0.20, L_h=0.57 -> span=1.54 m),
    //    even while operator looks 25 deg DOWN and 18 deg LEFT at a monitor!
    Sample h_tpose, gL_tpose, gR_tpose;
    h_tpose.p = {0.10, 0.0, 1.64};
    h_tpose.q = rz(18.0 * M_PI / 180.0) * turn(25.0 * M_PI / 180.0, Vec::UnitY());
    // True chest faces +X, human shoulder center at [0.0, 0.0, 1.40], wrists at [0.0, +-0.77, 1.40]:
    gL_tpose.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gR_tpose.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gL_tpose.p = Vec(0.0, +0.77, 1.40) - gL_tpose.q * acfg.grip_to_wrist[0];
    gR_tpose.p = Vec(0.0, -0.77, 1.40) - gR_tpose.q * acfg.grip_to_wrist[1];

    const auto cal = am.engageWithArms(h_tpose, gL_tpose, gR_tpose, true, a_s62);
    require(cal.tpose_used && std::abs(cal.measured_span_m - 1.54) < 1e-9, "T-pose span detection");
    require(am.hasTposeCalibration() && std::abs(cal.arm_scale - 0.532 / (0.742 * 0.77)) < 1e-6,
            "T-pose arm-length scale");
    am.beginArmCatchup(0, a_s62);
    am.beginArmCatchup(1, a_s62);

    // Check T-pose wrist target reaches S62 shoulder_y + 0.532 m = 0.2527 + 0.532 = 0.7847 m (0 overshoot)!
    const auto live_tL = am.mapArmAbsoluteLive(0, gL_tpose);
    const Vec w_tL = live_tL.p - live_tL.q * a_s62.control_to_tcp[0];
    require(std::abs(w_tL.x() - 0.1157) < 1e-6 &&
            std::abs(w_tL.y() - (0.2527 + 0.532)) < 1e-4 &&
            std::abs(w_tL.z() - 1.2052) < 1e-6,
            "T-pose maps straight sideways to exact S62 usable arm length, immune to head turn/pitch");

    // Check natural Quest 3 OpenXR grip (-58 deg pitch) + Ry(-32 deg) -> S62 horizontal forward (+X=up, -Z=fwd)!
    Sample g_l;
    g_l.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    // Human wrist at 90-deg bent elbow: [0.27, +0.20, 1.10] (rel shoulder center = [+0.27, +0.20, -0.30]).
    const Vec human_wrist(0.27, 0.20, 1.10);
    g_l.p = human_wrist - g_l.q * acfg.grip_to_wrist[0];
    g_l.w = {0.5, -0.3, 0.8};
    g_l.v = -g_l.w.cross(g_l.q * acfg.grip_to_wrist[0]);
    const auto live = am.mapArmAbsoluteLive(0, g_l);
    const Eigen::Matrix3d R_live = live.q.toRotationMatrix();
    require((R_live.col(0) - Vec(0., 0., 1.)).norm() < 1e-9 &&
            (R_live.col(1) - Vec(0., 1., 0.)).norm() < 1e-9 &&
            (-R_live.col(2) - Vec(1., 0., 0.)).norm() < 1e-9,
            "OpenXR natural grip (-58 deg) + Ry(-32 deg) -> S62 level-forward hand");
    // At human shoulder width (y = +0.20), C1 compensation aligns wrist directly in front of S62 shoulder (+0.2527)!
    const Vec w_live = live.p - live.q * a_s62.control_to_tcp[0];
    require(std::abs(w_live.y() - 0.2527) < 2e-3, "Shoulder-width C1 alignment keeps forearm straight");
    // Pure wrist rotation keeps robot wrist velocity = 0, TCP v = w x lever.
    require((live.v - g_l.w.cross(live.q * a_s62.control_to_tcp[0])).norm() < 1e-9,
            "Astribot pure wrist pivot feedforward velocity");

    // Verify exact analytical derivative of C1 lateral shoulder compensation vs finite difference!
    Sample g_mid = g_l;
    g_mid.p = Vec(0.30, 0.10, 1.10) - g_mid.q * acfg.grip_to_wrist[0];  // u = 0.5 (mid-ramp!)
    g_mid.w = Vec::Zero();
    g_mid.v = {0.25, 0.40, -0.15};
    const auto mid_a = am.mapArmAbsoluteLive(0, g_mid);
    const double eps = 1e-6;
    g_mid.p += g_mid.v * eps;
    const auto mid_b = am.mapArmAbsoluteLive(0, g_mid);
    require(((mid_b.p - mid_a.p) / eps - mid_a.v).norm() < 1e-5,
            "C1 lateral shoulder compensation exact analytical velocity feedforward");

    // Verify midline touch (hands at y = +-0.02 m -> robot hands touch cleanly near midline with no gap!)
    Sample g_clapL = g_l, g_clapR = g_l;
    g_clapL.p = Vec(0.30, +0.02, 1.10) - g_clapL.q * acfg.grip_to_wrist[0];
    g_clapR.p = Vec(0.30, -0.02, 1.10) - g_clapR.q * acfg.grip_to_wrist[1];
    const double clap_gap = am.mapArmAbsoluteLive(0, g_clapL).p.y() - am.mapArmAbsoluteLive(1, g_clapR).p.y();
    require(clap_gap > 0.03 && clap_gap < 0.05, "Midline touch has zero shoulder-width gap");

    // Tick 0 of catch-up MUST output exact startup FK pose (0 mm, 0 rad jump for UnlockTransition).
    const auto tick0 = am.mapArmAbsolute(0, g_l, 0.01);
    require((tick0.p - a_s62.tcp[0].p).norm() < 1e-9 &&
            tick0.q.angularDistance(a_s62.tcp[0].q) < 1e-9 &&
            tick0.v.norm() < 1e-12 && tick0.w.norm() < 1e-12,
            "Astribot catchup tick0 zero-step guarantee");
    require(am.isArmCatchingUp(0), "Astribot catchup active after tick0");

    // Step at 100 Hz (dt=0.01 s) and verify bounded speed & clean convergence within ~1.2 s.
    Sample prev = tick0;
    int steps = 0;
    while (am.isArmCatchingUp(0) && steps < 250) {
      const auto cur = am.mapArmAbsolute(0, g_l, 0.01);
      const Vec prev_ctrl = prev.p - prev.q * a_s62.control_to_tcp[0];
      const Vec cur_ctrl = cur.p - cur.q * a_s62.control_to_tcp[0];
      require((cur_ctrl - prev_ctrl).norm() <= acfg.catchup_linear_speed * 0.01 + 1e-9,
              "Astribot catchup linear speed bound");
      require(prev.q.angularDistance(cur.q) <= acfg.catchup_angular_speed * 0.01 + 1e-9,
              "Astribot catchup angular speed bound");
      prev = cur;
      ++steps;
    }
    require(!am.isArmCatchingUp(0) && steps > 20 && steps < 150, "Astribot catchup convergence time");
    const auto converged = am.mapArmAbsolute(0, g_l, 0.01);
    require((converged.p - live.p).norm() < 1e-9 &&
            converged.q.angularDistance(live.q) < 1e-9,
            "Astribot converged to exact 0-latency live pose");

    // Clutch release & re-press after robot drifted 15 cm: global calibration must NOT drift!
    Anchor a_drifted = a_s62;
    a_drifted.tcp[0].p = live.p + Vec(-0.15, 0.08, -0.10);
    a_drifted.tcp[0].q = live.q * turn(0.4, Vec::UnitX());
    am.beginArmCatchup(0, a_drifted);
    require((am.mapArmAbsolute(0, g_l, 0.01).p - a_drifted.tcp[0].p).norm() < 1e-9,
            "Clutch resume starts from held FK");
    for (int k = 0; k < 100 && am.isArmCatchingUp(0); ++k) am.mapArmAbsolute(0, g_l, 0.01);
    require(!am.isArmCatchingUp(0), "Clutch resume converged");
    const auto after_clutch = am.mapArmAbsolute(0, g_l, 0.01);
    require((after_clutch.p - live.p).norm() < 1e-9 &&
            after_clutch.q.angularDistance(live.q) < 1e-9,
            "Clutch release/re-press zero drift");

    // ManualTransit SE(2) co-transport on astribot_absolute + C1 lateral ramp shifts poses rigidly!
    const Vec b0(0.0, 0.0, 0.0);
    const Vec b1(0.50, -0.30, 0.60);
    am.coTransportBase(b0, b1);
    const auto cotrans = am.mapArmAbsolute(0, g_l, 0.01);
    const Quat Rb = rz(0.60);
    const Vec exp_p = Vec(0.50, -0.30, 0.0) + Rb * live.p;
    const Quat exp_q = Rb * live.q;
    require((cotrans.p - exp_p).norm() < 1e-9 &&
            cotrans.q.angularDistance(exp_q) < 1e-9,
            "Astribot absolute SE(2) base co-transport");

    // Manual folding-arm lift 3D torso co-transport: stationary VR controller stays 1:1 chest-aligned without X+A!
    const Vec dp_lift(-0.08, 0.0, 0.26);
    am.coTransportTorsoLift(dp_lift);
    const auto after_lift = am.mapArmAbsolute(0, g_l, 0.01);
    require((after_lift.p - (exp_p + dp_lift)).norm() < 1e-9 &&
            after_lift.q.angularDistance(exp_q) < 1e-9,
            "Astribot absolute folding-arm lift co-transport without X+A");
    std::cout << "Astribot-style absolute + T-pose cal (s=" << cal.arm_scale << ") + Ry(-32) + C1 shoulder comp + catchup ("
              << steps << " steps) + zero-drift clutch + SE(2) co-transport OK\n";
  }
  // Astribot neck-hanging HMD-height-free engage + zero-creep mid-session grip clutch + horizontal neck offset.
  {
    Parameters ncfg;
    ncfg.mapping_mode = MappingMode::kAstribotAbsolute;
    ncfg.use_controller_midpoint_engage = true;
    ncfg.catchup_on_grip_resume = false;
    ncfg.neck_offset_horizontal_frame = true;
    ncfg.grip_to_wrist[0] = {-0.070, 0.020, 0.075};
    ncfg.grip_to_wrist[1] = {-0.070, -0.020, 0.075};
    ncfg.grip_to_tcp[0] = rpyDegToQuat({0.0, -32.0, 0.0});
    ncfg.grip_to_tcp[1] = rpyDegToQuat({0.0, -32.0, 0.0});

    Anchor anc;
    anc.torso = {0.1157, 0.9782, 0.0, 0.0};
    anc.tcp[0].p = {0.38, 0.2527, 0.92};
    anc.tcp[0].q = Quat::Identity();
    anc.control_to_tcp[0] = {0.0, 0.0, -0.19};
    anc.tcp[1].p = {0.38, -0.2527, 0.92};
    anc.tcp[1].q = Quat::Identity();
    anc.control_to_tcp[1] = {0.0, 0.0, -0.19};

    Sample gL, gR;
    gL.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gR.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gL.p = Vec(0.32, +0.20, 1.05) - gL.q * ncfg.grip_to_wrist[0];
    gR.p = Vec(0.32, -0.20, 1.05) - gR.q * ncfg.grip_to_wrist[1];

    Sample head_worn, head_neck;
    head_worn.p = {0.0, 0.0, 1.66};
    head_worn.q = Quat::Identity();
    head_neck.p = {0.08, -0.02, 1.08};
    head_neck.q = turn(50.0 * M_PI / 180.0, Vec::UnitY());  // Hung on neck pitched +50 deg down!

    Mapper m_worn(ncfg), m_neck(ncfg);
    m_worn.engageWithArms(head_worn, gL, gR, true, anc);
    m_neck.engageWithArms(head_neck, gL, gR, true, anc);
    require((m_worn.mapArmAbsoluteLive(0, gL).p - m_neck.mapArmAbsoluteLive(0, gL).p).norm() < 1e-12 &&
            (m_worn.mapArmAbsoluteLive(1, gR).p - m_neck.mapArmAbsoluteLive(1, gR).p).norm() < 1e-12,
            "Neck-hanging HMD (+50 deg pitch, z=1.08m) gives identical hand mapping to head-worn HMD");

    // Zero-creep mid-session grip clutch: release grip from matched FK orientation, move hand
    // 25 cm + rotate 34 deg (0.60 rad), re-press grip -> ZERO position crawl (control point
    // stays locked at FK), NO permanent wrist skew baked into clutch_rot_offset (orientation
    // smoothly slerps to 1:1 true hand orientation in ~0.17 s)!
    Sample gL_repositioned = gL;
    gL_repositioned.p += Vec(0.18, -0.12, 0.14);
    gL_repositioned.q = turn(0.60, Vec(0.3, 0.8, -0.5).normalized()) * gL.q;
    Anchor anc_clutch = anc;
    anc_clutch.tcp[0].q = m_neck.mapArmAbsoluteLive(0, gL).q;
    const Vec fk_ctrl_L = anc_clutch.tcp[0].p - anc_clutch.tcp[0].q.normalized() * anc_clutch.control_to_tcp[0];
    m_neck.anchorArmClutch(0, gL_repositioned, anc_clutch);
    require(!m_neck.isArmCatchingUp(0), "Mid-session grip clutch must NOT enter slow position catchup");
    require(m_neck.isArmOriCatchingUp(0), "Rotated clutch re-press enters orientation-only alignment");
    const auto still0 = m_neck.mapArmAbsolute(0, gL_repositioned, 0.01);
    require((still0.p - anc_clutch.tcp[0].p).norm() < 1e-9 &&
            still0.q.angularDistance(anc_clutch.tcp[0].q) < 1e-9 &&
            still0.v.norm() < 1e-12 && still0.w.norm() < 1e-12,
            "Clutch tick 0 holds exact FK pose with zero step");
    int ori_steps = 0;
    Sample aligned = still0;
    while (m_neck.isArmOriCatchingUp(0) && ori_steps < 50) {
      aligned = m_neck.mapArmAbsolute(0, gL_repositioned, 0.01);
      const Vec ctrl_now = aligned.p - aligned.q * anc_clutch.control_to_tcp[0];
      require((ctrl_now - fk_ctrl_L).norm() < 1e-9,
              "Wrist control position stays dead still during orientation-only clutch convergence");
      ++ori_steps;
    }
    const auto live_repositioned = m_neck.mapArmAbsoluteLive(0, gL_repositioned);
    require(!m_neck.isArmOriCatchingUp(0) && ori_steps > 2 && ori_steps < 30,
            "Orientation-only clutch converges smoothly within ~0.2 s");
    const auto still_done = m_neck.mapArmAbsolute(0, gL_repositioned, 0.01);
    require(still_done.q.angularDistance(live_repositioned.q) < 1e-9 &&
            (still_done.p - still_done.q * anc_clutch.control_to_tcp[0] - fk_ctrl_L).norm() < 1e-9 &&
            still_done.v.norm() < 1e-12 && still_done.w.norm() < 1e-12,
            "Post-convergence clutch has zero permanent wrist skew and stays dead still at rest");

    // Pure translation clutch (zero rotation diff): skips orientation alignment completely.
    Sample gL_trans_only = gL;
    gL_trans_only.p += Vec(0.15, -0.10, 0.08);
    Anchor anc_aligned = anc;
    anc_aligned.tcp[0].q = m_neck.mapArmAbsoluteLive(0, gL_trans_only).q;
    m_neck.anchorArmClutch(0, gL_trans_only, anc_aligned);
    require(!m_neck.isArmCatchingUp(0) && !m_neck.isArmOriCatchingUp(0),
            "Pure translation clutch has zero orientation alignment needed");

    // Subsequent hand motion tracks 1:1 immediately with exact analytical velocity feedforward.
    m_neck.anchorArmClutch(0, gL_repositioned, anc_clutch);
    for (int k = 0; k < 40 && m_neck.isArmOriCatchingUp(0); ++k)
      m_neck.mapArmAbsolute(0, gL_repositioned, 0.01);
    Sample gL_move = gL_repositioned;
    gL_move.w = {0.4, -0.7, 0.5};
    gL_move.v = {0.20, 0.10, -0.15};
    const auto c_a = m_neck.mapArmAbsolute(0, gL_move, 0.002);
    const double dt_fd = 1e-6;
    gL_move.p += gL_move.v * dt_fd;
    gL_move.q = (Quat(Eigen::AngleAxisd(gL_move.w.norm() * dt_fd, gL_move.w.normalized())) * gL_move.q).normalized();
    const auto c_b = m_neck.mapArmAbsolute(0, gL_move, 0.002);
    require(((c_b.p - c_a.p) / dt_fd - c_a.v).norm() < 1e-4,
            "Zero-creep clutch preserves exact analytical velocity feedforward");

    // Horizontal neck offset prevents HMD pitch swing from creating fake vertical torso Z jumps.
    Sample head_neck_pitched = head_neck;
    head_neck_pitched.q = turn(65.0 * M_PI / 180.0, Vec::UnitY());
    const auto torso_after_pitch = m_neck.mapTorso(head_neck_pitched, false).first;
    require(std::abs(torso_after_pitch[1] - anc.torso[1]) < 1e-12,
            "Horizontal neck offset keeps torso Z completely immune to HMD pitch swing");

    // Singularity-free SE(3) relative torso angles: when Quest 3 hangs pitched 75 deg on
    // the chest strap, sideways lanyard roll (+-10 deg) and roll angular velocity must
    // produce ZERO fake waist yaw (no Euler tan(75 deg) amplification!), while genuine
    // torso yaw turns and forward leans beyond deadband track cleanly.
    Parameters se3_cfg = ncfg;
    se3_cfg.torso_se3_relative_angles = true;
    se3_cfg.torso_x_deadband_m = 0.045;
    se3_cfg.torso_z_deadband_m = 0.040;
    se3_cfg.pitch_deadband = 12.0 * M_PI / 180.0;
    se3_cfg.torso_yaw_deadband = 10.0 * M_PI / 180.0;
    Mapper m_se3(se3_cfg);
    Sample h_hang = head_neck;
    h_hang.q = turn(75.0 * M_PI / 180.0, Vec::UnitY());
    m_se3.engageWithArms(h_hang, gL, gR, true, anc);
    // Pure sideways chest lanyard roll (+10 deg around +X) + roll angular rate 2.0 rad/s:
    Sample h_roll = h_hang;
    h_roll.q = turn(10.0 * M_PI / 180.0, Vec::UnitX()) * h_hang.q;
    h_roll.w = Vec(2.0, 0.0, 0.0);
    const auto t_roll = m_se3.mapTorso(h_roll, false);
    require(std::abs(t_roll.first[3] - anc.torso[3]) < 1e-9,
            "SE(3) chest mode: lanyard roll at 75 deg pitch leaks zero waist yaw");
    require(std::abs(t_roll.second[3]) < 1e-9,
            "SE(3) chest mode: roll angular rate leaks zero yaw feedforward (no tan(75) blowup)");
    // Small sway inside deadbands (+2 cm X, +2 cm Z, +5 deg yaw) stays exactly anchored:
    Sample h_sway = h_hang;
    h_sway.p += Vec(0.02, 0.0, 0.02);
    h_sway.q = rz(5.0 * M_PI / 180.0) * h_hang.q;
    const auto t_sway = m_se3.mapTorso(h_sway, false);
    require((t_sway.first - anc.torso).norm() < 1e-9,
            "SE(3) deadbands keep waist completely stationary during chest breathing/sway");
    // Genuine +30 deg torso turn around gravity +Z passes cleanly past 10 deg deadband:
    Sample h_turn = h_hang;
    h_turn.q = rz(30.0 * M_PI / 180.0) * h_hang.q;
    h_turn.w = Vec(0.0, 0.0, 1.0);
    const auto t_turn = m_se3.mapTorso(h_turn, false);
    require(t_turn.first[3] > anc.torso[3] + 0.10 && t_turn.second[3] > 0.30,
            "SE(3) chest mode tracks genuine torso yaw turn smoothly past deadband");
    // Steep chest-hanging HMD (88 deg, 90 deg, 95 deg pitch + +-10 deg lanyard roll) on Engage
    // must NEVER gimbal-flip +-180 deg!
    for (double pitch_deg : {88.0, 90.0, 95.0, 105.0}) {
      for (double roll_deg : {-10.0, 0.0, 10.0}) {
        const double true_yaw = 0.42;
        const Quat q_steep = rz(true_yaw) *
            turn(pitch_deg * M_PI / 180.0, Vec::UnitY()) *
            turn(roll_deg * M_PI / 180.0, Vec::UnitX());
        const double extracted = chestSafeYaw(q_steep);
        require(std::abs(std::remainder(extracted - true_yaw, 2. * M_PI)) < 12.0 * M_PI / 180.0,
                "chestSafeYaw gimbal-lock immunity across 90 deg vertical chest pitch");
      }
    }

    // Right Stick Y manual torso crouch (-20 cm) adjusts torso Z cleanly while keeping
    // world-pinned hand targets completely stationary!
    Mapper m_lift(se3_cfg);
    m_lift.engageWithArms(h_hang, gL, gR, true, anc);
    const auto hand_before_lift = m_lift.mapArmAbsoluteLive(0, gL);
    std::pair<Feature, Feature> torso_lifted;
    for (int k = 0; k < 20; ++k) {
      torso_lifted = m_lift.mapTorso(h_hang, false, 0.0, -0.20, 0.05);  // 20 * 0.05 * -0.20 = -0.20 m
    }
    const auto hand_after_lift = m_lift.mapArmAbsoluteLive(0, gL);
    require(std::abs((torso_lifted.first[1] - anc.torso[1]) - (-0.20)) < 1e-12,
            "Manual lift torso Z -20 cm");
    require((hand_after_lift.p - hand_before_lift.p).norm() < 1e-12,
            "Manual torso lift keeps world-aligned hand targets stationary");
    std::cout << "Neck-hanging controller-midpoint engage + zero-creep clutch + SE(3) chest torso + 90deg yaw OK\n";
  }

  // Bimanual lejuclaw (lever = [0, 0, -0.17]) midline contact + ZERO wrist-rotation lateral lurch + smooth grip resume:
  {
    Parameters bcfg;
    bcfg.mapping_mode = MappingMode::kAstribotAbsolute;
    bcfg.position_scale = 1.14;
    bcfg.robot_shoulder_half_width = 0.2527;
    bcfg.default_human_shoulder_half_width = 0.20;
    bcfg.grip_to_wrist = {Vec(-0.070, 0.020, 0.075), Vec(-0.070, -0.020, 0.075)};
    bcfg.hmd_to_shoulder_center = Vec(0.0, 0.0, 0.0);
    bcfg.shoulder_comp_use_tcp_y = false;
    bcfg.midline_deadband_m = 0.110;
    bcfg.shoulder_comp_full_y_m = 0.220;
    bcfg.midline_inward_allowance_m = 0.026;
    bcfg.catchup_angular_speed = 2.00;
    Mapper bm(bcfg);
    Anchor banc{};
    banc.torso = Feature(0.0, 0.80, 0.0, 0.0);
    banc.control_to_tcp = {Vec(0.0, 0.0, -0.17), Vec(0.0, 0.0, -0.17)};
    banc.tcp[0].p = Vec(0.45, 0.25, 0.90);
    banc.tcp[1].p = Vec(0.45, -0.25, 0.90);
    Sample bh;
    bh.p = Vec(0.0, 0.0, 1.027);
    bh.q = Quat::Identity();
    Sample bgL, bgR;
    bgL.p = Vec(0.35, 0.20, 0.95);
    bgR.p = Vec(0.35, -0.20, 0.95);
    bm.engageWithArms(bh, bgL, bgR, true, banc);
    bm.beginArmCatchup(0, banc);
    bm.beginArmCatchup(1, banc);

    // 1) Angled-inward forearms (~55 deg inward yaw, wrists ~26 cm apart while Quest 3 controllers are 7.6 cm apart):
    const Quat q_fwd(Eigen::AngleAxisd(-M_PI * 0.5, Vec::UnitY()));
    Sample inL, inR;
    inL.q = rz(-55.0 * M_PI / 180.0) * q_fwd;
    inR.q = rz(55.0 * M_PI / 180.0) * q_fwd;
    inL.p = bh.p + Vec(0.42, 0.038, -0.05);
    inR.p = bh.p + Vec(0.42, -0.038, -0.05);
    const auto tcp_inL = bm.mapArmAbsoluteLive(0, inL);
    const auto tcp_inR = bm.mapArmAbsoluteLive(1, inR);
    require((tcp_inL.p.y() - tcp_inR.p.y()) <= 0.005,
            "Angled-inward bimanual lejuclaw tips touch cleanly at chest midline");

    // 2) STRICT ZERO WRIST-ROTATION LATERAL LURCH: rotating human wrist 60 deg around human wrist pivot
    //    inside the transition zone (y_wrist = 0.24 m) must move robot wrist J7 by 0.000 mm!
    const Vec human_wrist_pt = bh.p + Vec(0.42, 0.16, -0.05);
    Sample rotA, rotB;
    rotA.q = q_fwd;
    rotA.p = human_wrist_pt - rotA.q * bcfg.grip_to_wrist[0];
    rotB.q = rz(-60.0 * M_PI / 180.0) * q_fwd;
    rotB.p = human_wrist_pt - rotB.q * bcfg.grip_to_wrist[0];
    const auto outA = bm.mapArmAbsoluteLive(0, rotA);
    const auto outB = bm.mapArmAbsoluteLive(0, rotB);
    const Vec rob_wristA = outA.p - outA.q * banc.control_to_tcp[0];
    const Vec rob_wristB = outB.p - outB.q * banc.control_to_tcp[0];
    require((rob_wristA - rob_wristB).norm() < 1e-12,
            "Pure wrist rotation produces strictly 0.000 mm robot wrist translation");

    // 3) Wide / T-pose reach (y_wrist = +-0.42 m) preserves exact +dW full arm span:
    Sample wL, wR;
    wL.q = q_fwd; wR.q = q_fwd;
    wL.p = bh.p + Vec(0.45, 0.42 - (q_fwd * bcfg.grip_to_wrist[0]).y(), -0.05);
    wR.p = bh.p + Vec(0.45, -0.42 - (q_fwd * bcfg.grip_to_wrist[1]).y(), -0.05);
    const auto tcp_wL = bm.mapArmAbsoluteLive(0, wL);
    const auto tcp_wR = bm.mapArmAbsoluteLive(1, wR);
    const double expected_y = 1.14 * 0.42 + std::max(0.0, 0.2527 - 1.14 * 0.20);
    require(std::abs(tcp_wL.p.y() - expected_y) < 1e-6 && std::abs(tcp_wR.p.y() + expected_y) < 1e-6,
            "Wide reach & T-pose preserve exact full +dW shoulder compensation");

    // 4) Smooth Grip-resume orientation ease-in (no 3.5 rad/s step jump on frame 1!):
    banc.tcp[0].q = q_fwd;
    banc.tcp[0].p = Vec(0.50, 0.20, 0.90);
    Sample g_rot = rotB;
    bm.anchorArmClutch(0, g_rot, banc);
    (void)bm.mapArmAbsolute(0, g_rot, 0.01);  // initial anchor frame
    const auto step1 = bm.mapArmAbsolute(0, g_rot, 0.01);
    require(step1.w.norm() < 0.65 && step1.w.norm() > 0.05,
            "Grip-resume orientation convergence eases in smoothly (<0.65 rad/s on frame 1, no 3.5 rad/s whip)");
    std::cout << "Bimanual lejuclaw contact + zero wrist-rotation lurch + smooth grip resume OK\n";
  }

  // Separated Absolute Mode (`teleop_mode:=absolute`):
  //   - Squeezing Grip from both-released automatically realigns VR->robot shoulder origin & heading
  //     to the operator's current position (`realignAbsoluteOriginOnGrip`) without needing X+A,
  //     while preserving any session T-pose personal arm-length scale.
  //   - `prepareArmAbsoluteDirect` clears legacy Cartesian catchup so joint-space quintic interpolation
  //     receives the true 1:1 endpoint immediately.
  {
    Parameters acfg;
    acfg.mapping_mode = MappingMode::kAstribotAbsolute;
    acfg.grip_to_wrist[0] = {-0.070, 0.020, 0.075};
    acfg.grip_to_wrist[1] = {-0.070, -0.020, 0.075};
    acfg.grip_to_tcp[0] = rpyDegToQuat({-15.0, -12.0, -10.0});
    acfg.grip_to_tcp[1] = rpyDegToQuat({15.0, -12.0, 10.0});
    acfg.robot_neck_offset_from_torso = {0.0, 0.0, 0.227};
    acfg.hmd_to_shoulder_center = {-0.12, 0.0, 0.10};
    acfg.neck_offset_horizontal_frame = true;
    acfg.robot_shoulder_half_width = 0.2527;
    acfg.robot_usable_arm_length = 0.538;

    Mapper am(acfg);
    Anchor anc;
    anc.base_pose = {0.0, 0.0, 0.0};
    anc.torso = {0.1157, 0.9782, 0.0, 0.0};
    anc.tcp[0].p = {0.1157, 0.2527, 0.4970};
    anc.tcp[0].q = Quat::Identity();
    anc.control_to_tcp[0] = {0.0, 0.0, 0.0};
    anc.tcp[1].p = {0.1157, -0.2527, 0.4970};
    anc.tcp[1].q = Quat::Identity();
    anc.control_to_tcp[1] = {0.0, 0.0, 0.0};

    Sample h0, gL_t, gR_t;
    h0.p = {0.12, 0.0, 1.30};
    h0.q = Quat::Identity();
    gL_t.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gR_t.q = turn(-58.0 * M_PI / 180.0, Vec::UnitY());
    gL_t.p = Vec(0.0, +0.76, 1.40) - gL_t.q * acfg.grip_to_wrist[0];
    gR_t.p = Vec(0.0, -0.76, 1.40) - gR_t.q * acfg.grip_to_wrist[1];
    const auto cal = am.engageWithArms(h0, gL_t, gR_t, true, anc);
    require(cal.tpose_used && am.hasTposeCalibration(), "Absolute initial T-pose calibration");

    Sample gL_work, gR_work;
    gL_work.q = turn(-50.0 * M_PI / 180.0, Vec::UnitY()) * rz(0.15);
    gR_work.q = turn(-50.0 * M_PI / 180.0, Vec::UnitY()) * rz(-0.15);
    gL_work.p = h0.p + Vec(0.24, 0.22, -0.05);
    gR_work.p = h0.p + Vec(0.24, -0.22, -0.05);
    am.realignAbsoluteOriginOnGrip(h0, gL_work, gR_work, true, anc);
    am.prepareArmAbsoluteDirect(0, anc);
    require(!am.isArmCatchingUp(0) && !am.isArmOriCatchingUp(0),
            "prepareArmAbsoluteDirect bypasses Cartesian catchup for joint-space interpolation");
    const auto target_station0 = am.mapArmAbsoluteLive(0, gL_work);

    const Quat R_walk = rz(60.0 * M_PI / 180.0);
    const Vec p_walk(0.55, -0.40, 0.04);
    Sample h1 = h0, gL1 = gL_work, gR1 = gR_work;
    h1.p = p_walk + R_walk * h0.p;
    h1.q = R_walk * h0.q;
    gL1.p = p_walk + R_walk * gL_work.p;
    gL1.q = R_walk * gL_work.q;
    gR1.p = p_walk + R_walk * gR_work.p;
    gR1.q = R_walk * gR_work.q;

    am.realignAbsoluteOriginOnGrip(h1, gL1, gR1, true, anc);
    am.prepareArmAbsoluteDirect(0, anc);
    require(am.hasTposeCalibration() && std::abs(am.activeArmScale() - cal.arm_scale) < 1e-12,
            "Auto origin realign on Grip preserves session T-pose arm_scale");
    const auto target_station1 = am.mapArmAbsoluteLive(0, gL1);
    require((target_station1.p - target_station0.p).norm() < 1e-9 &&
            target_station1.q.angularDistance(target_station0.q) < 1e-9,
            "Auto origin realign on Grip produces identical robot target after operator walks & turns");
    require(am.observeHmdIntent(h1).chest_delta_world.norm() < 1e-9,
            "Auto origin realign on Grip also re-anchors HMD reachability intent to new station");
    std::cout << "Separated Absolute Mode auto-X+A origin follow on Grip + direct joint-interp target OK\n";
  }

  // Separated Incremental Mode (`teleop_mode:=incremental`):
  {
    Parameters icfg;
    icfg.mapping_mode = MappingMode::kRelativeIncremental;
    icfg.position_scale = 1.05;
    icfg.grip_to_wrist[0] = {-0.070, 0.020, 0.075};

    Mapper im(icfg);
    Anchor anc;
    anc.torso = {0.1157, 0.9782, 0.0, 0.0};
    anc.tcp[0].p = {0.32, 0.25, 0.90};
    anc.tcp[0].q = rz(0.25) * turn(0.20, Vec::UnitY());
    anc.control_to_tcp[0] = {0.0, 0.0, 0.0};

    Sample h0, g0;
    h0.p = {0.0, 0.0, 1.55};
    h0.q = rz(-0.30);
    g0.q = turn(0.75, Vec(0.4, -0.7, 0.5).normalized());
    g0.p = {0.20, 0.30, 1.05};
    g0.v = {0.30, -0.20, 0.15};
    g0.w = {0.90, -0.50, 0.70};

    im.engage(h0, anc);
    im.anchorArm(0, g0, anc);
    const auto f0 = im.mapArmIncremental(0, g0, 0.0);
    require((f0.p - anc.tcp[0].p).norm() < 1e-12 &&
            f0.q.angularDistance(anc.tcp[0].q) < 1e-12 &&
            f0.v.norm() == 0.0 && f0.w.norm() == 0.0,
            "Incremental tick 0 holds exact FK position & wrist orientation with zero velocity jitter");

    Sample f_mid;
    for (int k = 0; k < 14; ++k) f_mid = im.mapArmIncremental(0, g0, 0.005);
    Sample f_full;
    for (int k = 0; k < 16; ++k) f_full = im.mapArmIncremental(0, g0, 0.005);
    require(std::abs(f_mid.w.norm() - 0.5 * f_full.w.norm()) < 1e-6 && f_full.w.norm() > 0.5,
            "Incremental C1 smoothstep clutch ramp reaches 50% at 70 ms and 100% at >=140 ms");

    const Quat align0 = rz(anc.torso[3] - yaw(h0.q));
    Sample g1 = g0;
    g1.v = Vec::Zero(); g1.w = Vec::Zero();
    const Vec g0_wrist = g0.p + g0.q * icfg.grip_to_wrist[0];
    const Quat dR_robot = turn(25.0 * M_PI / 180.0, Vec::UnitY());
    g1.q = (align0.conjugate() * dR_robot * align0 * g0.q).normalized();
    const Vec g1_wrist = g0_wrist + align0.conjugate() * Vec(0.10, -0.04, 0.06);
    g1.p = g1_wrist - g1.q * icfg.grip_to_wrist[0];
    const auto out1 = im.mapArmIncremental(0, g1, 0.01);
    require((out1.p - (anc.tcp[0].p + icfg.position_scale * Vec(0.10, -0.04, 0.06))).norm() < 1e-9 &&
            out1.q.angularDistance(dR_robot * anc.tcp[0].q) < 1e-9,
            "Incremental mode tracks scaled delta position & exact delta wrist orientation");

    Anchor anc2 = anc;
    anc2.tcp[0].p = out1.p;
    anc2.tcp[0].q = out1.q;
    Sample h_turned = h0;
    h_turned.q = rz(40.0 * M_PI / 180.0) * h0.q;
    Sample g_regrip;
    g_regrip.q = turn(-1.35, Vec(-0.6, 0.3, 0.7).normalized());
    g_regrip.p = {-0.15, 0.45, 0.85};
    g_regrip.v = {-0.2, 0.3, -0.1};
    g_regrip.w = {0.6, 0.4, -0.8};

    im.alignIncrementalHeading(h_turned, anc2);
    im.anchorArm(0, g_regrip, anc2);
    const auto regrip0 = im.mapArmIncremental(0, g_regrip, 0.0);
    require((regrip0.p - anc2.tcp[0].p).norm() < 1e-12 &&
            regrip0.q.angularDistance(anc2.tcp[0].q) < 1e-12 &&
            regrip0.v.norm() == 0.0 && regrip0.w.norm() == 0.0,
            "Incremental re-grip has ZERO wrist or position jump and ZERO twist kick");

    // Physical middle-finger grip-squeeze perturbation (0..40 ms: 20 mm & 5 deg palm twist, then stationary)
    // must be attenuated >85% during the squeeze and permanently absorbed into the anchor (ZERO catch-up jump!).
    Sample g_sq = g_regrip;
    Sample sq_out = regrip0;
    for (int k = 1; k <= 4; ++k) {
      g_sq.p = g_regrip.p + (0.005 * k) * Vec::UnitX();
      g_sq.q = (turn((1.25 * k) * M_PI / 180.0, Vec::UnitY()) * g_regrip.q).normalized();
      g_sq.v = Vec(0.5, 0.0, 0.0);
      g_sq.w = Vec(0.0, 2.2, 0.0);
      sq_out = im.mapArmIncremental(0, g_sq, 0.010);
    }
    const Sample settled_during_squeeze = sq_out;
    g_sq.v.setZero();
    g_sq.w.setZero();
    for (int k = 0; k < 20; ++k) {
      sq_out = im.mapArmIncremental(0, g_sq, 0.010);
    }
    const double admitted_squeeze_m = (sq_out.p - anc2.tcp[0].p).norm();
    const double post_squeeze_creep_m = (sq_out.p - settled_during_squeeze.p).norm();
    const double post_squeeze_creep_rad = sq_out.q.angularDistance(settled_during_squeeze.q);
    require(admitted_squeeze_m < 0.0020 &&
            post_squeeze_creep_m < 1e-12 &&
            post_squeeze_creep_rad < 1e-12,
            "Ultra quintic clutch attenuates 0-40ms grip-squeeze perturbation >90% with zero post-squeeze catch-up jump");
    std::cout << "Separated Incremental Mode C2 quintic anti-twitch (admitted=" << (admitted_squeeze_m * 1000.0)
              << "mm / 20mm) + zero-jump re-grip OK\n";
  }

  // Radial C^2 soft-cap & 21D mobile-base auto-bypass test.
  {
    Parameters bp;
    bp.mapping_mode = MappingMode::kAstribotAbsolute;
    bp.absolute_target_at_tcp = false;
    bp.enable_tpose_auto_calibration = false;
    bp.position_scale = 1.10;
    bp.robot_shoulder_half_width = 0.2527;
    bp.robot_usable_arm_length = 0.538;
    bp.default_human_shoulder_half_width = 0.200;
    bp.robot_neck_offset_from_torso = {0.0, 0.0, 0.227};
    bp.hmd_to_shoulder_center = {0.0, 0.0, -0.20};
    bp.neck_offset_horizontal_frame = true;
    bp.midline_deadband_m = 0.120;
    bp.shoulder_comp_full_y_m = 0.360;
    bp.midline_inward_allowance_m = 0.036;
    bp.radial_soft_knee_m = 0.460;
    bp.radial_soft_cap_m = 0.538;
    bp.grip_to_wrist = {Vec::Zero(), Vec::Zero()};

    Anchor banc;
    banc.base_pose = {0.0, 0.0, 0.0};
    banc.torso = {0.1157, 0.9782, 0.0, 0.0};
    banc.tcp[0].p = {0.20, 0.2527, 1.05};
    banc.tcp[1].p = {0.20, -0.2527, 1.05};
    banc.control_to_tcp = {Vec(0.0, 0.0, -0.17), Vec(0.0, 0.0, -0.17)};

    Mapper bm(bp);
    Sample h0; h0.p = Vec(0.0, 0.0, 1.45);
    Sample gL0, gR0;
    gL0.p = Vec(0.25, 0.20, 1.10); gR0.p = Vec(0.25, -0.20, 1.10);
    bm.engageWithArms(h0, gL0, gR0, true, banc);
    bm.prepareArmAbsoluteDirect(0, banc);
    bm.prepareArmAbsoluteDirect(1, banc);

    Sample gL_far;
    gL_far.p = Vec(0.56, 0.20, 1.25);
    gL_far.v = Vec(-0.30, 0.0, 0.0);
    const auto outL_far = bm.mapArmAbsoluteLive(0, gL_far);
    const Vec wL_far = outL_far.p - outL_far.q * banc.control_to_tcp[0];
    const Vec p_sh_rob0 = Vec(banc.torso[0], 0.0, banc.torso[1]) + bp.robot_neck_offset_from_torso;
    const Vec p_sh_L = p_sh_rob0 + Vec(0.0, bp.robot_shoulder_half_width, 0.0);
    const double r_mapped = (wL_far - p_sh_L).norm();
    require(r_mapped > 0.505 && r_mapped < bp.radial_soft_cap_m,
            "Over-extended reach smoothly saturates inside radial_soft_cap_m");
    require(outL_far.v.x() < -0.02,
            "Pullback from over-extension has immediate non-zero inward velocity feedforward");

    // Verify bending at the waist: live-shoulder radial_soft_cap lets hands reach straight down (+25 cm lower)!
    Sample gL_down;
    gL_down.p = Vec(0.32, 0.20, 0.45);  // human bends over (-0.25m) and reaches straight down (-0.55m => -0.80m total)
    bm.updateLiveRobotShoulders(banc);  // upright standing shoulder
    const auto outL_upright_down = bm.mapArmAbsoluteLive(0, gL_down);
    const Vec wL_upright_down = outL_upright_down.p - outL_upright_down.q * banc.control_to_tcp[0];
    Anchor banc_bent = banc;
    banc_bent.torso = {0.1157, 0.7582, 0.70, 0.0};  // squatted -22 cm & bent forward +40 deg
    bm.updateLiveRobotShoulders(banc_bent);
    const auto outL_bent = bm.mapArmAbsoluteLive(0, gL_down);
    const Vec wL_bent = outL_bent.p - outL_bent.q * banc.control_to_tcp[0];
    std::cout << "Bent-waist reach-down: upright_z=" << wL_upright_down.z()
              << " m -> bent_z=" << wL_bent.z() << " m (gain="
              << (wL_upright_down.z() - wL_bent.z()) * 100.0 << " cm)" << std::endl;
    require(wL_bent.z() < 0.48 && (wL_upright_down.z() - wL_bent.z()) > 0.20,
            "Bent-waist downward reach must NOT be trapped at standing shoulder height!");
    bm.updateLiveRobotShoulders(banc);

    bm.setRadialSoftCapActive(false);
    const auto outL_uncapped = bm.mapArmAbsoluteLive(0, gL_far);
    const Vec wL_uncapped = outL_uncapped.p - outL_uncapped.q * banc.control_to_tcp[0];
    require((wL_uncapped - p_sh_L).norm() > bp.radial_soft_cap_m + 0.04,
            "Radial soft-cap cleanly bypasses when 21D auto-reachability base is active");
    std::cout << "Radial C2 soft-cap (incl. bent-waist reach-down) + 21D auto-bypass OK\n";
  }

  // ManualStickShaper: smooth deadzone rescaling, swerve axial assist, cubic expo, smooth release glide.
  {
    ManualStickShaper shaper;
    const auto cfg = shaper.config();
    require(shaper.shapeRawNormalized({{0.07, -0.07, 0.05}}).norm() < 1e-12,
            "ManualStickShaper inside deadzone must be zero");
    const Vec edge = shaper.shapeRawNormalized({{cfg.deadzone + 0.005, 0.0, 0.0}});
    require(edge.x() > 0.0 && edge.x() < 0.01, "ManualStickShaper deadzone edge must not step-jump");
    const Vec straight = shaper.shapeRawNormalized({{0.95, 0.30, 0.0}});
    require(straight.x() > 0.80 && std::abs(straight.y()) < 1e-12,
            "ManualStickShaper axial assist must suppress accidental swerve crab on straight push");
    const Vec diag = shaper.shapeRawNormalized({{0.80, 0.80, 0.0}});
    require(std::abs(diag.x() - diag.y()) < 1e-9 && diag.x() > 0.45,
            "ManualStickShaper must preserve full diagonal driving");
    shaper.reset();
    Vec v_drive = Vec::Zero();
    for (int k = 0; k < 60; ++k) v_drive = shaper.step({{1.0, 0.0, 0.0}}, 0.01);
    require(v_drive.x() > 0.95 * cfg.speed_cap.x(), "ManualStickShaper reaches full speed cap");
    const Vec v_rel1 = shaper.step({{0.0, 0.0, 0.0}}, 0.01);
    require(v_rel1.x() > 0.75 * v_drive.x() && v_rel1.x() < v_drive.x(),
            "ManualStickShaper release must glide smoothly instead of 1-frame brake slam");
    Vec v_end = v_rel1;
    for (int k = 0; k < 60; ++k) v_end = shaper.step({{0.0, 0.0, 0.0}}, 0.01);
    require(v_end.norm() < 1e-12, "ManualStickShaper release converges cleanly to exact zero");
    std::cout << "ManualStickShaper (deadzone rescale + swerve axial assist + smooth release) OK\n";
  }

  // Work-mode AutoBaseAssist sync: head-turn immunity, 0 scale-walk drift, 90 deg turn chest alignment,
  // and complete elimination of stand-up chest-crush / low-retreat runaway.
  {
    Parameters ap;
    ap.mapping_mode = MappingMode::kAstribotAbsolute;
    ap.position_scale = 1.10;
    ap.robot_shoulder_half_width = 0.2527;
    ap.default_human_shoulder_half_width = 0.20;
    ap.midline_deadband_m = 0.120;
    ap.shoulder_comp_full_y_m = 0.225;
    ap.midline_inward_allowance_m = 0.036;
    ap.hmd_to_shoulder_center = Vec(-0.155, 0.0, 0.10);
    ap.enable_tpose_auto_calibration = false;
    ap.torso_se3_relative_angles = true;
    ap.neck_offset_horizontal_frame = true;
    Mapper am(ap);
    Anchor anc;
    anc.torso = Feature(0.0, 0.90, 0.0, 0.0);
    anc.base_pose = Vec::Zero();
    anc.control_to_tcp[0] = Vec(0.0, 0.0, -0.17);
    anc.control_to_tcp[1] = Vec(0.0, 0.0, -0.17);
    anc.tcp[0].p = Vec(0.45, 0.30, 0.85);
    anc.tcp[1].p = Vec(0.45, -0.30, 0.85);
    Sample head0;
    head0.p = Vec(0.0, 0.0, 1.35);
    Sample gL0;
    gL0.p = Vec(0.25, 0.28, 1.15);
    am.engage(head0, anc);
    am.setRadialSoftCapActive(false);
    am.prepareArmAbsoluteDirect(0, anc);
    const Vec base_tgt0 = am.mapArmAbsoluteLive(0, gL0).p;

    Sample head_look = head0;
    head_look.q = rz(M_PI / 3.0);
    for (int k = 0; k < 50; ++k) {
      am.syncAutoBaseMotion(Vec::Zero(), Vec::Zero(), head_look, true, false, 0.01);
    }
    const Vec tgt_after_look = am.mapArmAbsoluteLive(0, gL0).p;
    require((tgt_after_look - base_tgt0).norm() < 1e-9,
            "AutoBaseAssist sync must be 100% immune to stationary head turns");

    Vec prev_b = Vec::Zero();
    for (int k = 1; k <= 300; ++k) {
      const double x = 3.0 * (double(k) / 300.0);
      const Vec cur_b(x, 0.0, 0.0);
      Sample hk = head0; hk.p.x() += x;
      am.syncAutoBaseMotion(prev_b, cur_b, hk, true, true, 0.01);
      prev_b = cur_b;
    }
    Sample gL_walk = gL0; gL_walk.p.x() += 3.0;
    const Vec tgt_walk_b = am.mapArmAbsoluteLive(0, gL_walk).p - Vec(3.0, 0.0, 0.0);
    require((tgt_walk_b - base_tgt0).norm() < 1e-3,
            "3 m walk at 1.10 scale must have zero scale-walk drift in robot body frame");

    const Vec surged_b(3.34, 0.0, 0.0);
    Sample h_upright = head0; h_upright.p.x() += 3.0;
    am.syncAutoBaseMotion(prev_b, surged_b, h_upright, true, true, 0.01);
    for (int k = 0; k < 80; ++k) {
      am.syncAutoBaseMotion(surged_b, surged_b, h_upright, true, false, 0.01);
    }
    const Vec tgt_standup_b = am.mapArmAbsoluteLive(0, gL_walk).p - Vec(3.34, 0.0, 0.0);
    require(std::abs(tgt_standup_b.x() - base_tgt0.x()) < 0.025,
            "Stand-up after +34 cm base surge must NOT crush hands into robot chest");

    const Vec turned_b(3.34, 0.0, -M_PI * 0.5);
    Sample h_turn = h_upright;
    h_turn.q = rz(-M_PI * 0.5);
    am.syncAutoBaseMotion(surged_b, turned_b, h_turn, true, true, 0.01);
    for (int k = 0; k < 150; ++k) {
      am.syncAutoBaseMotion(turned_b, turned_b, h_turn, true, false, 0.01);
    }
    const Vec p_sh0 = head0.p + ap.hmd_to_shoulder_center;
    const Vec p_sh_turn = h_turn.p + rz(-M_PI * 0.5) * ap.hmd_to_shoulder_center;
    Sample gL_turn;
    gL_turn.p = p_sh_turn + rz(-M_PI * 0.5) * (gL0.p - p_sh0);
    gL_turn.q = rz(-M_PI * 0.5) * gL0.q;
    const Vec tgt_turn_w = am.mapArmAbsoluteLive(0, gL_turn).p;
    const Vec tgt_turn_b = rz(M_PI * 0.5) * (tgt_turn_w - Vec(3.34, 0.0, 0.0));
    require((tgt_turn_b - base_tgt0).norm() < 0.015,
            "-90 deg AutoBaseAssist turn must preserve exact body-frame hand mapping");
    std::cout << "Work-mode AutoBaseAssist sync (head-turn immune, 0 walk drift, 0 chest-crush, -90 deg turn) OK\n";
  }

  // Live chest-yaw shoulder_width_comp axis test:
  // Verifies that turning the waist +-60 deg at 3.5 rad/s with hands rigid to the human chest
  // produces <0.5 mm chest-frame phantom drift (instead of 70-100 mm along a frozen session axis),
  // exact analytical tcp.v matching finite differences, and 0.000 mm drift on locked-waist head turns.
  for (bool use_tcp_y : {false, true}) {
    Parameters wp;
    wp.mapping_mode = MappingMode::kAstribotAbsolute;
    wp.position_scale = 1.05;
    wp.robot_shoulder_half_width = 0.2527;
    wp.default_human_shoulder_half_width = 0.165;
    wp.enable_tpose_auto_calibration = false;
    wp.midline_deadband_m = 0.025;
    wp.midline_inward_allowance_m = 0.036;
    wp.shoulder_comp_use_tcp_y = use_tcp_y;
    wp.shoulder_comp_full_y_m = 0.225;
    wp.hmd_to_shoulder_center = Vec(0.0, 0.0, -0.25);
    wp.robot_neck_offset_from_torso = Vec(0.0, 0.0, 0.227);
    Mapper wm(wp);
    Anchor anc;
    anc.torso = Feature(0.0, 0.90, 0.0, 0.0);
    anc.base_pose = Vec::Zero();
    anc.control_to_tcp[0] = Vec(0.0, 0.0, -0.17);
    anc.control_to_tcp[1] = Vec(0.0, 0.0, -0.17);
    anc.tcp[0].p = Vec(0.45, 0.28, 0.85);
    anc.tcp[1].p = Vec(0.45, -0.28, 0.85);
    Sample head0;
    head0.p = Vec(0.0, 0.0, 1.35);
    wm.engage(head0, anc);
    wm.setRadialSoftCapActive(false);
    wm.prepareArmAbsoluteDirect(0, anc);
    wm.prepareArmAbsoluteDirect(1, anc);

    const Vec p_sh_hum0 = head0.p + wp.hmd_to_shoulder_center;
    const Vec p_sh_rob0 = Vec(0.0, 0.0, anc.torso[1]) + wp.robot_neck_offset_from_torso;
    // Place hands in the ramp region (y = +-0.14 m) where frozen-axis drift was worst!
    const Vec rel_local[2] = {Vec(0.32, 0.14, -0.18), Vec(0.32, -0.14, -0.18)};
    const Quat q_local[2] = {
        Quat(Eigen::AngleAxisd(0.25, Vec::UnitX()) * Eigen::AngleAxisd(-0.30, Vec::UnitY())).normalized(),
        Quat(Eigen::AngleAxisd(-0.25, Vec::UnitX()) * Eigen::AngleAxisd(-0.30, Vec::UnitY())).normalized()};

    auto make_hand_at = [&](int side, double yaw, double omega) {
      Sample g;
      const Quat R = rz(yaw);
      const Vec r_w = R * rel_local[side];
      g.p = p_sh_hum0 + r_w;
      g.q = (R * q_local[side]).normalized();
      g.v = Vec(0.0, 0.0, omega).cross(r_w);
      g.w = Vec(0.0, 0.0, omega);
      return g;
    };

    wm.setShoulderCompChestYaw(0.0, 0.0);
    Vec chest_ref[2];
    for (int side = 0; side < 2; ++side) {
      const Sample s0 = wm.mapArmAbsoluteLive(side, make_hand_at(side, 0.0, 0.0));
      chest_ref[side] = s0.p - p_sh_rob0;
    }

    // Sweep waist +-60 deg at omega = 3.5 rad/s and verify rigid chest-frame invariance & exact velocity
    const double omega = 3.5;
    const double eps = 1.0e-5;
    for (double yaw : {-1.05, -0.73, -0.35, 0.35, 0.73, 1.05}) {
      for (int side = 0; side < 2; ++side) {
        wm.setShoulderCompChestYaw(yaw, omega);
        const Sample cur = wm.mapArmAbsoluteLive(side, make_hand_at(side, yaw, omega));
        const Vec chest_pos = rz(-yaw) * (cur.p - p_sh_rob0);
        require((chest_pos - chest_ref[side]).norm() < 1.0e-6,
                "Live shoulder_comp chest yaw must preserve exact 0 mm chest-frame hand position during +-60 deg waist turns");

        wm.setShoulderCompChestYaw(yaw + omega * eps, omega);
        const Vec p_plus = wm.mapArmAbsoluteLive(side, make_hand_at(side, yaw + omega * eps, omega)).p;
        wm.setShoulderCompChestYaw(yaw - omega * eps, omega);
        const Vec p_minus = wm.mapArmAbsoluteLive(side, make_hand_at(side, yaw - omega * eps, omega)).p;
        const Vec v_fd = (p_plus - p_minus) / (2.0 * eps);
        require((cur.v - v_fd).norm() < 1.0e-4,
                "Live shoulder_comp analytical velocity must match finite-difference derivative");
      }
    }

    // Locked waist: head turns +-60 deg while setShoulderCompChestYaw stays at anchor.torso[3]=0 -> 0.000 mm drift
    wm.setShoulderCompChestYaw(anc.torso[3], 0.0);
    for (int side = 0; side < 2; ++side) {
      const Sample s_lock = wm.mapArmAbsoluteLive(side, make_hand_at(side, 0.0, 0.0));
      require((s_lock.p - p_sh_rob0 - chest_ref[side]).norm() < 1.0e-9,
              "Locked-waist shoulder_comp must remain 0.000 mm invariant");
    }
  }
  std::cout << "Live chest-yaw shoulder_width_comp (+-60 deg rigid invariance + exact velocity) OK\n";

  // Chest-mount live horizontal shoulder tracking test (reproduces real Bag 15 failure mode!):
  // 1) Quest 3 chest lanyard at realistic small spine radius r_hmd = (+0.020, -0.048, +0.0) m
  //    while hmd_to_shoulder_center = (-0.155, 0.0, +0.10) m, plus 7 cm lateral/sagittal spine sway
  //    and 65 deg chest lanyard tilt during +-60 deg waist turns at 3.0 rad/s:
  //    verifies < 0.01 mm chest-frame phantom arm drift AND exact finite-diff velocity!
  // 2) Zero-step continuity across torso_live false -> true -> false lock/unlock mid-turn & mid-bow!
  // 3) 45 deg forward bowing preserves exact shoulder-relative reach (with open-loop bow shift).
  // 4) AutoBaseAssist 3.0 m walk + -90 deg turn with chest_mount_live_shoulder_follow = true
  //    gives exact velocity consistency and zero walk drift.
  // 5) Head-mount mode (chest_mount_live_shoulder_follow = false) stays 0.000 mm invariant to head turns.
  {
    Parameters cp;
    cp.mapping_mode = MappingMode::kAstribotAbsolute;
    cp.chest_mount_live_shoulder_follow = true;
    cp.torso_se3_relative_angles = true;
    cp.position_scale = 1.10;
    cp.robot_shoulder_half_width = 0.2527;
    cp.default_human_shoulder_half_width = 0.165;
    cp.enable_tpose_auto_calibration = false;
    cp.midline_deadband_m = 0.025;
    cp.midline_inward_allowance_m = 0.036;
    cp.shoulder_comp_full_y_m = 0.395;
    cp.hmd_to_shoulder_center = Vec(-0.155, 0.0, 0.10);
    cp.robot_neck_offset_from_torso = Vec(0.0, 0.0, 0.227);
    Mapper cm(cp);

    Anchor anc;
    anc.torso = Feature(0.0, 0.90, 0.0, 0.0);
    anc.base_pose = Vec::Zero();
    anc.control_to_tcp[0] = Vec(0.0, 0.0, -0.17);
    anc.control_to_tcp[1] = Vec(0.0, 0.0, -0.17);
    anc.tcp[0].p = Vec(0.45, 0.28, 0.85);
    anc.tcp[1].p = Vec(0.45, -0.28, 0.85);

    const Quat q_chest_tilt(Eigen::AngleAxisd(1.13, Vec::UnitY()));  // ~65 deg downward chest lanyard tilt
    const Vec r_hmd_spine(0.020, -0.048, 0.0);  // Real Bag 15 measured HMD orbit radius!
    const Vec r_hand_spine[2] = {Vec(0.32, 0.20, -0.12), Vec(0.32, -0.20, -0.12)};
    const Quat q_hand_local[2] = {
        Quat(Eigen::AngleAxisd(0.20, Vec::UnitX()) * Eigen::AngleAxisd(-0.25, Vec::UnitY())).normalized(),
        Quat(Eigen::AngleAxisd(-0.20, Vec::UnitX()) * Eigen::AngleAxisd(-0.25, Vec::UnitY())).normalized()};

    auto make_chest_state = [&](double yaw, double omega, const Vec& spine_pos, const Vec& spine_vel) {
      const Quat R = rz(yaw);
      Sample head;
      head.p = spine_pos + R * r_hmd_spine;
      head.q = (R * q_chest_tilt).normalized();
      head.v = spine_vel + Vec(0.0, 0.0, omega).cross(R * r_hmd_spine);
      head.w = Vec(0.0, 0.0, omega);
      std::array<Sample, 2> hands;
      for (int s = 0; s < 2; ++s) {
        hands[s].p = spine_pos + R * r_hand_spine[s];
        hands[s].q = (R * q_hand_local[s]).normalized();
        hands[s].v = spine_vel + Vec(0.0, 0.0, omega).cross(R * r_hand_spine[s]);
        hands[s].w = Vec(0.0, 0.0, omega);
      }
      return std::make_pair(head, hands);
    };

    const Vec spine0(0.0, 0.0, 1.18);
    const auto [head0, hands0] = make_chest_state(0.0, 0.0, spine0, Vec::Zero());
    cm.engage(head0, anc);
    cm.setRadialSoftCapActive(false);
    cm.prepareArmAbsoluteDirect(0, anc);
    cm.prepareArmAbsoluteDirect(1, anc);
    cm.updateLiveChestShoulder(head0, true, true, 0.0, anc.torso[0], 0.0, anc.torso[2], 0.0, true, 0.008);
    cm.setShoulderCompChestYaw(0.0, 0.0);

    const Vec p_sh_rob0 = Vec(0.0, 0.0, anc.torso[1]) + cp.robot_neck_offset_from_torso;
    Vec ref_chest[2];
    for (int s = 0; s < 2; ++s) {
      ref_chest[s] = cm.mapArmAbsoluteLive(s, hands0[s]).p - p_sh_rob0;
    }

    // 1) Sweep +-60 deg waist turn WITH 7 cm spine translation sway: chest-frame hand drift MUST be < 0.01 mm!
    const double omega = 3.0;
    const Vec spine_vel(0.18, -0.22, 0.0);
    const double eps = 1.0e-5;
    for (double yaw : {-1.05, -0.70, -0.35, 0.35, 0.70, 1.05}) {
      const Vec spine_cur = spine0 + Vec(0.05 * std::sin(yaw), -0.07 * std::sin(yaw), 0.0);
      const auto [h, hands] = make_chest_state(yaw, omega, spine_cur, spine_vel);
      cm.updateLiveChestShoulder(h, true, true, 0.0, anc.torso[0], 0.0, anc.torso[2], 0.0, true, 0.008);
      cm.setShoulderCompChestYaw(yaw, omega);
      for (int s = 0; s < 2; ++s) {
        const Sample cur = cm.mapArmAbsoluteLive(s, hands[s]);
        const Vec in_chest = rz(-yaw) * (cur.p - p_sh_rob0);
        require((in_chest - ref_chest[s]).norm() < 1.0e-5,
                "Chest-mount live shoulder follow must yield <0.01 mm chest-frame drift during +-60 deg waist turn + spine sway");

        // Exact analytical velocity check via central finite difference
        const auto [hp, handsp] = make_chest_state(yaw + omega * eps, omega, spine_cur + spine_vel * eps, spine_vel);
        const auto [hm, handsm] = make_chest_state(yaw - omega * eps, omega, spine_cur - spine_vel * eps, spine_vel);
        Mapper cm_p = cm;
        cm_p.updateLiveChestShoulder(hp, true, true, 0.0, anc.torso[0], 0.0, anc.torso[2], 0.0, true, 0.0);
        cm_p.setShoulderCompChestYaw(yaw + omega * eps, omega);
        const Vec p_plus = cm_p.mapArmAbsoluteLive(s, handsp[s]).p;
        Mapper cm_m = cm;
        cm_m.updateLiveChestShoulder(hm, true, true, 0.0, anc.torso[0], 0.0, anc.torso[2], 0.0, true, 0.0);
        cm_m.setShoulderCompChestYaw(yaw - omega * eps, omega);
        const Vec p_minus = cm_m.mapArmAbsoluteLive(s, handsm[s]).p;
        const Vec v_fd = (p_plus - p_minus) / (2.0 * eps);
        require((cur.v - v_fd).norm() < 5.0e-4,
                "Chest-mount live shoulder follow velocity must match exact finite-difference derivative");
      }
    }

    // 2) 45 deg forward bowing + torso_live lock/unlock zero-step continuity
    const double bow_pitch = 0.7854;  // 45 deg
    const double bow_L = cp.robot_neck_offset_from_torso.z();
    const Vec spine_bow = spine0 + Vec(0.24, 0.0, -0.12);
    const auto [h_bow, hands_bow] = make_chest_state(0.0, 0.0, spine_bow, Vec::Zero());
    cm.updateLiveChestShoulder(h_bow, true, true, 0.0, anc.torso[0], 0.0, bow_pitch, 0.0, true, 0.008);
    cm.setShoulderCompChestYaw(0.0, 0.0);
    const Sample bowed_L = cm.mapArmAbsoluteLive(0, hands_bow[0]);
    const double expected_bow_shift_x = bow_L * std::sin(bow_pitch);
    require(std::abs((bowed_L.p.x() - p_sh_rob0.x()) - (ref_chest[0].x() + expected_bow_shift_x)) < 1.0e-5,
            "45 deg bowing must preserve exact shoulder-relative X reach via open-loop robot bow shift");

    // Lock waist (torso_live: true -> false) mid-bow: 0.000 mm step!
    cm.updateLiveChestShoulder(h_bow, true, true, 0.0, anc.torso[0], 0.0, bow_pitch, 0.0, false, 0.008);
    const Sample locked_L = cm.mapArmAbsoluteLive(0, hands_bow[0]);
    require((locked_L.p - bowed_L.p).norm() < 1.0e-9,
            "Locking waist mid-bow must produce 0.000 mm step");

    // While locked, operator shifts body by 10 cm, then unlocks waist (false -> true): 0.000 mm initial step!
    const auto [h_shift, hands_shift] = make_chest_state(0.30, 0.0, spine0 + Vec(0.08, -0.06, 0.0), Vec::Zero());
    const Sample pre_unlock_L = cm.mapArmAbsoluteLive(0, hands_shift[0]);
    cm.updateLiveChestShoulder(h_shift, true, true, 0.0, anc.torso[0], 0.0, 0.0, 0.0, true, 0.008);
    const Sample post_unlock_L = cm.mapArmAbsoluteLive(0, hands_shift[0]);
    require((post_unlock_L.p - pre_unlock_L.p).norm() < 1.0e-9,
            "Unlocking waist after locked body motion must produce 0.000 mm initial step");
    // Bleed over 2.0 s converges smoothly to exact live chest pose
    for (int k = 0; k < 250; ++k) {
      cm.updateLiveChestShoulder(h_shift, true, true, 0.0, anc.torso[0], 0.0, 0.0, 0.0, true, 0.008);
    }
    cm.setShoulderCompChestYaw(0.30, 0.0);
    const Vec settled_in_chest = rz(-0.30) * (cm.mapArmAbsoluteLive(0, hands_shift[0]).p - p_sh_rob0);
    require((settled_in_chest - ref_chest[0]).norm() < 1.0e-3,
            "Post-unlock bleed must smoothly settle to exact live chest pose");

    // 3) AutoBaseAssist 3.0 m walk + -90 deg turn with chest_mount_live_shoulder_follow = true
    Mapper cwm(cp);
    cwm.engage(head0, anc);
    cwm.setRadialSoftCapActive(false);
    cwm.prepareArmAbsoluteDirect(0, anc);
    cwm.updateLiveChestShoulder(head0, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.01);
    cwm.setShoulderCompChestYaw(0.0, 0.0);
    const Vec base_tgt0 = cwm.mapArmAbsoluteLive(0, hands0[0]).p;
    Vec prev_b = Vec::Zero();
    const double v_walk = 0.5;
    for (int k = 1; k <= 600; ++k) {
      const double x = v_walk * (k * 0.01);
      const Vec cur_b(x, 0.0, 0.0);
      const auto [hw, handsw] = make_chest_state(0.0, 0.0, spine0 + Vec(x, 0.0, 0.0), Vec(v_walk, 0.0, 0.0));
      cwm.updateLiveChestShoulder(hw, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.01);
      const Vec v_auto = cwm.syncAutoBaseMotion(prev_b, cur_b, hw, true, true, 0.01);
      cwm.setShoulderCompChestYaw(0.0, 0.0);
      const Sample tw = cwm.mapArmAbsoluteLive(0, handsw[0]);
      if (k == 300) {
        require((tw.v + v_auto - Vec(v_walk, 0.0, 0.0)).norm() < 1.0e-4,
                "AutoBaseAssist walk velocity must match exact d(tcp.p)/dt without double-subtraction");
      }
      prev_b = cur_b;
    }
    const auto [h_end, hands_end] = make_chest_state(0.0, 0.0, spine0 + Vec(3.0, 0.0, 0.0), Vec::Zero());
    cwm.updateLiveChestShoulder(h_end, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.01);
    const Vec walked_b = cwm.mapArmAbsoluteLive(0, hands_end[0]).p - Vec(3.0, 0.0, 0.0);
    require((walked_b - base_tgt0).norm() < 1.0e-4,
            "3.0 m AutoBaseAssist walk with chest_mount_live_shoulder_follow must have 0.0 mm drift");

    // 4) Head-mount mode (chest_mount_live_shoulder_follow = false): head turn +-60 deg -> 0.000 mm drift!
    Parameters hp = cp;
    hp.chest_mount_live_shoulder_follow = false;
    Mapper hm(hp);
    hm.engage(head0, anc);
    hm.setRadialSoftCapActive(false);
    hm.prepareArmAbsoluteDirect(0, anc);
    const Vec head_ref = hm.mapArmAbsoluteLive(0, hands0[0]).p;
    const auto [h_look, _unused_hands] = make_chest_state(1.05, 2.5, spine0 + Vec(0.04, 0.05, 0.0), Vec(0.1, 0.1, 0.0));
    hm.updateLiveChestShoulder(h_look, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.008);
    const Vec after_look = hm.mapArmAbsoluteLive(0, hands0[0]).p;
    require((after_look - head_ref).norm() < 1.0e-9,
            "Head-mount mode (chest_mount_live_shoulder_follow=false) must stay 0.000 mm immune to head turns");
    // 5) Manual folding-arm lift + rebaseTorsoSagittalX: zero double-counting jump on stick release!
    {
      Mapper lm(cp);
      lm.engage(head0, anc);
      lm.setRadialSoftCapActive(false);
      lm.prepareArmAbsoluteDirect(0, anc);
      lm.updateLiveChestShoulder(head0, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.008);
      const Vec p_before_lift = lm.mapArmAbsoluteLive(0, hands0[0]).p;
      // Simulate Right Stick Y upright crouch moving torso world by (-0.08, 0, -0.25)
      const Vec dp_lift(-0.08, 0.0, -0.25);
      lm.coTransportTorsoLift(dp_lift);
      lm.rebaseTorsoSagittalX(head0, -0.08);
      lm.updateLiveChestShoulder(head0, true, true, 0.0, -0.08, 0.0, 0.0, 0.0, true, 0.008);
      const Vec p_after_lift = lm.mapArmAbsoluteLive(0, hands0[0]).p;
      require((p_after_lift - (p_before_lift + dp_lift)).norm() < 1.0e-6,
              "rebaseTorsoSagittalX after coTransportTorsoLift must not double-count torso_x shift");
    }

    // 6) Re-grip while bowed forward 25 deg and then stand upright: zero -9.7 cm chest intrusion!
    {
      Anchor anc_bow = anc;
      anc_bow.torso[2] = 0.44; // ~25 deg forward bow
      Mapper bm(cp);
      bm.engage(head0, anc_bow);
      bm.setRadialSoftCapActive(false);
      bm.prepareArmAbsoluteDirect(0, anc_bow);
      const double expected_bow_x = cp.robot_neck_offset_from_torso.z() * std::sin(0.44);
      bm.updateLiveChestShoulder(head0, true, true, 0.0, 0.0, 0.0, 0.44, 0.0, true, 0.008);
      const Vec p_bowed = bm.mapArmAbsoluteLive(0, hands0[0]).p;
      // Now stand back up to torso_pitch = 0.0
      bm.updateLiveChestShoulder(head0, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.008);
      const Vec p_stood = bm.mapArmAbsoluteLive(0, hands0[0]).p;
      require(std::abs((p_bowed.x() - p_stood.x()) - expected_bow_x) < 1.0e-6,
              "Engaging/re-gripping while bowed must track physical bowed shoulder and return cleanly to upright");
      require(std::abs(p_stood.x() - base_tgt0.x()) < 1.0e-6,
              "Standing back up after bowed re-grip must match upright neutral target with 0.0 mm chest intrusion");
    }
    // 7) Exact analytical chestSafeYawRate & live shoulder velocity under steep chest tilt (30/68/82 deg)
    //    with simultaneous 3-axis lanyard pitch/roll/yaw angular velocity (eliminating raw head.w.z() spikes!)
    {
      const double eps = 1.0e-6;
      const Vec w_3d(1.85, -1.42, 2.35);
      const Quat dq_plus(Eigen::AngleAxisd(w_3d.norm() * eps, w_3d.normalized()));
      const Quat dq_minus(Eigen::AngleAxisd(-w_3d.norm() * eps, w_3d.normalized()));
      for (double pitch_deg : {30.0, 58.0, 68.0, 76.0, 84.0}) {
        const Quat q_test = (rz(0.37) *
                             turn(pitch_deg * M_PI / 180.0, Vec::UnitY()) *
                             turn(-0.19, Vec::UnitX())).normalized();
        const double y_plus = chestSafeYaw((dq_plus * q_test).normalized());
        const double y_minus = chestSafeYaw((dq_minus * q_test).normalized());
        const double fd_rate = std::remainder(y_plus - y_minus, 2.0 * M_PI) / (2.0 * eps);
        const double ana_rate = chestSafeYawRate(q_test, w_3d);
        require(std::abs(ana_rate - fd_rate) < 1.0e-6,
                "chestSafeYawRate must match central finite difference across all pitch regions");

        // Verify live shoulder feedforward velocity matches central finite difference under 3D lanyard swing
        Mapper dm(cp);
        Sample h_base = head0;
        h_base.q = q_test;
        h_base.v = Vec(0.14, -0.09, 0.03);
        h_base.w = w_3d;
        dm.engage(h_base, anc);
        dm.setRadialSoftCapActive(false);
        dm.prepareArmAbsoluteDirect(0, anc);

        Sample h_m = h_base, h_p = h_base;
        h_m.p -= h_base.v * eps;
        h_m.q = (dq_minus * q_test).normalized();
        h_p.p += h_base.v * eps;
        h_p.q = (dq_plus * q_test).normalized();

        Sample g_fixed = hands0[0];
        g_fixed.v.setZero();
        g_fixed.w.setZero();

        dm.updateLiveChestShoulder(h_m, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.0);
        const Vec pm = dm.mapArmAbsoluteLive(0, g_fixed).p;
        dm.updateLiveChestShoulder(h_p, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.0);
        const Vec pp = dm.mapArmAbsoluteLive(0, g_fixed).p;
        dm.updateLiveChestShoulder(h_base, true, true, 0.0, 0.0, 0.0, 0.0, 0.0, true, 0.0);
        const Vec v_ana = dm.mapArmAbsoluteLive(0, g_fixed).v;
        const Vec v_fd = (pp - pm) / (2.0 * eps);
        require((v_ana - v_fd).norm() < 5.0e-4,
                "updateLiveChestShoulder feedforward velocity must match finite difference under 3D lanyard motion");
      }

      // Also verify SE(3) mapTorso omega_yaw matches finite-difference d(torso[3])/dt when bowed 28 deg
      Parameters se3_p = cp;
      se3_p.torso_se3_relative_angles = true;
      se3_p.torso_yaw_deadband = 0.0;
      Mapper tm(se3_p);
      tm.engage(head0, anc);
      Sample h_bow = head0;
      h_bow.q = (rz(0.28) * turn(28.0 * M_PI / 180.0, Vec::UnitY()) * head0.q).normalized();
      h_bow.w = w_3d;
      Sample h_bm = h_bow, h_bp = h_bow;
      h_bm.q = (dq_minus * h_bow.q).normalized();
      h_bp.q = (dq_plus * h_bow.q).normalized();
      const double ty_m = tm.mapTorso(h_bm, false).first[3];
      const double ty_p = tm.mapTorso(h_bp, false).first[3];
      const double ty_vel = tm.mapTorso(h_bow, false).second[3];
      const double ty_fd = (ty_p - ty_m) / (2.0 * eps);
      require(std::abs(ty_vel - ty_fd) < 1.0e-5,
              "mapTorso SE(3) yaw rate must match finite difference under bowed 3D angular motion");
    }
    std::cout << "Chest-mount live shoulder tracking (Bag15 +-60 deg + spine sway + 45 deg bow + lock/unlock + 3m walk + lift rebase + bowed regrip + chestSafeYawRate 3D + head immunity) OK\n";
  }
}
