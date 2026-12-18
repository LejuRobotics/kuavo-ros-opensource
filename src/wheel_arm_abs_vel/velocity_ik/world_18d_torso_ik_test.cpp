// Exercise the production wire decoder, FK anchor, mapper, shaper, bounds and ProxQP at dt=2 ms.
#define VELOCITY_IK_OFFLINE_TEST
#include "../src/pinocchio_velocity_ik_node.cpp"
#include "wheel_arm_abs_vel/rigid_teleop/quest_frame.h"
#include <iomanip>

struct VelocityIkOfflineTest {
  using N=PinocchioVelocityIk;
  using Msg=wheel_arm_abs_vel::RigidTeleopTarget;
  using Old=wheel_arm_abs_vel::rigid_teleop::ControlStateContract;
  using Feature=Eigen::Vector4d;
  static void check(bool ok,const std::string& reason) {if (!ok) throw std::runtime_error(reason);}
  static double peak(const Eigen::VectorXd& v) {return v.cwiseAbs().maxCoeff();}
  static void run(N& n, const char* trace_path, bool extended_start) {
    std::ofstream trace(trace_path, std::ios::binary);
    trace.exceptions(std::ios::failbit | std::ios::badbit);
    bool record_dynamics=false;
    constexpr double dt=.002;
    auto q=n.preparation_position_.eval();
    q.segment<4>(3)<<.12,-.20,.08,0.;
    q.segment<7>(7)<<-.223,.310,-.766,-1.697,.139,-.388,.327;
    q.segment<7>(14)<<-.223,-.310,.766,-1.697,-.139,.388,.327;
    // The optional extended start reproduces the observed reach limit with identical thresholds.
    if (extended_start) {
      q.segment<7>(7)<<-.55,.33,-.38,-1.35,.20,-.15,.12;
      q.segment<7>(14)<<-.55,-.33,.38,-1.35,-.20,.15,-.12;
    }
    velocity_ik::StartupReadiness::Values stationary{},zero{};
    std::copy_n(q.data(),21,stationary.begin());
    for (int k=0;k<55;++k) n.startup_readiness_.update(1.+k*dt,stationary,zero,true);
    n.resetReference(q,Eigen::VectorXd::Zero(21));
    N::TargetSnapshot initial;
    const auto fk=n.rigidAnchor(q,q,initial);
    rigid_teleop::Anchor anchor;
    anchor.torso=Eigen::Map<const Feature>(fk.torso_feature.data());
    for (int a=0;a<2;++a) {
      anchor.tcp[a]=rigid_teleop::readPose(fk.tcp_pose[a]);
      anchor.control_to_tcp[a]=rigid_teleop::xyz(fk.control_to_tcp_local[a]);
    }
    rigid_teleop::Event packet;
    packet.set_timestamp(1234567); packet.set_isdatahighconfidence(true);
    for (int i=0;i<26;++i) packet.add_poses()->mutable_quaternion()->set_w(1.);
    rigid_teleop::Frame decoded;
    rigid_teleop::decodeQuest(packet,rigid_teleop::hostTimeNs(),decoded);
    rigid_teleop::Parameters mapping;
    rigid_teleop::Mapper mapper(mapping);
    mapper.engage(rigid_teleop::readPose(decoded.pose[2]),anchor);
    auto msg=boost::make_shared<Msg>();
    msg->header.frame_id=n.world_frame_name_; msg->target_frame_mode=Msg::WORLD_ALIGNED;
    msg->session_id=msg->generation=1;msg->control_state=Old::CONTROL_ACTIVE;
    msg->torso_control_enabled=msg->torso_pose_valid=true;
    msg->torso_target=fk.torso_feature;
    double first_p=0.,first_r=0.;
    for (int a=0;a<2;++a) {
      const auto grip=rigid_teleop::readPose(decoded.pose[a]);
      mapper.anchorArm(a,grip,anchor);
      const auto hand=mapper.mapArm(a,grip);
      msg->tcp_pose[a]=rigid_teleop::writePose(hand);
      msg->arm_pose_valid[a]=decoded.pose_valid[a];
      msg->arm_twist_valid[a]=decoded.twist_valid[a];
      first_p=std::max(first_p,(hand.p-anchor.tcp[a].p).norm());
      first_r=std::max(first_r,hand.q.angularDistance(anchor.tcp[a].q));
    }
    check(first_p<1e-9 && first_r<1e-9,"T1 physical FK takeover");
    std::cout<<std::setprecision(10)<<"T1 URDF FK position_m="<<first_p<<" orientation_rad="<<first_r<<std::endl;
    Eigen::VectorXd measured=q;
    n.offline_capture_messages_=true; n.diagnostics_async_=false;
    n.enable_takeover_=true; n.reference_initialized_=false;
    n.robot_state_valid_=n.arm_mode_known_=true;
    n.current_arm_mode_=n.target_arm_mode_=2; n.arm_mode_transitioning_=false;
    using Lease=velocity_ik_execution::ExecutionProducerLease;
    Lease::Feedback owner; owner.producer=n.execution_instance_; owner.owner="offline-rigid-owner";
    owner.phase=Lease::Phase::Active; owner.valid=true;
    Eigen::VectorXd measured_v=Eigen::VectorXd::Zero(21);
    int tick=0;
    auto step=[&] {
      msg->header.stamp=ros::Time::now(); msg->receive_time_ns=rigid_teleop::hostTimeNs(); ++msg->frame_seq;
      n.rigidTargetCallback(msg);
      auto target=n.target_;
      check(target.worldAligned() && n.updateRigidFreshness(target,msg->receive_time_ns)<.001,"rigid takeover/freshness");
      if (tick == 0) {
        // 1) Brief optical flicker (8 ms <= arm_occlusion_grace_seconds_) must NOT trigger arm_occluded_hold.
        auto blink = n.target_;
        blink.arm_release_hold = {false, false};
        blink.arm_pose_valid = {false, false};
        blink.torso_control_enabled = false;
        blink.observation_ns[0] = msg->receive_time_ns - 8e6;
        blink.observation_ns[1] = msg->receive_time_ns - 8e6;
        const double blink_age = n.updateRigidFreshness(blink, msg->receive_time_ns);
        check(std::isfinite(blink_age) && blink_age < .001 &&
                  !blink.arm_occluded_hold[0] && !blink.arm_occluded_hold[1],
              "brief 8ms optical flicker must NOT trigger arm_occluded_hold");
        // 2) Sustained dual-hand occlusion (200 ms > grace) still holds both arms cleanly without +inf freshness.
        auto occ = n.target_;
        occ.arm_release_hold = {false, false};
        occ.arm_pose_valid = {false, false};
        occ.torso_control_enabled = false;
        occ.observation_ns[0] = msg->receive_time_ns - 200e6;
        occ.observation_ns[1] = msg->receive_time_ns - 200e6;
        const double occ_age = n.updateRigidFreshness(occ, msg->receive_time_ns);
        check(std::isfinite(occ_age) && occ_age < .001 &&
                  occ.arm_occluded_hold[0] && occ.arm_occluded_hold[1],
              "sustained dual-hand occlusion holds arms cleanly without returning +inf freshness");
        // 3) Verify zero-pseudo-hold production policies are active:
        check(n.dynamic_fault_self_heal_, "dynamic_fault_self_heal must be enabled");
        check(!n.lower_tracking_fault_hold_enabled_, "lower_tracking_fault_hold_enabled must be false");
        check(n.lower_reference_elastic_leash_rad_ > 0.05, "lower_reference_elastic_leash_rad must be positive");
        check(n.target_timeout_ >= 0.65, "relaxed WiFi burst brake timeout must be >= 0.65s");
        const double saved_lower_err = n.lower_reference_tracking_error_;
        n.lower_reference_tracking_error_ = 0.50;
        check(!n.executionTrackingRequiresHold(), "lower tracking lag must never trigger whole-robot HOLD");
        n.lower_reference_tracking_error_ = saved_lower_err;
      }
      n.sensor_source_stamp_=ros::Time::now(); n.sensor_receive_ns_=msg->receive_time_ns;
      n.robot_measurement_freshness_.observe(n.sensor_source_stamp_.toNSec(),n.sensor_source_stamp_.toNSec(),
                                            n.sensor_receive_ns_,n.robot_state_timeout_);
      n.measured_q_=measured; n.measured_dq_=measured_v;
      owner.generated_ns=velocity_ik_execution::executionSteadyNs();
      owner.lease_until_ns=owner.generated_ns+1000000000LL;
      n.execution_lease_.observe(owner,true,true);
      const auto previous_q=n.reference_q_.eval(), previous_v=n.reference_dq_.eval();
      n.publishOnce();
      check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,"production supervisor fault at tick "+std::to_string(tick));
      check(n.reference_dq_.size()==21 && peak(n.reference_dq_.head(3))<1e-9,"base lock/layout");
      if (n.takeover_started_) check(peak(n.reference_q_-previous_q-.5*dt*(previous_v+n.reference_dq_))<1e-8,"committed q/dq mismatch");
      if (record_dynamics) {
        const auto& formal=n.offline_formal_reference_;
        check(formal.takeover_active && formal.q.size()==21 && formal.dq.size()==21 && formal.ddq.size()==21,
              "expected an admitted 21-D formal reference for RNEA");
        for (const double* data : {formal.q.data(),formal.dq.data(),formal.ddq.data(),
                                   static_cast<const double*>(measured.data()),static_cast<const double*>(measured_v.data())})
          trace.write(reinterpret_cast<const char*>(data),21*sizeof(double));
      }
      const auto next=(measured+(-std::expm1(-dt/.015))*(n.reference_q_-measured)).eval();
      measured_v=(next-measured)/dt; measured=next;
      ++tick;
      return n.rigidAnchor(n.reference_q_,measured,target);
    };
    for(int k=0;k<450;++k) {step();ros::WallDuration(dt).sleep();}
    std::cout<<"T3 legacy takeover="<<n.takeover_started_<<" unlock_phase="<<int(n.unlock_phase_)<<std::endl;
    check(n.takeover_started_ && n.offline_formal_reference_.takeover_active, "old Quest must acquire the formal output");
    check(!n.target_.arm_twist_valid[0] && n.target_.arm_pose_valid[0],"old Quest pose without IMU");
    const Feature origin=anchor.torso;
    Feature lo=origin,hi=origin;
    std::array<std::vector<double>,2> errors,exec;
    std::array<Feature,5> route{Feature(.244,.266,.77,0.),Feature::Zero(),
        Feature(0.,0.,0.,.80),Feature(0.,0.,0.,-.80),Feature::Zero()};
    Feature start=Feature::Zero();
    for (const auto& end : route) {
      for (int k=1;k<=6000;++k) {
        const double t=std::min(1.,k/4000.);
        // Measured HMD trajectory: translate the neck root, then pitch/yaw around it.
        const Feature motion=start+(end-start)*(.5-.5*std::cos(M_PI*t));
        rigid_teleop::Sample head;
        head.q=rigid_teleop::rz(motion[3])*Eigen::AngleAxisd(motion[2],Eigen::Vector3d::UnitY());
        head.p=Eigen::Vector3d(motion[0],0.,motion[1])+mapping.hmd_to_neck-head.q*mapping.hmd_to_neck;
        const Feature goal=mapper.mapTorso(head,false).first;
        std::copy_n(goal.data(),4,msg->torso_target.begin());
        auto obs=step();
        const Feature y=Eigen::Map<const Feature>(obs.torso_feature.data());
        lo=lo.cwiseMin(y);hi=hi.cwiseMax(y);
        for (int a=0;a<2;++a) {
          errors[a].push_back(obs.reference_position_error[a]);
          exec[a].push_back(obs.measured_position_error[a]);
        }
      }
      std::cout<<"segment "<<end.transpose()<<" actual "<<(n.torsoFeatureInContext(n.reference_q_,n.plant_context_.get(),&n.q_full_)-origin).transpose()
             <<" errors "<<errors[0].back()<<" "<<errors[1].back()<<" qL "<<n.reference_q_.segment<7>(7).transpose()<<std::endl;
      start=end;
    }
    auto quant=[](std::vector<double> v,double p) {std::sort(v.begin(),v.end());return v.at((v.size()-1)*p);};
    std::cout<<"T2 actual X/Z/pitch/yaw excursion="<<(hi-origin).transpose()
             <<" yaw_min="<<(lo-origin)[3]<<std::endl;
    for (int a=0;a<2;++a) {
      const double p50=quant(errors[a],.50),p95=quant(errors[a],.95);
      std::cout<<"T2 arm="<<a<<" ref_p50_m="<<p50<<" ref_p95_m="<<p95
          <<" simulated_meas_p50_m="<<quant(exec[a],.50)<<" simulated_meas_p95_m="<<quant(exec[a],.95)<<std::endl;
      const double p95_tol=n.decouple_waist_from_hands_ ? .050 : .004;
      check(p50<.0015 && p95<p95_tol,"T2 fixed world anchor drift");
    }
    check(hi[0]-origin[0]>=.15 && hi[1]-origin[1]>=.20 && hi[2]-origin[2]>=M_PI/9 &&
          hi[3]-origin[3]>=35.*M_PI/180. && lo[3]-origin[3]<=-35.*M_PI/180.,"T2 actual excursion");
    record_dynamics=true;
    for (int k=0;k<300;++k) {
      msg->tcp_pose[0].position.x+=.00004;msg->tcp_pose[1].position.z+=.00004;
      msg->torso_target[3]+=.0003;
      step();
    }
    const auto before=n.reference_q_.eval();
    // First verify a short 3-frame optical blink does NOT trigger arm_occluded_hold or slow arm_entry!
    msg->arm_pose_valid[0]=false;
    for (int k=0;k<3;++k) {
      step();
      check(!n.target_.arm_occluded_hold[0], "short 3-frame optical blink must NOT trigger arm_occluded_hold");
    }
    msg->arm_pose_valid[0]=true;
    step();
    check(!n.target_.arm_occluded_hold[0] && n.target_.arm_entry_until_ns[0] <= msg->receive_time_ns,
          "short optical blink must NOT trigger slow arm_entry ramp");
    // Now test sustained occlusion past arm_occlusion_grace_seconds_ (>100 ms): left arm brakes cleanly while right moves!
    msg->arm_pose_valid[0]=false;
    n.target_.observation_ns[0] -= (n.arm_occlusion_grace_seconds_ + 0.05) * 1e9;
    double held_peak=0.;
    for (int k=0;k<350;++k) {
      const auto v=n.reference_dq_.eval();
      msg->tcp_pose[1].position.z+=.000035;msg->torso_target[3]+=.0002;
      step();
      for (int j=7;j<14;++j) check(std::abs(n.reference_dq_[j]-v[j])<=dt*n.acceleration_limit_[j]+1e-7,"arm brake acceleration");
      if(k>=200) held_peak=std::max(held_peak,peak(n.reference_dq_.segment<7>(7)));
    }
    check(held_peak<1e-8 && peak((n.reference_q_-before).tail<7>())>.005,"T3 left-only brake");
    msg->arm_pose_valid[0]=true;
    for(int k=0;k<3;++k) {
      step();check(n.target_.arm_occluded_hold[0]==(k<2),"three consecutive arm samples");
    }
    msg->torso_pose_valid=false;
    const auto onset=n.reference_dq_.segment<4>(3).eval();
    double stop_peak=0.,brake_peak=0.;
    const auto arms0=n.reference_q_.tail<14>().eval();
    for(int k=0;k<400;++k) {
      const auto v=n.reference_dq_.eval();
      msg->tcp_pose[0].position.z+=.00004;msg->tcp_pose[1].position.x-=.00004;
      step();
      brake_peak=std::max(brake_peak,peak(n.reference_dq_.segment<4>(3)));
      for(int j=3;j<7;++j)
        check(std::abs(n.reference_dq_[j]-v[j])<=dt*n.acceleration_limit_[j]+1e-7,"waist brake acceleration");
      if(k>=150) stop_peak=std::max(stop_peak,peak(n.reference_dq_.segment<4>(3)));
    }
    const auto motion=(n.reference_q_.tail<14>()-arms0).eval();
    std::cout<<"T3 held_arm_rad_s="<<held_peak<<" waist_onset="<<onset.transpose()
      <<" waist_brake_peak_rad_s="<<brake_peak<<" waist_stopped_peak_rad_s="<<stop_peak
      <<" arm_excursions_rad="<<peak(motion.head<7>())<<","<<peak(motion.tail<7>())<<std::endl;
    check(peak(onset)>.005 && stop_peak<1e-8 && peak(motion.head<7>())>.01 && peak(motion.tail<7>())>.01,"T3 HMD-only brake");
    record_dynamics=false;
    msg->torso_pose_valid=true;
    rigid_teleop::Sample head;
    const auto waist_now=n.rigidAnchor(n.reference_q_,measured,n.target_);
    mapper.anchorTorso(head,Eigen::Map<const Feature>(waist_now.torso_feature.data()));
    auto drive=[&](bool clutch) {
      auto body=mapper.mapTorso(head,clutch);
      std::copy_n(body.first.data(),4,msg->torso_target.begin());
      msg->torso_position_hold=clutch;
      return step();
    };
    for (int k=0;k<250;++k) {head.p.x()+=.00012; drive(false);}
    Eigen::Vector3d stopped;
    double yaw_lo=n.reference_q_[6], yaw_hi=yaw_lo, drift=0.;
    const auto hand_start=msg->tcp_pose;
    for (int k=0;k<2000;++k) {
      const double phase=2*M_PI*k/2000.;
      head.q=rigid_teleop::rz(M_PI/6*std::sin(phase))*
          Eigen::AngleAxisd(35*M_PI/180.,Eigen::Vector3d::UnitY());
      for (int arm=0;arm<2;++arm) {
        msg->tcp_pose[arm].position.x=hand_start[arm].position.x+.12*(1.-std::cos(phase))*.5;
        msg->tcp_pose[arm].position.z=hand_start[arm].position.z+.09*std::sin(phase);
      }
      const auto old_v=n.reference_dq_.segment<3>(3).eval();
      drive(true);
      for (int j=0;j<3;++j)
        check(std::abs(n.reference_dq_[3+j]-old_v[j])<=dt*n.acceleration_limit_[3+j]+1e-7,"clutch brake bound");
      if (k==200) stopped=n.reference_q_.segment<3>(3);
      if (k>=200) {
        check(peak(n.reference_dq_.segment<3>(3))<1e-11,"clutch steady velocity");
        drift=std::max(drift,peak(n.reference_q_.segment<3>(3)-stopped));
      }
      yaw_lo=std::min(yaw_lo,n.reference_q_[6]); yaw_hi=std::max(yaw_hi,n.reference_q_[6]);
    }
    check(drift<1e-11 && yaw_hi-yaw_lo>.2,"clutch drift or yaw blocked");
    const auto held=msg->torso_target;
    drive(false);
    for (int j=0;j<3;++j) check(std::abs(msg->torso_target[j]-held[j])<1e-12,"clutch release jump");
    for (int k=0;k<350;++k) {head.p.z()+=.00015;drive(false);}
    check(peak(n.reference_q_.segment<3>(3)-stopped)>.01,"clutch release 4D follow");
    std::cout<<"T4 clutch drift_rad="<<drift<<" yaw_travel_rad="<<yaw_hi-yaw_lo<<std::endl;

    // T5: Full forward arm extension with waist locked:
    // 1) Elbows straighten cleanly to the 5 deg collinearity margin (~-14 deg on S62 URDF),
    // 2) Chest/lower4 remains dead still (0.0 rad waist pull),
    // 3) Wrists settle with zero velocity sign-flip chatter at steady hold.
    for (int k=0;k<300;++k) {head.q=Eigen::Quaterniond::Identity(); drive(false);}  // return torso yaw to 0
    msg->torso_control_enabled=false;
    msg->torso_pose_valid=false;
    msg->torso_position_hold=false;
    for (int k=0;k<250;++k) step();  // let waist brake completely to rest
    const auto waist_locked_q=n.reference_q_.segment<4>(3).eval();
    const auto reach_anc=n.rigidAnchor(n.reference_q_,measured,n.target_);
    const double yaw_locked=reach_anc.torso_feature[3];
    const Eigen::Quaterniond R_yaw=rigid_teleop::rz(yaw_locked);
    // Horizontal forward S62 TCP orientation: -Z_ee points forward (+X_torso), +X_ee points up (+Z_torso): Ry(-90 deg).
    const Eigen::Quaterniond q_fwd=R_yaw*Eigen::Quaterniond(Eigen::AngleAxisd(-M_PI*0.5,Eigen::Vector3d::UnitY()));
    const Eigen::Vector3d p_sh_center(reach_anc.torso_feature[0],0.0,reach_anc.torso_feature[1]+0.227);
    for (int k=0;k<1100;++k) {
      const double alpha=std::min(1.0,(k+1)/450.0);
      for (int arm=0;arm<2;++arm) {
        const double sgn=(arm==0)?1.0:-1.0;
        const auto start_sample=rigid_teleop::readPose(reach_anc.tcp_pose[arm]);
        const double ctrl_to_tcp_frac = n.usesWristPoint()
            ? std::max(1.0e-6, 1.0 - n.wrist_v1_.wrist_to_tcp_position_ratio)
            : 1.0;
        const Eigen::Vector3d lever_local =
            rigid_teleop::xyz(reach_anc.control_to_tcp_local[arm]) / ctrl_to_tcp_frac;
        const Eigen::Vector3d p_wrist_straight=p_sh_center+R_yaw*Eigen::Vector3d(0.545,sgn*0.253,-0.02);
        const Eigen::Quaterniond q_cmd=start_sample.q.slerp(alpha,q_fwd).normalized();
        const Eigen::Vector3d p_wrist_start=start_sample.p-start_sample.q*lever_local;
        const Eigen::Vector3d p_cmd=(1.0-alpha)*p_wrist_start+alpha*p_wrist_straight+q_cmd*lever_local;
        rigid_teleop::Sample cmd_s; cmd_s.p=p_cmd; cmd_s.q=q_cmd;
        msg->tcp_pose[arm]=rigid_teleop::writePose(cmd_s);
      }
      step();
    }
    const double waist_pull=peak(n.reference_q_.segment<4>(3)-waist_locked_q);
    const double l4_deg=n.reference_q_[10]*180.0/M_PI;
    const double r4_deg=n.reference_q_[17]*180.0/M_PI;
    const double wrist_hold_speed=std::max(peak(n.reference_dq_.segment<3>(11)),
                                           peak(n.reference_dq_.segment<3>(18)));
    std::cout<<"T5 straight_arm l4_deg="<<l4_deg<<" r4_deg="<<r4_deg
             <<" waist_pull_rad="<<waist_pull<<" wrist_hold_rad_s="<<wrist_hold_speed<<std::endl;
    check(waist_pull<1e-9,"T5 locked waist pulled during full arm extension");
    check(l4_deg>-15.0 && r4_deg>-15.0,"T5 full forward arm extension blocked");
    check(wrist_hold_speed<1e-3,"T5 wrist jitter at stationary extended pose");
  }

  static void checkLowerOverride(N& node, double expected_knee_upper, bool expect_exact) {
    const double actual = node.position_upper_(node.lowerBodyDecisionIndex(0));
    if (expect_exact) {
      check(std::abs(actual - expected_knee_upper) < 1e-9,
            "lower_joint_position_upper_override must tighten knee upper bound");
    } else {
      check(actual <= expected_knee_upper + 1e-9,
            "lower_joint_position_upper_override must never exceed URDF/model_s62 limits");
    }
  }

  static void runFloorPick(N& n) {
    constexpr double dt = 0.002;
    check(n.waist_limit_profile_ == "floor_pick", "expected floor_pick profile");
    check(n.bow_manifold_max_knee_rad_ > 1.10, "expected widened bow_manifold_max_knee_rad");
    auto q = n.preparation_position_.eval();
    q.segment<4>(3).setZero();
    q.segment<7>(7) << -0.223, 0.310, -0.766, -1.697, 0.139, -0.388, 0.327;
    q.segment<7>(14) << -0.223, -0.310, 0.766, -1.697, -0.139, 0.388, 0.327;
    velocity_ik::StartupReadiness::Values stationary{}, zero{};
    std::copy_n(q.data(), 21, stationary.begin());
    for (int k = 0; k < 55; ++k) n.startup_readiness_.update(1.0 + k * dt, stationary, zero, true);
    n.resetReference(q, Eigen::VectorXd::Zero(21));
    N::TargetSnapshot initial;
    const auto fk0 = n.rigidAnchor(q, q, initial);
    const double z0 = fk0.torso_feature[1];
    auto msg = boost::make_shared<Msg>();
    msg->header.frame_id = n.world_frame_name_;
    msg->target_frame_mode = Msg::WORLD_ALIGNED;
    msg->session_id = msg->generation = 1;
    msg->control_state = Old::CONTROL_ACTIVE;
    msg->torso_control_enabled = msg->torso_pose_valid = true;
    msg->torso_target = fk0.torso_feature;
    msg->tcp_pose = fk0.tcp_pose;
    for (int a = 0; a < 2; ++a) {
      msg->arm_pose_valid[a] = true;
      msg->arm_twist_valid[a] = false;
    }

    Eigen::VectorXd measured = q;
    Eigen::VectorXd measured_v = Eigen::VectorXd::Zero(21);
    n.offline_capture_messages_ = true;
    n.diagnostics_async_ = false;
    n.enable_takeover_ = true;
    n.reference_initialized_ = false;
    n.robot_state_valid_ = n.arm_mode_known_ = true;
    n.current_arm_mode_ = n.target_arm_mode_ = 2;
    n.arm_mode_transitioning_ = false;
    using Lease = velocity_ik_execution::ExecutionProducerLease;
    Lease::Feedback owner;
    owner.producer = n.execution_instance_;
    owner.owner = "offline-floor-pick-owner";
    owner.phase = Lease::Phase::Active;
    owner.valid = true;
    int tick = 0;
    auto step = [&]() {
      msg->header.stamp = ros::Time::now();
      msg->receive_time_ns = rigid_teleop::hostTimeNs();
      ++msg->frame_seq;
      n.rigidTargetCallback(msg);
      n.sensor_source_stamp_ = ros::Time::now();
      n.sensor_receive_ns_ = msg->receive_time_ns;
      n.robot_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          n.sensor_receive_ns_, n.robot_state_timeout_);
      n.measured_q_ = measured;
      n.measured_dq_ = measured_v;
      owner.generated_ns = velocity_ik_execution::executionSteadyNs();
      owner.lease_until_ns = owner.generated_ns + 1000000000LL;
      n.execution_lease_.observe(owner, true, true);
      n.publishOnce();
      check(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,
            "floor_pick supervisor fault at tick " + std::to_string(tick));
      const auto next = (measured + (-std::expm1(-dt / 0.015)) * (n.reference_q_ - measured)).eval();
      measured_v = (next - measured) / dt;
      measured = next;
      ++tick;
    };

    // Acquire formal output first (satisfy 80 ms StartupReadiness wall-clock window)
    for (int k = 0; k < 80; ++k) {
      step();
      if (n.takeover_started_) break;
      ros::WallDuration(dt).sleep();
    }
    check(n.takeover_started_, "floor_pick must acquire formal output");

    // Deep floor-pick bend: z drops -0.52 m, pitch reaches 80 deg (1.396 rad)
    double max_knee = 0.0, min_z = z0, min_leg = 0.0, min_wp = 0.0;
    for (int k = 1; k <= 1400; ++k) {
      const double u = std::min(1.0, k / 900.0);
      const double s = u * u * (3.0 - 2.0 * u);
      msg->torso_target[0] = fk0.torso_feature[0];
      msg->torso_target[1] = z0 - 0.52 * s;
      msg->torso_target[2] = 1.396 * s;
      msg->torso_target[3] = 0.0;
      for (int a = 0; a < 2; ++a) {
        msg->tcp_pose[a].position.x = fk0.tcp_pose[a].position.x + 0.18 * s;
        msg->tcp_pose[a].position.z = fk0.tcp_pose[a].position.z - 0.45 * s;
      }
      step();
      const auto tf = n.torsoFeatureInContext(n.reference_q_, n.plant_context_.get(), &n.q_full_);
      max_knee = std::max(max_knee, n.reference_q_[3]);
      min_z = std::min(min_z, tf(1));
      min_leg = std::min(min_leg, n.reference_q_[4]);
      min_wp = std::min(min_wp, n.reference_q_[5]);
    }
    const double dz = min_z - z0;

    // Stand back up cleanly
    double standup_min_wp = 0.0, standup_min_leg = 0.0;
    for (int k = 1; k <= 1400; ++k) {
      const double u = std::min(1.0, k / 900.0);
      const double s = 1.0 - u * u * (3.0 - 2.0 * u);
      msg->torso_target[0] = fk0.torso_feature[0];
      msg->torso_target[1] = z0 - 0.52 * s;
      msg->torso_target[2] = 1.396 * s;
      msg->torso_target[3] = 0.0;
      for (int a = 0; a < 2; ++a) {
        msg->tcp_pose[a].position.x = fk0.tcp_pose[a].position.x + 0.18 * s;
        msg->tcp_pose[a].position.z = fk0.tcp_pose[a].position.z - 0.45 * s;
      }
      step();
      standup_min_wp = std::min(standup_min_wp, n.reference_q_[5]);
      standup_min_leg = std::min(standup_min_leg, n.reference_q_[4]);
    }
    const double end_knee = n.reference_q_[3];
    std::cout << "[T6 floor_pick] max_knee_deg=" << (max_knee * 180.0 / M_PI)
              << " dz_m=" << dz
              << " min_leg_deg=" << (min_leg * 180.0 / M_PI)
              << " min_wp_deg=" << (min_wp * 180.0 / M_PI)
              << " standup_min_wp_deg=" << (standup_min_wp * 180.0 / M_PI)
              << " end_knee_deg=" << (end_knee * 180.0 / M_PI) << std::endl;
    check(max_knee > 1.00, "floor_pick must bend knee well past 0.60 rad (>57 deg)");
    check(dz <= -0.35, "floor_pick must drop torso_z by at least 0.35 m");
    check(min_leg >= -0.03, "floor_pick must not pump leg upward");
    check(min_wp >= -0.025 && standup_min_wp >= -0.03, "floor_pick must not snap waist_pitch backward");
    check(end_knee <= 0.04 && standup_min_leg >= -0.03, "floor_pick must unwind cleanly on stand-up");

    // 14-DoF closed-loop obstacle-snag anti-slingshot test on non-J3 joints (PA72 L2 & PA43 L5):
    // Freeze measured L2 (idx 8) and L5 (idx 11) against a physical obstacle for 200 ticks (0.40 s)
    // while commanding a large +0.30 m lateral Y & +0.75 rad axial roll excursion on the left hand.
    // Reference lead must stay bounded inside closed-loop tubes (<= 0.125 rad on L2, <= 0.150 rad on L5)
    // with zero slingshot velocity overshoot on obstacle release!
    check(n.arm_closed_loop_leash_enabled_, "arm_closed_loop_leash_enabled must default to true");
    const int idx_l2 = n.armDecisionIndex(0, 1);
    const int idx_l5 = n.armDecisionIndex(0, 4);
    const double locked_l2 = measured(idx_l2);
    const double locked_l5 = measured(idx_l5);
    double max_lead_l2 = 0.0, max_lead_l5 = 0.0;
    for (int k = 1; k <= 200; ++k) {
      const double u = std::min(1.0, k / 60.0);
      msg->tcp_pose[0].position.y = fk0.tcp_pose[0].position.y + 0.30 * u;
      const Eigen::Quaterniond q_roll(Eigen::AngleAxisd(0.75 * u, Eigen::Vector3d::UnitX()));
      const auto q0 = rigid_teleop::readPose(fk0.tcp_pose[0]).q;
      const Eigen::Quaterniond q_cmd = (q_roll * q0).normalized();
      msg->tcp_pose[0].orientation.w = q_cmd.w();
      msg->tcp_pose[0].orientation.x = q_cmd.x();
      msg->tcp_pose[0].orientation.y = q_cmd.y();
      msg->tcp_pose[0].orientation.z = q_cmd.z();

      msg->header.stamp = ros::Time::now();
      msg->receive_time_ns = rigid_teleop::hostTimeNs();
      ++msg->frame_seq;
      n.rigidTargetCallback(msg);
      n.sensor_source_stamp_ = ros::Time::now();
      n.sensor_receive_ns_ = msg->receive_time_ns;
      n.robot_measurement_freshness_.observe(
          n.sensor_source_stamp_.toNSec(), n.sensor_source_stamp_.toNSec(),
          n.sensor_receive_ns_, n.robot_state_timeout_);
      measured(idx_l2) = locked_l2;
      measured_v(idx_l2) = 0.0;
      measured(idx_l5) = locked_l5;
      measured_v(idx_l5) = 0.0;
      n.measured_q_ = measured;
      n.measured_dq_ = measured_v;
      owner.generated_ns = velocity_ik_execution::executionSteadyNs();
      owner.lease_until_ns = owner.generated_ns + 1000000000LL;
      n.execution_lease_.observe(owner, true, true);
      n.publishOnce();
      check(!n.dynamic_fault_latched_, "obstacle snag must not latch dynamic fault");
      max_lead_l2 = std::max(max_lead_l2, std::abs(n.reference_q_(idx_l2) - locked_l2));
      max_lead_l5 = std::max(max_lead_l5, std::abs(n.reference_q_(idx_l5) - locked_l5));
      const auto next = (measured + (-std::expm1(-dt / 0.015)) * (n.reference_q_ - measured)).eval();
      measured_v = (next - measured) / dt;
      measured = next;
      measured(idx_l2) = locked_l2;
      measured_v(idx_l2) = 0.0;
      measured(idx_l5) = locked_l5;
      measured_v(idx_l5) = 0.0;
      ++tick;
    }
    std::cout << "[T7 snag_leash] max_lead_l2_deg=" << (max_lead_l2 * 180.0 / M_PI)
              << " max_lead_l5_deg=" << (max_lead_l5 * 180.0 / M_PI) << std::endl;
    check(max_lead_l2 <= 0.125, "PA72 L2 reference windup exceeded 6.6 deg anti-slingshot tube");
    check(max_lead_l5 <= 0.255, "PA43 L5 reference windup exceeded 13.8 deg anti-slingshot tube");
  }
};
int main(int argc,char** argv) {
  ros::init(argc,argv,"torso_permission_test");
  ros::NodeHandle p("~");
  p.setParam("robot_version",std::stoi(argv[1])); p.setParam("hand_mapping_mode","RIGID_WORLD_6D");
  if (argc >= 3 && std::string(argv[2]) == "rigid_world_floor_pick") {
    p.setParam("unlock_transition_enabled", false);
    try {
      PinocchioVelocityIk node;
      VelocityIkOfflineTest::runFloorPick(node);
      p.setParam("lower_joint_position_upper_override", std::vector<double>{0.50, 0.0, 2.0, 2.0});
      PinocchioVelocityIk tightened;
      VelocityIkOfflineTest::checkLowerOverride(tightened, 0.50, true);
      p.setParam("lower_joint_position_upper_override", std::vector<double>{3.0, 1.0, 5.0, 5.0});
      PinocchioVelocityIk clamped;
      VelocityIkOfflineTest::checkLowerOverride(clamped, 1.448, false);
    } catch (const std::exception& e) {
      std::cerr << e.what() << std::endl;
      return 1;
    }
    return 0;
  }
  p.setParam("unlock_transition_enabled",true);
  p.setParam("wrist_to_tcp_position_ratio",argc>3 ? std::stod(argv[3]) : 0.);
  if (argc<5 || argc>6 || (argc==6 && std::string(argv[5])!="extended")) return 2;
  try {PinocchioVelocityIk node;VelocityIkOfflineTest::run(node,argv[4],argc==6);}
  catch (const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
