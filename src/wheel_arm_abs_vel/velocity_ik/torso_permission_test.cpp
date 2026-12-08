// Production callback, publishOnce and QP with ideal feedback; no robot transport.
#define VELOCITY_IK_OFFLINE_TEST
#include "../src/pinocchio_velocity_ik_node.cpp"
#include <iostream>
#include <type_traits>
#include <ros/callback_queue.h>
#include <ros/serialization.h>
struct VelocityIkOfflineTest {
 using Node=PinocchioVelocityIk;
 using Msg=wheel_arm_abs_vel::TeleopTcpTarget;
 static void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
 static double lowerMax(Node& n,const Eigen::VectorXd& x){double e=0.;for(int i:n.dof_layout_.decisionIndices(DofGroup::kLowerBody))e=std::max(e,std::abs(x(i)));return e;}
 static double armMax(Node& n,const Eigen::VectorXd& x){double e=0.;for(int arm=0;arm<2;++arm)for(int j=0;j<7;++j)e=std::max(e,std::abs(x(n.armDecisionIndex(arm,j))));return e;}
 template<class M> static boost::shared_ptr<M> readBagMessage(std::ifstream& input) {
  uint32_t size=0;input.read(reinterpret_cast<char*>(&size),sizeof(size));
  require(input && size>0 && size<1000000,"bad offline bag message length");
  std::vector<uint8_t> bytes(size);input.read(reinterpret_cast<char*>(bytes.data()),size);
  require(bool(input),"truncated offline bag message");
  // Old raw target fixtures ended just before the trailing knee_leg_hold flag.
  const bool is_target = std::is_same<M, Msg>::value;
  if (is_target) bytes.push_back(0);
  ros::serialization::IStream stream(bytes.data(),bytes.size());
  auto message=boost::make_shared<M>();ros::serialization::deserialize(stream,*message);
  require(stream.getLength() <= (is_target ? 1u : 0u), "unexpected offline message length");
  return message;
 }
 static void replayBag(Node& n,const std::string& path,double lag) {
  std::ifstream input(path,std::ios::binary);
  auto sensor=readBagMessage<kuavo_msgs::sensorsData>(input);
  std::vector<std::pair<double,Msg::Ptr>> frames;double time;
  while(input.read(reinterpret_cast<char*>(&time),sizeof(time)))
   frames.emplace_back(time,readBagMessage<Msg>(input));
  require(!frames.empty() && n.enable_takeover_,"empty replay or disabled reference authority");
  sensor->header.stamp=ros::Time::now();n.robotStateCallback(sensor);
  require(n.robot_state_valid_,"invalid recorded sensor state");
  n.reference_q_=n.measured_q_.cwiseMax(n.position_lower_).cwiseMin(n.position_upper_);
  n.reference_dq_.setZero();n.reference_ddq_.setZero();
  for(int a=0;a<2;++a)for(int j=0;j<7;++j)
   n.preparation_position_[n.armDecisionIndex(a,j)]=j==0?.2618:j==3?-.5236:0.;
  n.reference_initialized_=n.takeover_started_=n.arm_mode_known_=n.base_state_valid_=true;
  n.current_arm_mode_=n.target_arm_mode_=2;n.arm_mode_transitioning_=false;n.session_anchor_.valid=true;
  n.offline_capture_messages_=true;n.diagnostics_async_=false;n.publish_input_debug_=false;
  using Lease=velocity_ik_execution::ExecutionProducerLease;
  Lease::Feedback lease;lease.producer=n.execution_instance_;lease.owner="private-bag-replay";
  lease.valid=true;lease.phase=Lease::Phase::Active;
  DecisionVector feedback=n.reference_q_.eval(),feedback_v=n.reference_dq_.eval();
  const auto start=std::chrono::steady_clock::now();size_t frame=0;
  const auto initial=n.reference_q_.eval();
  auto frozen_min=initial,frozen_max=initial;
  bool sampled_frozen=false;int completed_returns=0;bool last_prepared=false;
  const std::string csv=path+".lag"+std::to_string(lag)+".csv";
  std::ofstream output(csv);output<<std::setprecision(12);
  output<<"time,phase,return_phase,prepared,session,generation,max_arm_speed,max_arm_delta,model_gap_m\n";
  for(int k=0;k<=std::ceil(frames.back().first/n.dt_);++k) {
   const double seconds=k*n.dt_;
   std::this_thread::sleep_until(start+std::chrono::microseconds(2000*k));
   const auto now=ros::Time::now();const auto ns=n.monotonicNs();
   n.measured_q_=feedback;n.measured_dq_=feedback_v;n.sensor_source_stamp_=now;n.sensor_receive_ns_=ns;
   n.robot_measurement_freshness_.observe(now.toNSec(),now.toNSec(),ns,n.robot_state_timeout_);
   n.base_measurement_freshness_.observe(now.toNSec(),now.toNSec(),ns,n.base_state_timeout_);
   lease.generated_ns=velocity_ik_execution::executionSteadyNs();lease.lease_until_ns=lease.generated_ns+1000000000LL;
   n.execution_lease_.observe(lease,true,true);
   while(frame<frames.size() && frames[frame].first<=seconds) {
    auto message=frames[frame++].second;
    const auto processing=message->mapper_publish_stamp-message->mapper_receive_stamp;
    message->mapper_publish_stamp=now;message->mapper_receive_stamp=now-processing;n.targetCallback(message);
   }
   const auto old_q=n.reference_q_.eval(),old_v=n.reference_dq_.eval();n.publishOnce();
   require(!n.dynamic_fault_latched_ && !n.reference_tracking_fault_latched_,"fault during bag replay");
   require(maxAbs(n.reference_q_-old_q-.001*(old_v+n.reference_dq_))<1e-8,"bag replay integration mismatch");
   if(seconds>=1.2 && seconds<=12.8) {
    if(!sampled_frozen){frozen_min=frozen_max=n.reference_q_;sampled_frozen=true;}
    frozen_min=frozen_min.cwiseMin(n.reference_q_);frozen_max=frozen_max.cwiseMax(n.reference_q_);
   }
   if(n.preparation_complete_ && !last_prepared)++completed_returns;
   last_prepared=n.preparation_complete_;
   if(lag>0.) {
    const auto next=(feedback+(-std::expm1(-n.dt_/lag))*(n.reference_q_-feedback)).eval();
    feedback_v=(next-feedback)/n.dt_;feedback=next;
   } else {feedback=n.reference_q_;feedback_v=n.reference_dq_;}
   if(k%2==0) {
    n.setPlantDecisionPositions(n.reference_q_);std::array<std::array<double,7>,2> zero{};
    const double gap=n.unlock_geometry_.clearance(*n.plant_,*n.plant_context_,n.torso_frame_name_,zero);
    output<<seconds<<','<<int(n.unlock_phase_)<<','<<int(n.return_phase_)<<','<<n.preparation_complete_<<','
          <<n.target_.session_id<<','<<n.target_.generation<<','<<n.maxArmAbs(n.reference_dq_)<<','
          <<n.maxArmAbs(n.reference_q_-initial)<<','<<gap<<'\n';
   }
  }
  const double range=n.maxArmAbs(frozen_max-frozen_min);
  require(sampled_frozen && range>.01,"recorded frozen interval still has no arm motion");
  std::cout<<"PASS BAG_REPLAY frames="<<frame<<" lag="<<lag<<" formerly_frozen_joint_range_rad="
           <<range<<" completed_returns="<<completed_returns<<" csv="<<csv<<'\n';
 }
 static void boundarySeams(Node& n){
  for(int index=0;index<n.decisionDofCount();++index) {
   if(n.isDecisionGroup(index,DofGroup::kBase))continue;
   for(bool upper:{false,true}) {
    Node::SolverRequest r;r.reference_q=n.preparation_position_;
    r.reference_dq=Eigen::VectorXd::Zero(n.decisionDofCount());r.reference_ddq=r.reference_dq;
    r.cycle_dt=.002;r.lower_joint_recruitment.fill(0.);r.lower_body_recruitment=0.;
    r.target.arm_hold=true;
    r.reference_q(index)=(upper?n.position_upper_(index):n.position_lower_(index))+(upper?1.:-1.)*1e-11;
    r.reference_dq(index)=(upper?1.:-1.)*5e-10;
    Eigen::VectorXd lo,hi;
    require(n.calculatePositionVelocityBounds(r,false,&lo,&hi),"numerical endpoint seam prevents lock");
    const auto bounds=n.calculateHardBounds(r);
    require(bounds.valid,"numerical endpoint seam prevents hard hold");
    require(std::abs(bounds.lower(index))<1e-8 && std::abs(bounds.upper(index))<1e-8,"seam introduced motion");
    r.reference_q(index)=(upper?n.position_upper_(index):n.position_lower_(index))+(upper?1.:-1.)*1e-5;
    require(!n.calculatePositionVelocityBounds(r,false,&lo,&hi),"material boundary violation silently accepted");
   }
  }
  std::cout<<"PASS arm/lower boundary numerical seams and material overrun rejection\n";
 }
 // Exercise the QP with nonzero error and feedforward even on the held axes.
 // An integration test on a correctly clamped target alone cannot detect a nonzero held row.
 static void checkTorsoTaskRows(Node& n) {
   const int dof = n.decisionDofCount();
   Node::SolverRequest request;
   auto& intent = request.target.body_intent;
   intent.torso_valid = true;
   const Eigen::Vector3d mismatch(.15, .20, .09);
   intent.desired_torso_feature = n.torsoFeatureInContext(n.reference_q_, n.capture_context_.get(), &n.capture_q_full_);
   intent.desired_torso_feature.tail<3>() += mismatch;
   intent.desired_torso_velocity.tail<3>().setConstant(.1);
   request.input_budget = request.acquisition_blend = 1.;
   for (bool position_hold : {false, true}) {
     for (bool knee_hold : {false, true}) {
       request.target.torso_position_hold = position_hold;
       request.target.knee_leg_hold = knee_hold;
       DecisionMatrix jacobian, hessian = DecisionMatrix::Zero(dof, dof);
       DecisionVector velocity, gradient = DecisionVector::Zero(dof);
       bool root_active;
       double error, base_error;
       require(n.calculateBodyTaskTerms(request, n.reference_q_, &jacobian, &velocity, &hessian,
                                        &gradient, &error, &base_error, &root_active), "invalid torso task");
       Eigen::Vector3d expected = mismatch;
       if (position_hold || knee_hold) expected(0) = 0.;
       if (position_hold) expected(1) = 0.;
       for (int axis = 0; axis < 3; ++axis) {
         const bool active = expected(axis) != 0.;
         require((jacobian.row(axis).norm() > 1.e-12) == active &&
                 (std::abs(velocity(axis)) > 1.e-12) == active, "incorrect Jacobian or velocity clutch");
       }
       require(std::abs(error - expected.norm()) < 1.e-12, "torso error included a held task axis");
     }
   }
 }
 static void run(Node& n,const std::string& scenario){
  n.reference_q_=n.preparation_position_;n.reference_dq_.setZero();n.reference_ddq_.setZero();
  // Locked means current pose, not the configured ready pose.
  const int knee=n.lowerBodyDecisionIndex(1);
  n.reference_q_(knee)=std::clamp(n.reference_q_(knee)+.03,n.joint_safe_lower_(knee),n.joint_safe_upper_(knee));
  if (scenario == "knee_leg_lock") {
    n.reference_q_(n.lowerBodyDecisionIndex(0)) = .18;
    n.reference_q_(n.lowerBodyDecisionIndex(1)) = -.38;
    n.reference_q_(n.lowerBodyDecisionIndex(2)) = .20;
  }
  const bool full_reset=scenario.rfind("reset_",0)==0;
  if(full_reset) {
   for(int i:n.dof_layout_.decisionIndices(DofGroup::kLowerBody)) {
    const double direction=n.preparation_position_(i)+.04<n.joint_safe_upper_(i)?1.:-1.;
    n.reference_q_(i)=n.preparation_position_(i)+direction*.04;
   }
   for(int arm=0;arm<2;++arm) {
    const int i=n.armDecisionIndex(arm,1);
    n.reference_q_(i)=std::clamp(n.reference_q_(i)+.08,n.joint_safe_lower_(i),n.joint_safe_upper_(i));
   }
  }
  n.reference_initialized_=n.takeover_started_=n.enable_takeover_=true;
  n.robot_state_valid_=n.arm_mode_known_=true;n.current_arm_mode_=n.target_arm_mode_=2;n.arm_mode_transitioning_=false;
  n.session_anchor_.valid=true;n.session_anchor_.session_id=1;n.session_anchor_.generation=1;n.session_anchor_.base_coordinate_epoch=0;
  if(scenario=="tracking_lag") {
   // Reproduce the right-elbow command/feedback gap from the 18:56 bag.
   // The fixture has no hardware transport and never enables a motor.
   using Phase=Node::UnlockPhase;
   const int elbow=n.armDecisionIndex(1,3);
   n.reference_q_[elbow]=-2.400351035323815;
   auto measured=n.reference_q_.eval();measured[elbow]=-2.271305822813991;
   const auto zero=DecisionVector::Zero(n.decisionDofCount()).eval();
   const auto original_q=n.reference_q_.eval();
   require(n.maxArmAbs(measured-n.reference_q_)>.10,"fixture lost the recorded tracking error");
   auto raw=n.target_,live=raw;live.arm_target_torso_relative=true;
   n.unlock_key_valid_=true;n.unlock_session_=raw.session_id;n.unlock_generation_=raw.generation;
   n.unlock_epoch_=raw.body.coordinate_epoch;n.unlock_base_epoch_=0;
   n.unlock_arm_operation_seq_=raw.arm_operation_seq;n.ready_follow_guard_=false;
   n.unlock_total_elapsed_=0.;n.unlock_elapsed_=.1;
   n.unlock_plan_.valid=true;n.unlock_plan_.points={n.reference_q_,n.reference_q_};
   n.unlock_plan_.points.back()[elbow]+=.05;n.unlock_plan_.durations={1.};
   n.unlock_phase_=Phase::Executing;
   n.updateUnlockLifecycle(raw,live,0,true,false,false,measured,zero,.002);
   require(n.unlock_phase_==Phase::Executing,"tracking error blocked planned acquisition");
   n.unlock_phase_=Phase::Joining;n.unlock_join_elapsed_=0.;
   n.updateUnlockLifecycle(raw,live,0,true,false,false,measured,zero,.002);
   require(n.unlock_phase_==Phase::Joining,"tracking error blocked live handoff");
   n.cancelReturnPath();
   const auto velocity=n.returnPathVelocity(n.preparation_position_,measured,zero,.002);
   require(n.return_phase_==Phase::Executing && velocity[elbow]>0.,
           "tracking error prevented X+A return from starting");
   require(std::abs(velocity[elbow])<=.002*std::min(n.unlock_acceleration_,n.acceleration_limit_[elbow])+1e-10,
           "return bypassed the existing acceleration limit");
   raw.arm_hold=true;
   n.updateUnlockLifecycle(raw,live,0,false,false,false,measured,zero,.002);
   require(n.unlock_phase_==Phase::Suspended,"X+B no longer interrupts acquisition");
   require(maxAbs(n.reference_q_-original_q)<1e-12,"lag handling stepped the position reference");
   std::cout<<"PASS recorded 0.129045-rad right-elbow lag: acquisition, handoff, X+A return; X+B and acceleration limit retained\n";
   return;
  }
  n.diagnostics_async_=false;n.publish_input_debug_=false;
  n.reference_pub_=n.nh_.advertise<wheel_arm_abs_vel::VelocityIkShadow>("/offline/reference",1);
  using Lease=velocity_ik_execution::ExecutionProducerLease;
  Lease::Feedback f;f.producer=n.execution_instance_;f.owner="torso-test";f.valid=true;f.phase=Lease::Phase::Active;
  f.generated_ns=velocity_ik_execution::executionSteadyNs();f.lease_until_ns=f.generated_ns+3600000000000LL;n.execution_lease_.observe(f,true,true);
  Msg::Ptr m(new Msg);m->header.frame_id="quest_chest_robot_axes";
  m->left_controlled_frame=n.left_controlled_frame_;m->right_controlled_frame=n.right_controlled_frame_;
  m->control_state=Msg::CONTROL_ACTIVE;m->control_valid=m->left_valid=m->right_valid=true;
  m->estimated_twists_valid=true;  // synthetic pose stream carries a valid zero twist
  m->source=Msg::SOURCE_QUEST_CONTROLLER;m->session_id=2;m->generation=2;
  m->body_tracking_frame=n.body_tracking_frame_name_;m->body_high_confidence=true;m->chest_valid=true;
  const Eigen::Quaterniond rot(n.rotationFromRpy(Eigen::Vector3d(M_PI/2.,0.,M_PI/2.)));
  m->chest_pose.orientation.x=rot.x();m->chest_pose.orientation.y=rot.y();m->chest_pose.orientation.z=rot.z();m->chest_pose.orientation.w=rot.w();
  m->chest_pose.position.z=1.3;m->body_coordinate_epoch=1;
  n.setPlantDecisionPositions(n.reference_q_);
  const auto& torso=n.plant_->GetFrameByName(n.torso_frame_name_);
  for(int arm=0;arm<2;++arm){
   const auto pose=n.plant_->GetFrameByName(n.hand_frame_names_[arm]).CalcPose(*n.plant_context_,torso);
   auto& p=arm?m->right_tcp_pose:m->left_tcp_pose;
   p.position.x=pose.translation().x();p.position.y=pose.translation().y();p.position.z=pose.translation().z();
   const Eigen::Quaterniond q(pose.rotation().matrix());p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();
  }
  if (scenario=="torso_orientation") {
    constexpr double deg=M_PI/180.;
    m->torso_control_enabled=true;
    n.session_anchor_.valid=true;
    int frame=0;
    auto observe=[&](double roll,double pitch,double yaw) {
      const Eigen::Quaterniond chest=
          Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX()) * rot;
      m->chest_pose.orientation=n.toPose(Eigen::Vector3d::Zero(),chest).orientation;
      m->header.seq=++frame;m->header.stamp.fromSec(100.+frame*.01);
      m->mapper_publish_stamp=ros::Time::now();
      // Acquisition-time estimates may jitter backwards even for a newer
      // source stamp. They must not discard a valid orientation observation.
      m->source_relative_age=frame%2?.001:0.;
      n.targetCallback(m);
      require(n.target_.valid,"orientation callback rejected a valid source frame");
    };
    for(double roll:{0.,15.*deg,-20.*deg}) {
      ++m->body_coordinate_epoch;
      observe(roll,0.,179.*deg);
      require(n.captureSessionBodyAnchor(n.target_,n.reference_q_,false),"orientation anchor capture failed");
      const auto robot_anchor=n.session_body_anchor_.robot_torso_feature;
      const auto human_anchor=n.session_body_anchor_.human.torso_orientation.rpy;
      for(int i=0;i<=2400;++i) {
        const double pitch=(i<=1200?i:2400-i)*.1*deg;
        observe(roll,pitch,179.*deg);
        const auto intent=n.calculateBodyIntent(n.target_);
        require(intent.torso_valid,"continuous torso intent became invalid");
        const double yaw_command=intent.desired_torso_feature(3)-robot_anchor(3);
        if(std::abs(roll)<1e-12)
          require(std::abs(yaw_command)<1e-8,"pure bow commanded waist yaw");
        else
          require(std::abs(yaw_command)<n.torso_yaw_gain_*(std::abs(roll)+5.*deg),
                  "pure bow yaw followed the singular roll split");
        require(std::abs(intent.desired_torso_feature(2)-robot_anchor(2)-n.torso_pitch_gain_*pitch)<1e-8,
                "pitch folded back across 90 degrees");
        require(intent.desired_torso_velocity.allFinite(),"singular torso feedforward");
        require((n.session_body_anchor_.human.torso_orientation.rpy-human_anchor).norm()<1e-12,
                "orientation continuation moved the fixed human anchor");
        const auto repeated=n.calculateBodyIntent(n.target_);
        require((repeated.desired_torso_feature-intent.desired_torso_feature).norm()<1e-12,
                "repeated solver read advanced the orientation state");
      }
      for(int i=0;i<=1100;++i)observe(roll,i*.1*deg,179.*deg);
      for(int i=1;i<=600;++i)observe(roll,110.*deg,(179.+i*.1)*deg);
      const auto turned=n.calculateBodyIntent(n.target_);
      const Eigen::Matrix3d turned_rotation=
          (Eigen::AngleAxisd((179.+60.)*deg,Eigen::Vector3d::UnitZ())*
           Eigen::AngleAxisd(110.*deg,Eigen::Vector3d::UnitY())*
           Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
      const double turned_yaw=velocity_ik::ContinuousTorsoOrientation::nearest(
          velocity_ik::torsoHeading(turned_rotation).yaw, human_anchor.z());
      require(std::abs(turned.desired_torso_feature(3)-robot_anchor(3)-
                       n.torso_yaw_gain_*(turned_yaw-human_anchor.z()))<1e-6,
              "turning while bent or crossing yaw wrap lost its absolute gain");
      const auto before=n.target_.body.torso_orientation;
      m->arm_hold=true;++m->arm_operation_seq;
      n.targetCallback(m);  // A same-stamp X+B packet is authority, not a new pose.
      require(n.target_.arm_hold,"X+B operation was rejected");
      require(n.target_.body.torso_orientation.source_time==before.source_time &&
              (n.target_.body.torso_orientation.rpy-before.rpy).norm()<1e-12,
              "lifecycle-only packet advanced orientation history");
      m->chest_valid=false;
      m->header.seq=++frame;m->header.stamp.fromSec(100.+frame*.01);
      m->mapper_publish_stamp=ros::Time::now();
      n.targetCallback(m);
      require(n.target_.body.torso_orientation.source_time==before.source_time,
              "cached invalid-body frame renewed orientation history");
      m->chest_valid=true;
      m->control_valid=false;
      m->header.seq=++frame;m->header.stamp.fromSec(100.+frame*.01);
      n.targetCallback(m);
      require(!n.target_.valid &&
              n.target_.body.torso_orientation.source_time==before.source_time,
              "invalid contract renewed or discarded the orientation branch");
      m->control_valid=true;
      ++m->generation;m->arm_hold=false;++m->arm_operation_seq;
      observe(roll,110.*deg,239.*deg);
      require((n.target_.body.torso_orientation.rpy-before.rpy).norm()<1e-8,
              "generation change inverted the retained orientation branch");
      require(n.captureSessionBodyAnchor(n.target_,n.reference_q_,false),"X+A-style recapture failed");
      const auto recaptured=n.calculateBodyIntent(n.target_);
      require((recaptured.desired_torso_feature-n.session_body_anchor_.robot_torso_feature).norm()<1e-8,
              "new absolute anchor retained old motion");
    }
    ++m->body_coordinate_epoch;
    observe(0.,0.,-30.*deg);
    require(std::abs(n.target_.body.torso_orientation.rpy.z()+30.*deg)<1e-8 &&
            n.target_.body.torso_orientation.pitch_yaw_rate.norm()<1e-8,
            "new coordinate epoch retained old orientation history");
    std::cout<<"PASS production callback/absolute torso intent: deep bow, side lean, "
             <<"turning, fixed anchor, repeated reads, X+B/generation and coordinate reset\n";
    return;
  }
  int tick=0;
  bool publish_target=true;
  auto step=[&]{
   ros::WallDuration(.002).sleep();
   n.measured_q_=n.reference_q_;n.measured_dq_=n.reference_dq_;
   const auto now=ros::Time::now();n.robot_measurement_freshness_.observe(now.toNSec(),now.toNSec(),n.monotonicNs(),n.robot_state_timeout_);
   m->header.seq=++tick;m->header.stamp.fromSec(100.+tick*.002);m->mapper_publish_stamp=now;
   if(publish_target)n.targetCallback(m);const auto q=n.reference_q_.eval(),v=n.reference_dq_.eval();n.publishOnce();
   if(n.dynamic_fault_latched_) {
    Node::SolverRequest probe;probe.reference_q=q;probe.reference_dq=v;probe.reference_ddq=n.reference_ddq_;
    probe.cycle_dt=.002;probe.lower_joint_recruitment.fill(m->torso_control_enabled?1.:0.);probe.lower_body_recruitment=m->torso_control_enabled?1.:0.;
    Eigen::VectorXd lo,hi;const bool pv=n.calculatePositionVelocityBounds(probe,false,&lo,&hi);
    const auto bounds=n.calculateHardBounds(probe);
    const auto torso_bounds=n.calculateTorsoVelocityConstraintsInContext(probe,n.supervisor_context_.get(),&n.supervisor_q_full_);
    std::cerr<<"fault tick="<<tick<<" posvel="<<pv<<" hard="<<bounds.valid<<" torso="<<torso_bounds.valid<<" q="<<q.transpose()<<" v="<<v.transpose()<<"\nlo="<<lo.transpose()<<"\nhi="<<hi.transpose()<<'\n';
   }
   require(!n.dynamic_fault_latched_,"dynamic fault");require(!n.reference_tracking_fault_latched_,"tracking fault");
   require(maxAbs(n.reference_q_-q-.001*(v+n.reference_dq_))<1e-8,"integration mismatch");
  };
  if (scenario == "waist_limit_default" || scenario == "waist_limit_extended" ||
      scenario == "waist_limit_mechanical") {
    const std::string expected_mode =
        scenario == "waist_limit_default" ? "default"
        : (scenario == "waist_limit_extended" ? "extended" : "mechanical");
    const bool expect_workspace = (expected_mode != "mechanical");
    // Numerical / nonlinear-FK discretization tolerance only (no braking overshoot slack).
    constexpr double kLinearNumTol = 5.0e-4;   // 0.5 mm
    constexpr double kAngularNumTol = 5.0e-4;  // ~0.029 deg

    std::string resolved_mode;
    bool resolved_enabled = !expect_workspace;
    require(n.pnh_.getParam("resolved_waist_limit_mode", resolved_mode) &&
                resolved_mode == expected_mode,
            "resolved_waist_limit_mode mismatch");
    require(n.pnh_.getParam("resolved_torso_workspace_enabled", resolved_enabled) &&
                resolved_enabled == expect_workspace,
            "resolved_torso_workspace_enabled mismatch");
    std::vector<double> resolved_lower, resolved_upper;
    require(n.pnh_.getParam("resolved_torso_workspace_lower", resolved_lower) &&
                n.pnh_.getParam("resolved_torso_workspace_upper", resolved_upper),
            "resolved_torso_workspace params missing");
    if (expect_workspace) {
      require(resolved_lower.size() == kTorsoConstraintCount &&
                  resolved_upper.size() == kTorsoConstraintCount,
              "resolved_torso_workspace bounds size mismatch");
      if (expected_mode == "default") {
        require(std::abs((resolved_lower[1] - n.torso_z_center_) - (-0.22)) < 1.e-6 &&
                    std::abs(resolved_upper[2] - 5.0 * M_PI / 18.0) < 1.e-6 &&
                    std::abs(resolved_upper[3] - M_PI / 2.0) < 1.e-6,
                "default resolved torso workspace offsets mismatch");
      } else {
        require(std::abs((resolved_lower[1] - n.torso_z_center_) - (-0.45)) < 1.e-6 &&
                    std::abs(resolved_upper[2] - M_PI / 2.0) < 1.e-6 &&
                    std::abs(resolved_upper[3] - M_PI / 2.0) < 1.e-6,
                "extended resolved torso workspace offsets mismatch");
      }
    } else {
      require(resolved_lower.empty() && resolved_upper.empty(),
              "mechanical mode must not publish synthetic placeholder workspace bounds");
    }

    using Shadow = wheel_arm_abs_vel::VelocityIkShadow;
    Shadow::ConstPtr latest_shadow;
    ros::CallbackQueue shadow_queue;
    ros::NodeHandle observer;
    observer.setCallbackQueue(&shadow_queue);
    const auto shadow_sub = observer.subscribe<Shadow>(
        n.reference_pub_.getTopic(), 1,
        [&](const Shadow::ConstPtr& msg) { latest_shadow = msg; });

    Node::SolverRequest probe;
    probe.reference_q = n.reference_q_;
    probe.reference_dq = n.reference_dq_;
    probe.cycle_dt = n.dt_;
    const auto torso_probe = n.calculateTorsoVelocityConstraintsInContext(
        probe, n.supervisor_context_.get(), &n.supervisor_q_full_);
    require(torso_probe.valid, "initial torso constraint invalid");
    require(torso_probe.matrix.rows() == (expect_workspace ? kTorsoConstraintCount : 0),
            "unexpected torso constraint row count for waist_limit_mode");
    for (int k = 0; k < kTorsoConstraintCount; ++k) {
      require(std::isfinite(torso_probe.value.at(k)),
              "non-finite initial torso constraint value");
      if (expect_workspace) {
        require(std::isfinite(torso_probe.position_lower.at(k)) &&
                    std::isfinite(torso_probe.position_upper.at(k)),
                "non-finite initial torso workspace bounds");
      } else {
        require(std::isnan(torso_probe.position_lower.at(k)) &&
                    std::isnan(torso_probe.position_upper.at(k)),
                "mechanical torso constraint bounds must be NaN (not applicable)");
      }
    }

    auto check_diagnostics = [&]() {
      shadow_queue.callAvailable();
      require(bool(latest_shadow), "missing VelocityIkShadow diagnostic message");
      require(latest_shadow->waist_limit_mode == expected_mode &&
                  latest_shadow->torso_workspace_enabled == expect_workspace,
              "VelocityIkShadow waist_limit_mode/torso_workspace_enabled mismatch");

      Node::FeasibilityRequest feas_req;
      feas_req.target = n.target_;
      feas_req.reference_q = n.reference_q_;
      feas_req.reference_seq = static_cast<uint64_t>(tick);
      feas_req.enqueue_time = ros::WallTime::now();
      feas_req.tracking_active = true;
      const auto feas = n.calculateFeasibilityDebug(feas_req);
      require(feas.valid && feas.torso_constraints_valid, "feasibility debug invalid");
      require(feas.waist_limit_mode == expected_mode &&
                  feas.torso_workspace_enabled == expect_workspace,
              "VelocityIkFeasibilityDebug waist_limit_mode/torso_workspace_enabled mismatch");
      for (int k = 0; k < kTorsoConstraintCount; ++k) {
        require(std::isfinite(feas.torso_constraint_value.at(k)),
                "non-finite torso feasibility value");
        if (expect_workspace) {
          require(std::isfinite(feas.torso_constraint_lower.at(k)) &&
                      std::isfinite(feas.torso_constraint_upper.at(k)) &&
                      std::isfinite(feas.torso_lower_margin.at(k)) &&
                      std::isfinite(feas.torso_upper_margin.at(k)),
                  "non-finite torso feasibility bounds/margins in active workspace mode");
          require(std::abs(feas.torso_constraint_lower.at(k) - resolved_lower.at(k)) < 1.e-9 &&
                      std::abs(feas.torso_constraint_upper.at(k) - resolved_upper.at(k)) < 1.e-9,
                  "feasibility debug bounds disagree with resolved workspace params");
        } else {
          require(std::isnan(feas.torso_constraint_lower.at(k)) &&
                      std::isnan(feas.torso_constraint_upper.at(k)) &&
                      std::isnan(feas.torso_lower_margin.at(k)) &&
                      std::isnan(feas.torso_upper_margin.at(k)),
                  "mechanical feasibility bounds/margins must be NaN (not applicable)");
        }
      }
    };

    auto set_orientation = [&](double chest_pitch, double chest_yaw) {
      const Eigen::Quaterniond q = Eigen::AngleAxisd(chest_yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(chest_pitch, Eigen::Vector3d::UnitY()) * rot;
      m->chest_pose.orientation = n.toPose(Eigen::Vector3d::Zero(), q).orientation;
    };
    auto check_joint_limits = [&]() {
      for (int j = 0; j < kLowerBodyDof; ++j) {
        const int idx = n.lowerBodyDecisionIndex(j);
        require(n.reference_q_(idx) >= n.position_lower_(idx) - 1.e-6 &&
                    n.reference_q_(idx) <= n.position_upper_(idx) + 1.e-6,
                "lower-body reference violated URDF mechanical joint limits");
      }
    };
    std::array<double, 4> worst_lower_excess{0., 0., 0., 0.};
    std::array<double, 4> worst_upper_excess{0., 0., 0., 0.};
    auto check_workspace_frame = [&](const Eigen::Vector4d& feat) {
      if (!expect_workspace) return;
      for (int k = 0; k < kTorsoConstraintCount; ++k) {
        const double tol = k < 2 ? kLinearNumTol : kAngularNumTol;
        const double lo_excess = resolved_lower[k] - feat(k);
        const double hi_excess = feat(k) - resolved_upper[k];
        worst_lower_excess[k] = std::max(worst_lower_excess[k], lo_excess);
        worst_upper_excess[k] = std::max(worst_upper_excess[k], hi_excess);
        if (lo_excess > tol || hi_excess > tol) {
          std::cerr << "[waist_limit:" << expected_mode << "] frame bound violation axis=" << k
                    << " val=" << feat(k) << " bounds=[" << resolved_lower[k]
                    << "," << resolved_upper[k] << "] excess=(" << lo_excess << ","
                    << hi_excess << ") tol=" << tol << std::endl;
          require(false, "IK reference exceeded configured torso workspace bound");
        }
      }
    };
    auto read_feat = [&]() {
      return n.torsoFeatureInContext(
          n.reference_q_, n.capture_context_.get(), &n.capture_q_full_);
    };

    m->torso_control_enabled = true;
    m->torso_position_hold = false;
    m->knee_leg_hold = false;
    ++m->torso_operation_seq;
    for (int i = 0; i < 1500 && (n.unlock_phase_ != Node::UnlockPhase::Done || !n.torso_control_requested_); ++i) {
      step();
      check_joint_limits();
      check_workspace_frame(read_feat());
    }
    require(n.unlock_phase_ == Node::UnlockPhase::Done && n.torso_control_requested_,
            "torso follow did not become active");
    check_diagnostics();

    const double base_chest_z = m->chest_pose.position.z;
    const double ready_z = n.torso_z_center_;

    // 1) Fast unlocked deep forward bend + squat (high speed into boundary).
    const double target_pitch = 120.0 * M_PI / 180.0;
    const double target_squat = -0.96;  // * 0.50 height gain -> -0.48 m desired drop
    const int fast_ramp = 600;          // 1.2 s fast ramp saturates lower-body speeds
    double min_x = 1e9, max_x = -1e9, min_pitch = 1e9, max_pitch = -1e9, min_z = 1e9;
    double max_abs_yaw_during_pitch = 0.0;
    for (int i = 1; i <= fast_ramp + 1400; ++i) {
      const double u = std::min(1.0, static_cast<double>(i) / fast_ramp);
      m->chest_pose.position.z = base_chest_z + u * target_squat;
      set_orientation(u * target_pitch, 0.0);
      step();
      check_joint_limits();
      const Eigen::Vector4d feat = read_feat();
      check_workspace_frame(feat);
      min_x = std::min(min_x, feat(0));
      max_x = std::max(max_x, feat(0));
      min_pitch = std::min(min_pitch, feat(2));
      max_pitch = std::max(max_pitch, feat(2));
      min_z = std::min(min_z, feat(1));
      max_abs_yaw_during_pitch = std::max(max_abs_yaw_during_pitch, std::abs(feat(3)));
    }
    check_diagnostics();
    if (expected_mode == "default") {
      require(max_pitch > 49.0 * M_PI / 180.0 && max_pitch <= resolved_upper[2] + kAngularNumTol,
              "default mode did not reach and hold +50 deg pitch cap");
      require(max_x >= resolved_upper[0] - 0.01 && max_x <= resolved_upper[0] + kLinearNumTol,
              "default mode did not reach and hold +0.18 m forward x cap");
    } else if (expected_mode == "extended") {
      require(max_pitch > 88.0 * M_PI / 180.0 && max_pitch <= resolved_upper[2] + kAngularNumTol,
              "extended mode did not reach and hold +90 deg pitch cap");
      require(min_z < ready_z - 0.35 && min_z >= resolved_lower[1] - kLinearNumTol,
              "extended mode did not lower torso deeply inside -0.45 m cap");
    } else {
      require(max_pitch > 106.0 * M_PI / 180.0, "mechanical mode did not exceed +106 deg pitch");
      require(min_z < ready_z - 0.36, "mechanical mode did not lower torso past default cap");
      require(max_abs_yaw_during_pitch < 0.05,
              "mechanical deep bend past 90 deg induced yaw flip");
    }

    // 2) Return upright, then test backward pitch limit (-30 deg) & recovery.
    for (int i = 1; i <= 700; ++i) {
      const double u = 1.0 - static_cast<double>(i) / 700.0;
      m->chest_pose.position.z = base_chest_z + u * target_squat;
      set_orientation(u * target_pitch, 0.0);
      step();
      check_joint_limits();
      check_workspace_frame(read_feat());
    }
    for (int i = 0; i < 400; ++i) {
      step();
      check_joint_limits();
      check_workspace_frame(read_feat());
    }
    double max_z = ready_z;
    if (expect_workspace) {
      // 1b) Fast vertical stand-up from low-ready (q=[0,0,0] is folded knee/leg)
      //     to directly exercise nonlinear FK z_upper = ready_z + 0.34 m braking.
      const double target_rise = 0.96;  // * 0.50 height gain -> +0.48 m desired rise
      for (int i = 1; i <= fast_ramp + 1400; ++i) {
        const double u = std::min(1.0, static_cast<double>(i) / fast_ramp);
        m->chest_pose.position.z = base_chest_z + u * target_rise;
        set_orientation(0.0, 0.0);
        step();
        check_joint_limits();
        const Eigen::Vector4d feat = read_feat();
        check_workspace_frame(feat);
        max_z = std::max(max_z, feat(1));
      }
      require(max_z >= resolved_upper[1] - 0.01 &&
                  max_z <= resolved_upper[1] + kLinearNumTol,
              "fast stand-up did not reach and hold +0.34 m height upper cap");
      for (int i = 1; i <= 700; ++i) {
        const double u = 1.0 - static_cast<double>(i) / 700.0;
        m->chest_pose.position.z = base_chest_z + u * target_rise;
        set_orientation(0.0, 0.0);
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
      for (int i = 0; i < 400; ++i) {
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
    }
    if (expect_workspace) {
      const double back_pitch = -50.0 * M_PI / 180.0;
      for (int i = 1; i <= 1100; ++i) {
        const double u = std::min(1.0, static_cast<double>(i) / 400.0);
        set_orientation(u * back_pitch, 0.0);
        step();
        check_joint_limits();
        const Eigen::Vector4d feat = read_feat();
        check_workspace_frame(feat);
        min_x = std::min(min_x, feat(0));
        min_pitch = std::min(min_pitch, feat(2));
      }
      if (expected_mode == "default") {
        // Default x_lower = ready_x - 0.18 m can engage before -30 deg backward pitch;
        // verify the robot reaches either the -0.18 m rear x cap or -30 deg pitch cap
        // without violating any bound.
        require(min_pitch >= resolved_lower[2] - kAngularNumTol &&
                    min_x >= resolved_lower[0] - kLinearNumTol &&
                    (min_pitch < -28.0 * M_PI / 180.0 || min_x <= resolved_lower[0] + 0.01),
                "default backward pitch did not reach rear x_lower or -30 deg pitch cap");
      } else {
        require(min_pitch < -28.0 * M_PI / 180.0 && min_pitch >= resolved_lower[2] - kAngularNumTol,
                "extended backward pitch did not reach and hold -30 deg lower bound");
      }
      for (int i = 1; i <= 600; ++i) {
        const double u = 1.0 - static_cast<double>(i) / 600.0;
        set_orientation(u * back_pitch, 0.0);
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
      for (int i = 0; i < 400; ++i) {
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
    }

    // 3) Fast large yaw (+200 deg human -> +140 deg robot in 1.0 s, saturating 2 rad/s cap)
    //    and negative yaw (-200 deg) for active workspace modes.
    const double human_yaw = 200.0 * M_PI / 180.0;
    double max_yaw = -1e9, min_yaw = 1e9;
    for (int i = 1; i <= 1400; ++i) {
      const double u = std::min(1.0, static_cast<double>(i) / 500.0);
      set_orientation(0.0, u * human_yaw);
      step();
      check_joint_limits();
      const Eigen::Vector4d feat = read_feat();
      check_workspace_frame(feat);
      max_yaw = std::max(max_yaw, feat(3));
    }
    if (expect_workspace) {
      require(max_yaw > 89.0 * M_PI / 180.0 && max_yaw <= resolved_upper[3] + kAngularNumTol,
              "fast +yaw did not brake cleanly inside +90 deg workspace cap");
      for (int i = 1; i <= 1600; ++i) {
        const double u = std::min(1.0, static_cast<double>(i) / 700.0);
        set_orientation(0.0, (1.0 - 2.0 * u) * human_yaw);
        step();
        check_joint_limits();
        const Eigen::Vector4d feat = read_feat();
        check_workspace_frame(feat);
        min_yaw = std::min(min_yaw, feat(3));
      }
      require(min_yaw < -89.0 * M_PI / 180.0 && min_yaw >= resolved_lower[3] - kAngularNumTol,
              "fast -yaw did not brake cleanly inside -90 deg workspace cap");
      for (int i = 1; i <= 700; ++i) {
        const double u = 1.0 - static_cast<double>(i) / 700.0;
        set_orientation(0.0, -u * human_yaw);
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
      for (int i = 0; i < 400; ++i) {
        step();
        check_joint_limits();
        check_workspace_frame(read_feat());
      }
    } else {
      require(max_yaw > 126.0 * M_PI / 180.0, "mechanical mode failed to exceed +126 deg yaw");
      for (int i = 1; i <= 700; ++i) {
        const double u = 1.0 - static_cast<double>(i) / 700.0;
        set_orientation(0.0, u * human_yaw);
        step();
        check_joint_limits();
      }
      for (int i = 0; i < 400; ++i) {
        step();
        check_joint_limits();
      }
    }

    // 4) lock_knee_leg (knee_leg_hold=true): only waist_pitch drives pitch;
    //    braking uses waist_pitch acceleration only and must still hold exact cap.
    const int knee_idx = n.lowerBodyDecisionIndex(0);
    const int leg_idx = n.lowerBodyDecisionIndex(1);
    const int pitch_idx = n.lowerBodyDecisionIndex(2);
    const double locked_knee_q = n.reference_q_(knee_idx);
    const double locked_leg_q = n.reference_q_(leg_idx);
    m->knee_leg_hold = true;
    ++m->torso_operation_seq;
    double locked_max_pitch = -1e9;
    for (int i = 1; i <= 1500; ++i) {
      const double u = std::min(1.0, static_cast<double>(i) / 500.0);
      set_orientation(u * target_pitch, 0.0);
      step();
      check_joint_limits();
      require(std::abs(n.reference_q_(knee_idx) - locked_knee_q) < 1.e-5 &&
                  std::abs(n.reference_q_(leg_idx) - locked_leg_q) < 1.e-5,
              "knee_leg_hold allowed knee/leg drift during waist_limit deep bend");
      const Eigen::Vector4d feat = read_feat();
      check_workspace_frame(feat);
      locked_max_pitch = std::max(locked_max_pitch, feat(2));
    }
    if (expected_mode == "default") {
      require(locked_max_pitch > 49.0 * M_PI / 180.0 &&
                  locked_max_pitch <= resolved_upper[2] + kAngularNumTol,
              "lock_knee_leg default mode did not hold +50 deg pitch cap");
    } else if (expected_mode == "extended") {
      require(locked_max_pitch > 89.0 * M_PI / 180.0 &&
                  locked_max_pitch <= resolved_upper[2] + kAngularNumTol,
              "lock_knee_leg extended mode did not hold +90 deg pitch cap");
    } else {
      require(locked_max_pitch > 100.0 * M_PI / 180.0,
              "lock_knee_leg mechanical mode did not exceed +100 deg pitch");
    }
    // Return upright and release knee_leg_hold.
    for (int i = 1; i <= 600; ++i) {
      const double u = 1.0 - static_cast<double>(i) / 600.0;
      set_orientation(u * target_pitch, 0.0);
      step();
      check_joint_limits();
      check_workspace_frame(read_feat());
    }
    for (int i = 0; i < 400; ++i) {
      step();
      check_joint_limits();
      check_workspace_frame(read_feat());
    }
    m->knee_leg_hold = false;
    ++m->torso_operation_seq;
    for (int i = 0; i < 50; ++i) {
      step();
      check_joint_limits();
    }

    // 5) Out-of-bounds / over-speed braking + inward recovery (反向回收) for active modes.
    if (expect_workspace) {
      const double overspeed_q =
          resolved_upper[2] - n.reference_q_(knee_idx) - n.reference_q_(leg_idx) + 0.12;
      n.reference_q_(pitch_idx) = overspeed_q;
      n.reference_dq_.setZero();
      n.reference_dq_(pitch_idx) = 0.60;  // outward speed already outside nominal upper bound
      n.measured_q_ = n.reference_q_;
      n.measured_dq_ = n.reference_dq_;
      // Keep commanding further outward: must brake to rest without fault and never accelerate outward.
      set_orientation(target_pitch, 0.0);
      double prev_pitch_dq =
          n.reference_dq_(knee_idx) + n.reference_dq_(leg_idx) + n.reference_dq_(pitch_idx);
      double stopped_pitch = -1e9;
      bool stopped = false;
      for (int i = 0; i < 400; ++i) {
        step();
        check_joint_limits();
        const double dq_p =
            n.reference_dq_(knee_idx) + n.reference_dq_(leg_idx) + n.reference_dq_(pitch_idx);
        const Eigen::Vector4d feat = read_feat();
        if (!stopped) {
          require(dq_p <= prev_pitch_dq + 1.e-6,
                  "out-of-bounds over-speed state accelerated further outward");
          prev_pitch_dq = dq_p;
          if (dq_p <= 1.e-4) {
            stopped = true;
            stopped_pitch = feat(2);
          }
        } else {
          require(feat(2) <= stopped_pitch + kAngularNumTol,
                  "out-of-bounds torso crept further outward after stopping");
        }
      }
      require(stopped, "out-of-bounds over-speed torso did not brake to rest");
      // Now command inward recovery back to upright: must smoothly re-enter workspace.
      for (int i = 1; i <= 1400; ++i) {
        const double u = 1.0 - std::min(1.0, static_cast<double>(i) / 500.0);
        set_orientation(u * target_pitch, 0.0);
        step();
        check_joint_limits();
      }
      const Eigen::Vector4d recovered = read_feat();
      require(recovered(2) <= resolved_upper[2] - 0.10,
              "inward recovery from out-of-bounds failed to re-enter workspace");
      check_workspace_frame(recovered);
    } else {
      // Verify supervisor projection (X+A PREPARE) with 0 torso rows returns cleanly.
      m->control_state = Msg::CONTROL_PREPARE;
      ++m->generation;
      for (int i = 0; i < 6000 && !n.preparation_complete_; ++i) {
        step();
        check_joint_limits();
      }
      require(n.preparation_complete_, "PREPARE failed to complete in mechanical mode");
      require(lowerMax(n, n.reference_q_ - n.preparation_position_) <=
                  n.preparation_lower_position_tolerance_,
              "mechanical PREPARE did not converge lower body to ready pose");
    }
    std::cout << "PASS " << scenario << ": x_range=[" << min_x << "," << max_x << "] min_pitch_deg=" << (min_pitch * 180.0 / M_PI)
              << " max_pitch_deg=" << (max_pitch * 180.0 / M_PI)
              << " locked_max_pitch_deg=" << (locked_max_pitch * 180.0 / M_PI)
              << " min_z_m=" << min_z << " max_z_m=" << max_z << " ready_z_m=" << ready_z
              << " max_yaw_deg=" << (max_yaw * 180.0 / M_PI)
              << " max_excess=[" << std::max(worst_lower_excess[0], worst_upper_excess[0]) << ","
              << std::max(worst_lower_excess[1], worst_upper_excess[1]) << ","
              << std::max(worst_lower_excess[2], worst_upper_excess[2]) << ","
              << std::max(worst_lower_excess[3], worst_upper_excess[3]) << "]"
              << std::endl;
    return;
  }
  if (scenario == "knee_leg_lock") {
    const int knee = n.lowerBodyDecisionIndex(0), leg = n.lowerBodyDecisionIndex(1);
    const int pitch = n.lowerBodyDecisionIndex(2), yaw = n.lowerBodyDecisionIndex(3);
    checkTorsoTaskRows(n);
    using Shadow = wheel_arm_abs_vel::VelocityIkShadow;
    Shadow::ConstPtr diagnostic;
    ros::CallbackQueue queue;
    ros::NodeHandle observer;
    observer.setCallbackQueue(&queue);
    const auto sub = observer.subscribe<Shadow>(n.reference_pub_.getTopic(), 1,
        [&](const Shadow::ConstPtr& msg) { diagnostic = msg; });
    n.diagnostics_async_ = false;
    auto run_ticks = [&](int count) { for (int i = 0; i < count; ++i) step(); };
    auto permission = [&](bool enabled, bool position_hold, bool knee_leg_hold) {
      m->torso_control_enabled = enabled;
      m->torso_position_hold = position_hold;
      m->knee_leg_hold = knee_leg_hold;
      ++m->torso_operation_seq;
    };
    auto lower_pair = [&](const DecisionVector& q) { return Eigen::Vector2d(q[knee], q[leg]); };
    permission(true, false, false);
    for (int i = 0; i < 1500 && (n.unlock_phase_ != Node::UnlockPhase::Done || !n.torso_control_requested_); ++i)
      step();
    require(n.unlock_phase_ == Node::UnlockPhase::Done && n.torso_control_requested_, "torso follow was not ready");
    m->chest_pose.position.z += .08;
    run_ticks(75);
    const auto moving = lower_pair(n.reference_dq_);
    require(moving.cwiseAbs().minCoeff() > 1.e-4, "both folding joints must be moving before locking");

    const auto old = boost::make_shared<Msg>(*m);
    permission(true, false, true);
    n.targetCallback(m);  // An operator can change permissions between two skeleton frames.
    require(n.target_.knee_leg_hold, "same-stamp knee lock was discarded");
    n.targetCallback(old);
    old->torso_operation_seq = m->torso_operation_seq;
    n.targetCallback(old);
    require(n.target_.knee_leg_hold, "late or contradictory packet undid the knee lock");
    auto speed = moving.cwiseAbs().eval();
    for (int i = 0; i < 200; ++i) {
      step();
      const auto next = lower_pair(n.reference_dq_).cwiseAbs().eval();
      require((next - speed).maxCoeff() < 1.e-7, "locked folding joints accelerated");
      speed = next;
    }
    require(speed.maxCoeff() < 1.e-7, "folding joints failed to stop");
    const auto stopped = n.reference_q_.eval();
    double drift = 0.;
    auto track_locked = [&](int count) {
      for (int i = 0; i < count; ++i) {
        step();
        drift = std::max(drift, (lower_pair(n.reference_q_) - lower_pair(stopped)).cwiseAbs().maxCoeff());
      }
    };
    track_locked(500);  // Settle the earlier height command with both joints locked.
    const double level_pitch = n.reference_q_[pitch];
    m->chest_pose.position.z -= .15;
    track_locked(500);
    queue.callAvailable();
    require(diagnostic && diagnostic->valid && diagnostic->target_seq + 40 >= m->header.seq,
            "missing live torso-error diagnostic after the squat");
    const double squat_error = diagnostic->torso_task_error;
    const double squat_pitch = std::abs(n.reference_q_[pitch] - level_pitch);
    const auto feature = n.torsoFeatureInContext(n.reference_q_, n.capture_context_.get(), &n.capture_q_full_);
    const double height_error = std::abs(n.torso_reference_.p(0) - feature(1));
    const double held_height_speed = std::abs(n.torso_reference_.v(0));

    auto set_orientation = [&](double chest_pitch, double chest_yaw) {
      const Eigen::Quaterniond q = Eigen::AngleAxisd(chest_yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(chest_pitch, Eigen::Vector3d::UnitY()) * rot;
      m->chest_pose.orientation = n.toPose(Eigen::Vector3d::Zero(), q).orientation;
    };
    const auto before_turn = n.reference_q_.eval();
    set_orientation(.10, .18);
    m->left_tcp_pose.position.x += .04;
    m->right_tcp_pose.position.x += .04;
    track_locked(650);
    const auto turned = n.reference_q_.eval();
    require(turned[pitch] - before_turn[pitch] > .01 && turned[yaw] - before_turn[yaw] > .01,
            "locked folding joints blocked waist pitch or yaw");
    require(armMax(n, turned - before_turn) > .001, "knee lock blocked arm following");
    require(n.active_lower_joint_recruitment_ == std::array<double,4>{{0.,0.,1.,1.}}, "wrong follow permissions");

    permission(true, true, true);
    track_locked(250);
    require(n.active_lower_joint_recruitment_ == std::array<double,4>{{0.,0.,0.,1.}}, "yaw-only bypassed");
    const double held_pitch = n.reference_q_[pitch], initial_yaw = n.reference_q_[yaw];
    set_orientation(.29, .29);
    track_locked(550);
    require(std::abs(n.reference_q_[pitch] - held_pitch) < 1.e-7 &&
            n.reference_q_[yaw] - initial_yaw > .02, "position lock failed to isolate pitch from live yaw");
    const double height_offset = n.session_body_anchor_.position_resume_offset(0);
    permission(true, false, true);  // Pitch resumes; height remains held.
    double pitch_release_drift = 0.;
    for (int i = 0; i < 200; ++i) {
      track_locked(1);
      pitch_release_drift = std::max(pitch_release_drift, std::abs(n.reference_q_[pitch] - held_pitch));
    }
    const bool height_anchor_unchanged = n.session_body_anchor_.position_resume_offset(0) == height_offset;
    require(n.active_lower_joint_recruitment_ == std::array<double,4>{{0.,0.,1.,1.}}, "pitch did not resume");
    const double pitch_offset = n.session_body_anchor_.position_resume_offset(1);
    // Height changes again after the pitch-only release. Its own unlock must discard this history.
    m->chest_pose.position.z -= .09;
    track_locked(450);
    const auto released = lower_pair(n.reference_q_);
    permission(true, false, false);  // Keep every human pose unchanged from the very first unlocked tick.
    double release_drift = 0.;
    for (int i = 0; i < 200; ++i) {
      step();
      release_drift = std::max(release_drift, (lower_pair(n.reference_q_) - released).cwiseAbs().maxCoeff());
    }
    std::cout << "clutch measurements: locked_drift_rad=" << drift << " squat_pitch_rad=" << squat_pitch
              << " torso_task_error=" << squat_error << " shaped_height_error_m=" << height_error
              << " pitch_release_drift_rad=" << pitch_release_drift
              << " stationary_unlock_peak_rad=" << release_drift << std::endl;
    require(height_anchor_unchanged, "releasing pitch changed the locked height anchor");
    require(n.session_body_anchor_.position_resume_offset(1) == pitch_offset,
            "releasing height changed the live pitch anchor");
    require(drift < 1.e-7 && squat_pitch < 1.e-4, "height input displaced locked joints or waist pitch");
    require(squat_error < 1.e-4 && height_error < 1.e-7 && held_height_speed < 1.e-9,
            "held height accumulated in the shaper or the published torso task error");
    require(pitch_release_drift < 1.e-5, "waist pitch caught up with a historical rotation on release");
    require(release_drift < 1.e-5, "folding joints chased the historical height on release");
    require(n.active_lower_joint_recruitment_ == std::array<double,4>{{1.,1.,1.,1.}},
            "unlock failed to restore all four permissions");
    const auto before_lift = lower_pair(n.reference_q_);
    const double old_height = n.torsoFeatureInContext(n.reference_q_, n.capture_context_.get(), &n.capture_q_full_)(1);
    m->chest_pose.position.z += .06;
    for (int i = 0; i < 250; ++i) {
      const auto old_speed = lower_pair(n.reference_dq_);
      step();
      const auto delta_speed = (lower_pair(n.reference_dq_) - old_speed).cwiseAbs().eval();
      require((delta_speed - n.dt_ * lower_pair(n.acceleration_limit_)).maxCoeff() < 1.e-7,
              "new height command exceeded folding joint acceleration limits");
    }
    const auto release_motion = (lower_pair(n.reference_q_) - before_lift).eval();
    const double lift = n.torsoFeatureInContext(n.reference_q_, n.capture_context_.get(), &n.capture_q_full_)(1) - old_height;
    require(lift > .005 && release_motion.cwiseAbs().minCoeff() > 1.e-4 && release_motion.cwiseAbs().maxCoeff() > .01,
            "new height command did not restore folding-joint following");
    // Release height during live angular motion as well: neither angular shaper may be reseeded.
    permission(true, false, true);
    for (int i = 1; i <= 150; ++i) {
      set_orientation(.29 + .0004 * i, .29 + .0006 * i);
      step();
    }
    const auto angular_speed = n.torso_reference_.v.tail<2>().eval();
    require(angular_speed.minCoeff() > .05, "fixture did not establish live pitch and yaw");
    permission(true, false, false);
    set_orientation(.29 + .0004 * 151, .29 + .0006 * 151);
    step();
    require((n.torso_reference_.v.tail<2>() - angular_speed).cwiseAbs().maxCoeff() < .01,
            "height release interrupted live pitch or yaw");

    permission(false, false, true);
    step();
    require(n.active_lower_joint_recruitment_ == std::array<double,4>{{0.,0.,0.,0.}}, "torso lock bypassed");
    m->control_state = Msg::CONTROL_PREPARE;
    ++m->generation;
    for (int i = 0; i < 6000 && !n.preparation_complete_; ++i) step();
    require(n.preparation_complete_ && lowerMax(n, n.reference_q_ - n.preparation_position_) <=
            n.preparation_lower_position_tolerance_, "knee lock blocked explicit full-body reset");
    std::cout << "PASS knee/leg lock: initial_dq=" << moving.transpose()
              << " released_delta_rad=" << release_motion.transpose()
              << " new_height_response_m=" << lift
              << " waist_pitch_yaw_rad=" << turned[pitch] - before_turn[pitch] << ' '
              << turned[yaw] - before_turn[yaw] << " reset=complete" << std::endl;
    return;
  }
  if (scenario == "xa_close_return") {
    // The first seed is the frozen command in the 17:39:17 bag, with
    // 8.84 mm model clearance. The second is the former 6 mm rejection
    // fixture. Both must now return under the ordinary joint supervisor.
    const auto origin=n.reference_q_.eval();
    const std::array<std::array<double,14>,3> starts{{
      {.3042870315,-.0502438563,-.0627412575,-.5906617701,.0076753392,.0355962400,-.0293800792,
       .2969517155,-.0703973723,-.0469681500,-.5865662654,-.0649012927,-.0010582971,.0234696190},
      {.200735,.242907,-.678298,-1.362924,-.398447,0.,0., .2618,0.,0.,-.5236,0.,0.,0.},
      {-1.45380,-.05724,-.51234,-.48408,.97566,.14056,-.07684,
       -1.52354,.04390,.71313,-.44316,-.81000,-.02453,.11893}
    }};
    for(int a=0;a<2;++a)for(int j=0;j<7;++j)
      n.preparation_position_[n.armDecisionIndex(a,j)]=j==0?.2618:j==3?-.5236:0.;
    for(size_t sample=0;sample<starts.size();++sample) {
      n.reference_q_=origin;n.reference_dq_.setZero();n.reference_ddq_.setZero();
      // Each recorded pose is a separate starting condition. Reset the
      // completed return before replacing the simulated robot posture.
      n.cancelReturnPath();
      n.preparation_active_=false;n.preparation_settle_cycles_=0;
      for(int a=0;a<2;++a)for(int j=0;j<7;++j)
        n.reference_q_[n.armDecisionIndex(a,j)]=starts[sample][7*a+j];
      if(sample<2) {
        n.setPlantDecisionPositions(n.reference_q_);
        std::array<std::array<double,7>,2> zero{};
        require(n.unlock_geometry_.clearance(*n.plant_,*n.plant_context_,n.torso_frame_name_,zero)<.01,
                "near-body regression no longer represents the rejected pose");
      }
      m->control_state=Msg::CONTROL_PREPARE;++m->generation;
      n.preparation_complete_=false;
      const auto start=n.reference_q_.eval();
      int first_motion=-1;
      for(int i=0;i<2500 && !n.preparation_complete_;++i) {
        step();
        if(first_motion<0 && armMax(n,n.reference_q_-start)>1e-6)first_motion=i;
      }
      require(first_motion>=0 && first_motion<30,"near-body return did not begin promptly");
      require(n.preparation_complete_,"one X+A must reach ready from the recorded near-body pose");
      require(armMax(n,n.reference_q_-n.preparation_position_)<=n.preparation_position_tolerance_,
              "PREPARE reported completion away from ready");
      std::cout<<"PASS near-body return seed="<<sample<<" first_motion_s="<<.002*first_motion<<'\n';
    }
    return;
  }
  if (scenario=="xa_torso_handoff") {
    using Phase=Node::UnlockPhase;
    m->torso_control_enabled=true;
    auto chest=[&](double height,double pitch,double yaw) {
      m->chest_pose.position.z=height;
      const Eigen::Quaterniond orientation=
          Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY()) * rot;
      m->chest_pose.orientation=n.toPose(Eigen::Vector3d::Zero(),orientation).orientation;
    };
    for(int i=0;i<500 && n.unlock_phase_!=Phase::Joining;++i)step();
    require(n.unlock_phase_==Phase::Joining && !n.arm_only_join_, "expected whole-body unlock");
    chest(1.27,-.06,.10);
    const auto start=n.reference_q_.eval();
    for(int i=0;i<1500 && n.unlock_phase_!=Phase::Done;++i)step();
    require(n.unlock_phase_==Phase::Done && n.torso_control_requested_, "torso did not take over");
    const auto feature=n.torsoFeatureInContext(start,n.plant_context_.get(),&n.q_full_);
    require((n.last_body_intent_.desired_torso_feature-feature).norm()<1e-8,
            "torso took over with displacement accumulated during arm entry");
    for(int i=0;i<160;++i)step();
    require(lowerMax(n,n.reference_q_-start)<1e-8, "stationary chest caused lower-body catch-up");

    chest(1.25,-.09,.16);
    for(int i=0;i<300;++i)step();
    const Eigen::Vector3d delta(-.02*n.torso_height_gain_,-.03*n.torso_pitch_gain_,
                                .06*n.torso_yaw_gain_);
    require((n.last_body_intent_.desired_torso_feature.tail<3>()-feature.tail<3>()-delta).norm()<1e-8,
            "live height, pitch or yaw lost its configured gain");
    const auto tracked=n.torsoFeatureInContext(n.reference_q_,n.plant_context_.get(),&n.q_full_);
    require(tracked[1]<feature[1]-.001 && tracked[2]<feature[2]-.005 && tracked[3]>feature[3]+.005,
            "live torso did not track the new chest motion");

    m->arm_hold=true;++m->arm_operation_seq;
    for(int i=0;i<100;++i)step();
    m->arm_hold=false;++m->arm_operation_seq;
    for(int i=0;i<1500;++i) {
      step();
      if(n.arm_only_join_ && n.unlock_phase_==Phase::Done)break;
    }
    require(n.arm_only_join_ && n.unlock_phase_==Phase::Done, "X+B resume did not complete");
    require((n.last_body_intent_.desired_torso_feature.tail<3>()-feature.tail<3>()-delta).norm()<1e-8,
            "X+B arm-only handoff reset the torso target");
    std::cout<<"PASS X+A torso handoff, stationary chest, live height/pitch/yaw and X+B resume\n";
    return;
  }
  if (scenario=="follow_entry") {
   const auto ready=n.reference_q_.eval();
   std::array<Eigen::Vector3d,2> hand_goal;
   std::array<Eigen::Quaterniond,2> rotation_goal;
   auto goal=[&](double offset) {
    auto q=ready;
    for(int a=0;a<2;++a) {
     q[n.armDecisionIndex(a,0)]-=offset;
     q[n.armDecisionIndex(a,3)]-=std::abs(offset)*.7;
     for (int k : {0,3}) {
      const int j=n.armDecisionIndex(a,k);
      require(q[j]>n.position_lower_[j]+n.position_limit_margin_+n.boundary_brake_guard_ &&
              q[j]<n.position_upper_[j]-n.position_limit_margin_-n.boundary_brake_guard_,
              "requested test pose exceeds operating travel");
     }
    }
    n.setPlantDecisionPositions(q);
    for(int a=0;a<2;++a) {
     const auto pose=n.plant_->GetFrameByName(n.hand_frame_names_[a]).CalcPose(*n.plant_context_,torso);
     hand_goal[a]=pose.translation();
     rotation_goal[a]=Eigen::Quaterniond(pose.rotation().matrix());
     const Eigen::Vector3d origin=n.plant_->GetFrameByName(n.shoulder_frame_names_[a])
         .CalcPose(*n.plant_context_,torso).translation()-Eigen::Vector3d(0.,a==0?.15:-.15,.42);
     auto& p=a?m->right_tcp_pose:m->left_tcp_pose;
     p=n.toPose(hand_goal[a]-origin,rotation_goal[a]);
    }
   };
   auto error=[&]() {
    n.setPlantDecisionPositions(n.reference_q_);
    Eigen::Vector2d e=Eigen::Vector2d::Zero();
    for(int a=0;a<2;++a) {
     const auto actual=n.plant_->GetFrameByName(n.hand_frame_names_[a]).CalcPose(*n.plant_context_,torso);
     e.x()=std::max(e.x(),(actual.translation()-hand_goal[a]).norm());
     e.y()=std::max(e.y(),rotation_goal[a].angularDistance(Eigen::Quaterniond(actual.rotation().matrix())));
    }
    return e;
   };
   for(int round=0;round<4;++round) {
    if(round) {
     m->arm_hold=true;++m->arm_operation_seq;
     for(int i=0;i<100;++i)step();
     const auto paused=n.reference_q_.eval();
     goal(round==1 ? -.20 : (round==2 ? .80 : -.26));
     for(int i=0;i<40;++i)step();
     require(armMax(n,n.reference_q_-paused)<1e-8,"moved during operator pause");
     m->arm_hold=false;++m->arm_operation_seq;
    } else goal(.25);
    const auto origin=n.reference_q_.eval();
    const double initial=error().x();
    int entry_ticks=0, first_motion=-1;
    double previous=0.;
    for(int i=0;i<1800;++i) {
     if(i==65)goal(round==1 ? -.25 : (round==2 ? .85 : (round==3 ? -.29 : .33)));  // live endpoint, no new operation
     step();
     if(!n.entry_key_valid_)continue;
     require(n.entry_progress_>=previous,"VR frames restarted interpolation");
     previous=n.entry_progress_;
     ++entry_ticks;
     if(first_motion<0 && armMax(n,n.reference_q_-origin)>1e-6)first_motion=entry_ticks;
     if(!n.entry_active_)break;
    }
    require(entry_ticks>1 && entry_ticks<900,"no bounded entry or handoff");
    require(first_motion>0 && first_motion<30,"entry added a standstill dwell");
    const auto handoff=error();
    std::cout<<"entry "<<round<<": "<<.002*entry_ticks<<" s; first motion "
             <<.002*first_motion<<" s; TCP error "<<initial<<" -> "<<handoff.transpose()<<std::endl;
    require(handoff.x()<.035 && handoff.y()<.14,"entry handed off far from reachable live goal");
    for(int i=0;i<180;++i)step();
    require(!n.entry_active_ && n.entry_progress_==1.,"ordinary follow restarted interpolation");
    require(error().x()<.025 && error().y()<.10,"did not track live endpoint");
    require(lowerMax(n,n.reference_q_-ready)<1e-8,"arm acquisition recruited lower body");
   }
   return;
  }
  if(full_reset) {
   m->control_state=Msg::CONTROL_PREPARE;
   const auto initial=n.reference_q_.eval();
   for(int k=0;k<6000 && !n.preparation_complete_;++k) {
    if(k==80 && scenario=="reset_hold")m->control_state=Msg::CONTROL_HOLD;
    if(k==80 && scenario=="reset_stale")publish_target=false;
    step();
    require(n.reference_q_.allFinite() && n.reference_dq_.allFinite(),"nonfinite reset trajectory");
    if(k>=700 && scenario!="reset_complete")break;
   }
   require(!n.target_.torso_control_enabled,"reset enabled human torso following");
   if(scenario=="reset_complete") {
    require(n.preparation_complete_,"full reset did not complete");
    for(int i:n.dof_layout_.decisionIndices(DofGroup::kLowerBody)) {
     require(std::abs(n.reference_q_(i)-n.preparation_position_(i))<=n.preparation_lower_position_tolerance_,"lower joint not reset");
     require(std::abs(n.reference_q_(i)-initial(i))>.02,"lower joint skipped");
    }
    require(armMax(n,n.reference_q_-n.preparation_position_)<=n.preparation_position_tolerance_,"arms not reset");
   } else {
    require(!n.preparation_complete_,"cancelled reset falsely completed");
    require(maxAbs(n.reference_dq_)<1e-8,"cancelled reset failed to brake");
    const auto held=n.reference_q_.eval();
    for(int k=0;k<100;++k)step();
    require(maxAbs(n.reference_q_-held)<1e-8,"cancelled reset drifted");
   }
   std::cout<<"PASS "<<scenario<<" all four lower joints and both arms, ticks="<<tick<<'\n';
   return;
  }
  step();const auto locked=n.reference_q_.eval();
  m->left_tcp_pose.position.x+=.10;m->right_tcp_pose.position.x+=.10;m->chest_pose.position.z+=.15;
  for(int k=0;k<600;++k)step();
  require(lowerMax(n,n.reference_q_-locked)<1e-10,"X+A follow moved locked folding joints");
  require(maxAbs(n.reference_q_-locked)>1e-4,"fixture did not move arms");
  require(!n.calculateBodyIntent(n.target_).torso_valid,"locked body intent remained active");
  std::cout<<"PASS locked follow: arms move, lower displacement="<<lowerMax(n,n.reference_q_-locked)<<'\n';
  m->torso_control_enabled=true;const auto before=n.reference_q_.eval();step();
  require(n.torso_control_requested_,"permission did not activate");
  const auto feature=n.torsoFeatureInContext(before,n.plant_context_.get(),&n.q_full_);
  require((n.calculateBodyIntent(n.target_).desired_torso_feature-feature).norm()<1e-9,"enable jumps to accumulated human displacement");
  m->chest_pose.position.z-=.10;
  for(int k=0;k<300;++k)step();
  require(lowerMax(n,n.reference_q_-before)>1e-5,"enabled torso did not respond");
  std::cout<<"PASS enabled torso responds, lower displacement="<<lowerMax(n,n.reference_q_-before)<<'\n';
  // X+B pauses only arms while the same ACTIVE owner continues torso motion.
  m->left_tcp_pose.position.x+=.12;m->right_tcp_pose.position.x+=.12;
  for(int k=0;k<40;++k)step();
  require(armMax(n,n.reference_dq_)>1e-5,"arm pause fixture was not moving");
  const auto old_follow=boost::make_shared<Msg>(*m);
  const auto body_anchor=n.session_body_anchor_.human.chest_position.eval();
  const auto hand_alignment=n.session_target_alignment_.torso_from_source;
  const auto observation=n.target_.observation_ns;
  m->arm_hold=true;++m->arm_operation_seq;
  n.targetCallback(m); // same skeleton stamp: apply operation, not fake freshness
  require(n.target_.arm_hold,"same-stamp arm pause was discarded as duplicate");
  require(n.target_.observation_ns==observation,"operation refreshed stale skeleton");
  for(int k=0;k<200;++k)step();
  require(armMax(n,n.reference_dq_)<1e-9,"arm-only pause did not brake arms");
  const auto held=n.reference_q_.eval();
  m->left_tcp_pose.position.x+=.15;m->right_tcp_pose.position.x+=.15;
  m->chest_pose.position.z-=.08;
  for(int k=0;k<300;++k)step();
  require(armMax(n,n.reference_q_-held)<1e-8,"paused arms followed live targets");
  require(lowerMax(n,n.reference_q_-held)>1e-5,"X+B also stopped torso");
  require(n.torso_control_requested_,"arm pause revoked torso permission");
  old_follow->header.stamp=m->header.stamp;
  n.targetCallback(old_follow);
  require(n.target_.arm_hold && n.target_.arm_operation_seq==m->arm_operation_seq,
          "old arm follow packet undid pause");
  std::cout<<"PASS X+B: arms held, torso moved="<<lowerMax(n,n.reference_q_-held)<<"; stale operation rejected\n";
  if(scenario=="stop" || scenario=="stale") {
    if(scenario=="stop")m->control_state=Msg::CONTROL_HOLD;
    else m->left_valid=m->right_valid=m->chest_valid=m->body_high_confidence=false;
    for(int k=0;k<700;++k)step();
    require(maxAbs(n.reference_dq_)<1e-8,"stop/lost input failed to stop whole body");
    const auto stopped_all=n.reference_q_.eval();
    m->chest_pose.position.z+=.15;m->left_tcp_pose.position.x+=.10;
    for(int k=0;k<100;++k)step();
    require(maxAbs(n.reference_q_-stopped_all)<1e-8,"stopped whole body drifted");
    std::cout<<"PASS global "<<scenario<<" still stops arms and torso; ticks="<<tick<<'\n';
    return;
  }
  m->arm_hold=false;++m->arm_operation_seq;
  for(int k=0;k<200;++k)step();
  require(armMax(n,n.reference_q_-held)>1e-5,"X+B resume did not restore arm follow");
  require((n.session_body_anchor_.human.chest_position-body_anchor).norm()<1e-12,
          "arm resume recalibrated live torso");
  for(int arm=0;arm<2;++arm)
    require((n.session_target_alignment_.torso_from_source[arm].matrix()-hand_alignment[arm].matrix()).norm()<1e-12,
            "arm resume changed absolute hand calibration");
  require(n.torso_control_requested_,"arm resume revoked torso");
  std::cout<<"PASS X+B resumes absolute arm mapping without changing torso anchor\n";
  m->arm_hold=true;++m->arm_operation_seq;
  for(int k=0;k<200;++k)step();
  require(armMax(n,n.reference_dq_)<1e-9,"second arm pause failed");
  const auto paused_again=n.reference_q_.eval();
  m->torso_control_enabled=false;
  for(int k=0;k<300;++k)step();
  std::cout<<"disable lower max velocity="<<lowerMax(n,n.reference_dq_)<<" dq="<<n.reference_dq_.transpose()<<'\n';
  // Use the production QP certificate tolerance for the combined 18-joint
  // equality. Do not mistake sub-nanoradian numerical residuals for motion.
  require(lowerMax(n,n.reference_dq_)<1e-8,"disable did not stop lower velocity");
  const auto stopped=n.reference_q_.eval();m->chest_pose.position.z+=.30;
  for(int k=0;k<150;++k)step();
  require(lowerMax(n,n.reference_q_-stopped)<1e-8,"disabled torso drifted");
  require(armMax(n,n.reference_q_-paused_again)<1e-8,"disabling torso resumed paused arms");
  m->arm_hold=false;++m->arm_operation_seq;
  m->control_state=Msg::CONTROL_PREPARE;++m->generation;
  const double initial_lower_error=lowerMax(n,n.reference_q_-n.preparation_position_);
  require(initial_lower_error>.015,"PREPARE fixture did not displace folding joints");
  for(int k=0;k<6000 && !n.preparation_complete_;++k)step();
  require(n.preparation_complete_,"whole-body PREPARE did not complete");
  const double lower_error=lowerMax(n,n.reference_q_-n.preparation_position_);
  require(lower_error<=n.preparation_lower_position_tolerance_,"PREPARE skipped lower ready pose");
  require(armMax(n,n.reference_q_-n.preparation_position_)<=n.preparation_position_tolerance_,
          "PREPARE skipped arm ready pose");
  require(lowerMax(n,n.reference_q_-stopped)>.005,"PREPARE did not move folding joints");
  require(!n.target_.torso_control_enabled,"PREPARE required torso follow permission");
  std::cout<<"PASS X+A full-body PREPARE with torso disabled: initial lower error="
           <<initial_lower_error<<" final="<<lower_error<<'\n';
  // Reordered permission from an old operation cannot re-enable the live one.
  auto old=boost::make_shared<Msg>(*m);old->generation=2;old->torso_control_enabled=true;
  n.targetCallback(old);require(!n.target_.torso_control_enabled,"old generation enabled torso");
  std::cout<<"PASS stale-generation permission rejected; ticks="<<tick<<'\n';
 }
};
int main(int argc,char**argv){ros::init(argc,argv,"torso_permission_test",ros::init_options::NoSigintHandler);
 ros::NodeHandle p("~");p.setParam("robot_version",argc>1?std::stoi(argv[1]):62);p.setParam("enable_natural_hang_bootstrap",false);
 const std::string scenario = argc > 2 ? argv[2] : "normal";
 if (scenario == "waist_limit_invalid") {
   try {
     PinocchioVelocityIk n;
     std::cerr << "FAIL invalid waist_limit_mode was unexpectedly accepted\n";
     return 1;
   } catch (const std::runtime_error& e) {
     if (std::string(e.what()).find("waist_limit_mode") == std::string::npos) {
       std::cerr << "FAIL unexpected error: " << e.what() << '\n';
       return 1;
     }
     std::cout << "PASS waist_limit_invalid rejected: " << e.what() << std::endl;
     return 0;
   }
 }
 try{PinocchioVelocityIk n;VelocityIkOfflineTest::boundarySeams(n);
  if (scenario == "bag_replay") {
    VelocityIkOfflineTest::require(argc == 5, "bag_replay requires an input file and a feedback lag");
    VelocityIkOfflineTest::replayBag(n, argv[3], std::stod(argv[4]));
  } else {
    VelocityIkOfflineTest::run(n, scenario);
  }
 }catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
