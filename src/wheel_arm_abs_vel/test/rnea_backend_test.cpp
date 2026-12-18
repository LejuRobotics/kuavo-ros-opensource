#include "../velocity_ik/model_pinocchio.h"
#include <pinocchio/algorithm/frames.hpp>
#include "wheel_arm_abs_vel/humanoid_wheel_wbc/RneaBackend.h"
#include <humanoid_wheel_interface/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <Eigen/Cholesky>
#include "wheel_arm_abs_vel/humanoid_controllers/arm_inertia_feedforward.h"
#include "wheel_arm_abs_vel/common/wheel_arm_gains.h"
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <chrono>
#include <algorithm>

using namespace ocs2;
using namespace ocs2::mobile_manipulator;
namespace {
int checks=0;
void require(bool condition,const char* name) {
  if(!condition) throw std::runtime_error(name);
  ++checks;
}
void near(const vector_t& a,const vector_t& b,const char* name) {
  require(a.size()==b.size() && (a-b).norm()<1e-8*(1+b.norm()),name);
}
template<class F> void rejects(F f,const char* name) {
  bool rejected=false;
  try {f();} catch(const std::invalid_argument&) {rejected=true;}
  require(rejected,name);
}
}

int main(int argc,char** argv) {
 try {
  if(argc<2 || argc>4) throw std::invalid_argument("usage: rnea_backend_test REPOSITORY_ROOT [ROBOT_VERSION]");
  const std::string root=argv[1];
  const std::string version=argc>=3?argv[2]:"62";
  require(HighlyDynamic::isWheelArmS62Family(std::stoi(version)), "supported model version");
  const std::string task=root+"/src/humanoid-wheel-control/humanoid_wheel_interface/config/kuavo_s"+version+"/task.info";
  std::vector<std::string> removed;
  loadData::loadStdVector<std::string>(task,"model_information.removeJoints",removed,false);
  const auto type=ManipulatorModelType::WheelWorldBasedMobileManipulator;
  auto interface=createPinocchioInterface(root+"/src/kuavo_assets/models/biped_s"+version+"/urdf/biped_s"+version+".urdf",type,removed);
  auto info=createManipulatorModelInfo(interface,type,"base_link","waist_yaw_link",{});
  const auto& model=interface.getModel(); auto& data=interface.getData();
  require(model.nq==21 && model.nv==21 && info.armDim==18,"actual model dimensions");
  if (argc == 4) {
    const auto profile = YAML::LoadFile(root + "/src/wheel_arm_abs_vel/config/rnea_rigid_controller.yaml");
    const auto table = [&](const char* key) -> vector_t {
      const auto values = profile[key].as<std::vector<double>>();
      return Eigen::Map<const vector_t>(values.data(), values.size());
    };
    RneaSettings settings;
    settings.accelerationCutoffHz = profile["acceleration_cutoff_hz"].as<double>();
    settings.dynamicRampSeconds = profile["dynamic_ramp_seconds"].as<double>();
    settings.velocityCutoffHz = profile["velocity_cutoff_hz"].as<double>();
    vector_t model_limits = vector_t::Zero(11);
    loadData::loadEigenMatrix(task, "torqueLimitsTask", model_limits);
    settings.torqueLimit.resize(18);
    settings.torqueLimit << model_limits.head(4), model_limits.tail(7), model_limits.tail(7);
    settings.torqueLimit *= profile["torque_limit_ratio"].as<double>();
    const auto groups = [&](const std::string& key) -> vector_t {
      vector_t values(18);
      values.head(4).setConstant(profile[key+"_lower"].as<double>());
      values.tail(14).setConstant(profile[key+"_arm"].as<double>());
      return values;
    };
    settings.torqueRateLimit=groups("torque_rate"); settings.accelerationLimit=groups("acceleration_limit");
    settings.jerkLimit=table("jerk_limit"); settings.frictionScale=table("friction_comp_scale");
    settings.coulombTorque=table("tau_c"); settings.viscousCoefficient=table("b"); settings.frictionVelocity=table("v0");
    const auto gains=humanoid_controller::configuredDdqGains(profile["ddq_feedforward_gains"].as<std::vector<double>>());
    RneaBackend backend(interface,info,settings);
    std::ifstream stream(argv[3],std::ios::binary);
    Eigen::Matrix<double,21,5> sample;
    SystemObservation measured;
    DynamicsReference formal;
    formal.accelerationValid=formal.formalVelocityAdmitted=formal.atomicReference=true;
    constexpr double dt=.002;
    int samples=0;
    double peak_tau=0.,peak_ddq=0.;
    while(stream.read(reinterpret_cast<char*>(sample.data()),sizeof(double)*sample.size())) {
      formal.q=sample.col(0); formal.v=sample.col(1); formal.acceleration=gains.cwiseProduct(sample.col(2).tail(18));
      measured.state=sample.col(3); measured.input=sample.col(4);
      const auto out=backend.update(formal,measured,dt,0.);
      require(out.valid && out.torque.allFinite() && (out.torque.cwiseAbs().array() <= settings.torqueLimit.array()+1.e-9).all(),
              "SHM formal reference -> RNEA torque certificate");
      peak_tau=std::max(peak_tau,out.torque.cwiseAbs().maxCoeff());
      peak_ddq=std::max(peak_ddq,formal.acceleration.cwiseAbs().maxCoeff());
      ++samples;
    }
    require(stream.eof() && stream.gcount()==0 && samples>=1000 && peak_ddq>.01, "complete moving reference trace");
    std::cout << "P1 formal_reference_to_RNEA samples=" << samples << " dt=" << dt
              << " peak_admitted_ddq=" << peak_ddq << " peak_torque_Nm=" << peak_tau << std::endl;
    return 0;
  }
  {
    velocity_ik::ModelPinocchio ik(root+"/src/kuavo_assets/models/biped_s"+version+"/urdf/biped_s"+version+".urdf",
                                   "base_link", removed);
    ik.Finalize();auto context=ik.CreateDefaultContext();
    require(ik.num_positions()==21 && ik.num_velocities()==21,"IK dimensions match WBC");
    for(size_t k=0;k<info.dofNames.size();++k)
      require(ik.GetJointByName(info.dofNames[k]).position_start()==static_cast<int>(k+3),
              "IK/WBC controlled joint order");
    for(int sample=0;sample<128;++sample) {
      auto q=ik.GetPositions(*context);q.setZero();
      q.head(3)<<.1*sample,-.05*sample,.01*sample;
      for(size_t k=0;k<info.dofNames.size();++k) q[k+3]=.2*std::sin(.17*sample+.37*k);
      ik.SetPositions(context.get(),q);
      pinocchio::framesForwardKinematics(model,data,q);
      for(const auto* frame:{"base_link","waist_yaw_link","zarm_l1_link","zarm_r1_link",
                            "zarm_l4_link","zarm_r4_link","zarm_l7_end_effector","zarm_r7_end_effector"}) {
        require(model.existFrame(frame),"WBC frame exists");
        const auto actual=ik.GetFrameByName(frame).CalcPoseInWorld(*context);
        const auto& expected=data.oMf[model.getFrameId(frame)];
        require((actual.p-expected.translation()).norm()<1e-12,"IK/WBC FK position");
        require((actual.R.matrix()-expected.rotation()).norm()<1e-12,"IK/WBC FK rotation");
      }
    }
  }
  RneaSettings s;
  s.torqueLimit=vector_t::Constant(18,1e6);
  s.torqueRateLimit=vector_t::Constant(18,1e12);
  s.accelerationLimit=vector_t::Constant(18,1e4);
  s.jerkLimit=vector_t::Constant(18,1e12);
  s.dynamicRampSeconds=0.001;
  SystemObservation m;
  m.state=vector_t::Zero(21);m.input=vector_t::Zero(21);
  m.state.segment(3,4)<<-0.2,0.4,-0.2,0.1;
  DynamicsReference r;
  r.q=m.state;r.v=m.input;r.acceleration=vector_t::Zero(18);

  s.mode="gravity";
  RneaBackend gravity(interface,info,s);
  auto result=gravity.update(r,m,0.002,0.001);
  require(result.valid,"gravity output valid");
  vector_t g=pinocchio::computeGeneralizedGravity(model,data,m.state);
  near(result.torque,g.tail(18),"gravity matches Pinocchio");
  // A deliberately remote target cannot inject an extra software PD term.
  r.q.tail(18).array()+=0.3;r.v.tail(18).array()+=0.2;
  near(gravity.update(r,m,0.002,0.001).torque,g.tail(18),"no hidden reference PD");
  auto moved=m;moved.state.head(3)<<2,-3,1.2;moved.input.head(3)<<1,2,3;
  near(gravity.update(r,moved,0.002,0.001).torque,g.tail(18),"base frozen explicitly");
  s.mode="bias";
  m.input.tail(18).setLinSpaced(18,-0.3,0.3);
  RneaBackend bias(interface,info,s);
  const vector_t expectedBias=pinocchio::rnea(model,data,m.state,m.input,vector_t::Zero(21));
  near(bias.update(r,m,0.002,0).torque,expectedBias.tail(18),"bias matches RNEA");
  s.mode="full";
  r.acceleration.setLinSpaced(18,-0.4,0.4);r.accelerationValid=true;
  vector_t a=vector_t::Zero(21);a.tail(18)=r.acceleration;
  RneaBackend full(interface,info,s);
  const vector_t expectedFull=pinocchio::rnea(model,data,m.state,m.input,a);
  near(full.update(r,m,0.002,0).torque,expectedFull.tail(18),"full matches RNEA");
  pinocchio::crba(model,data,m.state);
  matrix_t M=data.M.selfadjointView<Eigen::Upper>();
  near(expectedFull,M*a+expectedBias,"RNEA equals M*a+nle, full physical coupling");
  {
    using namespace humanoid_controller;
    const auto legacy = legacyDdqGains(.4, .5);
    require((legacy.head<4>().array() == .4).all() &&
            (legacy.tail<14>().array() == .2).all(), "legacy gains resolved once at initialization");
    std::vector<double> configured(18);
    for (int j = 0; j < 18; ++j) configured[j] = j * .04;
    const auto gains = configuredDdqGains(configured);
    auto scaled = r;
    scaled.acceleration = gains.cwiseProduct(r.acceleration);
    auto expected_a = vector_t::Zero(21).eval();
    expected_a.tail(18) = scaled.acceleration;
    const vector_t expected = (M * expected_a + expectedBias).tail(18);
    scaled.accelerationGain = .01;  // Old WBC diagnostic metadata cannot scale RNEA.
    scaled.formalVelocityAdmitted = true;
    RneaBackend once(interface, info, s);
    near(once.update(scaled, m, .002, 0).rawTorque, expected, "single 18-axis inertia scaling");
    const auto ref_v = scaled.v;
    auto filtered = s;
    filtered.accelerationCutoffHz = 40.;
    RneaBackend cutoff(interface, info, filtered);
    auto lowpass = cutoff.update(scaled, m, .002, 0);
    const double alpha = -std::expm1(-2. * M_PI * 40. * .002);
    near(lowpass.rawTorque, (expectedBias + alpha * M * expected_a).tail(18), "40 Hz acceleration step");
    near(scaled.v, ref_v, "filter only touches torque input");
    rejects([]{configuredDdqGains(std::vector<double>(17));}, "gain table dimension");
    rejects([]{configuredDdqGains(std::vector<double>(18, 1.1));}, "gain table range");
    std::cout << "P1 ddq legacy_lower=" << legacy[0] << " legacy_arm=" << legacy[4]
              << " scale_once_error_Nm=" << (once.update(scaled,m,.002,0).rawTorque-expected).norm()
              << " acceleration_filter_alpha=" << alpha << std::endl;
  }
  {
    auto fr = r; fr.accelerationValid = false;
    fr.formalVelocityAdmitted = true;
    auto fs = s;
    fs.coulombTorque.setConstant(2.); fs.viscousCoefficient.setConstant(.15);
    fs.frictionScale.setConstant(.7); fs.frictionVelocity.setConstant(.05);
    RneaBackend friction(interface,info,fs), disabled(interface,info,s);
    auto torqueDifference = [&](double dq) -> vector_t {
      fr.v.tail(18).setConstant(dq);
      const auto ff = friction.update(fr,m,.002,0);
      const auto off = disabled.update(fr,m,.002,0);
      near(off.rawTorque,expectedBias.tail(18),"zero disturbance when friction disabled");
      return ff.rawTorque-off.rawTorque;
    };
    for (double dq : {-.4, -.05, -1.e-8, 0., 1.e-8, .05, .4}) {
      const double predicted = .7*2.*std::tanh(dq/.05)+.15*dq;
      near(torqueDifference(dq),vector_t::Constant(18,predicted),"friction is continuous and uses q_ref velocity");
    }
    std::cout << "P1 friction_off_Nm=0 zero_Nm=" << torqueDifference(0.).norm()
              << " at_1e-8_Nm=" << torqueDifference(1.e-8)[0] << std::endl;
    fr.formalVelocityAdmitted = false;
    near(torqueDifference(.4), vector_t::Zero(18), "unowned/intervened reference does not drive friction");
    fs.frictionScale[3]=.851;
    rejects([&]{RneaBackend invalid(interface,info,fs);},"eta above 0.85");
    fs.frictionScale[3]=.85; fs.frictionVelocity[3]=0.;
    rejects([&]{RneaBackend invalid(interface,info,fs);},"zero smoothing speed");
    fs.frictionVelocity[3]=.081;
    rejects([&]{RneaBackend invalid(interface,info,fs);},"smoothing speed above calibrated range");
  }
  // Loss of ddq preserves bias instead of zeroing torque.
  r.accelerationValid=false;
  near(full.update(r,m,0.002,0).torque,expectedBias.tail(18),"invalid ddq falls back to bias");
  require(full.update(r,m,0.002,0.2).valid,"delayed state does not stop dynamics");
  require(full.update(r,m,0.002,-0.1).valid,"measurement age does not stop dynamics");
  require(full.update(r,m,0.2,0).valid,"long cycle does not stop dynamics");
  require(!full.update(r,m,0.0,0).valid,"zero dt rejected");
  require(!full.update(r,m,-0.002,0).valid,"negative dt rejected");
  require(!full.update(r,m,std::numeric_limits<double>::quiet_NaN(),0).valid,"NaN dt rejected");
  require(!full.update(r,m,std::numeric_limits<double>::infinity(),0).valid,"infinite dt rejected");
  auto bad=m;bad.input[4]=std::numeric_limits<double>::quiet_NaN();
  require(!full.update(r,bad,0.002,0).valid,"NaN measurement rejected");
  auto badRef=r;badRef.q[4]=std::numeric_limits<double>::infinity();
  require(!full.update(badRef,m,0.002,0).valid,"nonfinite reference rejected");
  badRef=r;badRef.accelerationValid=true;badRef.acceleration.resize(1);
  require(!full.update(badRef,m,0.002,0).valid,"wrong ddq dimension rejected");
  auto badInfo=info;std::swap(badInfo.dofNames[0],badInfo.dofNames[1]);
  rejects([&]{RneaBackend x(interface,badInfo,s);},"joint permutation rejected");
  auto badSettings=s;badSettings.mode="typo";
  rejects([&]{RneaBackend x(interface,info,badSettings);},"invalid mode rejected");
  badSettings=s;badSettings.torqueLimit[0]=0;
  rejects([&]{RneaBackend x(interface,info,badSettings);},"invalid limits rejected");
  badSettings=s;badSettings.velocityCutoffHz=std::numeric_limits<double>::quiet_NaN();
  rejects([&]{RneaBackend x(interface,info,badSettings);},"nonfinite setting rejected");

  // Test bounded transition and active limits independently of formula equality.
  s.torqueLimit.setConstant(2.0);s.torqueRateLimit.setConstant(10.0);
  s.jerkLimit.setConstant(100.0);s.dynamicRampSeconds=0.2;
  RneaBackend limited(interface,info,s);
  auto previous=limited.update(r,m,0.002,0);
  require(previous.valid && previous.torqueLimited,"torque saturation reported");
  for(int i=0;i<300;++i) {
    r.accelerationValid=i%2==0;r.acceleration.setConstant((i % 2) ?100:-100);
    auto next=limited.update(r,m,0.002,0);
    require(next.valid && next.torque.cwiseAbs().maxCoeff()<=2.0+1e-9,"absolute torque bound");
    require((next.torque-previous.torque).cwiseAbs().maxCoeff()<=0.020000001,"slew bound incl ddq validity chatter");
    previous=next;
  }
  require(previous.saturationSeconds>0.1,"persistent saturation observable");

  // Recover the applied acceleration from torque at a fixed, stationary pose.
  // This checks the final acceleration AFTER startup ramp, not just a filter's
  // internal state; ramp-after-slew would violate this contract.
  auto smoothSettings=s;
  smoothSettings.torqueLimit.setConstant(1e6);
  smoothSettings.torqueRateLimit.setConstant(1e12);
  smoothSettings.accelerationLimit.setConstant(2.0);
  smoothSettings.jerkLimit.setConstant(1.0);
  RneaBackend smooth(interface,info,smoothSettings);
  auto still=m;still.input.setZero();
  auto smoothReference=r;smoothReference.acceleration.setConstant(100.0);
  vector_t previousA=vector_t::Zero(18);
  const matrix_t jointM=M.bottomRightCorner(18,18);
  for(int i=0;i<300;++i) {
    smoothReference.accelerationValid=i<150;
    const auto next=smooth.update(smoothReference,still,0.002,0);
    require(next.valid,"ramped full output valid");
    const vector_t recovered=jointM.ldlt().solve(next.rawTorque-g.tail(18));
    require(recovered.cwiseAbs().maxCoeff()<=2.0+1e-8,"final acceleration bound");
    require((recovered-previousA).cwiseAbs().maxCoeff()<=0.00200001,"final jerk bound during ramp and loss of ddq");
    previousA=recovered;
  }

  // Replay direction reversals at each tuned IK jerk * 0.25. Recover the
  // applied acceleration from real model torque to detect additional FF lag.
  auto alignedSettings=smoothSettings;
  alignedSettings.dynamicRampSeconds=.001;
  alignedSettings.accelerationLimit.setConstant(100.);
  alignedSettings.jerkLimit << 200,200,200,200,6250,6250,500,6250,1000,1500,1500,
                                             6250,6250,500,6250,1000,1500,1500;
  RneaBackend aligned(interface,info,alignedSettings);
  auto legacySettings=alignedSettings;legacySettings.jerkLimit.tail(14).setConstant(500.);
  RneaBackend legacy(interface,info,legacySettings);
  auto reversal=r;reversal.accelerationValid=true;reversal.acceleration.setZero();
  double legacyError=0.,alignedError=0.;
  for(int tick=0;tick<1000;++tick) {
    const double sign=((tick/20)%2) ? -1. : 1.;
    for(int j=0;j<18;++j) reversal.acceleration[j]=std::clamp(
        reversal.acceleration[j]+sign*alignedSettings.jerkLimit[j]*.002,-10.,10.);
    const auto tuned=aligned.update(reversal,still,.002,0.);
    const auto old=legacy.update(reversal,still,.002,0.);
    require(tuned.valid && old.valid,"aligned reversal valid");
    const vector_t aTuned=jointM.ldlt().solve(tuned.rawTorque-g.tail(18));
    const vector_t aOld=jointM.ldlt().solve(old.rawTorque-g.tail(18));
    alignedError=std::max(alignedError,(aTuned-reversal.acceleration).cwiseAbs().maxCoeff());
    legacyError=std::max(legacyError,(aOld-reversal.acceleration).cwiseAbs().maxCoeff());
  }
  require(alignedError<1e-8,"per-joint jerk adds no second acceleration delay");
  require(legacyError>1.,"baseline reversal fixture must expose old lag");
  std::cout<<"PASS 1000 reversal cycles, acceleration error aligned="<<alignedError<<" baseline="<<legacyError<<'\n';

  // Startup gravity ramp eliminates instantaneous 150-200 Nm FIRST_CMD shock while
  // converging smoothly to exact full gravity support after startupTorqueRampSeconds.
  {
    auto sr = s;
    sr.mode = "gravity";
    sr.torqueLimit.setConstant(1e6);
    sr.torqueRateLimit.setConstant(1e12);
    sr.startupTorqueRampSeconds = 0.35;
    RneaBackend ramped(interface, info, sr);
    auto still_pose = m;
    still_pose.input.setZero();
    auto still_ref = r;
    still_ref.v.setZero();
    still_ref.acceleration.setZero();
    still_ref.accelerationValid = false;
    const auto first = ramped.update(still_ref, still_pose, 0.002, 0.0);
    require(first.valid, "startup ramped first tick valid");
    require(first.torque.norm() < 0.005 * g.tail(18).norm(), "first tick torque starts near zero without step shock");
    vector_t prev = first.torque;
    double max_step = prev.cwiseAbs().maxCoeff();
    for (int tick = 1; tick < 200; ++tick) {
      const auto next = ramped.update(still_ref, still_pose, 0.002, 0.0);
      require(next.valid, "startup ramp tick valid");
      max_step = std::max(max_step, (next.torque - prev).cwiseAbs().maxCoeff());
      prev = next.torque;
    }
    // Max per-tick step of cosine ramp over 0.35s is (pi/2)*(dt/0.35)*max|g| (~0.9% of peak gravity).
    require(max_step < 0.02 * g.tail(18).cwiseAbs().maxCoeff(), "startup gravity ramp slew strictly bounded");
    near(prev, g.tail(18), "startup gravity ramp converges exactly to full gravity after 0.35s");
    auto bad_sr = sr;
    bad_sr.startupTorqueRampSeconds = -0.1;
    rejects([&]{RneaBackend x(interface, info, bad_sr);}, "negative startupTorqueRampSeconds rejected");
  }

  // Model Data must be private to the backend.
  data.tau.setConstant(123.0);
  limited.update(r,m,0.002,0);
  require((data.tau.array()==123.0).all(),"Pinocchio Data not shared");
  std::vector<double> times;
  for(int i=0;i<12000;++i) {
    const auto start=std::chrono::steady_clock::now();
    require(limited.update(r,m,0.002,0).valid,"long-run finite output");
    times.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count());
  }
  std::sort(times.begin(),times.end());
  std::cout<<"PASS "<<checks<<" checks, actual s"<<version<<" model, 12000 cycles; wall us median="
           <<times[6000]<<" p99="<<times[11880]<<" max="<<times.back()<<" (container, not robot RT guarantee)\n";
  return 0;
 } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
