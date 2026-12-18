// Offline replay of exactly the inputs seen by the executing controller.
#include <wheel_arm_abs_vel/humanoid_wheel_wbc/RneaBackend.h>
#include <wheel_arm_abs_vel/RigidDynamicsSample.h>
#include <humanoid_wheel_interface/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ros/package.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <yaml-cpp/yaml.h>
#include <cstdio>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace dyn = ocs2::mobile_manipulator;
using ocs2::vector_t;

dyn::RneaSettings settingsFrom(const YAML::Node& yaml, const std::string& task) {
  dyn::RneaSettings settings;
  settings.mode=yaml["mode"].as<std::string>();
  settings.velocityCutoffHz=yaml["velocity_cutoff_hz"].as<double>();
  settings.accelerationCutoffHz=yaml["acceleration_cutoff_hz"].as<double>();
  settings.dynamicRampSeconds=yaml["dynamic_ramp_seconds"].as<double>();
  vector_t limits=vector_t::Zero(11);
  ocs2::loadData::loadEigenMatrix(task,"torqueLimitsTask",limits);
  settings.torqueLimit.resize(18);
  settings.torqueLimit << limits.head(4),limits.tail(7),limits.tail(7);
  settings.torqueLimit*=yaml["torque_limit_ratio"].as<double>();
  auto table=[&](const std::string& key) -> vector_t {
    const auto v=yaml[key].as<std::vector<double>>();
    return Eigen::Map<const vector_t>(v.data(),v.size());
  };
  auto groups=[&](const std::string& key) -> vector_t {
    if (yaml[key]) return table(key);
    vector_t v(18);
    v.head(4).setConstant(yaml[key+"_lower"].as<double>());
    v.tail(14).setConstant(yaml[key+"_arm"].as<double>());
    return v;
  };
  settings.torqueRateLimit=groups("torque_rate");
  settings.accelerationLimit=groups("acceleration_limit");
  settings.jerkLimit=groups("jerk_limit");
  settings.coulombTorque=table("tau_c");
  settings.viscousCoefficient=table("b");
  settings.frictionScale=table("friction_comp_scale");
  settings.frictionVelocity=table("v0");
  return settings;
}

int main(int argc, char** argv) {
  if (argc!=4 && argc!=5) {
    std::cerr<<"Usage: replay_rigid_rnea BAG ROBOT_VERSION OUTPUT.csv [rigid-profile.yaml]\n";
    return 2;
  }
  std::string temporary;
  try {
    const std::string version=argv[2];
    if (version.empty() || version.find_first_not_of("0123456789")!=std::string::npos)
      throw std::invalid_argument("expected numeric robot version");
    const auto task=ros::package::getPath("humanoid_wheel_interface")+"/config/kuavo_s"+version+"/task.info";
    const auto urdf=ros::package::getPath("kuavo_assets")+"/models/biped_s"+version+"/urdf/biped_s"+version+".urdf";
    const auto profile=argc==5?std::string(argv[4]):ros::package::getPath("wheel_arm_abs_vel")+"/config/rnea_rigid_controller.yaml";
    std::vector<std::string> removed;
    ocs2::loadData::loadStdVector<std::string>(task,"model_information.removeJoints",removed,false);
    auto type=dyn::ManipulatorModelType::WheelWorldBasedMobileManipulator;
    auto model=dyn::createPinocchioInterface(urdf,type,removed);
    auto info=dyn::createManipulatorModelInfo(model,type,"base_link","waist_yaw_link",{});
    dyn::RneaBackend backend(model,info,settingsFrom(YAML::LoadFile(profile),task));
    rosbag::Bag bag(argv[1],rosbag::bagmode::Read);
    rosbag::View view(bag,rosbag::TopicQuery("/dynamics/rigid_replay_input"));
    if (!view.size()) throw std::invalid_argument("bag lacks /dynamics/rigid_replay_input");
    std::string pattern=std::string(argv[3])+".XXXXXX";
    const int fd=mkstemp(pattern.data());
    if (fd<0) throw std::runtime_error("could not create output file");
    close(fd);
    temporary=pattern;
    std::ofstream out(temporary);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out<<"stamp_ns,cycle,dt,torque_limited,rate_limited";
    for (const auto& name:info.dofNames) out<<','<<name;
    out<<'\n'<<std::setprecision(17);
    uint64_t prev=0;
    for (const auto& entry:view) {
      auto m=entry.instantiate<wheel_arm_abs_vel::RigidDynamicsSample>();
      if (!m || (prev && m->cycle!=prev+1))
        throw std::invalid_argument("incompatible or discontinuous controller-cycle trace");
      prev=m->cycle;
      const auto vec=[](const auto& a){return Eigen::Map<const vector_t>(a.data(),a.size());};
      dyn::DynamicsReference ref;
      ref.q=vec(m->reference_q); ref.v=vec(m->reference_dq);
      ref.acceleration=vec(m->admitted_acceleration);
      ref.accelerationValid=m->acceleration_valid; ref.formalVelocityAdmitted=m->velocity_admitted;
      ocs2::SystemObservation obs; obs.state=vec(m->measured_q); obs.input=vec(m->measured_dq);
      const auto r=backend.update(ref,obs,m->dt,0.);
      if (!r.valid) throw std::runtime_error(r.reason);
      out<<m->header.stamp.toNSec()<<','<<m->cycle<<','<<m->dt<<','<<int(r.torqueLimited)<<','<<int(r.rateLimited);
      for (Eigen::Index j=0;j<r.torque.size();++j) out<<','<<r.torque[j];
      out<<'\n';
    }
    out.close();
    if (std::rename(temporary.c_str(),argv[3])) throw std::runtime_error("could not commit replay output");
    std::cout<<"Replayed "<<view.size()<<" controller ticks with "<<profile<<"\n";
  } catch(const std::exception& e) {if (!temporary.empty()) std::remove(temporary.c_str());std::cerr<<e.what()<<'\n';return 1;}
}
