// Run against a dedicated test ROS master, never a live robot master.
#include <ros/ros.h>
#include <ocs2_mpc/SystemObservation.h>
#include <humanoid_controllers/SafetyChecker.h>
#include <cassert>
#include <iostream>

int main(int argc, char** argv) {
  ros::init(argc, argv, "eval_orientation_test");
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner(1);
  spinner.start();
  ocs2::CentroidalModelInfo info;
  info.stateDim = 12;
  ocs2::SystemObservation observation;
  observation.state = ocs2::vector_t::Zero(12);
  observation.state[11] = 1.1;  // More than the normal 45-degree orientation limit.
  auto check = [&]() {
    ocs2::humanoid::SafetyChecker checker(info);
    return checker.check(observation, observation.state, observation.input);
  };
  for (int version : {200049, 100049}) {
    ros::param::set("/robot_version", version);
    for (double angle : {-1.1, 1.1}) {
      observation.state[11] = angle;
      ros::param::set("/real", false);
      ros::param::set("/competition/eval_mode", true);
      ros::param::set("/competition/eval_external_control", false);
      ros::WallDuration(.1).sleep();
      ocs2::humanoid::SafetyChecker checker(info);
      assert(!checker.check(observation, observation.state, observation.input));
      ros::param::set("/competition/eval_external_control", true);
      ros::WallDuration(.1).sleep();
      assert(checker.check(observation, observation.state, observation.input));
      ros::param::set("/competition/eval_external_control", false);
      ros::WallDuration(.1).sleep();
      assert(!checker.check(observation, observation.state, observation.input));
      ros::param::set("/competition/eval_external_control", true);
      ros::WallDuration(.1).sleep();
      ros::param::set("/competition/eval_mode", false);
      assert(!check());  // action/collect unchanged.
      ros::param::set("/competition/eval_mode", true);
      ros::param::set("/real", true);
      assert(!check());  // Real robot never bypassed.
    }
    std::cout << "PASS version=" << version
              << " init/handover/revoke/action-collect/real at +/-1.1rad" << std::endl;
  }
  ros::param::set("/real", false);
  ros::param::set("/robot_version", 49);
  assert(!check());  // Other robot configurations unchanged.
  observation.state[11] = 0.;
  assert(check());   // Normal orientation remains accepted.
  std::cout << "PASS scoped eval orientation checks" << std::endl;
}
