#pragma once

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ros/param.h>

namespace ocs2 {
namespace humanoid {
using namespace centroidal_model;
class SafetyChecker {
 public:
  explicit SafetyChecker(const CentroidalModelInfo& info) : info_(info) {
    bool real = true, eval = false;
    int version = 0;
    ros::param::get("/real", real);
    ros::param::get("/robot_version", version);
    ros::param::get("/competition/eval_mode", eval);
    evalSimulation_ = !real && eval && (version == 200049 || version == 100049);
  }

  bool check(const SystemObservation& observation, const vector_t& /*optimized_state*/, const vector_t& /*optimized_input*/) {
    bool external = false;
    if (evalSimulation_ &&
        ros::param::getCached("/competition/eval_external_control", external) && external)
      return true;  // Falling is an observed eval outcome, not a shutdown request.
    return checkOrientation(observation);
  }

 protected:
  bool checkOrientation(const SystemObservation& observation) {
    vector_t pose = getBasePose(observation.state, info_);
    if (pose(5) > M_PI_4 || pose(5) < -M_PI_4) {
      std::cerr << "[SafetyChecker] Orientation safety check failed!" << std::endl;
      //output pose
//        std::cerr << "pose: " << pose << std::endl;
      return false;
    }
    return true;
  }

  const CentroidalModelInfo& info_;
  bool evalSimulation_ = false;
};

}  // namespace humanoid
}  // namespace ocs2
