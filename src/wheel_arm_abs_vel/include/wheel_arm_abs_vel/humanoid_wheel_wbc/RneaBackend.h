#pragma once
#include <pinocchio/fwd.hpp>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <humanoid_wheel_interface/ManipulatorModelInfo.h>
#include "wheel_arm_abs_vel/humanoid_wheel_wbc/DynamicsBackend.h"
#include <string>
#include <vector>

namespace ocs2 { namespace mobile_manipulator {

struct RneaSettings {
  std::string mode = "full";  // gravity | bias | full
  vector_t torqueLimit, torqueRateLimit, accelerationLimit, jerkLimit;
  double accelerationCutoffHz = 0.;  // Legacy profile bypasses the acceleration filter.
  vector_t coulombTorque = vector_t::Zero(18);
  vector_t viscousCoefficient = vector_t::Zero(18);
  vector_t frictionScale = vector_t::Zero(18);
  vector_t frictionVelocity = vector_t::Constant(18, .05);
  double velocityCutoffHz = 30.0;
  double dynamicRampSeconds = 0.2;
  // Optional smooth C1 cosine startup torque ramp from 0 -> full gravity feedforward
  // (0.0 disables and preserves immediate gravity seeding for unit tests/offline calls).
  double startupTorqueRampSeconds = 0.0;
};

// Fixed planar base, free-space rigid-body feedforward. No WBC/QP dependency.
// q/v use the model coordinates; actuated outputs are mapped by joint name.
class RneaBackend final : public DynamicsBackend {
 public:
  RneaBackend(const PinocchioInterface& interface, const ManipulatorModelInfo& info,
              const RneaSettings& settings);
  const char* name() const override { return "rnea"; }
  DynamicsResult update(const DynamicsReference&, const SystemObservation&,
                        double dt, double measurementAge) override;
 private:
  PinocchioInterface interface_;
  RneaSettings settings_;
  std::vector<int> velocityIndices_;
  vector_t q_, v_, a_, filteredV_, filteredA_, previousTorque_;
  vector_t gravity_, bias_, full_;
  vector_t accelerationLowpass_;
  bool frictionEnabled_ = false;
  bool initialized_ = false;
  double elapsed_ = 0.0, saturationSeconds_ = 0.0;
};
}}
