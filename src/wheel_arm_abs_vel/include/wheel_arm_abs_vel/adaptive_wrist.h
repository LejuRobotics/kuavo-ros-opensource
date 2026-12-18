#pragma once

#include "wheel_arm_abs_vel/chest_wrist_mapping.h"

namespace wheel_arm_abs_vel::chest_wrist {

// Angle from the neutral forearm to the upper-arm direction about positive URDF J4.
inline double straightElbowAngle(const Eigen::Vector3d& shoulder, const Eigen::Vector3d& elbow,
                                 const Eigen::Vector3d& j6, const Eigen::Vector3d& joint_axis) {
  if (!joint_axis.allFinite() || std::abs(joint_axis.norm() - 1.) > 1.e-8)
    throw std::invalid_argument("invalid URDF J4 axis");
  const auto planar = [&](const Eigen::Vector3d& v) -> Eigen::Vector3d {
    return v - joint_axis * joint_axis.dot(v);
  };
  const Eigen::Vector3d upper = planar(elbow - shoulder), forearm = planar(j6 - elbow);
  if (!(upper.norm() > 1.e-9 && forearm.norm() > 1.e-9))
    throw std::invalid_argument("undefined URDF shoulder-J4-J6 alignment");
  return std::atan2(joint_axis.dot(forearm.cross(upper)), forearm.dot(upper));
}

inline Target absoluteWristTarget(const Pose& observation, const Pose& tool) {
  const Eigen::Quaterniond joint7 = (observation.orientation * tool.orientation.conjugate()).normalized();
  return {{observation.position, joint7},
          {observation.position + joint7 * tool.position, observation.orientation}};
}

}  // namespace wheel_arm_abs_vel::chest_wrist
