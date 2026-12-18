#pragma once

#include "wheel_arm_abs_vel/rigid_teleop/mapper.h"
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <time.h>

namespace rigid_teleop {
inline int64_t hostTimeNs() {
  timespec stamp;
  clock_gettime(CLOCK_MONOTONIC, &stamp);
  return int64_t(stamp.tv_sec) * 1000000000 + stamp.tv_nsec;
}
template <class T> Vec xyz(const T& p) { return {p.x, p.y, p.z}; }
template <class T> void setXyz(T& p, const Vec& v) { p.x=v.x(); p.y=v.y(); p.z=v.z(); }
inline Sample readPose(const geometry_msgs::Pose& p) {
  Sample s;
  s.p = xyz(p.position);
  s.q = {p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z};
  return s;
}
inline bool validPose(const Sample& s) {
  return s.p.allFinite() && std::abs(s.q.squaredNorm()-1.) < 1e-4;
}
inline geometry_msgs::Pose writePose(const Sample& s) {
  geometry_msgs::Pose p;
  setXyz(p.position, s.p);
  p.orientation.x=s.q.x(); p.orientation.y=s.q.y(); p.orientation.z=s.q.z(); p.orientation.w=s.q.w();
  return p;
}
inline geometry_msgs::Twist writeTwist(const Sample& s) {
  geometry_msgs::Twist t;
  setXyz(t.linear, s.v); setXyz(t.angular, s.w);
  return t;
}
} // namespace rigid_teleop
