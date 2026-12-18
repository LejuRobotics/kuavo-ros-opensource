#!/usr/bin/env python3
"""Regression test for 21D base linkage controller fixes in humanoidController_wheel_absolute:
1) World-to-body velocity transform uses raw /odom yaw (immune to startup setOdomReset() offset).
2) /move_base/base_cmd_vel defaults to 50 Hz (matching urobot consumption), does not flood at 500 Hz
   when steadily stopped or base_locked, and still publishes immediately (0 ms) on moving->stop edges.
3) Non-finite 21D worldVel fails closed to zero and resets the velocity limiter.
"""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
wheel = root.parent / "humanoid-wheel-control/humanoid_wheel_interface"
hdr = (root / "include/wheel_arm_abs_vel/humanoid_controllers/absolute/humanoidController_wheel_absolute.h").read_text()
src = (root / "src/absolute/humanoidController_wheel_absolute.cpp").read_text()

assert "double base_cmd_vel_publish_rate_{50.0};" in hdr, "Expected 50 Hz default base_cmd_vel_publish_rate_"
assert "bool last_cmd_vel_stopped_{false};" in hdr, "Expected last_cmd_vel_stopped_ state member"

yaw_begin = src.index("    double raw_odom_yaw = observation_wheel_.state[2];")
yaw_end = src.index("    markStageMs(\"sensor_obs\");", yaw_begin)
yaw_block = src[yaw_begin:yaw_end]

sel_begin = src.index("    if (use_whole_body_base_reference_ && wholeBodyIkAuthorityOwned)")
sel_end = src.index("    else if (fixed_velocity_ik_pipeline_ && velocity_ik_base_control_)", sel_begin)
sel_block = src[sel_begin:sel_end]

pub_begin = src.index("      velCmdMsg = humanoidController_wheel_wbc::applyMobileBaseLock(velCmdMsg, base_locked_);")
pub_end = src.index("    }else{", pub_begin)
pub_block = src[pub_begin:pub_end]

program = r"""
#include <Eigen/Core>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#define ROS_INFO_STREAM(...)
#include "wheel_arm_abs_vel/humanoid_controllers/MobileBaseLock.h"
#include "humanoid_wheel_interface/motion_planner/VelocityLimiter.h"

namespace geometry_msgs {
struct Vector { double x=0, y=0, z=0; };
struct Twist { Vector linear, angular; };
}
using vector_t = Eigen::VectorXd;
using Twist = geometry_msgs::Twist;

struct FakeControlDataManager {
  vector_t base_link_pose = vector_t::Zero(7);
  bool valid = true;
  bool getRealtimeBaseLinkPose(vector_t& out) const {
    if (!valid) return false;
    out = base_link_pose;
    return true;
  }
};

std::unique_ptr<FakeControlDataManager> control_data_manager_ = std::make_unique<FakeControlDataManager>();
struct { vector_t state = vector_t::Zero(21); } observation_wheel_;
struct { vector_t dq = vector_t::Zero(21); } wholeBodyIkReference;
bool use_whole_body_base_reference_ = true;
bool wholeBodyIkAuthorityOwned = true;
bool wholeBodyIkReferenceApplied = true;
bool base_locked_ = false;
bool enable_mpc_ = false;
bool baseCmdVelStatus_ = true;
enum class SoftPauseState { IDLE, PAUSED };
std::atomic<SoftPauseState> soft_pause_state_{SoftPauseState::IDLE};
std::string velocity_ik_base_gate_reason_;
auto velLimiter_ = std::make_shared<ocs2::mobile_manipulator::VelocityLimiter>(3);
std::unique_ptr<const ocs2::mobile_manipulator::VelocityLimiter> base_velocity_limiter_zero_;
double base_cmd_vel_publish_rate_ = 50.0;
std::chrono::steady_clock::time_point last_cmd_vel_pub_time_{};
bool last_cmd_vel_stopped_ = false;

struct FakePub {
  std::vector<std::pair<int, Twist>> sent;
  int current_tick = 0;
  void publish(const Twist& t) { sent.emplace_back(current_tick, t); }
} cmdVelPub_;

Eigen::Vector3d cmdVelWorldToBody(const Eigen::Vector3d& w, double yaw) {
  const double c = std::cos(-yaw), s = std::sin(-yaw);
  return Eigen::Vector3d(c * w.x() - s * w.y(), s * w.x() + c * w.y(), w.z());
}

void setRawOdomYaw(double raw_yaw, double startup_reset_yaw) {
  observation_wheel_.state[2] = std::atan2(std::sin(raw_yaw - startup_reset_yaw),
                                           std::cos(raw_yaw - startup_reset_yaw));
  control_data_manager_->base_link_pose.resize(7);
  control_data_manager_->base_link_pose << 1.0, 2.0, 0.185,
      std::cos(0.5 * raw_yaw), 0.0, 0.0, std::sin(0.5 * raw_yaw);
  control_data_manager_->valid = true;
}

void step(int tick_ms, std::chrono::steady_clock::time_point t0) {
  cmdVelPub_.current_tick = tick_ms;
  const auto updateWallStart = t0 + std::chrono::milliseconds(tick_ms);
""" + yaw_block + r"""
  geometry_msgs::Twist velCmdMsg;
""" + sel_block + pub_block + r"""
}

int main() {
  velLimiter_->setAccelerationLimits(Eigen::Vector3d(0.9, 0.9, 1.2), Eigen::Vector3d(0.9, 0.9, 1.2));
  velLimiter_->setAccelerationDt(0.002);
  base_velocity_limiter_zero_ = std::make_unique<const ocs2::mobile_manipulator::VelocityLimiter>(*velLimiter_);
  const auto t0 = std::chrono::steady_clock::now();

  // 1. World->body yaw invariance even when startup setOdomReset() captured psi0 = 90deg / 180deg / -135deg!
  for (double psi0 : {0.0, 1.57079632679, 3.14159265359, -2.35619449019}) {
    const double raw_yaw = psi0 + 0.35;
    setRawOdomYaw(raw_yaw, psi0);
    // IK commands pure +x body motion in raw /odom world frame:
    const Eigen::Vector3d v_body_cmd(0.25, -0.10, 0.20);
    const double c = std::cos(raw_yaw), s = std::sin(raw_yaw);
    wholeBodyIkReference.dq.head(3) << c * v_body_cmd.x() - s * v_body_cmd.y(),
                                       s * v_body_cmd.x() + c * v_body_cmd.y(),
                                       v_body_cmd.z();
    *velLimiter_ = *base_velocity_limiter_zero_;
    last_cmd_vel_pub_time_ = {};
    last_cmd_vel_stopped_ = false;
    cmdVelPub_.sent.clear();
    // Run 300 ticks (0.6 s @ 500 Hz) so limiter reaches steady state.
    for (int k = 0; k < 300; ++k) step(k * 2, t0);
    assert(!cmdVelPub_.sent.empty());
    // 0.6 s at 50 Hz = 30 msgs (allow 29..31 for boundary)
    assert(cmdVelPub_.sent.size() >= 29 && cmdVelPub_.sent.size() <= 31);
    const auto& last = cmdVelPub_.sent.back().second;
    assert(std::abs(last.linear.x - v_body_cmd.x()) < 1e-6);
    assert(std::abs(last.linear.y - v_body_cmd.y()) < 1e-6);
    assert(std::abs(last.angular.z - v_body_cmd.z()) < 1e-6);
  }

  // 2. Immediate 0 ms stop edge on moving -> stopped, then 50 Hz steady zero (NO 500 Hz flood!)
  setRawOdomYaw(1.2, 1.2);
  wholeBodyIkReference.dq.head(3) << 0.1, 0.2, 0.0;
  *velLimiter_ = *base_velocity_limiter_zero_;
  last_cmd_vel_pub_time_ = {};
  last_cmd_vel_stopped_ = false;
  cmdVelPub_.sent.clear();
  step(0, t0);  // tick 0 ms: publishes moving command
  assert(cmdVelPub_.sent.size() == 1);
  wholeBodyIkReference.dq.head(3).setZero();
  step(2, t0);  // tick 2 ms (only 2 ms later!): MUST publish zero IMMEDIATELY!
  assert(cmdVelPub_.sent.size() == 2);
  assert(cmdVelPub_.sent.back().first == 2);
  assert(cmdVelPub_.sent.back().second.linear.x == 0.0 &&
         cmdVelPub_.sent.back().second.linear.y == 0.0 &&
         cmdVelPub_.sent.back().second.angular.z == 0.0);
  // Next 1000 ms (500 ticks) steadily stopped: must publish ~50 times, NOT 500 times!
  const size_t before_steady = cmdVelPub_.sent.size();
  for (int k = 2; k <= 501; ++k) step(k * 2, t0);
  const size_t steady_count = cmdVelPub_.sent.size() - before_steady;
  assert(steady_count >= 49 && steady_count <= 51);

  // 3. base_locked=true steady state also throttled to 50 Hz (no 500 Hz flood!)
  base_locked_ = true;
  wholeBodyIkReference.dq.head(3) << 0.3, 0.0, 0.0;
  cmdVelPub_.sent.clear();
  last_cmd_vel_pub_time_ = {};
  last_cmd_vel_stopped_ = false;
  for (int k = 0; k < 500; ++k) step(k * 2, t0);
  assert(cmdVelPub_.sent.size() >= 49 && cmdVelPub_.sent.size() <= 51);
  for (const auto& item : cmdVelPub_.sent) {
    assert(item.second.linear.x == 0.0 && item.second.linear.y == 0.0 && item.second.angular.z == 0.0);
  }

  // 4. Non-finite worldVel fails closed to zero
  base_locked_ = false;
  wholeBodyIkReference.dq.head(3) << std::numeric_limits<double>::quiet_NaN(), 0.1, 0.0;
  last_cmd_vel_stopped_ = false;
  cmdVelPub_.sent.clear();
  step(2000, t0);
  assert(cmdVelPub_.sent.size() == 1);
  assert(cmdVelPub_.sent.back().second.linear.x == 0.0 &&
         cmdVelPub_.sent.back().second.linear.y == 0.0 &&
         cmdVelPub_.sent.back().second.angular.z == 0.0);

  return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="wheel-base-linkage-test-") as d:
    p = Path(d)
    (p / "ros").mkdir()
    (p / "ros/ros.h").write_text("// VelocityLimiter only includes ros/ros.h without calling it.\n")
    (p / "test.cpp").write_text(program)
    subprocess.run([
        "g++", "-std=c++17", "-O2", "-pthread",
        "-I" + str(p), "-I/usr/include/eigen3",
        "-I" + str(root / "include"), "-I" + str(wheel / "include"),
        str(p / "test.cpp"), str(wheel / "src/motion_planner/VelocityLimiter.cpp"),
        "-o", str(p / "test"),
    ], check=True)
    subprocess.run([str(p / "test")], check=True)
print("PASS: 21D raw-odom yaw invariance, 50 Hz steady throttle, 0 ms stop edge, NaN fail-closed")
