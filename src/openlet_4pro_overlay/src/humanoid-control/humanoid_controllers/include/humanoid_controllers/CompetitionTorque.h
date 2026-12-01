#pragma once
// Competition-only finalization. /joint_cmd is the final torque, never a PD request.
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <kuavo_msgs/jointCmd.h>
#include <kuavo_msgs/robotHandPosition.h>
#include <kuavo_msgs/sensorsData.h>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace humanoid_controller {
class CompetitionTorque {
 public:
  explicit CompetitionTorque(ros::NodeHandle& nh) {
    ros::NodeHandle private_nh("~");
    private_nh.param("competition_final_torque", enabled_, false);
    if (!enabled_) return;
    bool real = true;
    nh.getParam("/real", real);
    int version = 0;
    nh.getParam("/robot_version", version);
    nh.param("/competition/eval_mode", eval_mode_, false);
    nh.param("/competition/gripper_kp", gripper_kp_, 10.);
    if (!std::isfinite(gripper_kp_) || gripper_kp_ <= 0.)
      throw std::runtime_error("Invalid gripper tracking gain");
    // Task-specific ready opening, still driven through the final joint_cmd torque.
    double ready_gripper_q = 0.;
    nh.param("/competition/ready_gripper_q", ready_gripper_q, 0.);
    if (!std::isfinite(ready_gripper_q) || ready_gripper_q < -.4 || ready_gripper_q > 0.)
      throw std::runtime_error("Invalid ready gripper position");
    dexterous_ = version == 100049;
    const size_t joints = dexterous_ ? 48 : 30;
    hand_target_.assign(joints - 28, ready_gripper_q);
    if (dexterous_ && (!nh.getParam("/competition/finger_ranges", finger_ranges_) || finger_ranges_.size() != 20))
      throw std::runtime_error("Missing dexterous joint ranges");
    if (real || (version != 200049 && !dexterous_))
      throw std::runtime_error("Competition final torque requires a supported simulated 4pro");
    if (!nh.getParam("/competition/torque_limits", limits_) || limits_.size() != joints)
      throw std::runtime_error("Competition requires model-derived torque limits");
    if (!nh.getParam("/competition/joint_names", names_) || names_.size() != joints)
      throw std::runtime_error("Competition requires the model command order");
    if (!nh.getParam("/competition/tracking_kp", kp_) || kp_.size() != 28 ||
        !nh.getParam("/competition/tracking_kd", kd_) || kd_.size() != 28)
      throw std::runtime_error("Expected 28 competition joint tracking gains");
    for (size_t i = 0; i < 28; ++i)
      if (!std::isfinite(kp_[i]) || !std::isfinite(kd_[i]) || kp_[i] < 0 || kd_[i] < 0)
        throw std::runtime_error("Invalid competition joint tracking gains");
    for (double limit : limits_)
      if (!std::isfinite(limit) || limit <= 0) throw std::runtime_error("Invalid torque limit");
    std::vector<double> moments;
    if (!nh.getParam("/competition/head_first_moments", moments) || moments.size() != 6)
      throw std::runtime_error("Expected model-derived 200049 head first moments");
    for (double value : moments)
      if (!std::isfinite(value)) throw std::runtime_error("Invalid head first moment");
    head_first_ = Eigen::Vector3d(moments[0], moments[1], moments[2]);
    head_second_ = Eigen::Vector3d(moments[3], moments[4], moments[5]);
    imu_sub_ = nh.subscribe<kuavo_msgs::sensorsData>("/sensors_data_raw", 1,
      [this](const kuavo_msgs::sensorsData::ConstPtr& msg) {
        const auto& q = msg->imu_data.quat;
        Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
        if (!orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1.) > .01) return;
        std::lock_guard<std::mutex> lock(mutex_);
        gravity_ = orientation.normalized().conjugate() * Eigen::Vector3d(0., 0., -9.81);
        imu_received_ = ros::WallTime::now();
      }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
    std::string path;
    if (!nh.getParam("/competition/actuator_config", path))
      throw std::runtime_error("Missing actuator compensation config");
    auto params = YAML::LoadFile(path)["actuator_params"];
    if (!params.IsSequence() || params.size() != 14)
      throw std::runtime_error("Expected 14 arm compensation parameters");
    for (size_t i = 0; i < 14; ++i) {
      damping_[i] = params[i]["damping"].as<double>();
      friction_[i] = params[i]["frictionLoss"].as<double>();
      threshold_[i] = params[i]["frictionThreshold"].as<double>();
      alpha_[i] = params[i]["frictionAlpha"].as<double>();
    }
    state_sub_ = nh.subscribe<sensor_msgs::JointState>("/joint_states", 1,
      [this](const sensor_msgs::JointState::ConstPtr& msg) {
        if (msg->name != names_ || msg->position.size() != names_.size() || msg->velocity.size() != names_.size()) return;
        for (size_t i = 0; i < names_.size(); ++i)
          if (!std::isfinite(msg->position[i]) || !std::isfinite(msg->velocity[i])) return;
        std::lock_guard<std::mutex> lock(mutex_);
        q_ = msg->position; dq_ = msg->velocity; received_ = ros::WallTime::now();
      }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());
    hand_sub_ = nh.subscribe<kuavo_msgs::robotHandPosition>("/control_robot_hand_position", 1,
      [this](const kuavo_msgs::robotHandPosition::ConstPtr& msg) {
        if (blocksExternalCommands()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (dexterous_) {
          if (msg->left_hand_position.size() != 6 || msg->right_hand_position.size() != 6) return;
          // Inspire channel order: thumb MCP, thumb CMC, then four paired fingers.
          constexpr int channel[] = {1, 0, 2, 2, 3, 3, 4, 4, 5, 5};
          for (size_t i = 0; i < hand_target_.size(); ++i) {
            const auto& hand = i < 10 ? msg->left_hand_position : msg->right_hand_position;
            hand_target_[i] = std::min<int>(100, hand[channel[i % 10]]) * .01 * finger_ranges_[i];
          }
          return;
        }
        if (eval_mode_ && !msg->left_hand_position.empty()) {
          double value = msg->left_hand_position[0];
          if (std::isfinite(value)) hand_target_[0] = -.4 * (1. - std::clamp(value, 0., 100.) / 100.);
        }
        // Left hand keeps the ready pose during task1.
        if (!msg->right_hand_position.empty()) {
          double value = msg->right_hand_position[0];
          if (std::isfinite(value)) hand_target_[1] = -.4 * (1. - std::clamp(value, 0., 100.) / 100.);
        }
      });
  }

  bool enabled() const { return enabled_; }
  bool blocksExternalCommands() const {
    bool blocked = false;
    return enabled_ && eval_mode_ &&
        ros::param::getCached("/competition/eval_commands_blocked", blocked) && blocked;
  }

  bool finalize(kuavo_msgs::jointCmd& msg) {
    if (!enabled_) return true;
    std::lock_guard<std::mutex> lock(mutex_);
    if (q_.empty() || imu_received_.isZero()) return false;  // initialization barrier, physics remains paused
    if ((ros::WallTime::now() - received_).toSec() > .1)
      throw std::runtime_error("Competition joint feedback stale");
    if ((ros::WallTime::now() - imu_received_).toSec() > .1)
      throw std::runtime_error("Competition IMU feedback stale");
    if (msg.tau.size() != 28 || msg.joint_q.size() != 28 || msg.joint_v.size() != 28)
      throw std::runtime_error("Unexpected 200049 controller dimensions");
    // Same compensation as mujoco_cpp: ddq=0, commanded/measured velocity friction switch.
    // It is deliberately applied BEFORE publishing, never inside the simulator.
    for (size_t i = 0; i < 14; ++i) {
      double v = msg.joint_v[12+i];
      if (v * dq_[12+i] < 0) v = -v;
      if (std::abs(v) < threshold_[i]) v = 0;
      msg.tau[12+i] += damping_[i] * dq_[12+i] + friction_[i] * std::tanh(alpha_[i] * v);
    }
    // WBC inverse dynamics plus joint tracking correction, all before publication.
    for (size_t i = 0; i < 28; ++i)
      msg.tau[i] += kp_[i] * (msg.joint_q[i] - q_[i]) + kd_[i] * (msg.joint_v[i] - dq_[i]);
    // Native head PD has no gravity feedforward. Balance the real head/camera
    // mass in the publisher, so zero steady error does not require a PD torque.
    const Eigen::Matrix3d yaw = Eigen::AngleAxisd(q_[26], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d pitch_moment = yaw *
      (Eigen::AngleAxisd(q_[27], Eigen::Vector3d::UnitY()) * head_second_);
    msg.tau[26] -= Eigen::Vector3d::UnitZ().dot((yaw * head_first_ + pitch_moment).cross(gravity_));
    msg.tau[27] -= (yaw * Eigen::Vector3d::UnitY()).dot(pitch_moment.cross(gravity_));
    for (size_t i = 0; i < hand_target_.size(); ++i) {
      msg.joint_q.push_back(hand_target_[i]);
      msg.joint_v.push_back(0);
      msg.tau.push_back(gripper_kp_ * (hand_target_[i] - q_[28+i]) - (dexterous_ ? .04 : .5) * dq_[28+i]);
    }
    msg.tau_max = limits_;
    msg.tau_ratio.assign(names_.size(), 1.);
    msg.joint_kp.assign(names_.size(), 0.);
    msg.joint_kd.assign(names_.size(), 0.);
    msg.control_modes.assign(names_.size(), 2);
    for (size_t i = 0; i < names_.size(); ++i) {
      if (!std::isfinite(msg.tau[i])) throw std::runtime_error("Nonfinite final torque");
      msg.tau[i] = std::clamp(msg.tau[i], -limits_[i], limits_[i]);
    }
    if (msg.header.stamp.isZero()) msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "competition_final_tau_v1";
    return true;
  }
 private:
  bool enabled_ = false;
  double gripper_kp_ = 10.;
  std::mutex mutex_;
  ros::Subscriber state_sub_, hand_sub_, imu_sub_;
  ros::WallTime imu_received_;
  bool eval_mode_ = false;
  Eigen::Vector3d head_first_, head_second_, gravity_;
  ros::WallTime received_;
  std::vector<double> q_, dq_, limits_, kp_, kd_;
  std::vector<std::string> names_;
  bool dexterous_ = false;
  std::vector<double> hand_target_, finger_ranges_;
  std::array<double, 14> damping_{}, friction_{}, threshold_{}, alpha_{};
};
}  // namespace humanoid_controller
