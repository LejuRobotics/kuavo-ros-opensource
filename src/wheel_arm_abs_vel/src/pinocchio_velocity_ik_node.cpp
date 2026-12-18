#include "wheel_arm_abs_vel/RigidTeleopTarget.h"
#include "wheel_arm_abs_vel/VrHapticEvent.h"
#include "../velocity_ik/adaptive_bandwidth.h"
#include "../velocity_ik/forearm_roll_task.h"
#include "../velocity_ik/wrist_margin_allocation.h"
#include "../velocity_ik/natural_elbow_swivel.h"
#include "../velocity_ik/base_reachability_planner.h"
#include "wheel_arm_abs_vel/RigidTeleopAnchor.h"
#include "wheel_arm_abs_vel/rigid_teleop/ros_geometry.h"
#include <wheel_arm_abs_vel/motion_capture_ik/S6MotionProfile.h>
#include "wheel_arm_abs_vel/model/FullModelContract.h"
#include "wheel_arm_abs_vel/humanoid_controllers/ExecutionProducerLease.h"
#include "wheel_arm_abs_vel/humanoid_controllers/ClockedReferenceFreshness.h"
#include "wheel_arm_abs_vel/humanoid_controllers/ExecutionClockIdentity.h"
#include "../velocity_ik/async_diagnostics.h"
#include "../velocity_ik/runtime_timing_probe.h"
#include "../velocity_ik/runtime_thread_partition.h"
#include "../velocity_ik/hold_diagnostics.h"
#include <iomanip>
#include "wheel_arm_abs_vel/humanoid_controllers/WholeBodyReferenceShmRos.h"
#include "../velocity_ik/channel_observation.h"
#include "../velocity_ik/startup_readiness.h"
#include "../velocity_ik/continuous_reference.h"
#include "../velocity_ik/continuous_torso_orientation.h"
#include "../velocity_ik/fixed_prepare_transaction.h"
#include "../velocity_ik/sample_freshness.h"
#include "../velocity_ik/stop_reserve.h"
#include "../velocity_ik/exact_stop.h"
#include "../velocity_ik/operating_envelope.h"
#include "../velocity_ik/temporal_cost.h"
#include "../velocity_ik/joint_jerk.h"
#include "../velocity_ik/fixed_bandwidth_reference.h"
#include "../velocity_ik/third_order_position_reference.h"
#include "../velocity_ik/shm_phase_lock.h"
#include <cerrno>
#include <ctime>
#include "../velocity_ik/teleop_continuity.h"
#include <nlohmann/json.hpp>
#include "wheel_arm_abs_vel/motion_capture_ik/runtime/E2eDeadline.h"
#include <algorithm>
#include <atomic>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include "../velocity_ik/model_pinocchio.h"
#include "../velocity_ik/weighted_qp.h"
#include <nav_msgs/Odometry.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/Bool.h>

#include <geometry_msgs/PoseStamped.h>
#include <kuavo_msgs/sensorsData.h>
#include <kuavo_msgs/twoArmHandPose.h>
#include <kuavo_msgs/Float32MultiArrayStamped.h>

#include "wheel_arm_abs_vel/rigid_teleop/control_state.h"
#include "wheel_arm_abs_vel/adaptive_wrist.h"
#include "wheel_arm_abs_vel/sew_angle.h"

namespace wrist = wheel_arm_abs_vel::chest_wrist;
#include "wheel_arm_abs_vel/VelocityIkFeasibilityDebug.h"
#include "wheel_arm_abs_vel/VelocityIkShadow.h"
#include "wheel_arm_abs_vel/WholeBodyIkReference.h"
#include "wheel_arm_abs_vel/motion_capture_ik/whole_body_arm_record.h"
#include "motion_capture_ik/json.hpp"
#include "wheel_arm_abs_vel/motion_capture_ik/whole_body_dof_layout.h"
#include "wheel_arm_abs_vel/motion_capture_ik/whole_body_motion_policy.h"
#include "wheel_arm_abs_vel/motion_capture_ik/whole_body_recruitment.h"

namespace {

using motion_capture_ik::whole_body_ik::DofLayout;
using motion_capture_ik::whole_body_ik::DofGroup;
using motion_capture_ik::whole_body_ik::ArmPressure;
using motion_capture_ik::whole_body_ik::Recruitment;
using motion_capture_ik::whole_body_ik::calculateArmPressure;
using motion_capture_ik::whole_body_ik::risingPressure;
using motion_capture_ik::whole_body_ik::kArmCount;
using motion_capture_ik::whole_body_ik::kBaseDof;
using motion_capture_ik::whole_body_ik::kDofLayoutVersion;
using motion_capture_ik::whole_body_ik::kDualArmDof;
using motion_capture_ik::whole_body_ik::kJointsPerArm;
using motion_capture_ik::whole_body_ik::kLowerBodyDof;

using DecisionVector = Eigen::VectorXd;
using Vector7d = Eigen::Matrix<double, kJointsPerArm, 1>;
using DecisionMatrix = Eigen::MatrixXd;
using DecisionJacobian3d =
    Eigen::Matrix<double, 3, Eigen::Dynamic>;
using Matrix3x7d = Eigen::Matrix<double, 3, kJointsPerArm>;
using Matrix6x7d = Eigen::Matrix<double, 6, kJointsPerArm>;
constexpr int kTorsoConstraintCount = 4;
// Sensor/decision lower-body order is [knee, leg, waist_pitch, waist_yaw].
// Behavioural admission follows physical drivability from the top down.
constexpr std::array<int, kLowerBodyDof> kLowerRecruitmentOrder{3, 2, 1, 0};

enum class ShadowState : int {
  kWaitingForInput = 0,
  kTracking = 1,
  kStaleBraking = 2,
  kHold = 3,
  kModeBlocked = 4,
  kQpError = 5,
  kSafetyBraking = 6,
  kRecovering = 7,
  kPreparing = 8,
};

enum class TrackingSourceMode : int {
  kAuto = 0,
  kController = 1,
  kHand = 2,
};

enum class FeasibilityMode : int {
  kOff = wheel_arm_abs_vel::VelocityIkFeasibilityDebug::MODE_OFF,
  kShadow = wheel_arm_abs_vel::VelocityIkFeasibilityDebug::MODE_SHADOW,
  kActive = wheel_arm_abs_vel::VelocityIkFeasibilityDebug::MODE_ACTIVE,
};

bool allFinite(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

Eigen::Vector3d rotationLog(const Eigen::Matrix3d& rotation) {
  Eigen::AngleAxisd angle_axis(rotation);
  if (!std::isfinite(angle_axis.angle()) || !allFinite(angle_axis.axis())) {
    return Eigen::Vector3d::Zero();
  }
  return angle_axis.axis() * angle_axis.angle();
}

Eigen::Vector3d orientationError(const Eigen::Quaterniond& target,
                                 const Eigen::Quaterniond& current) {
  Eigen::Quaterniond delta = target * current.conjugate();
  if (delta.w() < 0.0) {
    delta.coeffs() *= -1.0;
  }
  delta.normalize();
  return rotationLog(delta.toRotationMatrix());
}

template <typename Derived>
double maxAbs(const Eigen::MatrixBase<Derived>& value) {
  return value.size() == 0 ? 0.0 : value.cwiseAbs().maxCoeff();
}

// Both recording names carry the same sample. Only serialize for connected recorders.
template <typename Message>
class RecordingPublisher {
 public:
  void advertise(ros::NodeHandle& nh, const std::string& topic) {
    public_topic_ = nh.advertise<Message>(topic, 2);
    record_topic_ = nh.advertise<Message>("/whole_body_velocity_ik/record" + topic, 2);
  }

  bool subscribed() const {
    return public_topic_.getNumSubscribers() || record_topic_.getNumSubscribers();
  }

  void publish(const Message& message) const {
    if (public_topic_.getNumSubscribers()) public_topic_.publish(message);
    if (record_topic_.getNumSubscribers()) record_topic_.publish(message);
  }

 private:
  ros::Publisher public_topic_;
  ros::Publisher record_topic_;
};

}  // namespace

class PinocchioVelocityIk {
 public:
  PinocchioVelocityIk() : nh_(), pnh_("~") {
    initializeDecisionStorage();
    loadParameters();
    buildModel();
    initializeUnlockPlanner();
    if (reachability_base_enabled_) {
      initializeReachabilityPlanner();
    } else if (rigid_input_ && clearance_barrier_enabled_) {
      initializeRealtimeClearanceModel();
    }
    {
      wheel_arm_abs_vel::WholeBodyIkReference layout;
      populateDecisionLayout(&layout);
      layout.header.frame_id = layout.world_frame = world_frame_name_;
      layout.session_frame = session_frame_name_;
      layout.execution_clock_domain = execution_clock_domain_;
      layout.producer_instance = execution_instance_;
      layout.q.resize(21); layout.dq.resize(21); layout.ddq.resize(21);
      layout.stopping_acceleration.resize(21);
      layout.position_lower.resize(21); layout.position_upper.resize(21);
      if (!kuavo_reference_shm::encode(layout, formal_payload_template_))
        throw std::runtime_error("Formal reference metadata exceeds fixed SHM layout");
    }
    if (reachability_base_enabled_ || clearance_barrier_enabled_) {
      weighted_qp_.prepareWorkspaces({{decisionDofCount(), kTorsoConstraintCount},
                                      {decisionDofCount() + 2, kTorsoConstraintCount + 2},
                                      {decisionDofCount() + 2, kTorsoConstraintCount + velocity_ik::kMaxActiveCbfContacts},
                                      {kLowerBodyDof, kTorsoConstraintCount}});
    } else {
      weighted_qp_.prepareWorkspaces({{decisionDofCount(), kTorsoConstraintCount},
                                      {kLowerBodyDof, kTorsoConstraintCount}});
    }

    pnh_.param("diagnostics_async", diagnostics_async_, true);
    pnh_.setParam("ik_backend", "PINOCCHIO_VELOCITY_IK_WEIGHTED_QP_V1");
    pnh_.setParam("qp_backend", "ProxQP");
    std::cout << "MODEL=PINOCCHIO IK_LEVEL=VELOCITY QP=WEIGHTED_SINGLE SOLVER=PROXQP ELBOW="
              << (natural_elbow_swivel_settings_.enabled ?
                      (natural_elbow_swivel_settings_.use_stereographic
                           ? (natural_elbow_swivel_settings_.nullspace_projection ? "NULLSPACE_STEREO_SEW" : "NATURAL_STEREO_SEW")
                           : "NATURAL_DROOP_SEW") : "OFF")
              << (natural_elbow_swivel_settings_.enabled ?
                      (natural_elbow_swivel_settings_.use_stereographic ? " SEW=STEREO" : " SEW=DROOP") : " SEW=OFF")
              << (roll_settings_.enabled ? " ROLL_DECOUPLE=ON" : "")
              << (rigid_bandwidth_.coherent_filter_enabled ? " FILTER=BSCP_C2_ULTRA" : "")
              << " HQP=OFF SQP=OFF REFERENCE=D_STYLE_TRAPEZOIDAL" << std::endl;

#ifndef VELOCITY_IK_OFFLINE_TEST
    if (use_controller_startup_arm_pose_) {
      controller_startup_arm_pose_sub_ = nh_.subscribe(
          "/whole_body_velocity_ik/controller_startup_arm_pose", 1,
          &PinocchioVelocityIk::controllerStartupArmPoseCallback, this);
    }
    continuity_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(
        "/whole_body_velocity_ik/diagnostics/continuity_v1", 2);
    haptic_pub_ = nh_.advertise<wheel_arm_abs_vel::VrHapticEvent>(
        "/wheel_arm/vr_haptic_event", 8);

    terminal_stop_sub_ = nh_.subscribe<std_msgs::Bool>(
        "/stop_robot", 1, [this](const std_msgs::Bool::ConstPtr& msg) {
          if (!msg || !msg->data) return;
          double captured_ns = 0.;
          {
            // Serialize the terminal latch with formal publication. A false
            // event or a later target cannot reactivate this process.
            std::lock_guard<std::mutex> lock(terminal_publication_mutex_);
            if (terminal_stop_requested_.exchange(true)) return;
            captured_ns = monotonicNs();
          }
          ROS_WARN("[VelocityIk] terminal stop latched monotonic_ns=%.0f; "
                   "formal publication disabled; restart required", captured_ns);
        }, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay());

    reference_transport_.configure(nh_,formal_reference_topic_,true);
    pnh_.setParam("reference_transport_active",reference_transport_.shm()?"shm":"ros");
    if (!reference_transport_.shm())
      execution_owner_sub_ = nh_.subscribe<wheel_arm_abs_vel::WholeBodyIkReference>(
          formal_reference_topic_ + "/execution_owner",2,
          [this](const wheel_arm_abs_vel::WholeBodyIkReference::ConstPtr& msg) {
            acceptExecutionFeedback(msg);
          },ros::VoidConstPtr(),ros::TransportHints().tcpNoDelay());
    rigid_limits_pub_=nh_.advertise<std_msgs::Float64MultiArray>("/wheel_arm/rigid_joint_limits",1,true);
    std_msgs::Float64MultiArray limits;
    for (const auto* v : {&velocity_limit_, &acceleration_limit_})
      limits.data.insert(limits.data.end(),v->data()+3,v->data()+21);
    rigid_limits_pub_.publish(limits);  // [velocity18, acceleration18], canonical non-base order
    rigid_anchor_pub_=nh_.advertise<wheel_arm_abs_vel::RigidTeleopAnchor>("/wheel_arm/rigid_anchor",1);
    target_sub_=nh_.subscribe("/wheel_arm/rigid_teleop_target",1,&PinocchioVelocityIk::rigidTargetCallback,this,ros::TransportHints().tcpNoDelay());
    robot_state_sub_ = nh_.subscribe(
        robot_state_topic_, 2,
        &PinocchioVelocityIk::robotStateCallback, this,
        ros::TransportHints().tcpNoDelay());
    if (enable_base_motion_) {
      base_state_sub_ = nh_.subscribe(base_state_topic_, 2, &PinocchioVelocityIk::baseStateCallback, this,
                                      ros::TransportHints().tcpNoDelay());
      if (reachability_base_enabled_) {
        reachability_base_diag_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(
            "/whole_body_velocity_ik/diagnostics/reachability_base_v1", 8);
      }
    } else {
      ROS_INFO("[VelocityIkShadow] Fixed-base mode does not require an odometry publisher; base x/y/yaw remain hard locked at the reference origin");
    }
    mode_sub_ = nh_.subscribe(mode_topic_, 2, &PinocchioVelocityIk::modeCallback, this);
    controller_target_qpos_sub_ = nh_.subscribe(
        "/humanoid_wheel/target_qpos", 1,
        &PinocchioVelocityIk::controllerTargetQposCallback, this,
        ros::TransportHints().tcpNoDelay());

    cycle_timing_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/cycle_timing", 32);
    bool runtime_probe_enabled=false;
    pnh_.param("runtime_probe_enabled",runtime_probe_enabled,false);
    if(runtime_probe_enabled) {
      bool audit=false, detail_enabled=true;
      int stride=10;
      pnh_.param("communication_full_rate_audit",audit,false);
      pnh_.param("runtime_probe_detail_stride",stride,10);
      pnh_.param("runtime_probe_detail_enabled",detail_enabled,true);
      if(audit) { stride=1; detail_enabled=true; }
      if(stride<1)throw std::runtime_error("runtime_probe_detail_stride must be positive");
      const auto probe_pub=nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_+"/ik_runtime_probe_v1",32);
      const auto summary_pub=nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_+"/ik_runtime_window_v1",8);
      runtime_probe_.start([probe_pub,summary_pub,stride,detail_enabled,
                           window=velocity_ik::runtime_probe::WindowStats{}]
                          (const velocity_ik::runtime_probe::Record& r) mutable {
        window.merge(r.window);  // Includes every cycle, before detail decimation.
        if(!window.cycles)return;
        if(window.cycles<static_cast<uint64_t>(stride) && r.size!=0)return;
        std_msgs::Float64MultiArray summary;
        summary.data={1.,r.serial,r.session,r.generation,r.reference,double(window.cycles),
            window.wall_max,window.cpu_max,window.voluntary,window.involuntary,
            window.minor,window.major,double(window.overflow),r.dropped};
        summary_pub.publish(summary); window={};
        // No detail allocation/fill on skipped cycles or with details disabled.
        if(!detail_enabled || r.size==0)return;
        std_msgs::Float64MultiArray msg;
        msg.data.reserve(10+7*r.size);
        msg.data={1.,r.pid,r.tid,r.serial,r.session,r.generation,r.reference,r.dropped,double(r.size),r.overflow?1.:0.};
        for(size_t i=0;i<r.size;++i) {
          const auto& p=r.points[i];
          msg.data.insert(msg.data.end(),{p.id,p.wall,p.cpu,p.voluntary,p.involuntary,p.minor,p.major});
        }
        probe_pub.publish(msg);
      });
    }

    qp_stats_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/qp_stats", 4);
    if (wrist_trace_enabled_) {
      layer_trace_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/phase1_layers_v1", 64);
    }
    if(joint_jerk_enabled_)joint_jerk_pub_=nh_.advertise<std_msgs::Float64MultiArray>(
        output_prefix_+"/joint_jerk_v1",8);
    q_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/q", 2);
    dq_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/dq", 2);
    ddq_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/ddq", 2);
    task_dq_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/task_dq", 2);
    status_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/status", 2);
    task_error_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/task_error", 2);
    channel_observation_pub_=nh_.advertise<std_msgs::Float64MultiArray>("/whole_body_velocity_ik/diagnostics/channel_observation",10);
    target_ff_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/target_twist_ff", 2);
    startup_readiness_pub_ = nh_.advertise<std_msgs::Float64MultiArray>(output_prefix_ + "/startup_readiness_v1", 2);

    reference_pub_ = nh_.advertise<wheel_arm_abs_vel::VelocityIkShadow>(output_prefix_ + "/reference", 2);
    if (enable_takeover_) {
      formal_reference_pub_ =
          nh_.advertise<wheel_arm_abs_vel::WholeBodyIkReference>(
              reference_transport_.shm()?formal_reference_topic_+"/shm_mirror":formal_reference_topic_, 2);
      initializeRecording();
    }
    if (enable_takeover_ && reference_transport_.shm()) {
      const auto publisher = formal_reference_pub_;
      formal_mirror_.start([publisher](const kuavo_reference_shm::Payload& payload) {
        wheel_arm_abs_vel::WholeBodyIkReference message;
        if (kuavo_reference_shm::decode(payload, message)) publisher.publish(message);
      });
    }
    ROS_INFO_STREAM("[VelocityIkShadow] ready: " << solver_rate_hz_ << " Hz reference supervisor, target=" << target_topic_
                                                  << ", robot_state=" << robot_state_topic_
                                                  << "[" << sensor_arm_start_index_ << ":"
                                                  << sensor_arm_start_index_ + kDualArmDof << "]"
                                                  << ", full_layout_dof="
                                                  << dof_layout_.fullDofCount()
                                                  << ", decision_dof="
                                                  << decisionDofCount()
                                                  << ", base_state="
                                                  << base_state_topic_
                                                  << ", world_frame="
                                                  << world_frame_name_
                                                  << ", session_frame="
                                                  << session_frame_name_
                                                  << ", output=" << output_prefix_
                                                  << ", tracking_source_mode="
                                                  << tracking_source_mode_name_
                                                  << ", feasibility_mode="
                                                  << feasibility_mode_name_
                                                  << ", takeover="
                                                  << (enable_takeover_ ? "enabled" : "disabled")
                                                  << ", formal_reference="
                                                  << formal_reference_topic_);
#endif
  }

  ~PinocchioVelocityIk() {
    stopReachabilityWorker();
    runtime_probe_.stop();
    formal_mirror_.stop();
    diagnostics_.stop();
  }

  void run() {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    if (reachability_base_enabled_) startReachabilityWorker();
    velocity_ik::configureIkThread();
    const int64_t period_ns = std::max<int64_t>(
        100000LL, static_cast<int64_t>(1.0e9 / std::max(solver_rate_hz_, 1.0)));
    int64_t next_due_ns = 0;
    kuavo_e2e::Deadline deadline(0);
    uint64_t runtime_probe_serial=0;
    while (ros::ok()) {
      velocity_ik::runtime_probe::Scope runtime_scope(runtime_probe_,++runtime_probe_serial);
      if (deadline.enabled()) deadline.wait();
      velocity_ik::runtime_probe::point(2);
      publishOnce();
      velocity_ik::runtime_probe::point(94);
      runtime_scope.reference(reference_sequence_);
      if (!deadline.enabled()) {
        timespec now_ts{};
        clock_gettime(CLOCK_MONOTONIC, &now_ts);
        const int64_t now_ns = static_cast<int64_t>(now_ts.tv_sec) * 1000000000LL + now_ts.tv_nsec;
        const int64_t pll_trim_ns = reference_transport_.shm()
            ? shm_phase_lock_.update(
                  period_ns,
                  last_formal_publish_steady_ns_.load(std::memory_order_relaxed),
                  last_owner_feedback_steady_ns_.load(std::memory_order_relaxed),
                  now_ns)
            : 0LL;
        if (next_due_ns == 0) {
          next_due_ns = now_ns + period_ns;
        } else {
          next_due_ns += period_ns + pll_trim_ns;
          // Skip expired releases instead of firing zero-sleep catch-up bursts
          if (next_due_ns < now_ns) {
            next_due_ns = now_ns + period_ns - ((now_ns - next_due_ns) % period_ns);
          }
        }
        timespec due_ts{static_cast<time_t>(next_due_ns / 1000000000LL),
                        static_cast<long>(next_due_ns % 1000000000LL)};
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &due_ts, nullptr) == EINTR) {}
      }
      velocity_ik::runtime_probe::point(96);
    }
    stopReachabilityWorker();
  }

 private:
  friend struct VelocityIkOfflineTest;
  struct ArmTarget {
    wrist::ElbowPlane human_elbow;
    Eigen::Vector3d hand_position{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond hand_orientation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d elbow_position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d hand_linear_ff{Eigen::Vector3d::Zero()};
    Eigen::Vector3d hand_angular_ff{Eigen::Vector3d::Zero()};
    Eigen::Vector3d elbow_linear_ff{Eigen::Vector3d::Zero()};
    bool elbow_valid{false};
  };

  struct WorkspaceProjection {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d velocity_map{Eigen::Matrix3d::Identity()};
    double raw_distance{0.0};
    double feasible_distance{0.0};
    double projection_distance{0.0};
  };

  struct HumanBodySample {
    Eigen::Vector3d root_position{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond root_orientation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d chest_position{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond chest_orientation{Eigen::Quaterniond::Identity()};
    velocity_ik::ContinuousTorsoOrientation torso_orientation;
    Eigen::Vector3d head_position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d left_shoulder_position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d right_shoulder_position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d root_linear_ff{Eigen::Vector3d::Zero()};
    Eigen::Vector3d chest_linear_ff{Eigen::Vector3d::Zero()};
    Eigen::Vector3d chest_angular_ff{Eigen::Vector3d::Zero()};
    std::string frame_id;
    uint64_t coordinate_epoch{0};
    bool root_valid{false};
    bool chest_valid{false};
    bool head_valid{false};
    bool left_shoulder_valid{false};
    bool right_shoulder_valid{false};
    bool high_confidence{false};

    bool torsoValid() const {
      // Optical confidence is metadata, not torso admission or continuity.
      return chest_valid;
    }
  };

  struct BodyIntent {
    Eigen::Vector2d root_translation{Eigen::Vector2d::Zero()};
    Eigen::Vector2d desired_base_translation{Eigen::Vector2d::Zero()};
    Eigen::Vector4d desired_torso_feature{Eigen::Vector4d::Zero()};
    Eigen::Vector3d mirror_translation{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d mirror_rotation{Eigen::Matrix3d::Identity()};
    Eigen::Vector2d desired_base_velocity{Eigen::Vector2d::Zero()};
    Eigen::Vector4d desired_torso_velocity{Eigen::Vector4d::Zero()};
    double root_translation_confidence{0.0};
    // relative_hand_motion is diagnostic only. Reach assistance is selected
    // from the robot arm's geometric reach/joint/singularity pressure, never
    // from how far the human moved since pressing the trigger.
    double relative_hand_motion{0.0};
    double reach_assist_demand{0.0};
    bool torso_valid{false};
  };

  enum class TargetFrameMode { kTorsoRelative=0, kWorldAligned=1, kUnaligned };
  struct TargetSnapshot {
    TargetFrameMode target_frame_mode = TargetFrameMode::kUnaligned;
    bool worldAligned() const { return target_frame_mode == TargetFrameMode::kWorldAligned; }
    std::array<bool,2> arm_pose_valid{{true,true}}, arm_twist_valid{}, arm_occluded_hold{};
    std::array<bool,2> arm_release_hold{{false,false}};
    std::array<unsigned,2> recovery_frames{};
    std::array<double,2> arm_entry_until_ns{};
    bool torso_twist_valid=false;
    uint8_t stiffness_mode=0;
    uint8_t pose_time_domain=0;  // RigidTeleopTarget clock domain of the source pose
    uint8_t base_control_mode=0;
    Eigen::Vector3d manual_base_twist_body{Eigen::Vector3d::Zero()};
    uint64_t base_realign_seq=0;
    bool hmd_intent_valid=false;
    Eigen::Vector3d hmd_chest_delta_world{Eigen::Vector3d::Zero()};
    double hmd_pitch_delta=0.0;
    double hmd_yaw_world=0.0;
    bool estimated_twists_valid=false;
    // Estimated acquisition instant in the local monotonic clock, one per
    // controlled hand and shared torso. Invalid/duplicate frames never renew it.
    std::array<double, 3> observation_ns{{0., 0., 0.}};
    uint64_t observation_sequence=0;
    std::array<ArmTarget, kArmCount> arm;
    std::array<velocity_ik::ChannelObservation, kArmCount> hand_observation;
    uint64_t body_observation_updates=0;
    double body_observation_host_ns=0, body_observation_dt=0;
    bool body_observation_changed=false;
    // The normal hand task is expressed in the robot torso frame.  A separate
    // world target exists only for explicit geometric reach assistance; it is
    // never used by ordinary Root/Chest body mirroring.
    std::array<ArmTarget, kArmCount> assist_arm_world;
    HumanBodySample body;
    BodyIntent body_intent;
    Eigen::Matrix3d body_mirror_rotation_world{Eigen::Matrix3d::Identity()};
    ros::WallTime receive_time;
    ros::Time source_stamp;
    double source_relative_age{0.0};
    ros::WallTime feedforward_sample_receive_time;
    ros::Time feedforward_sample_stamp;
    ros::WallTime body_feedforward_sample_receive_time;
    ros::Time body_feedforward_sample_stamp;
    std::string frame_id;
    uint8_t source{wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_UNKNOWN};
    uint64_t session_id{0};
    uint64_t generation{0};
    uint8_t absolute_state{0};
    uint8_t control_state{wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_INACTIVE};
    bool valid{false};
    bool torso_control_enabled{false};  // explicit operator permission, default locked
    bool torso_position_hold{false};
    uint64_t torso_operation_seq{0};
    bool arm_hold{false};
    uint64_t arm_operation_seq{0};

    bool feedforward_sample_valid{false};
    bool body_feedforward_sample_valid{false};
    uint64_t sequence{0};
    uint64_t unique_sequence{0};
    double receive_monotonic_ns=0;
    uint32_t source_frame_seq=0;
  };

  struct SessionBodyAnchor {
    HumanBodySample human;
    std::array<Eigen::Vector3d, kArmCount> neutral_hand_position{
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    Eigen::Vector4d robot_torso_feature{Eigen::Vector4d::Zero()};
    Eigen::Vector3d robot_torso_pivot_session{Eigen::Vector3d::Zero()};
    Eigen::Isometry3d robot_torso_pose_session{Eigen::Isometry3d::Identity()};
    Eigen::Vector2d accumulated_root_translation{Eigen::Vector2d::Zero()};
    Eigen::Vector4d accumulated_torso_delta{Eigen::Vector4d::Zero()};
    // Independent height/pitch clutch; yaw and hand alignment keep their anchors.
    Eigen::Vector2d position_resume_offset{Eigen::Vector2d::Zero()};
    uint64_t session_id{0};
    uint64_t generation{0};
    uint64_t coordinate_epoch{0};
    uint64_t base_coordinate_epoch{0};
    uint8_t source{wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_UNKNOWN};
    // A control-session restart is not a new human/robot calibration. Only a
    // previously ACTIVE map may survive X+B; PREPARE explicitly ends reuse.
    bool resume_mapping_valid{false};
    bool valid{false};
  };

  struct SolverRequest {
    uint64_t diagnostic_tick{0};
    bool catchup_correction=false;
    bool arm_entry=false;
    std::array<bool, kArmCount> rigid_arm_joint_entry{{false, false}};
    std::array<Vector7d, kArmCount> rigid_arm_joint_dq_des{Vector7d::Zero(), Vector7d::Zero()};
    std::array<double, kArmCount> rigid_arm_handoff_blend{{1.0, 1.0}};
    double acquisition_blend=1.;
    double input_budget=1.;
    TargetSnapshot target;
    DecisionVector reference_q;
    DecisionVector reference_dq;
    DecisionVector reference_ddq;
    // FK/tasks stay at reference_q. Measured state is used by the execution
    // governor, never substituted into the continuous reference trajectory.
    DecisionVector measured_q;
    DecisionVector measured_dq;
    std::array<double, kArmCount> arm_tracking_error{0.0, 0.0};
    bool measured_state_valid{false};
    uint64_t base_reference_seq{0};
    double cycle_dt{0.002};
    double target_age{std::numeric_limits<double>::infinity()};
    double feedforward_age{std::numeric_limits<double>::infinity()};
    double body_feedforward_age{std::numeric_limits<double>::infinity()};
    double lower_body_recruitment{0.0};
    std::array<double, kLowerBodyDof> lower_joint_recruitment{
        0.0, 0.0, 0.0, 0.0};
    double base_recruitment{0.0};
    bool base_velocity_task_active{false};
    bool base_relocating{false};
    bool low_pick_waist_assist{false};
    double low_pick_min_hand_z{1.0};
    double low_pick_floor_u{0.0};
    double bow_manifold_gate{1.0};
    double bend_squat_assist_blend{0.0};
    double bend_squat_min_hand_z{1.0};
    double bend_squat_pitch_delta{0.0};
    double hand_lean_assist_dx{0.0};
    double hand_lean_assist_pitch{0.0};
    Eigen::Vector3d base_desired_velocity_world{Eigen::Vector3d::Zero()};
    double base_velocity_weight{0.0};
    Eigen::Vector3d kinematic_base_pose{Eigen::Vector3d::Zero()};
    bool use_kinematic_base_pose{false};
    bool has_q_guide{false};
    Eigen::VectorXd q_guide;
    double q_guide_weight{0.0};
    std::array<double, kBaseDof> base_position_lower{0.0, 0.0, 0.0};
    std::array<double, kBaseDof> base_position_upper{0.0, 0.0, 0.0};
    bool base_session_bounds_valid{false};
    bool tracking{false};
  };

  struct SessionAnchor {
    Eigen::Vector2d translation{Eigen::Vector2d::Zero()};
    double yaw{0.0};
    uint64_t session_id{0};
    uint64_t generation{0};
    uint64_t base_coordinate_epoch{0};
    bool valid{false};
  };

  struct SessionTargetAlignment {
    // Per-arm rigid calibration from the frozen, chest-neutral Quest/session
    // mapping frame into the robot's shoulder-bearing torso frame.  Capturing
    // and applying the complete transform in the same frame avoids the former
    // bootstrap-time double rotation of world-coordinate offsets.
    std::array<Eigen::Isometry3d, kArmCount> torso_from_source{
        Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity()};
    uint64_t session_id{0};
    uint64_t generation{0};
    bool valid{false};
  };

  struct ReferenceHistorySample {
    ros::WallTime stamp;
    DecisionVector q;
  };

  struct SolverCandidate {
    std::array<std::array<double,3>, kArmCount> sew{};
    bool joint_jerk_active=false, joint_jerk_retry=false;
    bool diagnostics_due=false;
    bool jerk_diagnostics_due=false;
    int joint_jerk_first_code=0;
    // Per arm row: decision index, requested J, previous/next a, actual J,
    // excess, safety-relaxed flag, accepted lower/upper velocity.
    std::array<double,126> joint_jerk_diagnostics{};

    double continuity_relaxation=0.;
    double rt_min_clearance_m{std::numeric_limits<double>::infinity()};
    bool clearance_cbf_active{false};
    // Separate diagnostic ABI; never copied into the execution reference.
    // Final next-cycle velocity produced inside the common q/dq/ddq domain.
    // The publisher performs only a freshness/feasibility check; it does not
    // reshape this task with another trajectory state.
    DecisionVector task_dq;
    DecisionVector primary_dq;
    DecisionVector secondary_dq;
    DecisionMatrix primary_task_jacobian;
    DecisionVector primary_task_velocity;
    DecisionMatrix body_task_jacobian;
    DecisionVector body_task_velocity;
    // Exact dynamic domain used by the synchronous solve. A candidate is
    // committed only against this certificate; commit must not rebuild a
    // subtly different q/dq/ddq or torso domain.
    DecisionVector certified_dynamic_lower;
    DecisionVector certified_dynamic_upper;
    DecisionMatrix certified_constraint_matrix;
    DecisionVector certified_constraint_lower;
    DecisionVector certified_constraint_upper;
    bool dynamic_certificate_valid{false};
    std::array<double, kArmCount> sigma_min{0.0, 0.0};
    std::array<double, kArmCount> translation_sigma{0.0, 0.0};
    std::array<bool, kArmCount> singularity_escape_constraint_active{
        false, false};
    bool singularity_escape_constraint_fallback{false};
    Eigen::Vector3d base_vel_for_hands{Eigen::Vector3d::Zero()};
    std::array<double, kArmCount> primary_regularization{0.0, 0.0};
    std::array<double, kArmCount> orientation_task_scale{1.0, 1.0};
    std::array<double, kArmCount> position_task_weight_scale{1.0, 1.0};
    std::array<ArmPressure, kArmCount> arm_pressure{};
    Recruitment recruitment_target{};
    std::array<double, kLowerBodyDof> lower_joint_recruitment_target{
        0.0, 0.0, 0.0, 0.0};
    std::array<double, kLowerBodyDof> lower_joint_directional_effectiveness{
        0.0, 0.0, 0.0, 0.0};
    double geometric_reach_demand{0.0};
    double arm_only_task_residual{0.0};
    double arm_lower_task_residual{0.0};
    double lower_body_saturation{0.0};
    double primary_task_scale{1.0};
    std::array<double, kArmCount> translation_task_scale{1.0, 1.0};
    double solver_lower_body_recruitment{0.0};
    std::array<double, kLowerBodyDof> solver_lower_joint_recruitment{
        0.0, 0.0, 0.0, 0.0};
    double solver_base_recruitment{0.0};
    int primary_task_rank{0};
    int nullspace_dimension{0};
    double nullspace_residual{0.0};
    double primary_task_leakage{0.0};
    int secondary_return_code{-1100};
    std::array<double, 6> task_error{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    ros::WallTime finish_time;
    uint64_t base_reference_seq{0};
    uint64_t session_id{0};
    uint64_t generation{0};
    uint64_t target_seq{0};
    double solve_time_us{0.0};
    double torso_viability_relaxation{0.0};
    double torso_task_scale{0.0};
    double base_intent_task_scale{0.0};
    double torso_task_error{0.0};
    double base_intent_error{0.0};
    bool root_translation_intent_active{false};
    bool emergency_acceleration_used{false};
    bool solver_valid{false};
    int return_code{0};
  };

  struct HardBounds {
    DecisionVector lower;
    DecisionVector upper;
    DecisionVector position_velocity_lower, position_velocity_upper;
    DecisionVector stopping_lower, stopping_upper;
    bool emergency_acceleration_used{false};
    bool valid{false};
  };

  struct LinearConstraints {
    DecisionMatrix matrix;
    DecisionVector lower;
    DecisionVector upper;
    std::array<double, kTorsoConstraintCount> value{0.0, 0.0, 0.0,
                                                    0.0};
    std::array<double, kTorsoConstraintCount> position_lower{
        0.0, 0.0, 0.0, 0.0};
    std::array<double, kTorsoConstraintCount> position_upper{
        0.0, 0.0, 0.0, 0.0};
    bool valid{false};
  };

  struct SingularityConstraintSet {
    LinearConstraints linear;
    std::array<bool, kArmCount> active{false, false};
  };

  int decisionDofCount() const { return dof_layout_.decisionDofCount(); }

  int armDecisionIndex(int arm, int joint) const {
    return dof_layout_.armDecisionIndex(arm, joint);
  }

  int lowerBodyDecisionIndex(int joint) const {
    return lower_body_decision_indices_.at(static_cast<std::size_t>(joint));
  }

  int baseDecisionIndex(int dof) const {
    return base_decision_indices_.at(static_cast<std::size_t>(dof));
  }

  int baseDofForDecisionIndex(int decision_index) const {
    for (int dof = 0; dof < kBaseDof; ++dof) {
      if (baseDecisionIndex(dof) == decision_index) {
        return dof;
      }
    }
    throw std::out_of_range("decision index does not belong to the base");
  }

  int lowerBodyJointForDecisionIndex(int decision_index) const {
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      if (lowerBodyDecisionIndex(joint) == decision_index) {
        return joint;
      }
    }
    throw std::out_of_range(
        "decision index does not belong to the lower body");
  }

  bool isDecisionGroup(int decision_index, DofGroup group) const {
    return dof_layout_.decisionSpec(decision_index).group == group;
  }

  void lockBaseVelocity(DecisionVector* velocity) const {
    for (int dof = 0; dof < kBaseDof; ++dof) {
      (*velocity)(baseDecisionIndex(dof)) = 0.0;
    }
  }

  void synchronizeExogenousBasePosition(
      const DecisionVector& measured_q, DecisionVector* reference_q) const {
    for (int dof = 0; dof < kBaseDof; ++dof) {
      (*reference_q)(baseDecisionIndex(dof)) =
          measured_q(baseDecisionIndex(dof));
    }
  }

  std::array<double, 4> groupVelocityNorm(
      const DecisionVector& velocity) const {
    std::array<double, 4> squared_norm{0.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < decisionDofCount(); ++i) {
      const auto group = static_cast<std::size_t>(
          dof_layout_.decisionSpec(i).group);
      squared_norm.at(group) += velocity(i) * velocity(i);
    }
    for (double& value : squared_norm) {
      value = std::sqrt(value);
    }
    return squared_norm;
  }

  void populateBaseSessionBounds(SolverRequest* request) const {
    request->base_session_bounds_valid = session_anchor_.valid;
    if (!request->base_session_bounds_valid) {
      return;
    }
    const std::array<double, kBaseDof> center{
        session_anchor_.translation.x(), session_anchor_.translation.y(),
        session_anchor_.yaw};
    const std::array<double, kBaseDof> half_range{
        base_session_x_half_range_, base_session_y_half_range_,
        base_session_yaw_half_range_};
    for (int dof = 0; dof < kBaseDof; ++dof) {
      request->base_position_lower.at(dof) =
          center.at(dof) - half_range.at(dof);
      request->base_position_upper.at(dof) =
          center.at(dof) + half_range.at(dof);
    }
  }

  Matrix3x7d selectArmColumns(const DecisionJacobian3d& jacobian,
                              int arm) const {
    Matrix3x7d selected;
    for (int joint = 0; joint < kJointsPerArm; ++joint) {
      selected.col(joint) = jacobian.col(armDecisionIndex(arm, joint));
    }
    return selected;
  }

  void addArmValues(int arm, const Vector7d& value,
                    DecisionVector* target) const {
    for (int joint = 0; joint < kJointsPerArm; ++joint) {
      (*target)(armDecisionIndex(arm, joint)) += value(joint);
    }
  }

  void initializeDecisionStorage() {
    const int dof = decisionDofCount();
    const std::vector<int> base_indices =
        dof_layout_.decisionIndices(DofGroup::kBase);
    if (base_indices.size() != static_cast<std::size_t>(kBaseDof)) {
      throw std::logic_error(
          "whole-body stage must enable three planar base DoFs");
    }
    std::copy(base_indices.begin(), base_indices.end(),
              base_decision_indices_.begin());
    const std::vector<int> lower_body_indices =
        dof_layout_.decisionIndices(DofGroup::kLowerBody);
    if (lower_body_indices.size() !=
        static_cast<std::size_t>(kLowerBodyDof)) {
      throw std::logic_error(
          "lower-body stage must enable four lower-body joints");
    }
    std::copy(lower_body_indices.begin(), lower_body_indices.end(),
              lower_body_decision_indices_.begin());
    decision_position_index_.assign(dof, -1);
    decision_velocity_index_.assign(dof, -1);
    decision_sensor_index_.assign(dof, -1);
    measured_q_ = DecisionVector::Zero(dof);
    measured_dq_ = DecisionVector::Zero(dof);
    reference_q_ = DecisionVector::Zero(dof);
    reference_dq_ = DecisionVector::Zero(dof);
    reference_ddq_ = DecisionVector::Zero(dof);
    position_lower_ = DecisionVector::Constant(dof, -M_PI);
    position_upper_ = DecisionVector::Constant(dof, M_PI);
    joint_safe_range_ratio_ = DecisionVector::Constant(dof, 0.80);
    joint_safe_center_requested_ = DecisionVector::Zero(dof);
    joint_safe_center_ = DecisionVector::Zero(dof);
    joint_safe_lower_ = DecisionVector::Zero(dof);
    joint_safe_upper_ = DecisionVector::Zero(dof);
    posture_position_ = DecisionVector::Zero(dof);
    session_posture_position_ = DecisionVector::Zero(dof);
    preparation_position_ = DecisionVector::Zero(dof);
    startup_preparation_position_ = DecisionVector::Zero(dof);
    velocity_limit_ = DecisionVector::Constant(dof, 4.0);
    acceleration_limit_ = DecisionVector::Constant(dof, 50.0);
  }

  std::vector<double> buildDecisionDefault(
      const std::array<double, kBaseDof>& base_values,
      const std::array<double, kLowerBodyDof>& lower_body_values,
      const std::array<double, kJointsPerArm>& arm_values) const {
    std::vector<double> result(
        static_cast<std::size_t>(decisionDofCount()),
        std::numeric_limits<double>::quiet_NaN());
    for (int dof = 0; dof < kBaseDof; ++dof) {
      result.at(static_cast<std::size_t>(baseDecisionIndex(dof))) =
          base_values.at(static_cast<std::size_t>(dof));
    }
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      result.at(static_cast<std::size_t>(lowerBodyDecisionIndex(joint))) =
          lower_body_values.at(static_cast<std::size_t>(joint));
    }
    for (int arm = 0; arm < kArmCount; ++arm) {
      for (int joint = 0; joint < kJointsPerArm; ++joint) {
        result.at(static_cast<std::size_t>(armDecisionIndex(arm, joint))) =
            arm_values.at(static_cast<std::size_t>(joint));
      }
    }
    if (!std::all_of(result.begin(), result.end(),
                     [](double value) { return std::isfinite(value); })) {
      throw std::logic_error(
          "group defaults do not cover the active decision layout");
    }
    return result;
  }

  template <typename Message>
  void populateDecisionLayout(Message* message) const {
    message->dof_layout_version = kDofLayoutVersion;
    message->dof_names = dof_layout_.decisionNames();
    message->dof_groups = dof_layout_.decisionGroups();
  }

  void resizeReferenceDecisionFields(
      wheel_arm_abs_vel::VelocityIkShadow* message) const {
    const std::size_t dof = static_cast<std::size_t>(decisionDofCount());
    message->q.resize(dof);
    message->measured_q.resize(dof);
    message->dq.resize(dof);
    message->ddq.resize(dof);
    message->task_dq.resize(dof);
    message->primary_dq.resize(dof);
    message->secondary_dq.resize(dof);
    message->jerk_slack.resize(dof);
    message->boundary_brake.resize(dof);
    message->operational_boundary_brake.resize(dof);
  }

  void loadParameters() {
    pnh_.param("robot_version", robot_version_, 63);
    pnh_.param("ctrl_arm_idx", control_arm_index_, 2);
    pnh_.param("solver_rate_hz", solver_rate_hz_, 500.0);
    loadHandMapping();
    pnh_.param("target_topic", target_topic_, std::string("/mm/teleop_tcp_target"));
    pnh_.param("robot_state_topic", robot_state_topic_, std::string("/sensors_data_raw"));
    pnh_.param("base_state_topic", base_state_topic_, std::string("/odom"));
    pnh_.param("world_frame", world_frame_name_, std::string("odom"));
    pnh_.param("session_frame", session_frame_name_,
               std::string("ik_session_base"));
    pnh_.param("strict_base_state_frame", strict_base_state_frame_, true);
    pnh_.param("allow_legacy_base_link_session_frame",
               allow_legacy_base_link_session_frame_, true);
    pnh_.param("sensor_arm_start_index", sensor_arm_start_index_, -1);
    pnh_.param("mode_topic", mode_topic_, std::string("/humanoid_wheel/arm_control_mode_status"));
    pnh_.param("output_prefix", output_prefix_, std::string("/velocity_ik_shadow"));
    pnh_.param("enable_takeover", enable_takeover_, false);
    pnh_.param("formal_reference_topic", formal_reference_topic_,
               std::string("/whole_body_velocity_ik/reference"));
    pnh_.param("require_external_arm_mode", require_external_arm_mode_, false);
    pnh_.param("required_arm_mode", required_arm_mode_, 2);
    pnh_.param("strict_target_frame", strict_target_frame_, true);
    pnh_.param("tracking_source_mode", tracking_source_mode_name_, std::string("controller"));
    std::transform(
        tracking_source_mode_name_.begin(), tracking_source_mode_name_.end(),
        tracking_source_mode_name_.begin(),
        [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    if (tracking_source_mode_name_ == "auto") {
      tracking_source_mode_ = TrackingSourceMode::kAuto;
    } else if (tracking_source_mode_name_ == "controller") {
      tracking_source_mode_ = TrackingSourceMode::kController;
    } else if (tracking_source_mode_name_ == "hand" ||
               tracking_source_mode_name_ == "hand_tracking") {
      tracking_source_mode_ = TrackingSourceMode::kHand;
      tracking_source_mode_name_ = "hand";
    } else {
      throw std::runtime_error(
          "~tracking_source_mode must be one of auto|controller|hand, got " +
          tracking_source_mode_name_);
    }
    pnh_.param("publish_input_debug", publish_input_debug_, false);
    pnh_.param("feasibility_mode", feasibility_mode_name_, std::string("active"));
    std::transform(
        feasibility_mode_name_.begin(), feasibility_mode_name_.end(),
        feasibility_mode_name_.begin(),
        [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    if (feasibility_mode_name_ == "off") {
      feasibility_mode_ = FeasibilityMode::kOff;
    } else if (feasibility_mode_name_ == "shadow") {
      feasibility_mode_ = FeasibilityMode::kShadow;
    } else if (feasibility_mode_name_ == "active") {
      feasibility_mode_ = FeasibilityMode::kActive;
    } else {
      throw std::runtime_error(
          "~feasibility_mode must be one of off|shadow|active, got " +
          feasibility_mode_name_);
    }
    pnh_.param("nominal_arm_reach", nominal_arm_reach_, 0.70937088);
    pnh_.param("selected_reach_reserve", selected_reach_reserve_, 0.03);
    pnh_.param("workspace_projection_smoothing",
               workspace_projection_smoothing_, 0.005);
    pnh_.param("feasibility_characteristic_length",
               feasibility_characteristic_length_, 0.30);
    pnh_.param("feasibility_singularity_approach_threshold",
               feasibility_singularity_approach_threshold_, 0.035);
    pnh_.param("feasibility_singularity_escape_threshold",
               feasibility_singularity_escape_threshold_, 0.015);
    pnh_.param("enable_singularity_escape_constraints",
               enable_singularity_escape_constraints_, true);
    pnh_.param("translation_singularity_activation_sigma",
               translation_singularity_activation_sigma_, 0.060);
    pnh_.param("translation_singularity_safe_sigma",
               translation_singularity_safe_sigma_, 0.035);
    pnh_.param("translation_singularity_escape_sigma",
               translation_singularity_escape_sigma_, 0.015);
    pnh_.param("translation_singularity_gain",
               translation_singularity_gain_, 3.0);
    pnh_.param("singularity_gradient_step",
               singularity_gradient_step_, 0.002);
    pnh_.param("singularity_gradient_min_norm",
               singularity_gradient_min_norm_, 0.001);
    pnh_.param("natural_escape_speed", natural_escape_speed_, 0.40);
    pnh_.param("feasibility_joint_limit_approach_ratio",
               feasibility_joint_limit_approach_ratio_, 0.15);
    pnh_.param("feasibility_joint_limit_escape_ratio",
               feasibility_joint_limit_escape_ratio_, 0.05);
    pnh_.param("feasibility_escape_lookahead", feasibility_escape_lookahead_, 0.02);
    pnh_.param("feasibility_escape_joint_margin_weight",
               feasibility_escape_joint_margin_weight_, 0.05);
    pnh_.param("joint_limit_barrier_weight", joint_limit_barrier_weight_, 0.40);
    pnh_.param("joint_limit_barrier_gain", joint_limit_barrier_gain_, 0.80);
    pnh_.param("joint_safe_range_ratio", joint_safe_range_ratio_default_, 0.80);
    pnh_.param("lower_body_safe_range_ratio",
               lower_body_safe_range_ratio_default_, 0.60);
    pnh_.param("use_legacy_shoulder_pitch_cap",
               use_legacy_shoulder_pitch_cap_, false);
    pnh_.param("legacy_shoulder_pitch_upper",
               legacy_shoulder_pitch_upper_, 0.3);
    std::vector<double> reserve_candidates;
    if (!pnh_.getParam("reach_reserve_candidates", reserve_candidates) ||
        reserve_candidates.size() != feasibility_reach_reserve_candidates_.size()) {
      reserve_candidates = {0.03, 0.04, 0.05};
    }
    for (std::size_t i = 0; i < feasibility_reach_reserve_candidates_.size(); ++i) {
      feasibility_reach_reserve_candidates_.at(i) =
          std::max(0.0, reserve_candidates.at(i));
    }
    pnh_.param("duplicate_position_epsilon", duplicate_position_epsilon_, 1.0e-10);
    pnh_.param("duplicate_orientation_epsilon", duplicate_orientation_epsilon_, 1.0e-10);
    pnh_.param("left_controlled_frame", left_controlled_frame_, std::string("left_teleop_tcp"));
    pnh_.param("right_controlled_frame", right_controlled_frame_, std::string("right_teleop_tcp"));
    pnh_.param("body_tracking_frame", body_tracking_frame_name_,
               std::string("quest_tracking_robot_axes"));
    left_tcp_translation_ = loadVector3Parameter("left_tcp_translation", Eigen::Vector3d::Zero());
    right_tcp_translation_ = loadVector3Parameter("right_tcp_translation", Eigen::Vector3d::Zero());
    left_tcp_rpy_ = loadVector3Parameter("left_tcp_rpy", Eigen::Vector3d::Zero());
    right_tcp_rpy_ = loadVector3Parameter("right_tcp_rpy", Eigen::Vector3d::Zero());

    pnh_.param("target_timeout", target_timeout_, 0.15);
    pnh_.param("automatic_hold_enabled", automatic_hold_enabled_, true);
    pnh_.param("arm_occlusion_grace_seconds", arm_occlusion_grace_seconds_, 0.0);
    arm_occlusion_grace_seconds_ = std::max(0.0, arm_occlusion_grace_seconds_);
    pnh_.param("dynamic_fault_self_heal", dynamic_fault_self_heal_, false);
    pnh_.param("lower_tracking_fault_hold_enabled", lower_tracking_fault_hold_enabled_, true);
    pnh_.param("lower_reference_elastic_leash_rad", lower_reference_elastic_leash_rad_, 0.0);
    lower_reference_elastic_leash_rad_ = std::max(0.0, lower_reference_elastic_leash_rad_);
    pnh_.param("arm_closed_loop_leash_enabled", arm_closed_loop_leash_enabled_, true);
    pnh_.param("continuity/hold_on_timeout", input_continuity_.config.hold_on_timeout, true);
    pnh_.param("continuity/grace", input_continuity_.config.grace, .060);
    pnh_.param("continuity/brake", input_continuity_.config.brake, .150);
    pnh_.param("continuity/lost", input_continuity_.config.lost, .500);
    pnh_.param("continuity/recovery", input_continuity_.config.recovery, .100);
    pnh_.param("continuity/recovery_frames", input_continuity_.config.recovery_frames, 3);
    pnh_.param("arm_follow_entry/duration", entry_duration_, .55);
    pnh_.param("arm_follow_entry/occlusion_duration", occlusion_entry_duration_, entry_duration_);
    occlusion_entry_duration_ = std::max(0.0, occlusion_entry_duration_);
    pnh_.param("arm_follow_entry/joint_speed", entry_speed_, 1.0);
    ROS_INFO("[RuntimeHoldPolicy] automatic_hold_enabled=%s occ_grace=%.3fs occ_entry=%.2fs dynamic_self_heal=%s lower_track_hold=%s lower_leash=%.3frad brake=%.3fs",
        automatic_hold_enabled_ ? "true" : "false", arm_occlusion_grace_seconds_, occlusion_entry_duration_,
        dynamic_fault_self_heal_ ? "true" : "false", lower_tracking_fault_hold_enabled_ ? "true" : "false",
        lower_reference_elastic_leash_rad_, input_continuity_.config.brake);
    pnh_.param("arm_follow_entry/ready_rate_scale", ready_entry_rate_scale_, 1.0);
    pnh_.param("acquisition/joint_speed", acquisition_joint_speed_, .80);
    pnh_.param("acquisition/linear_speed", acquisition_linear_speed_, .40);
    pnh_.param("acquisition/angular_speed", acquisition_angular_speed_, 1.20);
    pnh_.param("acquisition/acceleration", acquisition_acceleration_, 3.00);
    pnh_.param("acquisition/position_tolerance", acquisition_position_tolerance_, .03);
    pnh_.param("acquisition/rotation_tolerance", acquisition_rotation_tolerance_, .15);
    pnh_.param("acquisition/settle", acquisition_.settle, .10);
    pnh_.param("acquisition/release", acquisition_.release, 1.);
    pnh_.param("post_acquisition_feedback_clamp", post_acquisition_feedback_clamp_, true);
    if (!input_continuity_.config.valid()) throw std::runtime_error("invalid continuity timing");
    for (double x : {entry_duration_, entry_speed_, ready_entry_rate_scale_, acquisition_joint_speed_, acquisition_linear_speed_,
         acquisition_angular_speed_, acquisition_acceleration_, acquisition_position_tolerance_,
         acquisition_rotation_tolerance_, acquisition_.settle, acquisition_.release})
      if (!std::isfinite(x) || x<=0) throw std::runtime_error("invalid acquisition limit");
    target_timeout_=input_continuity_.config.brake;
    pnh_.param("robot_state_timeout", robot_state_timeout_, 0.10);
    pnh_.param("base_state_timeout", base_state_timeout_, 0.10);
    pnh_.param("base_state_allow_clock_offset", base_state_allow_clock_offset_, false);
    pnh_.param("base_position_jump_threshold",
               base_position_jump_threshold_, 0.20);
    pnh_.param("base_yaw_jump_threshold",
               base_yaw_jump_threshold_, 0.35);
    pnh_.param("base_session_x_half_range",
               base_session_x_half_range_, 0.30);
    pnh_.param("base_session_y_half_range",
               base_session_y_half_range_, 0.30);
    pnh_.param("base_session_yaw_half_range",
               base_session_yaw_half_range_, 0.35);
    pnh_.param("base_tracking_translation_limit",
               base_tracking_translation_limit_, 0.15);
    pnh_.param("base_tracking_yaw_limit", base_tracking_yaw_limit_, 0.20);
    pnh_.param("feedforward_filter_time_constant", ff_filter_time_constant_, 0.030);
    pnh_.param("hand_position_cutoff_hz", hand_position_cutoff_hz_, 5.);
    pnh_.param("hand_position_filter_order", hand_position_filter_order_, 3);
    if(hand_position_filter_order_!=2 && hand_position_filter_order_!=3)
      throw std::runtime_error("hand_position_filter_order must be 2 or 3");
    pnh_.param("hand_orientation_cutoff_hz", hand_orientation_cutoff_hz_, 4.);
    pnh_.param("hand_orientation_filter_order", hand_orientation_filter_order_, hand_position_filter_order_);
    if(hand_orientation_filter_order_!=2 && hand_orientation_filter_order_!=3)
      throw std::runtime_error("hand_orientation_filter_order must be 2 or 3");
    pnh_.param("optical_hand_position_cutoff_hz", optical_hand_position_cutoff_hz_, hand_position_cutoff_hz_);
    pnh_.param("optical_hand_orientation_cutoff_hz", optical_hand_orientation_cutoff_hz_, hand_orientation_cutoff_hz_);
    pnh_.param("optical_hand_bounded_reference/enabled", optical_hand_bounded_reference_enabled_, false);
    pnh_.param("optical_hand_adaptive/enabled", optical_adaptive_enabled_, false);
    pnh_.param("optical_hand_adaptive/position_max_hz", optical_adaptive_position_max_hz_, 3.5);
    pnh_.param("optical_hand_adaptive/orientation_max_hz", optical_adaptive_orientation_max_hz_, 2.5);
    if(optical_adaptive_enabled_ &&
       (!std::isfinite(optical_adaptive_position_max_hz_) ||
        !std::isfinite(optical_adaptive_orientation_max_hz_) ||
        optical_adaptive_position_max_hz_<optical_hand_position_cutoff_hz_ ||
        optical_adaptive_orientation_max_hz_<optical_hand_orientation_cutoff_hz_ ||
        optical_adaptive_position_max_hz_>30. || optical_adaptive_orientation_max_hz_>30.))
      throw std::runtime_error("optical adaptive maximum cutoff must be finite, >= minimum and <=30 Hz");
    pnh_.param("optical_hand_bounded_reference/linear_speed", optical_linear_speed_limit_, .6);
    pnh_.param("optical_hand_bounded_reference/linear_acceleration", optical_linear_acceleration_limit_, 3.);
    pnh_.param("optical_hand_bounded_reference/angular_speed", optical_angular_speed_limit_, 2.);
    pnh_.param("optical_hand_bounded_reference/angular_acceleration", optical_angular_acceleration_limit_, 8.);
    for (double limit : {optical_linear_speed_limit_, optical_linear_acceleration_limit_,
                        optical_angular_speed_limit_, optical_angular_acceleration_limit_})
      if (!std::isfinite(limit) || limit <= 0.)
        throw std::runtime_error("optical reference limits must be finite and positive");
    pnh_.param("torso_reference_frequency", torso_reference_frequency_, 1.2);
    for(double hz : {hand_position_cutoff_hz_,hand_orientation_cutoff_hz_,
         optical_hand_position_cutoff_hz_,optical_hand_orientation_cutoff_hz_})
      if(!std::isfinite(hz) || hz<.5 || hz>30.)
        throw std::runtime_error("fixed hand cutoff must be finite and in [0.5,30] Hz");
    if(!std::isfinite(torso_reference_frequency_) || torso_reference_frequency_<.5 || torso_reference_frequency_>5.)
      throw std::runtime_error("invalid torso reference frequency");
    ROS_INFO("[VelocityIk] Skeleton CV -> fixed reference (no age prediction): controller hand %.2f/%.2f Hz, optical hand %.2f/%.2f Hz, torso %.2f Hz",
             hand_position_cutoff_hz_,hand_orientation_cutoff_hz_,
             optical_hand_position_cutoff_hz_,optical_hand_orientation_cutoff_hz_,torso_reference_frequency_);
    {
      velocity_ik::ShmPhaseLock::Settings pll_cfg;
      double lead_ms = 0.45;
      pnh_.param("shm_phase_lock_enabled", pll_cfg.enabled, true);
      pnh_.param("shm_phase_lock_lead_ms", lead_ms, 0.45);
      if (std::isfinite(lead_ms) && lead_ms >= 0.0 && lead_ms <= 1.0)
        pll_cfg.target_lead_ns = static_cast<int64_t>(std::llround(lead_ms * 1.0e6));
      shm_phase_lock_.configure(pll_cfg);
      ROS_INFO("[VelocityIk] ShmPhaseLock %s (target_lead=%.2f ms)",
               pll_cfg.enabled ? "enabled" : "disabled",
               static_cast<double>(pll_cfg.target_lead_ns) * 1.0e-6);
    }
    ROS_INFO("[VelocityIk] Controller Cartesian filter orders: pos/elbow=%d (%.2f Hz), ori=%d (%.2f Hz)",
             hand_position_filter_order_, hand_position_cutoff_hz_,
             hand_orientation_filter_order_, hand_orientation_cutoff_hz_);
    ROS_INFO("[VelocityIk] Optical bounded reference %s: linear v/a %.3f/%.3f, angular v/a %.3f/%.3f",
             optical_hand_bounded_reference_enabled_ ? "enabled" : "disabled",
             optical_linear_speed_limit_, optical_linear_acceleration_limit_,
             optical_angular_speed_limit_, optical_angular_acceleration_limit_);
    pnh_.param("feedforward_decay_time_constant", ff_decay_time_constant_, 0.050);
    pnh_.param("feedforward_hold_time", ff_hold_time_, 0.025);

    pnh_.param("enable_body_mirroring", enable_body_mirroring_, true);
    pnh_.param("enable_base_motion", enable_base_motion_, false);
    if (reachability_base_enabled_ && !rigid_input_) {
      throw std::invalid_argument("reachability_base requires hand_mapping_mode=RIGID_WORLD_6D");
    }
    if (enable_base_motion_ && !(rigid_input_ && reachability_base_enabled_)) {
      throw std::runtime_error("This 18-DoF controller requires enable_base_motion=false");
    }
    if (reachability_base_enabled_) {
      enable_base_motion_ = true;
    }
    pnh_.param("enable_root_translation_intent",
               enable_root_translation_intent_, true);
    pnh_.param("enable_root_yaw_intent",
               enable_root_yaw_intent_, false);
    if (!enable_base_motion_) {
      enable_root_translation_intent_ = false;
      enable_root_yaw_intent_ = false;
      ROS_WARN("[VelocityIkShadow] Base x/y/yaw are HARD LOCKED; tracking uses 18 active DoFs (waist + arms)");
    }
    pnh_.param("root_translation_deadband",
               root_translation_deadband_, 0.035);
    pnh_.param("root_translation_full_distance",
               root_translation_full_distance_, 0.10);
    pnh_.param("root_translation_coherence_start",
               root_translation_coherence_start_, 0.03);
    pnh_.param("root_translation_coherence_full",
               root_translation_coherence_full_, 0.12);
    pnh_.param("root_translation_active_confidence",
               root_translation_active_confidence_, 0.20);
    pnh_.param("root_translation_release_error",
               root_translation_release_error_, 0.01);
    pnh_.param("root_translation_gain", root_translation_gain_, 1.0);
    pnh_.param("torso_forward_gain", torso_forward_gain_, 0.50);
    pnh_.param("torso_height_gain", torso_height_gain_, 0.50);
    pnh_.param("torso_pitch_gain", torso_pitch_gain_, 1.0);
    pnh_.param("torso_yaw_gain", torso_yaw_gain_, 0.7);
    pnh_.param("torso_height_tracking_gain", torso_tracking_gain_(0), 4.0);
    pnh_.param("torso_pitch_tracking_gain", torso_tracking_gain_(1), 5.0);
    pnh_.param("torso_yaw_tracking_gain", torso_tracking_gain_(2), 8.0);
    pnh_.param("torso_intent_weight", torso_intent_weight_, 5.0);
    pnh_.param("base_intent_gain", base_intent_gain_, 2.0);
    pnh_.param("base_intent_weight", base_intent_weight_, 5.0);
    pnh_.param("body_torso_deadband", body_torso_deadband_, 0.015);
    pnh_.param("body_torso_full_error", body_torso_full_error_, 0.15);

    pnh_.param("hand_position_gain", hand_position_gain_, 8.0);
    pnh_.param("hand_orientation_gain", hand_orientation_gain_, 6.0);
    pnh_.param("elbow_position_gain", elbow_position_gain_, 5.0);
    pnh_.param("hand_position_weight", hand_position_weight_, 12.0);
    pnh_.param("hand_orientation_weight", hand_orientation_weight_, 6.0);
    // The elbow is a redundancy preference only.  A low default prevents the
    // human elbow hint from pulling the primary 6-D TCP task away from target.
    pnh_.param("elbow_position_weight", elbow_position_weight_, 0.15);
    pnh_.param("optical_left_elbow/enabled", optical_left_elbow_enabled_, false);
    pnh_.param("optical_left_elbow/weight", optical_left_elbow_weight_, elbow_position_weight_);
    if(!std::isfinite(optical_left_elbow_weight_) || optical_left_elbow_weight_<0.)
      throw std::runtime_error("optical left elbow weight must be finite and nonnegative");
    pnh_.param("optical_right_elbow/enabled", optical_right_elbow_enabled_, false);
    pnh_.param("optical_right_elbow/weight", optical_right_elbow_weight_, elbow_position_weight_);
    if(!std::isfinite(optical_right_elbow_weight_) || optical_right_elbow_weight_<0.)
      throw std::runtime_error("optical right elbow weight must be finite and nonnegative");

    pnh_.setParam("effective_elbow_weights", std::vector<double>{
        elbow_position_weight_, optical_left_elbow_enabled_ ? optical_left_elbow_weight_ : elbow_position_weight_,
        optical_right_elbow_enabled_ ? optical_right_elbow_weight_ : elbow_position_weight_});
    ROS_INFO("[VelocityIk] Optical left elbow preference %s: %.3f (standard %.3f)",
             optical_left_elbow_enabled_ ? "enabled" : "disabled",
             optical_left_elbow_weight_,elbow_position_weight_);
    ROS_INFO("[VelocityIk] Optical right elbow preference %s: %.3f (standard %.3f)",
             optical_right_elbow_enabled_ ? "enabled" : "disabled",
             optical_right_elbow_weight_,elbow_position_weight_);
    pnh_.param("posture_weight", posture_weight_, 0.010);
    pnh_.param("posture_gain", posture_gain_, 0.20);
    pnh_.param("lower_body_posture_weight",
               lower_body_posture_weight_, 0.25);
    pnh_.param("lower_body_posture_gain", lower_body_posture_gain_, 0.20);
    // TCP is still above elbow/posture objectives, but its inverse must not be
    // numerically undamped.  Joint proximity is handled per joint below; only
    // kinematic singularity raises this whole-arm numerical regularization.
    pnh_.param("primary_regularization_weight",
               primary_regularization_weight_, 0.0001);
    pnh_.param("primary_regularization_max_weight",
               primary_regularization_max_weight_, 0.002);
    pnh_.param("lower_body_primary_regularization_weight",
               lower_body_primary_regularization_weight_, 1.0);
    pnh_.param("lower_body_recruited_regularization_weight",
               lower_body_recruited_regularization_weight_, 0.010);
    if (!pnh_.getParam("base_primary_regularization_weight",
                       base_primary_regularization_weight_)) {
      // Temporary compatibility for step-3 launch/configuration snapshots.
      pnh_.param("base_locked_primary_regularization_weight",
                 base_primary_regularization_weight_, 1.0);
    }
    pnh_.param("base_recruited_regularization_weight",
               base_recruited_regularization_weight_, 0.10);
    pnh_.param("lower_body_recruited_posture_weight",
               lower_body_recruited_posture_weight_, 0.05);
    pnh_.param("nullspace_residual_tolerance",
               nullspace_residual_tolerance_, 1.0e-8);
    pnh_.param("global_nullspace_relative_tolerance",
               global_nullspace_relative_tolerance_, 1.0e-6);
    pnh_.param("secondary_correction_regularization",
               secondary_correction_regularization_, 1.0e-6);
    pnh_.param("base_damping", base_damping_, 1.0e-4);
    pnh_.param("singularity_damping", singularity_damping_, 0.12);
    pnh_.param("singularity_soft_threshold", singularity_soft_threshold_, 0.10);
    pnh_.param("singularity_hard_threshold", singularity_hard_threshold_, 0.025);

    pnh_.param("enable_continuous_recruitment",
               enable_continuous_recruitment_, true);
    pnh_.param("geometric_probe_speed", geometric_probe_speed_, 0.10);
    pnh_.param("recruitment_reach_start_distance",
               recruitment_reach_start_distance_,
               std::max(0.05, nominal_arm_reach_ - 0.10));
    pnh_.param("recruitment_reach_full_distance",
               recruitment_reach_full_distance_,
               nominal_arm_reach_ - selected_reach_reserve_);
    pnh_.param("recruitment_singularity_start",
               recruitment_singularity_start_,
               feasibility_singularity_approach_threshold_);
    pnh_.param("recruitment_singularity_full",
               recruitment_singularity_full_,
               feasibility_singularity_escape_threshold_);
    pnh_.param("recruitment_joint_margin_start",
               recruitment_joint_margin_start_, 0.25);
    pnh_.param("recruitment_joint_margin_full",
               recruitment_joint_margin_full_, 0.05);
    pnh_.param("lower_body_recruitment_rise_rate",
               lower_body_recruitment_rise_rate_, 2.0);
    pnh_.param("lower_body_recruitment_fall_rate",
               lower_body_recruitment_fall_rate_, 0.50);
    pnh_.param("base_recruitment_rise_rate",
               base_recruitment_rise_rate_, 1.0);
    pnh_.param("base_recruitment_fall_rate",
               base_recruitment_fall_rate_, 1.0);
    pnh_.param("base_admission_dwell_time",
               base_admission_dwell_time_, 0.40);
    pnh_.param("base_admission_on_threshold",
               base_admission_on_threshold_, 0.10);
    pnh_.param("base_admission_off_threshold",
               base_admission_off_threshold_, 0.03);
    pnh_.param("lower_directional_effectiveness_start",
               lower_directional_effectiveness_start_, 0.02);
    pnh_.param("lower_directional_effectiveness_full",
               lower_directional_effectiveness_full_, 0.15);
    pnh_.param("preparation_gain", preparation_gain_, 2.0);
    pnh_.param("preparation_handoff_duration", preparation_handoff_duration_, 0.02);
    if (!std::isfinite(preparation_handoff_duration_) ||
        preparation_handoff_duration_ < 0.0 || preparation_handoff_duration_ > 0.02)
      throw std::runtime_error("invalid preparation handoff duration");
    pnh_.param("preparation_arm_velocity_limit",
               preparation_arm_velocity_limit_, 0.60);
    pnh_.param("preparation_position_tolerance",
               preparation_position_tolerance_, 0.025);
    pnh_.param("preparation_measured_position_tolerance",
               preparation_measured_position_tolerance_, 0.060);
    pnh_.param("preparation_lower_position_tolerance", preparation_lower_position_tolerance_, 0.008);
    pnh_.param("preparation_lower_measured_position_tolerance", preparation_lower_measured_position_tolerance_, 0.015);
    pnh_.param("preparation_velocity_tolerance",
               preparation_velocity_tolerance_, 0.030);
    pnh_.param("preparation_settle_cycles",
               preparation_settle_cycles_required_, 25);
    auto& startup = startup_readiness_.settings;
    for (auto item : {std::make_pair("window", &startup.window),
         {"median_window", &startup.median_window}, {"arm_position", &startup.arm_position},
         {"lower_position", &startup.lower_position}, {"arm_speed", &startup.arm_speed},
         {"lower_speed", &startup.lower_speed}, {"arm_raw_speed", &startup.arm_raw_speed},
         {"lower_raw_speed", &startup.lower_raw_speed}, {"raw_dwell", &startup.raw_dwell},
         {"extreme_speed", &startup.extreme_speed}})
      pnh_.param(std::string("startup_readiness/")+item.first, *item.second, *item.second);
    startup.validate();
    // ACTIVE acquires the current human pose directly from measured q.
    // No preparatory wrist-dependent target recapture is allowed.
    enable_natural_hang_bootstrap_ = false;
    pnh_.param("natural_hang_arm_threshold",
               natural_hang_arm_threshold_, 0.08);
    auto load_lower_array = [this](
        const std::string& name,
        std::array<double, kLowerBodyDof>* values) {
      std::vector<double> configured;
      if (!pnh_.getParam(name, configured)) {
        return;
      }
      if (configured.size() != values->size() ||
          !std::all_of(configured.begin(), configured.end(),
                       [](double value) { return std::isfinite(value); })) {
        throw std::runtime_error("~" + name + " must contain four finite values");
      }
      std::copy(configured.begin(), configured.end(), values->begin());
    };
    load_lower_array("lower_joint_stage_start", &lower_joint_stage_start_);
    load_lower_array("lower_joint_stage_full", &lower_joint_stage_full_);
    load_lower_array("lower_joint_effort_multiplier",
                     &lower_joint_effort_multiplier_);
    if (pnh_.hasParam("rigid_torso_velocity_penalty_flexible")) {
      load_lower_array("rigid_torso_velocity_penalty_flexible",
                       &rigid_torso_velocity_penalty_flexible_);
      for (double v : rigid_torso_velocity_penalty_flexible_) {
        if (!std::isfinite(v) || v <= 0.0) {
          throw std::runtime_error("~rigid_torso_velocity_penalty_flexible must be positive");
        }
      }
      has_rigid_torso_velocity_penalty_flexible_ = true;
    }
    if (pnh_.hasParam("rigid_torso_velocity_penalty_stable")) {
      load_lower_array("rigid_torso_velocity_penalty_stable",
                       &rigid_torso_velocity_penalty_stable_);
      for (double v : rigid_torso_velocity_penalty_stable_) {
        if (!std::isfinite(v) || v <= 0.0) {
          throw std::runtime_error("~rigid_torso_velocity_penalty_stable must be positive");
        }
      }
      has_rigid_torso_velocity_penalty_stable_ = true;
    }
    pnh_.param("decouple_waist_from_hands", decouple_waist_from_hands_, false);
    load_lower_array("lower_joint_cost_velocity_scale", &lower_joint_cost_velocity_scale_);
    load_lower_array("preparation_lower_position", &preparation_lower_position_requested_);
    load_lower_array("torso_workspace_lower_offset", &torso_workspace_lower_offset_);
    load_lower_array("torso_workspace_upper_offset", &torso_workspace_upper_offset_);
    pnh_.param("waist_limit_profile", waist_limit_profile_, std::string("standard"));
    pnh_.param("bow_manifold_max_knee_rad", bow_manifold_max_knee_rad_, 0.60);
    pnh_.param("bow_manifold_knee_pitch_ratio", bow_manifold_knee_pitch_ratio_, 0.58);
    {
      std::vector<double> override_values;
      if (pnh_.getParam("lower_joint_position_lower_override", override_values)) {
        if (override_values.size() != kLowerBodyDof ||
            !std::all_of(override_values.begin(), override_values.end(),
                         [](double value) { return std::isfinite(value); })) {
          throw std::runtime_error(
              "~lower_joint_position_lower_override must contain four finite radians");
        }
        for (int j = 0; j < kLowerBodyDof; ++j) {
          lower_joint_position_lower_override_.at(j) = override_values.at(j);
        }
        has_lower_joint_position_lower_override_ = true;
      }
      if (pnh_.getParam("lower_joint_position_upper_override", override_values)) {
        if (override_values.size() != kLowerBodyDof ||
            !std::all_of(override_values.begin(), override_values.end(),
                         [](double value) { return std::isfinite(value); })) {
          throw std::runtime_error(
              "~lower_joint_position_upper_override must contain four finite radians");
        }
        for (int j = 0; j < kLowerBodyDof; ++j) {
          lower_joint_position_upper_override_.at(j) = override_values.at(j);
        }
        has_lower_joint_position_upper_override_ = true;
      }
    }
    load_lower_array("lower_joint_velocity_cap", &lower_joint_velocity_cap_);
    load_lower_array("lower_joint_acceleration_cap",
                     &lower_joint_acceleration_cap_);
    std::vector<double> preparation_arm_position;
    pnh_.param("use_controller_startup_arm_pose", use_controller_startup_arm_pose_, false);
    if (pnh_.getParam("preparation_arm_position", preparation_arm_position)) {
      if (preparation_arm_position.size() != kDualArmDof ||
          !std::all_of(preparation_arm_position.begin(),
                       preparation_arm_position.end(),
                       [](double value) { return std::isfinite(value); })) {
        throw std::runtime_error(
            "~preparation_arm_position must contain fourteen finite radians");
      }
      preparation_arm_position_requested_ = preparation_arm_position;
    }
    pnh_.param("cascade_lower_residual_start",
               cascade_lower_residual_start_, 0.015);
    pnh_.param("cascade_lower_residual_full",
               cascade_lower_residual_full_, 0.060);
    pnh_.param("cascade_base_residual_start",
               cascade_base_residual_start_, 0.020);
    pnh_.param("cascade_base_residual_full",
               cascade_base_residual_full_, 0.080);
    pnh_.param("cascade_base_tracking_error_start",
               cascade_base_tracking_error_start_, 0.040);
    pnh_.param("cascade_base_tracking_error_full",
               cascade_base_tracking_error_full_, 0.100);
    pnh_.param("lower_body_return_start",
               lower_body_return_start_, 0.015);
    pnh_.param("lower_body_return_full",
               lower_body_return_full_, 0.10);
    pnh_.param("minimum_translation_progress_ratio",
               minimum_translation_progress_ratio_, 0.02);

    pnh_.param("cascade_stage_dwell_time",
               cascade_stage_dwell_time_, 0.35);
    pnh_.param("cascade_stage_admission_threshold",
               cascade_stage_admission_threshold_, 0.15);
    pnh_.param("cascade_stage_release_dwell_time",
               cascade_stage_release_dwell_time_, 0.50);
    pnh_.param("cascade_stage_release_threshold",
               cascade_stage_release_threshold_, 0.05);
    pnh_.param("cascade_minimum_active_recruitment",
               cascade_minimum_active_recruitment_, 0.20);
    pnh_.param("cascade_directional_skip_threshold",
               cascade_directional_skip_threshold_, 0.01);
    pnh_.param("arm_reference_tracking_hard_limit",
               arm_reference_tracking_hard_limit_, 0.30);
    pnh_.param("lower_reference_tracking_hard_limit",
               lower_reference_tracking_hard_limit_, 0.20);
    pnh_.param("reference_tracking_fault_dwell",
               reference_tracking_fault_dwell_, 0.10);
    pnh_.param("reference_tracking_delay_compensation",
               reference_tracking_delay_compensation_, 0.025);
    pnh_.param("reference_tracking_delay_window",
               reference_tracking_delay_window_, 0.035);
    pnh_.param("arm_reference_tracking_qp_limit",
               arm_reference_tracking_qp_limit_, 0.12);
    pnh_.param("lower_reference_tracking_qp_limit",
               lower_reference_tracking_qp_limit_, 0.08);
    pnh_.param("reference_tracking_recovery_arm_limit",
               reference_tracking_recovery_arm_limit_, 0.08);
    pnh_.param("reference_tracking_recovery_lower_limit",
               reference_tracking_recovery_lower_limit_, 0.05);
    pnh_.param("reference_tracking_recovery_dwell",
               reference_tracking_recovery_dwell_, 0.40);
    pnh_.param("orientation_tracking_full_error",
               orientation_tracking_full_error_, 0.06);
    pnh_.param("orientation_tracking_zero_error",
               orientation_tracking_zero_error_, 0.16);
    pnh_.param("orientation_joint_margin_zero",
               orientation_joint_margin_zero_, 0.02);
    pnh_.param("orientation_joint_margin_full",
               orientation_joint_margin_full_, 0.15);

    pnh_.param("position_limit_margin", position_limit_margin_, 0.01);
    pnh_.param("boundary_brake_guard", boundary_brake_guard_, 0.02);
    pnh_.param("arm_boundary_execution_delay_proximal",
               arm_boundary_execution_delay_proximal_, 0.020);
    pnh_.param("arm_boundary_execution_delay_wrist",
               arm_boundary_execution_delay_wrist_, 0.045);
    pnh_.param("arm_boundary_execution_delay_wrist_j67",
               arm_boundary_execution_delay_wrist_j67_, -1.0);
    pnh_.param("emergency_acceleration_scale", emergency_acceleration_scale_, 2.0);
    pnh_.param("candidate_timeout", candidate_timeout_, 0.0045);
    pnh_.param("max_candidate_reference_lag_cycles",
               max_candidate_reference_lag_cycles_, 2);
    pnh_.param("max_candidate_hold_cycles", max_candidate_hold_cycles_, 3);
    pnh_.param("hold_velocity_threshold", hold_velocity_threshold_, 1.0e-3);
    pnh_.param("hold_acceleration_threshold", hold_acceleration_threshold_, 2.0e-2);
    // Legacy qpOASES CPU limit is intentionally not read: ProxQP uses max_iter=100.
    pnh_.setParam("qp_cpu_time_limit_status", "UNUSED_BY_PROXQP");
    pnh_.param("qp_max_working_set_recalculations", qp_max_working_set_recalculations_, 80);
    pnh_.param("diagnostic_rate_hz", diagnostic_rate_hz_, 100.0);
    pnh_.param("formal_reference_mirror_rate_hz", formal_reference_mirror_rate_hz_, diagnostic_rate_hz_);
    pnh_.param("torso_frame", torso_frame_name_,
               std::string("waist_yaw_link"));
    pnh_.param("torso_x_half_range", torso_x_half_range_, 0.18);
    pnh_.param("torso_z_half_range", torso_z_half_range_, 0.12);
    pnh_.param("torso_pitch_half_range", torso_pitch_half_range_,
               20.0 * M_PI / 180.0);
    pnh_.param("torso_yaw_half_range", torso_yaw_half_range_,
               45.0 * M_PI / 180.0);

    const std::vector<double> velocity_default =
        buildDecisionDefault(
            {0.15, 0.15, 0.30},
            {0.30, 0.45, 0.80, 2.00},
            {4.0, 4.0, 4.0, 4.0, 8.0, 8.0, 8.0});
    const std::vector<double> acceleration_default =
        buildDecisionDefault(
            {0.40, 0.40, 0.80},
            {1.00, 1.50, 3.00, 8.00},
            {50.0, 50.0, 50.0, 50.0, 100.0, 100.0, 100.0});
    const std::vector<double> safe_ratio_default = buildDecisionDefault(
        {1.0, 1.0, 1.0},
        {lower_body_safe_range_ratio_default_,
         lower_body_safe_range_ratio_default_,
         lower_body_safe_range_ratio_default_,
         lower_body_safe_range_ratio_default_},
        {joint_safe_range_ratio_default_, joint_safe_range_ratio_default_,
         joint_safe_range_ratio_default_, joint_safe_range_ratio_default_,
         joint_safe_range_ratio_default_, joint_safe_range_ratio_default_,
         joint_safe_range_ratio_default_});
    // Fixed v63 natural arm posture: shoulder pitch 15 deg and elbow -30 deg.
    // A fixed center is intentional; deriving it from the enable pose would
    // make the operating limits depend on where a teleoperation session starts.
    const std::vector<double> safe_center_default =
        buildDecisionDefault(
            {0.0, 0.0, 0.0},
            {14.27 * M_PI / 180.0, -25.27 * M_PI / 180.0,
             11.80 * M_PI / 180.0, 0.0},
            {M_PI / 12.0, 0.0, 0.0, -M_PI / 6.0, 0.0, 0.0, 0.0});
    velocity_limit_ = loadVectorParameter("joint_velocity_limits", velocity_default);
    acceleration_limit_ = loadVectorParameter("joint_acceleration_limits", acceleration_default);
    braking_limit_ = loadVectorParameter("joint_braking_limits", acceleration_default);
    outward_acceleration_limit_ = loadVectorParameter("joint_delay_outward_acceleration_limits", acceleration_default);
    if (reachability_base_enabled_) {
      for (int d = 0; d < kBaseDof; ++d) {
        const int idx = baseDecisionIndex(d);
        velocity_limit_(idx) = reachability_base_qp_vel_limit_(d);
        acceleration_limit_(idx) = reachability_base_qp_accel_limit_(d);
        braking_limit_(idx) = reachability_base_qp_accel_limit_(d);
        outward_acceleration_limit_(idx) = reachability_base_qp_accel_limit_(d);
      }
    }
    joint_jerk_enabled_=false;
    if(pnh_.hasParam("joint_jerk/enabled") && !pnh_.getParam("joint_jerk/enabled",joint_jerk_enabled_))
      throw std::runtime_error("joint_jerk/enabled must be a boolean");
    joint_jerk_limits_=DecisionVector::Zero(decisionDofCount());
    for(int arm=0;arm<kArmCount;++arm)for(int joint=0;joint<kJointsPerArm;++joint) {
      const std::string name="zarm_"+std::string(arm==0?"l":"r")+std::to_string(joint+1)+"_joint";
      const int i=dof_layout_.decisionIndexByName(name);
      if(i!=armDecisionIndex(arm,joint))throw std::runtime_error("joint jerk arm layout mismatch");
      double limit=joint<4?25000.:50000.;
      const std::string key="joint_jerk/limits/"+name;
      if(pnh_.hasParam(key) && !pnh_.getParam(key,limit))
        throw std::runtime_error("joint jerk limit must be numeric: "+key);
      if(!std::isfinite(limit)||limit<=0.)throw std::runtime_error("joint jerk limits must be finite and positive");
      joint_jerk_limits_(i)=limit;
    }
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      const int i = lowerBodyDecisionIndex(joint);
      const std::string& name = dof_layout_.decisionSpec(i).name;
      const std::string key = "joint_jerk/limits/" + name;
      if (pnh_.hasParam(key)) {
        double limit = 0.;
        if (!pnh_.getParam(key, limit) || !std::isfinite(limit) || limit <= 0.) {
          throw std::runtime_error("joint jerk limit must be positive: " + key);
        }
        joint_jerk_limits_(i) = limit;
      }
    }
    bool j3_profile = false;
    nh_.param("/j3_overshoot_profile/enabled", j3_profile, false);
    if (j3_profile) {
      // Resolve by canonical names. An invalid/partial profile fails at startup.
      for (const std::string name : {"zarm_l3_joint", "zarm_r3_joint"}) {
        const int i = dof_layout_.decisionIndexByName(name);
        if (i != (name == "zarm_l3_joint" ? 9 : 16))
          throw std::runtime_error("J3 profile requires the canonical 21-D layout");
        const std::string key = "/j3_overshoot_profile/joint_dynamic_overrides/" + name + "/";
        auto read = [&](const std::string& field) {
          double value = 0.;
          if (!nh_.getParam(key + field, value) || !std::isfinite(value) || value <= 0.)
            throw std::runtime_error("Invalid J3 dynamic profile: " + key + field);
          return value;
        };
        velocity_limit_(i) = read("velocity");
        acceleration_limit_(i) = read("acceleration");
        braking_limit_(i) = read("braking");
        outward_acceleration_limit_(i) = read("outward");
        joint_jerk_limits_(i) = read("jerk");
        if (braking_limit_(i) != acceleration_limit_(i) ||
            outward_acceleration_limit_(i) != acceleration_limit_(i))
          throw std::runtime_error("J3 acceleration/braking/outward contract must agree");
      }
    }
    bool wrist_envelope_enabled = true;
    pnh_.param("wrist_envelope/enabled", wrist_envelope_enabled, true);
    if (wrist_envelope_enabled) {
      for (int arm=0; arm<kArmCount; ++arm) for (int joint=4; joint<7; ++joint) {
        const std::string key = "wrist_envelope/j" + std::to_string(joint+1) + "/";
        auto read = [&](const std::string& field, double fallback) {
          double value = fallback;
          pnh_.param(key+field, value, fallback);
          if (!std::isfinite(value) || value <= 0.)
            throw std::runtime_error("Invalid wrist envelope: " + key + field);
          return value;
        };
        const int i = dof_layout_.decisionIndexByName("zarm_" + std::string(arm==0?"l":"r") +
                                                     std::to_string(joint+1) + "_joint");
        if (i != armDecisionIndex(arm,joint)) throw std::runtime_error("Wrist layout mismatch");
        velocity_limit_(i) = read("velocity", joint==4 ? 4.5 : 5.5);
        acceleration_limit_(i) = read("acceleration", joint==4 ? 45. : 55.);
        // Stopping certificates and command bounds must use the SAME limit.
        braking_limit_(i) = outward_acceleration_limit_(i) = acceleration_limit_(i);
        joint_jerk_limits_(i) = read("jerk", joint==4 ? 4000. : 6000.);
      }
    }
    bool s6_profile_enabled = false;
    pnh_.param("s6_motion_profile/enabled", s6_profile_enabled, false);
    if (s6_profile_enabled) {
      const ros::NodeHandle profile_node(pnh_, "s6_motion_profile");
      const auto profile = velocity_ik::readS6MotionProfile(profile_node, robot_version_);
      profile.applyDynamics(velocity_limit_, acceleration_limit_, braking_limit_,
                            outward_acceleration_limit_, joint_jerk_limits_,
          [&](const std::string& name) { return dof_layout_.decisionIndexByName(name); });
      ROS_INFO("[S6MotionProfile] IK robot_version=%d J3 v/a/j=%.3f/%.3f/%.3f; wrist a=%.3f/%.3f/%.3f; jerk=%s",
               robot_version_, velocity_limit_(9), acceleration_limit_(9), joint_jerk_limits_(9),
               acceleration_limit_(11), acceleration_limit_(12), acceleration_limit_(13),
               joint_jerk_enabled_ ? "on" : "off");
      pnh_.setParam("resolved_s6_motion_profile/enabled", true);
      pnh_.setParam("resolved_s6_motion_profile/velocity", std::vector<double>(velocity_limit_.data(), velocity_limit_.data()+velocity_limit_.size()));
      pnh_.setParam("resolved_s6_motion_profile/acceleration", std::vector<double>(acceleration_limit_.data(), acceleration_limit_.data()+acceleration_limit_.size()));
      pnh_.setParam("resolved_s6_motion_profile/braking", std::vector<double>(braking_limit_.data(), braking_limit_.data()+braking_limit_.size()));
      pnh_.setParam("resolved_s6_motion_profile/jerk", std::vector<double>(joint_jerk_limits_.data(), joint_jerk_limits_.data()+joint_jerk_limits_.size()));
    } else pnh_.setParam("resolved_s6_motion_profile/enabled", false);
    pnh_.param("separate_stopping_contract", separate_stopping_contract_, false);
    pnh_.param("operating_envelope/enabled", operating_envelope_enabled_, false);
    pnh_.param("temporal_cost/enabled", temporal_cost_enabled_, false);
    bool communication_audit = false;
    pnh_.param("communication_full_rate_audit", communication_audit, false);
    pnh_.param("operating_diagnostics/stride", envelope_diagnostics_stride_, 25);
    if (communication_audit) envelope_diagnostics_stride_ = 1;
    if (envelope_diagnostics_stride_ < 1)
      throw std::runtime_error("operating_diagnostics/stride must be positive");
    const auto zeros = std::vector<double>(decisionDofCount(), 0.);
    // Strict validation: a mistyped experiment must not silently use defaults.
    operating_extra_position_ = loadStrictNonnegativeVector(
        "operating_envelope/extra_position", zeros, false);
    operating_extra_time_ = loadStrictNonnegativeVector(
        "operating_envelope/extra_time", zeros, false);
    const auto aw = loadStrictNonnegativeVector("temporal_cost/acceleration_weight", zeros, false);
    const auto dw = loadStrictNonnegativeVector("temporal_cost/delta_acceleration_weight", zeros, false);
    const auto as = loadStrictNonnegativeVector("temporal_cost/acceleration_scale", acceleration_default, true);
    const auto ds = loadStrictNonnegativeVector("temporal_cost/delta_acceleration_scale", acceleration_default, true);
    temporal_cost_.resize(decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i)
      temporal_cost_[i] = {aw(i), dw(i), as(i), ds(i)};

    joint_safe_range_ratio_ = loadVectorParameter(
        "joint_safe_range_ratios", safe_ratio_default);
    joint_safe_center_requested_ = loadFiniteVectorParameter(
        "joint_safe_center", safe_center_default);

    solver_rate_hz_ = std::max(1.0, solver_rate_hz_);
    dt_ = 1.0 / solver_rate_hz_;
    candidate_timeout_ = std::max(candidate_timeout_, 1.5 * dt_);
    max_candidate_reference_lag_cycles_ =
        std::clamp(max_candidate_reference_lag_cycles_, 0, 4);
    max_candidate_hold_cycles_ =
        std::clamp(max_candidate_hold_cycles_, 0, 10);
    reference_tracking_delay_compensation_ = std::clamp(
        reference_tracking_delay_compensation_, 0.0, 0.10);
    reference_tracking_delay_window_ = std::clamp(
        reference_tracking_delay_window_, 0.0, 0.10);
    const auto diagnosticStride = [this](double rate) {
      return rate <= 0.0 ? 1 : std::max(1, static_cast<int>(
          std::round(solver_rate_hz_ / std::max(1.0, std::isfinite(rate) ? rate : 100.0))));
    };
    diagnostic_stride_ = diagnosticStride(diagnostic_rate_hz_);
    formal_reference_mirror_stride_ = diagnosticStride(formal_reference_mirror_rate_hz_);
    duplicate_position_epsilon_ = std::max(0.0, duplicate_position_epsilon_);
    duplicate_orientation_epsilon_ = std::max(0.0, duplicate_orientation_epsilon_);
    nominal_arm_reach_ = std::max(0.05, nominal_arm_reach_);
    selected_reach_reserve_ =
        std::clamp(selected_reach_reserve_, 0.0, nominal_arm_reach_ - 0.01);
    workspace_projection_smoothing_ =
        std::clamp(workspace_projection_smoothing_, 1.0e-5, 0.05);
    feasibility_characteristic_length_ =
        std::max(1.0e-3, feasibility_characteristic_length_);
    feasibility_singularity_escape_threshold_ =
        std::max(0.0, feasibility_singularity_escape_threshold_);
    feasibility_singularity_approach_threshold_ = std::max(
        feasibility_singularity_escape_threshold_ + 1.0e-6,
        feasibility_singularity_approach_threshold_);
    translation_singularity_escape_sigma_ =
        std::max(0.0, translation_singularity_escape_sigma_);
    translation_singularity_safe_sigma_ = std::max(
        translation_singularity_escape_sigma_ + 1.0e-6,
        translation_singularity_safe_sigma_);
    translation_singularity_activation_sigma_ = std::max(
        translation_singularity_safe_sigma_ + 1.0e-6,
        translation_singularity_activation_sigma_);
    translation_singularity_gain_ =
        std::max(0.0, translation_singularity_gain_);
    singularity_gradient_step_ =
        std::max(1.0e-5, singularity_gradient_step_);
    singularity_gradient_min_norm_ =
        std::max(0.0, singularity_gradient_min_norm_);
    natural_escape_speed_ = std::max(0.0, natural_escape_speed_);
    feasibility_joint_limit_escape_ratio_ =
        std::clamp(feasibility_joint_limit_escape_ratio_, 0.0, 0.49);
    feasibility_joint_limit_approach_ratio_ = std::clamp(
        std::max(feasibility_joint_limit_approach_ratio_,
                 feasibility_joint_limit_escape_ratio_ + 1.0e-6),
        0.0, 0.50);
    feasibility_escape_lookahead_ =
        std::max(1.0e-4, feasibility_escape_lookahead_);
    feasibility_escape_joint_margin_weight_ =
        std::max(0.0, feasibility_escape_joint_margin_weight_);
    joint_limit_barrier_weight_ = std::max(0.0, joint_limit_barrier_weight_);
    joint_limit_barrier_gain_ = std::max(0.0, joint_limit_barrier_gain_);
    joint_safe_range_ratio_default_ = std::clamp(
        joint_safe_range_ratio_default_, 0.10, 1.0);
    lower_body_safe_range_ratio_default_ = std::clamp(
        lower_body_safe_range_ratio_default_, 0.10, 1.0);
    for (int i = 0; i < decisionDofCount(); ++i) {
      joint_safe_range_ratio_(i) = std::clamp(
          joint_safe_range_ratio_(i), 0.10, 1.0);
    }
    primary_regularization_weight_ =
        std::max(1.0e-6, primary_regularization_weight_);
    primary_regularization_max_weight_ = std::max(
        primary_regularization_weight_, primary_regularization_max_weight_);
    lower_body_posture_weight_ = std::max(0.0, lower_body_posture_weight_);
    lower_body_recruited_posture_weight_ =
        std::max(0.0, lower_body_recruited_posture_weight_);
    lower_body_recruited_regularization_weight_ =
        std::max(1.0e-9, lower_body_recruited_regularization_weight_);
    base_recruited_regularization_weight_ =
        std::max(1.0e-9, base_recruited_regularization_weight_);
    lower_body_posture_gain_ = std::max(0.0, lower_body_posture_gain_);
    lower_body_primary_regularization_weight_ =
        std::max(1.0e-6, lower_body_primary_regularization_weight_);
    base_primary_regularization_weight_ =
        std::max(1.0e-6, base_primary_regularization_weight_);
    lower_body_recruited_regularization_weight_ = std::min(
        lower_body_recruited_regularization_weight_,
        lower_body_primary_regularization_weight_);
    base_recruited_regularization_weight_ = std::min(
        base_recruited_regularization_weight_,
        base_primary_regularization_weight_);
    lower_body_recruited_posture_weight_ = std::min(
        lower_body_recruited_posture_weight_, lower_body_posture_weight_);
    emergency_acceleration_scale_ =
        std::clamp(emergency_acceleration_scale_, 1.0, 4.0);
    arm_boundary_execution_delay_proximal_ = std::clamp(
        arm_boundary_execution_delay_proximal_, 0.0, 0.20);
    arm_boundary_execution_delay_wrist_ = std::clamp(
        arm_boundary_execution_delay_wrist_, 0.0, 0.20);
    arm_boundary_execution_delay_wrist_j67_ =
        arm_boundary_execution_delay_wrist_j67_ < 0.0
            ? arm_boundary_execution_delay_wrist_
            : std::clamp(arm_boundary_execution_delay_wrist_j67_, 0.0, 0.20);
    nullspace_residual_tolerance_ =
        std::max(1.0e-12, nullspace_residual_tolerance_);
    global_nullspace_relative_tolerance_ =
        std::clamp(global_nullspace_relative_tolerance_, 1.0e-12, 0.10);
    secondary_correction_regularization_ = std::max(
        1.0e-12, secondary_correction_regularization_);
    torso_x_half_range_ = std::max(0.01, torso_x_half_range_);
    torso_z_half_range_ = std::max(0.01, torso_z_half_range_);
    torso_pitch_half_range_ = std::max(1.0e-3, torso_pitch_half_range_);
    torso_yaw_half_range_ = std::max(1.0e-3, torso_yaw_half_range_);
    base_state_timeout_ = std::max(dt_, base_state_timeout_);
    base_position_jump_threshold_ =
        std::max(0.01, base_position_jump_threshold_);
    base_yaw_jump_threshold_ =
        std::clamp(base_yaw_jump_threshold_, 0.01, M_PI);
    base_session_x_half_range_ =
        std::max(0.01, base_session_x_half_range_);
    base_session_y_half_range_ =
        std::max(0.01, base_session_y_half_range_);
    base_session_yaw_half_range_ =
        std::clamp(base_session_yaw_half_range_, 0.01, M_PI);
    base_tracking_translation_limit_ =
        std::max(0.01, base_tracking_translation_limit_);
    base_tracking_yaw_limit_ =
        std::clamp(base_tracking_yaw_limit_, 0.01, M_PI);
    if (body_tracking_frame_name_.empty()) {
      throw std::runtime_error("~body_tracking_frame must be non-empty");
    }
    root_translation_deadband_ = std::max(
        0.0, root_translation_deadband_);
    root_translation_full_distance_ = std::max(
        root_translation_deadband_ + 1.0e-6,
        root_translation_full_distance_);
    root_translation_coherence_start_ = std::max(
        0.0, root_translation_coherence_start_);
    root_translation_coherence_full_ = std::max(
        root_translation_coherence_start_ + 1.0e-6,
        root_translation_coherence_full_);
    root_translation_active_confidence_ = std::clamp(
        root_translation_active_confidence_, 0.0, 1.0);
    root_translation_release_error_ = std::max(
        0.0, root_translation_release_error_);
    root_translation_gain_ = std::max(0.0, root_translation_gain_);
    torso_forward_gain_ = std::max(0.0, torso_forward_gain_);
    torso_height_gain_ = std::max(0.0, torso_height_gain_);
    torso_pitch_gain_ = std::max(0.0, torso_pitch_gain_);
    torso_yaw_gain_ = std::max(0.0, torso_yaw_gain_);
    if (!torso_tracking_gain_.array().isFinite().all() ||
        (torso_tracking_gain_.array() <= 0.0).any()) {
      throw std::runtime_error("torso tracking gains must be finite and positive");
    }
    torso_intent_weight_ = std::max(0.0, torso_intent_weight_);
    base_intent_gain_ = std::max(0.0, base_intent_gain_);
    base_intent_weight_ = std::max(0.0, base_intent_weight_);
    body_torso_deadband_ = std::max(0.0, body_torso_deadband_);
    body_torso_full_error_ = std::max(
        body_torso_deadband_ + 1.0e-6, body_torso_full_error_);
    const bool recruitment_thresholds_valid =
        recruitment_reach_start_distance_ <
            recruitment_reach_full_distance_ &&
        recruitment_singularity_start_ >
            recruitment_singularity_full_ &&
        recruitment_joint_margin_start_ >
            recruitment_joint_margin_full_;
    if (!recruitment_thresholds_valid) {
      throw std::runtime_error(
          "invalid continuous-recruitment thresholds: reach must rise, "
          "singularity and joint margin must fall");
    }
    lower_body_recruitment_rise_rate_ =
        std::max(1.0e-3, lower_body_recruitment_rise_rate_);
    geometric_probe_speed_ = std::max(1.0e-3, geometric_probe_speed_);
    lower_body_recruitment_fall_rate_ =
        std::max(1.0e-3, lower_body_recruitment_fall_rate_);
    base_recruitment_rise_rate_ =
        std::max(1.0e-3, base_recruitment_rise_rate_);
    base_recruitment_fall_rate_ =
        std::max(1.0e-3, base_recruitment_fall_rate_);
    const auto validate_rising_interval = [](double start, double full,
                                             const char* name) {
      if (!std::isfinite(start) || !std::isfinite(full) || start < 0.0 ||
          start >= full) {
        throw std::runtime_error(std::string("invalid ") + name +
                                 " interval");
      }
    };
    base_admission_dwell_time_ = std::max(0.0, base_admission_dwell_time_);
    base_admission_on_threshold_ = std::clamp(
        base_admission_on_threshold_, 1.0e-6, 1.0);
    base_admission_off_threshold_ = std::clamp(
        base_admission_off_threshold_, 0.0,
        base_admission_on_threshold_ - 1.0e-6);
    validate_rising_interval(
        lower_directional_effectiveness_start_,
        lower_directional_effectiveness_full_,
        "lower directional effectiveness");
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      if (lower_joint_stage_start_.at(joint) < 0.0 ||
          lower_joint_stage_full_.at(joint) > 1.0 ||
          lower_joint_stage_start_.at(joint) >=
              lower_joint_stage_full_.at(joint)) {
        throw std::runtime_error(
            "lower joint stage intervals must be ordered inside [0,1]");
      }
      lower_joint_effort_multiplier_.at(joint) = std::max(
          1.0, lower_joint_effort_multiplier_.at(joint));
      // Validate normalization separately: changing drive caps cannot change cost.
      motion_capture_ik::whole_body_ik::driveRegularization(
          lower_joint_effort_multiplier_.at(joint),
          lower_joint_cost_velocity_scale_.at(joint));
      if (torso_workspace_lower_offset_.at(joint) > 0.0 ||
          torso_workspace_upper_offset_.at(joint) < 0.0 ||
          torso_workspace_lower_offset_.at(joint) >= torso_workspace_upper_offset_.at(joint)) {
        throw std::runtime_error("torso workspace must contain the explicit ready pose");
      }
      lower_joint_velocity_cap_.at(joint) = std::max(
          1.0e-3, lower_joint_velocity_cap_.at(joint));
      lower_joint_acceleration_cap_.at(joint) = std::max(
          1.0e-3, lower_joint_acceleration_cap_.at(joint));
    }
    if (waist_limit_profile_ != "standard" &&
        waist_limit_profile_ != "deep" &&
        waist_limit_profile_ != "floor_pick") {
      throw std::runtime_error(
          "~waist_limit_profile must be one of standard, deep, floor_pick; got: " +
          waist_limit_profile_);
    }
    if (!std::isfinite(bow_manifold_max_knee_rad_) ||
        bow_manifold_max_knee_rad_ < 0.0 ||
        bow_manifold_max_knee_rad_ > M_PI) {
      throw std::runtime_error(
          "~bow_manifold_max_knee_rad must be finite inside [0, pi]");
    }
    if (!std::isfinite(bow_manifold_knee_pitch_ratio_) ||
        bow_manifold_knee_pitch_ratio_ <= 0.0 ||
        bow_manifold_knee_pitch_ratio_ > 2.0) {
      throw std::runtime_error(
          "~bow_manifold_knee_pitch_ratio must be finite inside (0, 2]");
    }
    preparation_gain_ = std::max(0.1, preparation_gain_);
    preparation_arm_velocity_limit_ = std::max(
        0.05, preparation_arm_velocity_limit_);
    preparation_position_tolerance_ = std::max(
        1.0e-3, preparation_position_tolerance_);
    preparation_measured_position_tolerance_ = std::max(
        preparation_position_tolerance_,
        preparation_measured_position_tolerance_);
    if (!std::isfinite(preparation_lower_position_tolerance_) ||
        !std::isfinite(preparation_lower_measured_position_tolerance_) ||
        preparation_lower_position_tolerance_ <= 0.0 ||
        preparation_lower_measured_position_tolerance_ < preparation_lower_position_tolerance_) {
      throw std::runtime_error("invalid lower-body ready settling tolerances");
    }
    preparation_velocity_tolerance_ = std::max(
        1.0e-3, preparation_velocity_tolerance_);
    preparation_settle_cycles_required_ = std::max(
        1, preparation_settle_cycles_required_);
    natural_hang_arm_threshold_ = std::max(
        0.01, natural_hang_arm_threshold_);
    validate_rising_interval(
        cascade_lower_residual_start_, cascade_lower_residual_full_,
        "lower cascade residual");
    validate_rising_interval(
        cascade_base_residual_start_, cascade_base_residual_full_,
        "base cascade residual");
    validate_rising_interval(
        cascade_base_tracking_error_start_,
        cascade_base_tracking_error_full_,
        "base cascade tracking error");
    validate_rising_interval(
        lower_body_return_start_, lower_body_return_full_,
        "lower-body return");
    minimum_translation_progress_ratio_ = std::clamp(
        minimum_translation_progress_ratio_, 0.0, 1.0);
    cascade_stage_dwell_time_ = std::max(0.0, cascade_stage_dwell_time_);
    cascade_stage_admission_threshold_ = std::clamp(
        cascade_stage_admission_threshold_, 1.0e-4, 1.0);
    cascade_stage_release_dwell_time_ = std::max(
        0.0, cascade_stage_release_dwell_time_);
    cascade_stage_release_threshold_ = std::clamp(
        cascade_stage_release_threshold_, 0.0,
        cascade_stage_admission_threshold_ - 1.0e-6);
    cascade_minimum_active_recruitment_ = std::clamp(
        cascade_minimum_active_recruitment_, 1.0e-3, 1.0);
    cascade_directional_skip_threshold_ = std::clamp(
        cascade_directional_skip_threshold_, 0.0, 1.0);
    arm_reference_tracking_hard_limit_ = std::max(
        0.01, arm_reference_tracking_hard_limit_);
    lower_reference_tracking_hard_limit_ = std::max(
        0.01, lower_reference_tracking_hard_limit_);
    reference_tracking_fault_dwell_ = std::max(
        0.0, reference_tracking_fault_dwell_);
    arm_reference_tracking_qp_limit_ = std::clamp(
        arm_reference_tracking_qp_limit_, 0.01,
        arm_reference_tracking_hard_limit_);
    lower_reference_tracking_qp_limit_ = std::clamp(
        lower_reference_tracking_qp_limit_, 0.01,
        lower_reference_tracking_hard_limit_);
    reference_tracking_recovery_arm_limit_ = std::clamp(
        reference_tracking_recovery_arm_limit_, 0.005,
        arm_reference_tracking_qp_limit_);
    reference_tracking_recovery_lower_limit_ = std::clamp(
        reference_tracking_recovery_lower_limit_, 0.005,
        lower_reference_tracking_qp_limit_);
    reference_tracking_recovery_dwell_ = std::max(
        0.0, reference_tracking_recovery_dwell_);
    orientation_tracking_full_error_ = std::max(
        0.0, orientation_tracking_full_error_);
    orientation_tracking_zero_error_ = std::max(
        orientation_tracking_full_error_ + 1.0e-6,
        orientation_tracking_zero_error_);
    orientation_joint_margin_zero_ = std::clamp(
        orientation_joint_margin_zero_, 0.0, 0.49);
    orientation_joint_margin_full_ = std::clamp(
        std::max(orientation_joint_margin_full_,
                 orientation_joint_margin_zero_ + 1.0e-6),
        0.0, 0.50);
    if (world_frame_name_.empty() || session_frame_name_.empty()) {
      throw std::runtime_error(
          "~world_frame and ~session_frame must both be non-empty");
    }
  }

  DecisionVector loadVectorParameter(const std::string& name,
                                     const std::vector<double>& fallback) {
    if (fallback.size() != static_cast<std::size_t>(decisionDofCount())) {
      throw std::logic_error("default parameter size does not match decision layout");
    }
    std::vector<double> values;
    if (!pnh_.getParam(name, values)) {
      values = fallback;
    }
    if (values.size() != static_cast<std::size_t>(decisionDofCount())) {
      ROS_WARN_STREAM("[VelocityIkShadow] ~" << name << " must contain "
                      << decisionDofCount() << " values for layout v"
                      << kDofLayoutVersion << "; using defaults");
      values = fallback;
    }
    DecisionVector result(decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i) {
      result(i) = std::max(1.0e-6, std::abs(values.at(i)));
    }
    return result;
  }

  DecisionVector loadStrictNonnegativeVector(
      const std::string& name, const std::vector<double>& fallback, bool positive) {
    std::vector<double> values = fallback;
    if (pnh_.hasParam(name) && !pnh_.getParam(name, values))
      throw std::runtime_error(name + " must be a numeric vector");
    if (values.size() != static_cast<size_t>(decisionDofCount()) ||
        !std::all_of(values.begin(), values.end(), [positive](double x) {
          return std::isfinite(x) && (positive ? x > 0. : x >= 0.);
        })) throw std::runtime_error(name + " has invalid size/value");
    return Eigen::Map<const DecisionVector>(values.data(), values.size());
  }

  DecisionVector loadFiniteVectorParameter(
      const std::string& name, const std::vector<double>& fallback) {
    if (fallback.size() != static_cast<std::size_t>(decisionDofCount())) {
      throw std::logic_error("default parameter size does not match decision layout");
    }
    std::vector<double> values;
    if (!pnh_.getParam(name, values)) {
      values = fallback;
    }
    const bool valid =
        values.size() == static_cast<std::size_t>(decisionDofCount()) &&
        std::all_of(values.begin(), values.end(),
                    [](double value) { return std::isfinite(value); });
    if (!valid) {
      ROS_WARN_STREAM("[VelocityIkShadow] ~" << name
                      << " must contain " << decisionDofCount()
                      << " finite values for layout v" << kDofLayoutVersion
                      << "; using defaults");
      values = fallback;
    }
    DecisionVector result(decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i) {
      result(i) = values.at(i);
    }
    return result;
  }

  Eigen::Vector3d loadVector3Parameter(const std::string& name,
                                       const Eigen::Vector3d& fallback) {
    std::vector<double> values;
    if (!pnh_.getParam(name, values)) {
      return fallback;
    }
    if (values.size() != 3 ||
        !std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); })) {
      ROS_WARN_STREAM("[VelocityIkShadow] ~" << name << " must contain 3 finite values; using defaults");
      return fallback;
    }
    return Eigen::Vector3d(values.at(0), values.at(1), values.at(2));
  }

  static Eigen::Matrix3d rotationFromRpy(const Eigen::Vector3d& rpy) {
    return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
  }

  void resolveClearanceEndEffectorType(const ros::NodeHandle& rb) {
    rb.param("ee_type", reachability_ee_type_, std::string(""));
    if (reachability_ee_type_.empty()) {
      pnh_.param("clearance_barrier/ee_type", reachability_ee_type_, std::string(""));
    }
    if (reachability_ee_type_.empty()) {
      std::string contract_json;
      if (nh_.getParam("/absolute_velocity_ik/end_effector_contract", contract_json) && !contract_json.empty()) {
        try {
          const auto parsed = nlohmann::json::parse(contract_json);
          if (parsed.contains("end_effector_type") && parsed["end_effector_type"].is_string()) {
            reachability_ee_type_ = parsed["end_effector_type"].get<std::string>();
          } else if (parsed.contains("EndEffectorType") && parsed["EndEffectorType"].is_array() &&
                     !parsed["EndEffectorType"].empty() && parsed["EndEffectorType"][0].is_string()) {
            reachability_ee_type_ = parsed["EndEffectorType"][0].get<std::string>();
          }
        } catch (...) {
        }
      }
      if (reachability_ee_type_.empty()) reachability_ee_type_ = "qiangnao";
    }
  }

  void loadClearanceBarrierParameters(const ros::NodeHandle& rb) {
    const ros::NodeHandle cb(rb, "clearance_barrier");
    const ros::NodeHandle cb_top(pnh_, "clearance_barrier");
    cb.param("enabled", clearance_barrier_enabled_, true);
    cb.param("activation_m", clearance_barrier_activation_m_, 0.045);
    cb.param("safe_m", clearance_barrier_safe_m_, 0.015);
    cb.param("alpha", clearance_barrier_alpha_, 6.0);
    cb.param("slack_weight", clearance_barrier_slack_weight_, 20000.0);
    cb.param("payload_mass_kg", clearance_payload_mass_kg_, 0.0);
    if (cb_top.hasParam("enabled")) cb_top.getParam("enabled", clearance_barrier_enabled_);
    if (cb_top.hasParam("activation_m")) cb_top.getParam("activation_m", clearance_barrier_activation_m_);
    if (cb_top.hasParam("safe_m")) cb_top.getParam("safe_m", clearance_barrier_safe_m_);
    if (cb_top.hasParam("alpha")) cb_top.getParam("alpha", clearance_barrier_alpha_);
    if (cb_top.hasParam("slack_weight")) cb_top.getParam("slack_weight", clearance_barrier_slack_weight_);
    if (cb_top.hasParam("payload_mass_kg")) cb_top.getParam("payload_mass_kg", clearance_payload_mass_kg_);
  }

  void initializeRealtimeClearanceModel() {
    auto clr_cfg = velocity_ik::ClearanceModelConfig::kuavo5WFixed18dDefault(
        robot_version_, reachability_ee_type_);
    clr_cfg.payload_mass_kg = std::max(0.0, clearance_payload_mass_kg_);
    clr_cfg.min_clearance_margin = clearance_barrier_safe_m_;
    rt_clearance_model_.setConfig(clr_cfg);
    rt_clearance_model_.bind(*plant_, hand_frame_names_);
  }

  void loadReachabilityBaseParameters() {
    const ros::NodeHandle rb(pnh_, "reachability_base");
    rb.param("whole_body_mode", reachability_whole_body_mode_, std::string("default"));
    if (reachability_whole_body_mode_.empty()) {
      reachability_whole_body_mode_ = "default";
    }
    if (reachability_whole_body_mode_ != "default" &&
        reachability_whole_body_mode_ != "synergy") {
      throw std::invalid_argument(
          "unknown reachability_base/whole_body_mode: " + reachability_whole_body_mode_ +
          " (expected default or synergy)");
    }
    rb.param("enabled", reachability_base_enabled_, false);
    resolveClearanceEndEffectorType(rb);
    loadClearanceBarrierParameters(rb);
    if (!reachability_base_enabled_) return;

    const auto readVec3 = [](const ros::NodeHandle& nh, const std::string& key,
                             const Eigen::Vector3d& fallback) {
      std::vector<double> v;
      if (!nh.getParam(key, v)) return fallback;
      if (v.size() != 3 || !Eigen::Map<Eigen::Vector3d>(v.data()).allFinite()) {
        throw std::invalid_argument("invalid 3-vector parameter: " + nh.resolveName(key));
      }
      return Eigen::Vector3d(v[0], v[1], v[2]);
    };

    reachability_planner_cfg_.base_speed_cap = readVec3(rb, "base_speed_cap", Eigen::Vector3d(0.35, 0.25, 0.55));
    reachability_planner_cfg_.base_brake_accel = readVec3(rb, "base_brake_accel", Eigen::Vector3d(0.75, 0.60, 1.10));
    const Eigen::Vector3d manual_cap = readVec3(rb, "manual_base_speed_cap", Eigen::Vector3d(0.45, 0.35, 0.65));
    reachability_base_qp_vel_limit_ = reachability_planner_cfg_.base_speed_cap.cwiseMax(manual_cap);
    reachability_base_qp_accel_limit_ = readVec3(rb, "base_accel_limit", reachability_planner_cfg_.base_brake_accel);

    rb.param("base_weight_relocation", reachability_base_weight_relocation_, 160.0);
    rb.param("base_weight_manual", reachability_base_weight_manual_, 200.0);
    rb.param("torso_x_weight_scale_relocating", reachability_torso_x_weight_scale_relocating_, 0.15);
    rb.param("guide_nullspace_weight", reachability_guide_nullspace_weight_, 0.04);
    rb.param("replan_period_s", reachability_replan_period_s_, 0.020);
    rb.param("odom_blend_alpha", reachability_odom_blend_alpha_, 0.18);

    rb.param("hmd_gate_enabled", reachability_hmd_gate_enabled_, true);
    rb.param("hmd_bend_pitch_trigger_rad", hmd_bend_pitch_trigger_rad_, 0.175);
    rb.param("hmd_bend_pitch_release_rad", hmd_bend_pitch_release_rad_, 0.105);
    rb.param("hmd_crouch_z_trigger_m", hmd_crouch_z_trigger_m_, -0.070);
    rb.param("hmd_crouch_z_release_m", hmd_crouch_z_release_m_, -0.040);
    rb.param("hmd_low_pick_hand_z_m", hmd_low_pick_hand_z_m_, 0.48);
    rb.param("hmd_low_pick_pitch_trigger_rad", hmd_low_pick_pitch_trigger_rad_, 0.095);
    rb.param("hmd_low_pick_crouch_z_m", hmd_low_pick_crouch_z_m_, -0.035);
    rb.param("hmd_codir_xy_trigger_m", hmd_codir_xy_trigger_m_, 0.090);
    rb.param("hmd_codir_xy_release_m", hmd_codir_xy_release_m_, 0.050);
    rb.param("hmd_yaw_cascade_trigger_rad", hmd_yaw_cascade_trigger_rad_, 0.49);
    rb.param("hmd_yaw_cascade_release_rad", hmd_yaw_cascade_release_rad_, 0.31);
    rb.param("max_auto_assist_radius_xy_m", max_auto_assist_radius_xy_m_, 0.50);
    rb.param("max_auto_assist_yaw_rad", max_auto_assist_yaw_rad_, 0.65);
    rb.param("live_saturation_pos_err_m", live_saturation_pos_err_m_, 0.030);

    const ros::NodeHandle cf(rb, "continuous_footprint");
    cf.param("enabled", cont_footprint_enabled_, cont_footprint_enabled_);
    cf.param("xy_deadzone_m", cont_xy_deadzone_m_, cont_xy_deadzone_m_);
    cf.param("xy_walk_deadzone_m", cont_xy_walk_deadzone_m_, cont_xy_walk_deadzone_m_);
    cf.param("xy_release_m", cont_xy_release_m_, cont_xy_release_m_);
    cf.param("xy_ramp_width_m", cont_xy_ramp_width_m_, cont_xy_ramp_width_m_);
    cf.param("xy_kp", cont_xy_kp_, cont_xy_kp_);
    cf.param("xy_ff_gain", cont_xy_ff_gain_, cont_xy_ff_gain_);
    cf.param("xy_coast_lead_s", cont_xy_coast_lead_s_, cont_xy_coast_lead_s_);
    cf.param("yaw_deadzone_rad", cont_yaw_deadzone_rad_, cont_yaw_deadzone_rad_);
    cf.param("yaw_release_rad", cont_yaw_release_rad_, cont_yaw_release_rad_);
    cf.param("yaw_ramp_width_rad", cont_yaw_ramp_width_rad_, cont_yaw_ramp_width_rad_);
    cf.param("yaw_turn_intent_rad", cont_yaw_turn_intent_rad_, cont_yaw_turn_intent_rad_);
    cf.param("yaw_kp", cont_yaw_kp_, cont_yaw_kp_);
    cf.param("yaw_ff_gain", cont_yaw_ff_gain_, cont_yaw_ff_gain_);
    cf.param("yaw_coast_lead_s", cont_yaw_coast_lead_s_, cont_yaw_coast_lead_s_);
    cf.param("walk_yaw_align_deadzone_rad", cont_walk_yaw_align_deadzone_rad_, cont_walk_yaw_align_deadzone_rad_);
    cf.param("low_squat_start_hand_z_m", cont_low_squat_start_hand_z_m_, cont_low_squat_start_hand_z_m_);
    cf.param("low_retreat_hand_z_m", cont_low_retreat_hand_z_m_, cont_low_retreat_hand_z_m_);
    cf.param("low_retreat_standoff_near_m", cont_low_retreat_standoff_near_m_, cont_low_retreat_standoff_near_m_);
    cf.param("low_retreat_standoff_low_m", cont_low_retreat_standoff_low_m_, cont_low_retreat_standoff_low_m_);
    cf.param("low_retreat_goal_margin_m", cont_low_retreat_goal_margin_m_, cont_low_retreat_goal_margin_m_);
    cf.param("low_approach_enter_m", cont_low_approach_enter_m_, cont_low_approach_enter_m_);
    cf.param("low_approach_goal_m", cont_low_approach_goal_m_, cont_low_approach_goal_m_);
    cf.param("low_retreat_deadband_m", cont_low_retreat_deadband_m_, cont_low_retreat_deadband_m_);
    cf.param("low_retreat_kp", cont_low_retreat_kp_, cont_low_retreat_kp_);
    cf.param("standup_reanchor_guard_s", cont_standup_reanchor_guard_s_, cont_standup_reanchor_guard_s_);
    cf.param("vel_filter_tau_rise_s", cont_vel_filter_tau_rise_s_, cont_vel_filter_tau_rise_s_);
    cf.param("vel_filter_tau_fall_s", cont_vel_filter_tau_fall_s_, cont_vel_filter_tau_fall_s_);
    cf.param("hmd_vel_tau_s", cont_hmd_vel_tau_s_, cont_hmd_vel_tau_s_);
    cf.param("hmd_vel_stop_timeout_s", cont_hmd_vel_stop_timeout_s_, cont_hmd_vel_stop_timeout_s_);
    cf.param("hmd_vel_deadband_mps", cont_hmd_vel_deadband_mps_, cont_hmd_vel_deadband_mps_);
    cf.param("hmd_yaw_vel_deadband_rps", cont_hmd_yaw_vel_deadband_rps_, cont_hmd_yaw_vel_deadband_rps_);
    cf.param("hand_comfort_enabled", cont_hand_comfort_enabled_, cont_hand_comfort_enabled_);
    cf.param("hand_comfort_x_min_m", cont_hand_comfort_x_min_m_, cont_hand_comfort_x_min_m_);
    cf.param("hand_comfort_x_max_m", cont_hand_comfort_x_max_m_, cont_hand_comfort_x_max_m_);
    cf.param("hand_comfort_y_half_m", cont_hand_comfort_y_half_m_, cont_hand_comfort_y_half_m_);
    cf.param("hand_comfort_enter_m", cont_hand_comfort_enter_m_, cont_hand_comfort_enter_m_);
    cf.param("hand_comfort_release_m", cont_hand_comfort_release_m_, cont_hand_comfort_release_m_);
    cf.param("hand_comfort_elbow_j4_rad", cont_hand_comfort_elbow_j4_rad_, cont_hand_comfort_elbow_j4_rad_);
    cf.param("hand_comfort_ff_gain", cont_hand_comfort_ff_gain_, cont_hand_comfort_ff_gain_);
    cf.param("hand_comfort_kp", cont_hand_comfort_kp_, cont_hand_comfort_kp_);
    cf.param("hand_yaw_comfort_enabled", cont_hand_yaw_comfort_enabled_, cont_hand_yaw_comfort_enabled_);
    cf.param("hand_yaw_bearing_deadzone_rad", cont_hand_yaw_bearing_deadzone_rad_, cont_hand_yaw_bearing_deadzone_rad_);
    cf.param("hand_yaw_bearing_gain", cont_hand_yaw_bearing_gain_, cont_hand_yaw_bearing_gain_);
    cf.param("hand_yaw_bearing_max_rad", cont_hand_yaw_bearing_max_rad_, cont_hand_yaw_bearing_max_rad_);
    cf.param("hand_squat_synergy_enabled", cont_hand_squat_synergy_enabled_, cont_hand_squat_synergy_enabled_);
    cf.param("hand_squat_min_dx_b_m", cont_hand_squat_min_dx_b_m_, cont_hand_squat_min_dx_b_m_);
    cf.param("hand_lean_assist_max_dx_m", cont_hand_lean_assist_max_dx_m_, cont_hand_lean_assist_max_dx_m_);
    cf.param("hand_lean_assist_max_pitch_rad", cont_hand_lean_assist_max_pitch_rad_, cont_hand_lean_assist_max_pitch_rad_);
    ROS_INFO(
        "[VelocityIK] 21D reachability_base whole_body_mode=%s (xy_dz=%.3f/%.3fm, yaw_dz=%.1fdeg, "
        "hand_comfort=%s [x=%.2f..%.2fm, y=+-%.2fm], hand_yaw=%s, hand_squat=%s@z<=%.2fm)",
        reachability_whole_body_mode_.c_str(),
        cont_xy_deadzone_m_, cont_xy_walk_deadzone_m_,
        cont_yaw_deadzone_rad_ * 180.0 / M_PI,
        cont_hand_comfort_enabled_ ? "ON" : "OFF",
        cont_hand_comfort_x_min_m_, cont_hand_comfort_x_max_m_, cont_hand_comfort_y_half_m_,
        cont_hand_yaw_comfort_enabled_ ? "ON" : "OFF",
        cont_hand_squat_synergy_enabled_ ? "ON" : "OFF",
        cont_low_squat_start_hand_z_m_);

    const ros::NodeHandle pl(rb, "planner");
    pl.param("pos_tol_m", reachability_planner_cfg_.pos_tol_m, reachability_planner_cfg_.pos_tol_m);
    pl.param("ori_tol_rad", reachability_planner_cfg_.ori_tol_rad, reachability_planner_cfg_.ori_tol_rad);
    pl.param("clearance_margin_trigger_m", reachability_planner_cfg_.clearance_margin_trigger_m,
             reachability_planner_cfg_.clearance_margin_trigger_m);
    pl.param("clearance_margin_release_m", reachability_planner_cfg_.clearance_margin_release_m,
             reachability_planner_cfg_.clearance_margin_release_m);
    pl.param("clearance_margin_goal_m", reachability_planner_cfg_.clearance_margin_goal_m,
             reachability_planner_cfg_.clearance_margin_goal_m);
    pl.param("path_clearance_margin_m", reachability_planner_cfg_.path_clearance_margin_m,
             reachability_planner_cfg_.path_clearance_margin_m);
    pl.param("com_min_margin_m", reachability_planner_cfg_.com_min_margin_m,
             reachability_planner_cfg_.com_min_margin_m);
    pl.param("equivalent_footprint_radius_m", reachability_planner_cfg_.equivalent_footprint_radius_m,
             reachability_planner_cfg_.equivalent_footprint_radius_m);
    pl.param("max_relocation_xy_m", reachability_planner_cfg_.max_relocation_xy_m,
             reachability_planner_cfg_.max_relocation_xy_m);
    pl.param("max_relocation_yaw_rad", reachability_planner_cfg_.max_relocation_yaw_rad,
             reachability_planner_cfg_.max_relocation_yaw_rad);
    pl.param("object_floor_clearance_radius_m", reachability_planner_cfg_.object_floor_clearance_radius_m,
             reachability_planner_cfg_.object_floor_clearance_radius_m);
    pl.param("low_object_height_threshold_m", reachability_planner_cfg_.low_object_height_threshold_m,
             reachability_planner_cfg_.low_object_height_threshold_m);
    pl.param("approach_pregrasp_lift_m", reachability_planner_cfg_.approach_pregrasp_lift_m,
             reachability_planner_cfg_.approach_pregrasp_lift_m);
    pl.param("prev_goal_hysteresis_cost", reachability_planner_cfg_.prev_goal_hysteresis_cost,
             reachability_planner_cfg_.prev_goal_hysteresis_cost);
    pl.param("ik_max_iters", reachability_planner_cfg_.ik_max_iters, reachability_planner_cfg_.ik_max_iters);
    pl.param("path_samples", reachability_planner_cfg_.path_samples, reachability_planner_cfg_.path_samples);
    pl.param("max_fixed_seeds", reachability_planner_cfg_.max_fixed_seeds, reachability_planner_cfg_.max_fixed_seeds);
    pl.param("max_candidate_seeds", reachability_planner_cfg_.max_candidate_seeds,
             reachability_planner_cfg_.max_candidate_seeds);
    pl.param("max_search_budget_ms", reachability_planner_cfg_.max_search_budget_ms,
             reachability_planner_cfg_.max_search_budget_ms);
    pl.param("velocity_kp_xy", reachability_planner_cfg_.velocity_kp_xy, reachability_planner_cfg_.velocity_kp_xy);
    pl.param("velocity_kp_yaw", reachability_planner_cfg_.velocity_kp_yaw, reachability_planner_cfg_.velocity_kp_yaw);
    pl.param("stop_tol_xy_m", reachability_planner_cfg_.stop_tol_xy_m, reachability_planner_cfg_.stop_tol_xy_m);
    pl.param("stop_tol_yaw_rad", reachability_planner_cfg_.stop_tol_yaw_rad,
             reachability_planner_cfg_.stop_tol_yaw_rad);
    pl.param("lateral_relocation_cost_scale", reachability_planner_cfg_.lateral_relocation_cost_scale,
             reachability_planner_cfg_.lateral_relocation_cost_scale);
    pl.param("min_effective_vel_xy", reachability_planner_cfg_.min_effective_vel_xy,
             reachability_planner_cfg_.min_effective_vel_xy);
    pl.param("min_effective_vel_yaw", reachability_planner_cfg_.min_effective_vel_yaw,
             reachability_planner_cfg_.min_effective_vel_yaw);
    pl.param("low_pick_clamp_min_z_m", reachability_planner_cfg_.low_pick_clamp_min_z_m,
             reachability_planner_cfg_.low_pick_clamp_min_z_m);
    pl.param("low_pick_clearance_trigger_m", reachability_planner_cfg_.low_pick_clearance_trigger_m,
             reachability_planner_cfg_.low_pick_clearance_trigger_m);
    pl.param("low_pick_clearance_release_m", reachability_planner_cfg_.low_pick_clearance_release_m,
             reachability_planner_cfg_.low_pick_clearance_release_m);
    pl.param("low_pick_clearance_goal_m", reachability_planner_cfg_.low_pick_clearance_goal_m,
             reachability_planner_cfg_.low_pick_clearance_goal_m);
    pl.param("comfort_reach_margin_m", reachability_planner_cfg_.comfort_reach_margin_m,
             reachability_planner_cfg_.comfort_reach_margin_m);
    pl.param("enable_best_effort_fallback", reachability_planner_cfg_.enable_best_effort_fallback,
             reachability_planner_cfg_.enable_best_effort_fallback);
  }

  void initializeReachabilityPlanner() {
    velocity_ik::PlannerModelBinding binding;
    binding.plant = plant_.get();
    binding.robot_version = robot_version_;
    for (int d = 0; d < kBaseDof; ++d) {
      const int idx = baseDecisionIndex(d);
      binding.base_q_idx[d] = decision_position_index_.at(idx);
      binding.base_v_idx[d] = decision_velocity_index_.at(idx);
    }
    for (int j = 0; j < kLowerBodyDof; ++j) {
      const int idx = lowerBodyDecisionIndex(j);
      binding.lower_q_idx[j] = decision_position_index_.at(idx);
      binding.lower_v_idx[j] = decision_velocity_index_.at(idx);
    }
    for (int arm = 0; arm < kArmCount; ++arm) {
      for (int k = 0; k < kJointsPerArm; ++k) {
        const int idx = armDecisionIndex(arm, k);
        binding.arm_q_idx[arm][k] = decision_position_index_.at(idx);
        binding.arm_v_idx[arm][k] = decision_velocity_index_.at(idx);
      }
    }
    binding.q_lower = Eigen::VectorXd::Constant(plant_->num_positions(), -1000.0);
    binding.q_upper = Eigen::VectorXd::Constant(plant_->num_positions(), 1000.0);
    binding.q_neutral = plant_->GetPositions(*plant_context_);
    for (int i = 0; i < decisionDofCount(); ++i) {
      const int q_idx = decision_position_index_.at(i);
      binding.q_neutral(q_idx) = preparation_position_(i);
      if (isDecisionGroup(i, DofGroup::kBase)) continue;
      if (isDecisionGroup(i, DofGroup::kLowerBody)) {
        const auto env = motion_capture_ik::whole_body_ik::readyJointEnvelope(
            position_lower_(i), position_upper_(i), preparation_position_(i),
            position_limit_margin_, boundary_brake_guard_);
        binding.q_lower(q_idx) = env.lower;
        binding.q_upper(q_idx) = env.upper;
      } else {
        binding.q_lower(q_idx) = position_lower_(i) + position_limit_margin_;
        binding.q_upper(q_idx) = position_upper_(i) - position_limit_margin_;
      }
    }
    if (elbow_extension_limit_enabled_) {
      for (int arm = 0; arm < kArmCount; ++arm) {
        const int j4_q = binding.arm_q_idx[arm][3];
        binding.q_upper(j4_q) = std::min(binding.q_upper(j4_q), elbow_extension_limit_[arm]);
      }
    }
    binding.torso_workspace_lower = torso_workspace_lower_;
    binding.torso_workspace_upper = torso_workspace_upper_;
    binding.base_frame_name = base_frame_name_;
    binding.torso_frame_name = torso_frame_name_;
    binding.hand_frame_names = hand_frame_names_;
    binding.wrist_link_names = wrist_frame_names_;
    binding.shoulder_frame_names = shoulder_frame_names_;
    binding.elbow_frame_names = elbow_frame_names_;

    auto clr_cfg = velocity_ik::ClearanceModelConfig::kuavo5WDefault(robot_version_, reachability_ee_type_);
    clr_cfg.payload_mass_kg = std::max(0.0, clearance_payload_mass_kg_);
    clr_cfg.min_clearance_margin = reachability_planner_cfg_.clearance_margin_trigger_m;

    if (!reachability_planner_.initialize(binding, clr_cfg, reachability_planner_cfg_)) {
      throw std::runtime_error("Failed to initialize BaseReachabilityPlanner");
    }
    rt_clearance_model_.setConfig(clr_cfg);
    rt_clearance_model_.bind(*plant_, hand_frame_names_);
    ROS_INFO("[VelocityIk] Demand-driven 21D reachability base planner initialized: "
             "v%d ee=%s dual_z_min=%.4f m single_z_min=%.4f m",
             robot_version_, reachability_ee_type_.c_str(),
             reachability_planner_.envelope().dual_avg_z_min,
             reachability_planner_.envelope().single_z_min[0]);
  }

  void startReachabilityWorker() {
    std::lock_guard<std::mutex> lock(reachability_mutex_);
    if (reachability_worker_running_) return;
    reachability_worker_running_ = true;
    reachability_worker_ = std::thread([this]() { reachabilityWorkerLoop(); });
  }

  void stopReachabilityWorker() {
    {
      std::lock_guard<std::mutex> lock(reachability_mutex_);
      if (!reachability_worker_running_) return;
      reachability_worker_running_ = false;
    }
    reachability_cv_.notify_all();
    if (reachability_worker_.joinable()) {
      reachability_worker_.join();
    }
  }

  void reachabilityWorkerLoop() {
    while (true) {
      velocity_ik::PlannerQuery query;
      {
        std::unique_lock<std::mutex> lock(reachability_mutex_);
        reachability_cv_.wait(lock, [this]() {
          return !reachability_worker_running_ || reachability_has_pending_query_;
        });
        if (!reachability_worker_running_) break;
        query = reachability_pending_query_;
        reachability_has_pending_query_ = false;
      }
      const velocity_ik::PlannerResult result = reachability_planner_.plan(query);
      const double now_ns = monotonicNs();
      {
        std::lock_guard<std::mutex> lock(reachability_mutex_);
        reachability_latest_result_ = result;
        reachability_latest_result_ns_ = now_ns;
      }
    }
  }

  void submitReachabilityQuery(const velocity_ik::PlannerQuery& query, bool synchronous_eval) {
    if (synchronous_eval) {
      const velocity_ik::PlannerResult result = reachability_planner_.plan(query);
      std::lock_guard<std::mutex> lock(reachability_mutex_);
      reachability_latest_result_ = result;
      reachability_latest_result_ns_ = monotonicNs();
      return;
    }
    {
      std::lock_guard<std::mutex> lock(reachability_mutex_);
      reachability_pending_query_ = query;
      reachability_has_pending_query_ = true;
    }
    reachability_cv_.notify_one();
  }

  bool consumeReachabilityResult(uint64_t session_id, uint64_t generation,
                                 uint64_t base_epoch, double now_ns,
                                 velocity_ik::PlannerResult* out) const {
    std::lock_guard<std::mutex> lock(reachability_mutex_);
    if (!reachability_latest_result_.valid) return false;
    if (reachability_latest_result_.session_id != session_id ||
        reachability_latest_result_.generation != generation ||
        reachability_latest_result_.base_coordinate_epoch != base_epoch) {
      return false;
    }
    const double age_s = (now_ns - reachability_latest_result_ns_) * 1.0e-9;
    if (!std::isfinite(age_s) || age_s < 0.0 || age_s > 0.35) return false;
    *out = reachability_latest_result_;
    return true;
  }

  void resetContinuousFootprintState() {
    cont_base_active_ = false;
    cont_xy_engaged_ = false;
    cont_xy_enter_latched_m_ = cont_xy_deadzone_m_;
    cont_xy_blend_ = 0.0;
    cont_xy_idle_ticks_ = 0;
    cont_xy_approach_dir_.setZero();
    cont_yaw_engaged_ = false;
    cont_yaw_blend_ = 0.0;
    cont_yaw_idle_ticks_ = 0;
    cont_yaw_approach_sign_ = 0.0;
    cont_low_retreat_active_ = false;
    cont_low_retreat_latched_ = false;
    cont_low_approach_latched_ = false;
    hmd_was_bent_over_ = false;
    hmd_standup_guard_s_ = 0.0;
    cont_vel_body_filt_.setZero();
    hmd_vel_initialized_ = false;
    hmd_vel_xy_filt_.setZero();
    hmd_yaw_vel_filt_ = 0.0;
    hmd_vel_elapsed_s_ = 0.0;
    hmd_yaw_vel_elapsed_s_ = 0.0;
    last_tick_planner_dominated_xy_ = false;
    last_tick_hand_comfort_dominated_xy_ = false;
    prev_measured_base_xy_initialized_ = false;
    cont_hand_xy_engaged_ = false;
    cont_hand_xy_blend_ = 0.0;
    cont_hand_xy_idle_ticks_ = 0;
    cont_hand_xy_approach_dir_.setZero();
    cont_hand_yaw_bias_filt_ = 0.0;
    cont_hand_squat_blend_filt_ = 0.0;
    cont_hand_lean_dx_filt_ = 0.0;
    cont_hand_lean_pitch_filt_ = 0.0;
    low_pick_floor_u_filt_ = 0.0;
    low_pick_floor_u_vel_ = 0.0;
  }

  void clearReachabilityState() {
    std::lock_guard<std::mutex> lock(reachability_mutex_);
    reachability_has_pending_query_ = false;
    reachability_latest_result_ = velocity_ik::PlannerResult{};
    reachability_latest_result_ns_ = 0.0;
    reachability_last_plan_submit_ns_ = 0.0;
    reachability_offline_plan_tick_ = 0;
    reachability_relocate_confirm_count_ = 0;
    reachability_last_counted_query_seq_ = 0;
  }

  void loadForearmRollSettings() {
    const auto read_opt = [&](const std::string& key, auto& value) {
      if (pnh_.hasParam(key) && !pnh_.getParam(key, value))
        throw std::invalid_argument("invalid forearm_roll_decoupling parameter: " + key);
    };
    read_opt("forearm_roll_decoupling/enabled", roll_settings_.enabled);
    read_opt("forearm_roll_decoupling/roll_pivot_radius_extension_m", roll_settings_.roll_pivot_radius_extension_m);
    read_opt("forearm_roll_decoupling/roll_catchup_j2_weight", roll_settings_.roll_catchup_j2_weight);
    read_opt("forearm_roll_decoupling/roll_catchup_onset_rad_s", roll_settings_.roll_catchup_onset_rad_s);
    read_opt("forearm_roll_decoupling/wrist_pivot_proximal_weight", roll_settings_.wrist_pivot_proximal_weight);
    read_opt("forearm_roll_decoupling/wrist_pivot_radius_m", roll_settings_.wrist_pivot_radius_m);
    read_opt("forearm_roll_decoupling/wrist_pivot_onset_rad_s", roll_settings_.wrist_pivot_onset_rad_s);
    read_opt("forearm_roll_decoupling/wrist_quiet_speed_onset_m_s", roll_settings_.wrist_quiet_speed_onset_m_s);
    read_opt("forearm_roll_decoupling/wrist_quiet_speed_full_m_s", roll_settings_.wrist_quiet_speed_full_m_s);
    read_opt("forearm_roll_decoupling/elbow_quiet_speed_onset_m_s", roll_settings_.elbow_quiet_speed_onset_m_s);
    read_opt("forearm_roll_decoupling/elbow_quiet_speed_full_m_s", roll_settings_.elbow_quiet_speed_full_m_s);
    read_opt("forearm_roll_decoupling/elbow_quiet_error_onset_m", roll_settings_.elbow_quiet_error_onset_m);
    read_opt("forearm_roll_decoupling/elbow_quiet_error_full_m", roll_settings_.elbow_quiet_error_full_m);
    read_opt("forearm_roll_decoupling/excess_deadband_rad_s", roll_settings_.excess_deadband_rad_s);
    read_opt("forearm_roll_decoupling/max_shoulder_roll_assist_rad_s", roll_settings_.max_shoulder_roll_assist_rad_s);
    read_opt("forearm_roll_decoupling/transient_roll_assist_rad_s", roll_settings_.transient_roll_assist_rad_s);
    read_opt("forearm_roll_decoupling/saturated_roll_weight_scale", roll_settings_.saturated_roll_weight_scale);
    read_opt("forearm_roll_decoupling/position_limit_roll_assist_scale", roll_settings_.position_limit_roll_assist_scale);
    read_opt("forearm_roll_decoupling/weight_transition_rad_s", roll_settings_.weight_transition_rad_s);
    read_opt("forearm_roll_decoupling/j5_allocation_weight", roll_settings_.j5_allocation_weight);
    if (roll_settings_.enabled) {
      for (const double x : {roll_settings_.max_shoulder_roll_assist_rad_s, roll_settings_.saturated_roll_weight_scale,
           roll_settings_.position_limit_roll_assist_scale, roll_settings_.weight_transition_rad_s,
           roll_settings_.j5_allocation_weight, roll_settings_.excess_deadband_rad_s,
           roll_settings_.wrist_pivot_proximal_weight, roll_settings_.roll_catchup_j2_weight,
           roll_settings_.roll_catchup_onset_rad_s, roll_settings_.roll_pivot_radius_extension_m,
           roll_settings_.wrist_pivot_radius_m, roll_settings_.wrist_pivot_onset_rad_s,
           roll_settings_.wrist_quiet_speed_onset_m_s, roll_settings_.wrist_quiet_speed_full_m_s}) {
        if (!std::isfinite(x) || x < 0.)
          throw std::invalid_argument("non-finite or negative forearm_roll_decoupling parameter");
      }
      if (!std::isfinite(roll_settings_.transient_roll_assist_rad_s))
        throw std::invalid_argument("non-finite transient_roll_assist_rad_s");
      if (roll_settings_.weight_transition_rad_s <= 0. || roll_settings_.wrist_pivot_radius_m <= 0. ||
          roll_settings_.wrist_pivot_onset_rad_s <= 0. || roll_settings_.roll_catchup_onset_rad_s <= 0. ||
          roll_settings_.saturated_roll_weight_scale > 1. || roll_settings_.position_limit_roll_assist_scale > 1.)
        throw std::invalid_argument("invalid forearm_roll_decoupling range");
    }
  }

  void loadHandMapping() {
    const auto mode = pnh_.param<std::string>("hand_mapping_mode", "MODEL_FOREARM_DIRECTION_6D");
    rigid_input_ = mode == "RIGID_WORLD_6D";
    loadForearmRollSettings();
    if (rigid_input_) {
      if (decisionDofCount()!=21 || solver_rate_hz_!=500.)
        throw std::invalid_argument("RIGID_WORLD_6D requires fixed base, 21 coordinates and 500 Hz");
      wrist_v1_.enabled=true;
      const auto read = [&](const std::string& key, double& value) {
        if (pnh_.hasParam(key) && !pnh_.getParam(key, value))
          throw std::invalid_argument("expected numeric rigid parameter: " + key);
      };
      wrist_trace_enabled_=pnh_.param("rigid_layer_trace",false);
      rigid_teleop_mode_ = pnh_.param<std::string>("teleop_mode", "absolute");
      if (rigid_teleop_mode_ != "absolute" && rigid_teleop_mode_ != "incremental") {
        throw std::invalid_argument("unknown rigid teleop_mode: " + rigid_teleop_mode_);
      }
      read("rigid_joint_entry_speed", rigid_joint_entry_speed_);
      read("rigid_joint_entry_min_duration", rigid_joint_entry_min_duration_);
      read("rigid_joint_entry_max_duration", rigid_joint_entry_max_duration_);
      read("rigid_joint_entry_gain", rigid_joint_entry_gain_);
      if (!(std::isfinite(rigid_joint_entry_speed_) && rigid_joint_entry_speed_ > 0.1 &&
            std::isfinite(rigid_joint_entry_min_duration_) && rigid_joint_entry_min_duration_ >= 0.1 &&
            std::isfinite(rigid_joint_entry_max_duration_) &&
            rigid_joint_entry_max_duration_ >= rigid_joint_entry_min_duration_ &&
            std::isfinite(rigid_joint_entry_gain_) && rigid_joint_entry_gain_ > 0.)) {
        throw std::invalid_argument("invalid rigid_joint_entry parameters");
      }
      rigid_shaper_held_ = {{true, true}};
      rigid_arm_was_held_ = {{true, true}};
      wrist_v1_.w_posture = .10;
      read("wrist_to_tcp_position_ratio", wrist_v1_.wrist_to_tcp_position_ratio);
      read("proximal_regularization_scale", wrist_v1_.proximal_regularization_scale);
      read("elbow_regularization_scale", wrist_v1_.elbow_regularization_scale);
      read("wrist_regularization_scale", wrist_v1_.wrist_regularization_scale);
      read("w_posture", wrist_v1_.w_posture);
      read("static_bandwidth_hz", rigid_bandwidth_.static_hz);
      read("dynamic_bandwidth_hz", rigid_bandwidth_.dynamic_hz);
      read("bandwidth_pos_threshold_m", rigid_bandwidth_.pos_threshold_m);
      double bw_ang_deg = rigid_bandwidth_.angle_threshold_rad * 180. / M_PI;
      if (pnh_.hasParam("bandwidth_angle_threshold_deg")) {
        read("bandwidth_angle_threshold_deg", bw_ang_deg);
        rigid_bandwidth_.angle_threshold_rad = bw_ang_deg * M_PI / 180.;
      }
      read("imu_weight", rigid_bandwidth_.imu_weight);
      read("imu_linear_deadband", rigid_bandwidth_.imu_linear_deadband);
      read("imu_angular_deadband", rigid_bandwidth_.imu_angular_deadband);
      read("predicted_imu_weight", rigid_bandwidth_.predicted_imu_weight);
      read("imu_decay_seconds", rigid_bandwidth_.imu_decay_seconds);
      read("imu_linear_speed_limit", rigid_bandwidth_.linear_speed_limit);
      read("imu_angular_speed_limit", rigid_bandwidth_.angular_speed_limit);
      if (pnh_.hasParam("coherent_filter_enabled") &&
          !pnh_.getParam("coherent_filter_enabled", rigid_bandwidth_.coherent_filter_enabled))
        throw std::invalid_argument("coherent_filter_enabled must be a boolean");
      read("coherent_fast_observer_hz", rigid_bandwidth_.coherent_fast_observer_hz);
      read("coherent_base_observer_hz", rigid_bandwidth_.coherent_base_observer_hz);
      read("coherent_speed_start", rigid_bandwidth_.coherent_speed_start);
      read("coherent_speed_full", rigid_bandwidth_.coherent_speed_full);
      read("coherent_excursion_start_m", rigid_bandwidth_.coherent_excursion_start_m);
      read("coherent_excursion_full_m", rigid_bandwidth_.coherent_excursion_full_m);
      read("coherent_omega_start", rigid_bandwidth_.coherent_omega_start);
      read("coherent_omega_full", rigid_bandwidth_.coherent_omega_full);
      if (pnh_.hasParam("coherent_angle_excursion_start_deg")) {
        double deg = rigid_bandwidth_.coherent_angle_excursion_start_rad * 180. / M_PI;
        read("coherent_angle_excursion_start_deg", deg);
        rigid_bandwidth_.coherent_angle_excursion_start_rad = deg * M_PI / 180.;
      }
      if (pnh_.hasParam("coherent_angle_excursion_full_deg")) {
        double deg = rigid_bandwidth_.coherent_angle_excursion_full_rad * 180. / M_PI;
        read("coherent_angle_excursion_full_deg", deg);
        rigid_bandwidth_.coherent_angle_excursion_full_rad = deg * M_PI / 180.;
      }
      read("coherent_tremor_radius_m", rigid_bandwidth_.coherent_tremor_radius_m);
      if (pnh_.hasParam("coherent_angle_tremor_deg")) {
        double deg = rigid_bandwidth_.coherent_angle_tremor_rad * 180. / M_PI;
        read("coherent_angle_tremor_deg", deg);
        rigid_bandwidth_.coherent_angle_tremor_rad = deg * M_PI / 180.;
      }
      read("coherent_tremor_floor", rigid_bandwidth_.coherent_tremor_floor);
      read("coherent_attack_seconds", rigid_bandwidth_.coherent_attack_seconds);
      read("coherent_release_seconds", rigid_bandwidth_.coherent_release_seconds);
      read("coherent_ff_smooth_seconds", rigid_bandwidth_.coherent_ff_smooth_seconds);
      if (pnh_.hasParam("coherent_subsample_propagation") &&
          !pnh_.getParam("coherent_subsample_propagation", rigid_bandwidth_.coherent_subsample_propagation))
        throw std::invalid_argument("coherent_subsample_propagation must be a boolean");
      read("coherent_max_propagation_seconds", rigid_bandwidth_.coherent_max_propagation_seconds);
      read("coherent_arrival_blend_seconds", rigid_bandwidth_.coherent_arrival_blend_seconds);
      read("coherent_lead_conservation", rigid_bandwidth_.coherent_lead_conservation);
      read("coherent_braking_guard_gain", rigid_bandwidth_.coherent_braking_guard_gain);
      read("coherent_braking_damping_gain", rigid_bandwidth_.coherent_braking_damping_gain);
      if (pnh_.hasParam("coherent_third_order_rotation") &&
          !pnh_.getParam("coherent_third_order_rotation", rigid_bandwidth_.coherent_third_order_rotation))
        throw std::invalid_argument("coherent_third_order_rotation must be a boolean");
      read("coherent_dir_time_constant", rigid_bandwidth_.coherent_dir_time_constant);
      read("coherent_precision_speed_start", rigid_bandwidth_.coherent_precision_speed_start);
      read("coherent_precision_speed_full", rigid_bandwidth_.coherent_precision_speed_full);
      read("coherent_precision_omega_start", rigid_bandwidth_.coherent_precision_omega_start);
      read("coherent_precision_omega_full", rigid_bandwidth_.coherent_precision_omega_full);
      read("coherent_precision_dir_start", rigid_bandwidth_.coherent_precision_dir_start);
      read("coherent_precision_dir_full", rigid_bandwidth_.coherent_precision_dir_full);
      read("coherent_precision_activity_floor", rigid_bandwidth_.coherent_precision_activity_floor);
      read("coherent_rot_bandwidth_scale", rigid_bandwidth_.coherent_rot_bandwidth_scale);
      read("coherent_rot_attack_seconds", rigid_bandwidth_.coherent_rot_attack_seconds);
      read("coherent_rot_ff_smooth_seconds", rigid_bandwidth_.coherent_rot_ff_smooth_seconds);
      if (pnh_.hasParam("coherent_rot_resonance_guard_enabled") &&
          !pnh_.getParam("coherent_rot_resonance_guard_enabled",
                         rigid_bandwidth_.coherent_rot_resonance_guard_enabled))
        throw std::invalid_argument("coherent_rot_resonance_guard_enabled must be a boolean");
      read("coherent_rot_mid_hz", rigid_bandwidth_.coherent_rot_mid_hz);
      read("coherent_rot_speed_tier_start", rigid_bandwidth_.coherent_rot_speed_tier_start);
      read("coherent_rot_speed_tier_full", rigid_bandwidth_.coherent_rot_speed_tier_full);
      read("coherent_rot_tremor_cap_hz", rigid_bandwidth_.coherent_rot_tremor_cap_hz);
      read("coherent_rot_notch_hz", rigid_bandwidth_.coherent_rot_notch_hz);
      read("coherent_rot_notch_q", rigid_bandwidth_.coherent_rot_notch_q);
      read("coherent_rot_bp_hz", rigid_bandwidth_.coherent_rot_bp_hz);
      read("coherent_rot_bp_q", rigid_bandwidth_.coherent_rot_bp_q);
      read("coherent_rot_bp_start", rigid_bandwidth_.coherent_rot_bp_start);
      read("coherent_rot_bp_full", rigid_bandwidth_.coherent_rot_bp_full);
      read("coherent_rot_bp_ratio_start", rigid_bandwidth_.coherent_rot_bp_ratio_start);
      read("coherent_rot_bp_ratio_full", rigid_bandwidth_.coherent_rot_bp_ratio_full);
      read("coherent_rot_ff_smooth_slow_seconds", rigid_bandwidth_.coherent_rot_ff_smooth_slow_seconds);
      read("coherent_rot_tremor_ff_cut", rigid_bandwidth_.coherent_rot_tremor_ff_cut);
      read("coherent_rot_zv_hz", rigid_bandwidth_.coherent_rot_zv_hz);
      read("coherent_rot_active_hz", rigid_bandwidth_.coherent_rot_active_hz);
      double elbow_margin_deg = 0.;
      read("elbow_flexion_margin_deg", elbow_margin_deg);
      if (!std::isfinite(elbow_margin_deg) || elbow_margin_deg < 0. || elbow_margin_deg >= 60.)
        throw std::invalid_argument("invalid rigid elbow_flexion_margin_deg");
      if (elbow_margin_deg > 0.) {
        elbow_flex_margin_ = elbow_margin_deg * M_PI / 180.;
        elbow_extension_limit_enabled_ = true;
      }
      if (pnh_.hasParam("rigid_posture_arm_target")) {
        std::vector<double> target;
        if (!pnh_.getParam("rigid_posture_arm_target", target) ||
            target.size() != static_cast<std::size_t>(kDualArmDof) ||
            !std::all_of(target.begin(), target.end(), [](double x) { return std::isfinite(x); }))
          throw std::invalid_argument("rigid_posture_arm_target must contain 14 finite values");
        rigid_posture_arm_target_requested_ = target;
        rigid_posture_target_enabled_ = true;
      }
      const ros::NodeHandle nes(pnh_, "natural_elbow_swivel");
      if (nes.hasParam("enabled") && !nes.getParam("enabled", natural_elbow_swivel_settings_.enabled))
        throw std::invalid_argument("natural_elbow_swivel/enabled must be a boolean");
      if (nes.hasParam("use_stereographic") && !nes.getParam("use_stereographic", natural_elbow_swivel_settings_.use_stereographic))
        throw std::invalid_argument("natural_elbow_swivel/use_stereographic must be a boolean");
      const auto read_nes = [&](const std::string& key, double& value) {
        if (nes.hasParam(key) && !nes.getParam(key, value))
          throw std::invalid_argument("expected numeric natural_elbow_swivel parameter: " + key);
      };
      read_nes("weight", natural_elbow_swivel_settings_.weight);
      read_nes("gain", natural_elbow_swivel_settings_.gain);
      read_nes("outward_deg", natural_elbow_swivel_settings_.outward_deg);
      read_nes("min_radius_m", natural_elbow_swivel_settings_.min_radius_m);
      read_nes("full_radius_m", natural_elbow_swivel_settings_.full_radius_m);
      read_nes("max_speed_rad_s", natural_elbow_swivel_settings_.max_speed_rad_s);
      read_nes("wrist_dir_weight", natural_elbow_swivel_settings_.wrist_dir_weight);
      read_nes("pos_outward_y_deg_per_m", natural_elbow_swivel_settings_.pos_outward_y_deg_per_m);
      read_nes("pos_outward_z_deg_per_m", natural_elbow_swivel_settings_.pos_outward_z_deg_per_m);
      read_nes("pos_outward_x_deg_per_m", natural_elbow_swivel_settings_.pos_outward_x_deg_per_m);
      read_nes("min_swivel_deg", natural_elbow_swivel_settings_.min_swivel_deg);
      read_nes("max_swivel_deg", natural_elbow_swivel_settings_.max_swivel_deg);
      read_nes("swivel_soft_margin_deg", natural_elbow_swivel_settings_.swivel_soft_margin_deg);
      read_nes("linear_error_sat_rad", natural_elbow_swivel_settings_.linear_error_sat_rad);
      read_nes("feedforward_scale", natural_elbow_swivel_settings_.feedforward_scale);
      read_nes("feedforward_max_speed_rad_s", natural_elbow_swivel_settings_.feedforward_max_speed_rad_s);
      read_nes("wrist_comfort_gain", natural_elbow_swivel_settings_.wrist_comfort_gain);
      read_nes("wrist_comfort_j67_weight", natural_elbow_swivel_settings_.wrist_comfort_j67_weight);
      read_nes("wrist_comfort_j5_weight", natural_elbow_swivel_settings_.wrist_comfort_j5_weight);
      read_nes("wrist_comfort_proximal_weight", natural_elbow_swivel_settings_.wrist_comfort_proximal_weight);
      read_nes("wrist_comfort_max_speed_rad_s", natural_elbow_swivel_settings_.wrist_comfort_max_speed_rad_s);
      read_nes("wrist_comfort_coupling_damping", natural_elbow_swivel_settings_.wrist_comfort_coupling_damping);
      if (nes.hasParam("nullspace_projection") &&
          !nes.getParam("nullspace_projection", natural_elbow_swivel_settings_.nullspace_projection))
        throw std::invalid_argument("natural_elbow_swivel/nullspace_projection must be a boolean");
      read_nes("nullspace_weight", natural_elbow_swivel_settings_.nullspace_weight);
      read_nes("nullspace_swivel_damping", natural_elbow_swivel_settings_.nullspace_swivel_damping);
      read_nes("nullspace_max_speed_rad_s", natural_elbow_swivel_settings_.nullspace_max_speed_rad_s);
      read_nes("extension_ergo_gain", natural_elbow_swivel_settings_.extension_ergo_gain);
      read_nes("y_cross_smooth_m", natural_elbow_swivel_settings_.y_cross_smooth_m);
      read_nes("palm_pronation_deg", natural_elbow_swivel_settings_.palm_pronation_deg);
      read_nes("anti_adduction_min_deg", natural_elbow_swivel_settings_.anti_adduction_min_deg);
      read_nes("anti_adduction_gain", natural_elbow_swivel_settings_.anti_adduction_gain);
      if (natural_elbow_swivel_settings_.enabled) {
        natural_elbow_swivel_settings_.validate();
      }
      const ros::NodeHandle wma(pnh_, "wrist_margin_allocation");
      if (wma.hasParam("enabled") && !wma.getParam("enabled", wrist_margin_settings_.enabled))
        throw std::invalid_argument("wrist_margin_allocation/enabled must be a boolean");
      const auto read_wma = [&](const std::string& key, double& value) {
        if (wma.hasParam(key) && !wma.getParam(key, value))
          throw std::invalid_argument("expected numeric wrist_margin_allocation parameter: " + key);
      };
      read_wma("swivel_margin_weight", wrist_margin_settings_.swivel_margin_weight);
      read_wma("swivel_margin_gain", wrist_margin_settings_.swivel_margin_gain);
      read_wma("swivel_margin_max_speed_rad_s", wrist_margin_settings_.swivel_margin_max_speed_rad_s);
      read_wma("swivel_coupling_damping", wrist_margin_settings_.swivel_coupling_damping);
      read_wma("sigma_min_onset", wrist_margin_settings_.sigma_min_onset);
      read_wma("sigma_min_full", wrist_margin_settings_.sigma_min_full);
      read_wma("wrist_j67_approach_ratio", wrist_margin_settings_.wrist_j67_approach_ratio);
      read_wma("wrist_j5_approach_ratio", wrist_margin_settings_.wrist_j5_approach_ratio);
      read_wma("proximal_approach_ratio", wrist_margin_settings_.proximal_approach_ratio);
      read_wma("wrist_j67_gradient_weight", wrist_margin_settings_.wrist_j67_gradient_weight);
      read_wma("wrist_j5_gradient_weight", wrist_margin_settings_.wrist_j5_gradient_weight);
      read_wma("proximal_gradient_weight", wrist_margin_settings_.proximal_gradient_weight);
      read_wma("proximal_release_margin_full", wrist_margin_settings_.proximal_release_margin_full);
      read_wma("proximal_release_margin_zero", wrist_margin_settings_.proximal_release_margin_zero);
      read_wma("proximal_release_non_axial_onset_rad", wrist_margin_settings_.proximal_release_non_axial_onset_rad);
      read_wma("proximal_release_non_axial_full_rad", wrist_margin_settings_.proximal_release_non_axial_full_rad);
      read_wma("clearance_gate_zero_m", wrist_margin_settings_.clearance_gate_zero_m);
      read_wma("clearance_gate_full_m", wrist_margin_settings_.clearance_gate_full_m);
      if (wrist_margin_settings_.enabled) wrist_margin_settings_.validate();
      wrist_v1_.validate();
      rigid_bandwidth_.validate();
      loadReachabilityBaseParameters();
      return;
    }
    throw std::invalid_argument("pinocchio_velocity_ik_node only supports hand_mapping_mode=RIGID_WORLD_6D, got: " + mode);
  }

  void buildModel() {
    const std::string assets_path = ros::package::getPath("kuavo_assets");
    if (assets_path.empty()) {
      throw std::runtime_error("kuavo_assets package is not available");
    }

    wheel_arm_abs_vel::fullModelRelativePath(robot_version_);  // reject unsupported versions
    const std::string version = std::to_string(robot_version_);
    const std::string config_path = assets_path + "/config/kuavo_v" + version + "/kuavo.json";
    std::ifstream config_file(config_path);
    if (!config_file.is_open()) {
      throw std::runtime_error("cannot open robot config: " + config_path);
    }
    nlohmann::json config;
    config_file >> config;
    std::string model_contract_json;
    if (!nh_.getParam("/whole_body_velocity_ik/model_contract_json", model_contract_json))
      throw std::runtime_error("Missing validated absolute model contract");
    const auto contract = nlohmann::json::parse(model_contract_json);
    if (contract.at("robot_version").get<int>() != robot_version_)
      throw std::runtime_error("Absolute IK/model contract robot_version mismatch");
    nlohmann::json overlay = nlohmann::json::object();
    for (auto it = contract.begin(); it != contract.end(); ++it) {
      if (it.key().rfind("velocity_ik_", 0) == 0) {
        overlay[it.key()] = it.value();
        config[it.key()] = it.value();
      }
    }

    const int configured_arm_dof = config.at("NUM_ARM_JOINT").get<int>();
    if (configured_arm_dof != kDualArmDof) {
      throw std::runtime_error(
          "whole-body velocity IK requires two seven-DoF arms");
    }
    const int configured_joint_count = config.at("NUM_JOINT").get<int>();
    const int configured_head_dof = config.value("NUM_HEAD_JOINT", 0);
    if (sensor_arm_start_index_ < 0) {
      // Joint feedback is ordered as lower body/wheels, waist, arms, head.
      sensor_arm_start_index_ = configured_joint_count - configured_head_dof - configured_arm_dof;
    }
    if (sensor_arm_start_index_ < 0 ||
        sensor_arm_start_index_ + configured_arm_dof > configured_joint_count) {
      throw std::runtime_error("invalid sensor arm range for robot configuration");
    }
    if (sensor_arm_start_index_ < kLowerBodyDof) {
      throw std::runtime_error(
          "whole-body velocity IK requires four lower-body sensor joints before "
          "the arm range");
    }
    const auto frame_names = config.at("end_frames_name_ik").get<std::vector<std::string>>();
    if (frame_names.size() < 5) {
      throw std::runtime_error("end_frames_name_ik must contain base, two hands and two elbows");
    }
    const double eef_z_offset = config.value("eef_z_offset", 0.0);

    if (!overlay.contains("velocity_ik_urdf") || !overlay.at("velocity_ik_urdf").is_string())
      throw std::runtime_error("Absolute velocity IK requires an explicit full-model contract");
    const std::string model_relative = overlay.at("velocity_ik_urdf").get<std::string>();
    const std::string model_path = assets_path + "/models/" + model_relative;
    wheel_arm_abs_vel::requireFullModel(robot_version_, assets_path, model_path);
    int controller_version = robot_version_;
    nh_.param("/robot_version", controller_version, robot_version_);
    if (controller_version != robot_version_)
      throw std::runtime_error("Absolute IK/controller robot_version mismatch");
    std::string controller_urdf;
    if (nh_.getParam("/urdfFile", controller_urdf))
      wheel_arm_abs_vel::requireFullModel(robot_version_, assets_path, controller_urdf);

    const auto fixed_joints = config.value(
        "velocity_ik_fixed_joints", std::vector<std::string>{});
    plant_ = std::make_unique<velocity_ik::ModelPinocchio>(
        model_path, frame_names.at(0), fixed_joints);
    if (config.contains("velocity_ik_urdf") &&
        (plant_->num_positions() != decisionDofCount() ||
         plant_->num_velocities() != decisionDofCount())) {
      throw std::runtime_error("Whole-body URDF reduction does not match the control layout");
    }
    pnh_.setParam("resolved_model_urdf", model_path);
    pnh_.setParam("resolved_model_fixed_joints", fixed_joints);
    ROS_INFO_STREAM("[PinocchioVelocityIk] URDF: " << model_path
        << ", nq=" << plant_->num_positions() << ", nv=" << plant_->num_velocities());

    const std::array<std::string, kArmCount> shadow_tcp_names{
        "velocity_ik_shadow_tcp_left", "velocity_ik_shadow_tcp_right"};
    const std::array<Eigen::Vector3d, kArmCount> tcp_translation{
        left_tcp_translation_, right_tcp_translation_};
    const std::array<Eigen::Vector3d, kArmCount> tcp_rpy{left_tcp_rpy_, right_tcp_rpy_};
    for (int arm = 0; arm < kArmCount; ++arm) {
      Eigen::Vector3d translation = tcp_translation.at(arm);
      translation.z() += eef_z_offset;
      std::string parent = frame_names.at(arm + 1);
      auto rotation = rotationFromRpy(tcp_rpy.at(arm));
      double record_z = eef_z_offset;
      const bool no_tool = wrist_v1_.enabled && (parent.empty() ||
          (parent == (arm == 0 ? "zarm_l7_end_effector" : "zarm_r7_end_effector") && !plant_->hasFrame(parent)));
      if (no_tool)
        throw std::invalid_argument("missing configured physical TCP parent for arm_scaled_wrist: " + parent);
      if (no_tool) {
        parent = wrist_frame_names_[arm];
        translation.setZero();
        rotation.setIdentity();
        record_z = 0.;
        ROS_INFO_STREAM("[ChestWrist] URDF has no tool at " << parent << "; physical TCP is J7");
      }
      plant_->addTcp(shadow_tcp_names.at(arm), parent, translation, rotation);
      hand_frame_names_.at(arm) = shadow_tcp_names.at(arm);
      absolute_record_frame_names_[arm] = "absolute_record_tcp_" + std::to_string(arm);
      const Eigen::Vector3d legacy_translation(0.0, 0.0, record_z);
      plant_->addTcp(absolute_record_frame_names_[arm], parent,
                     legacy_translation, Eigen::Matrix3d::Identity());
      auto& offset = absolute_record_tcp_offsets_[arm];
      offset.setIdentity();
      offset.linear() = rotation.transpose();
      offset.translation() = offset.linear() * (legacy_translation - translation);
      elbow_frame_names_.at(arm) = frame_names.at(arm + 3);
      shoulder_frame_names_.at(arm) =
          arm == 0 ? "zarm_l1_link" : "zarm_r1_link";
    }
    base_frame_name_ = frame_names.at(0);
    plant_->Finalize();
    plant_context_ = plant_->CreateDefaultContext();
    for (int arm = 0; arm < kArmCount; ++arm) {
      const auto& joint7 = plant_->GetFrameByName(wrist_frame_names_[arm]);
      const auto tool = plant_->GetFrameByName(hand_frame_names_[arm]).CalcPose(*plant_context_, joint7);
      wrist_tools_[arm] = {tool.translation(), Eigen::Quaterniond(tool.rotation().matrix())};
      if (elbow_extension_limit_enabled_) {
        const auto& torso = plant_->GetFrameByName(torso_frame_name_);
        const auto position = [&](const std::string& name) -> Eigen::Vector3d {
          return plant_->GetFrameByName(name).CalcPose(*plant_context_, torso).translation();
        };
        const Eigen::Vector3d shoulder_pos = position(shoulder_frame_names_[arm]);
        const auto& elbow = plant_->GetFrameByName(elbow_frame_names_[arm]);
        const auto joint = plant_->GetJointByName(arm == 0 ? "zarm_l4_joint" : "zarm_r4_joint");
        Eigen::MatrixXd spatial;
        plant_->spatialJacobian(*plant_context_, elbow, Eigen::Vector3d::Zero(), torso, torso, &spatial);
        const double straight = plant_->GetPositions(*plant_context_)[joint.position_start()] +
            wrist::straightElbowAngle(shoulder_pos, position(elbow_frame_names_[arm]),
                                      position(sew_wrist_frames_[arm]), spatial.col(joint.velocity_start()).head<3>());
        elbow_extension_limit_[arm] = straight - elbow_flex_margin_;
        if (elbow_extension_limit_[arm] <= joint.position_lower_limits()[0] ||
            elbow_extension_limit_[arm] >= joint.position_upper_limits()[0])
          throw std::invalid_argument("J4 flexion margin outside URDF limits");
        ROS_INFO_STREAM("[RigidIK] arm " << arm << " J4 collinear(rad)=" << straight
            << " extension_limit(rad)=" << elbow_extension_limit_[arm]);
      }
      if (wrist_v1_.enabled) {
        wrist_points_[arm] = wrist::TranslationPoint::onTool(wrist_tools_[arm], wrist_v1_.wrist_to_tcp_position_ratio);
      }
    }
    scratch_context_ = plant_->CreateDefaultContext();
    q_full_ = plant_->GetPositions(*plant_context_);
    scratch_q_full_ = plant_->GetPositions(*scratch_context_);
    for (int decision_index = 0; decision_index < decisionDofCount();
         ++decision_index) {
      const auto& spec = dof_layout_.decisionSpec(decision_index);
      if (spec.model_joint_name.empty()) {
        throw std::runtime_error(
            spec.name + " has no Pinocchio joint in the active decision layout");
      }
      const auto& joint = plant_->GetJointByName(spec.model_joint_name);
      if (joint.num_positions() != 1 || joint.num_velocities() != 1) {
        throw std::runtime_error(
            spec.model_joint_name + " is not a one-DoF joint");
      }
      decision_position_index_.at(decision_index) = joint.position_start();
      decision_velocity_index_.at(decision_index) = joint.velocity_start();
      position_lower_(decision_index) = joint.position_lower_limits()(0);
      position_upper_(decision_index) = joint.position_upper_limits()(0);
      // A model-source correction must not silently widen the teleop domain.
      // Intersect the explicit operating box with the canonical URDF limits.
      if (config.contains("velocity_ik_position_limits") &&
          config.at("velocity_ik_position_limits").contains(spec.model_joint_name)) {
        const auto bounds = config.at("velocity_ik_position_limits")
            .at(spec.model_joint_name).get<std::vector<double>>();
        if (bounds.size() != 2 || !std::isfinite(bounds[0]) ||
            !std::isfinite(bounds[1]) || bounds[0] >= bounds[1]) {
          throw std::runtime_error("Invalid velocity IK position limits for " + spec.model_joint_name);
        }
        position_lower_(decision_index) = std::max(position_lower_(decision_index), bounds[0]);
        position_upper_(decision_index) = std::min(position_upper_(decision_index), bounds[1]);
        if (position_lower_(decision_index) >= position_upper_(decision_index))
          throw std::runtime_error("Empty velocity IK position range for " + spec.model_joint_name);
      }
    }
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      const int index = lowerBodyDecisionIndex(joint);
      if (has_lower_joint_position_lower_override_) {
        position_lower_(index) = std::max(
            position_lower_(index), lower_joint_position_lower_override_.at(joint));
      }
      if (has_lower_joint_position_upper_override_) {
        position_upper_(index) = std::min(
            position_upper_(index), lower_joint_position_upper_override_.at(joint));
      }
      if (position_lower_(index) >= position_upper_(index)) {
        throw std::runtime_error(
            "Empty lower-body position range after applying lower_joint_position_*_override");
      }
    }
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      decision_sensor_index_.at(lowerBodyDecisionIndex(joint)) = joint;
    }
    for (int arm = 0; arm < kArmCount; ++arm) {
      for (int joint = 0; joint < kJointsPerArm; ++joint) {
        decision_sensor_index_.at(armDecisionIndex(arm, joint)) =
            sensor_arm_start_index_ + arm * kJointsPerArm + joint;
      }
    }

    const auto peak_velocity_rad_s =
        config.at("joint_peak_velocity_limits").get<std::vector<double>>();
    if (peak_velocity_rad_s.size() < kLowerBodyDof) {
      throw std::runtime_error("missing lower-joint peak protection limits");
    }
    // Hardware checks consume this field in rad/s. Explicit ROS operating
    // limits also remain below that ceiling; no degree conversion here.
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      const int index = lowerBodyDecisionIndex(joint);
      velocity_limit_(index) = motion_capture_ik::whole_body_ik::effectiveDriveVelocity(
          velocity_limit_(index), lower_joint_velocity_cap_.at(joint),
          peak_velocity_rad_s.at(joint));
      const double acc_before = std::max(1.0e-6, acceleration_limit_(index));
      acceleration_limit_(index) = std::min(
          acceleration_limit_(index),
          lower_joint_acceleration_cap_.at(joint));
      const double acc_scale = acceleration_limit_(index) / acc_before;
      if (acc_scale < 1.0 - 1.0e-9) {
        braking_limit_(index) *= acc_scale;
        outward_acceleration_limit_(index) = std::min(
            outward_acceleration_limit_(index), acceleration_limit_(index));
      }
    }
    if (!pnh_.hasParam("joint_safe_center") &&
        config.contains("leg_calibration_safe_pose")) {
      const auto safe_pose_degrees =
          config.at("leg_calibration_safe_pose").get<std::vector<double>>();
      if (safe_pose_degrees.size() ==
          static_cast<std::size_t>(kLowerBodyDof)) {
        for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          joint_safe_center_requested_(lowerBodyDecisionIndex(joint)) =
              safe_pose_degrees.at(joint) * M_PI / 180.0;
        }
      }
    }

    // By default velocity IK uses every joint's own URDF limits.  The old
    // shoulder-pitch cap remains an explicit rollback switch only; launch sets
    // it false, so v63 normally keeps its physical 0.6 rad upper limit.
    if (use_legacy_shoulder_pitch_cap_) {
      const int left_shoulder_pitch = armDecisionIndex(0, 0);
      const int right_shoulder_pitch = armDecisionIndex(1, 0);
      position_upper_(left_shoulder_pitch) = std::min(
          position_upper_(left_shoulder_pitch), legacy_shoulder_pitch_upper_);
      position_upper_(right_shoulder_pitch) = std::min(
          position_upper_(right_shoulder_pitch), legacy_shoulder_pitch_upper_);
      ROS_WARN_STREAM(
          "[VelocityIkShadow] legacy shoulder-pitch hard cap enabled: "
          << legacy_shoulder_pitch_upper_ << " rad");
    }
    // Keep the URDF interval as the absolute mechanical boundary, and derive
    // an inner operating envelope around a fixed natural posture.  The inner
    // envelope is deliberately not used to clamp q: outside it the controller
    // may still use the remaining physical buffer while it slows only the
    // outward component and always permits an inward escape.
    const DecisionVector physical_guard_lower =
        position_lower_.array() + position_limit_margin_ + boundary_brake_guard_;
    const DecisionVector physical_guard_upper =
        position_upper_.array() - position_limit_margin_ - boundary_brake_guard_;
    for (int i = 0; i < decisionDofCount(); ++i) {
      if (physical_guard_lower(i) >= physical_guard_upper(i)) {
        throw std::runtime_error(
            "joint physical range is too small for the configured safety guard");
      }
      joint_safe_center_(i) = std::clamp(
          joint_safe_center_requested_(i), physical_guard_lower(i),
          physical_guard_upper(i));
      if (std::abs(joint_safe_center_(i) - joint_safe_center_requested_(i)) >
          1.0e-12) {
        ROS_WARN_STREAM(
            "[VelocityIkShadow] joint " << i + 1
            << " safe center clamped from " << joint_safe_center_requested_(i)
            << " to " << joint_safe_center_(i));
      }
      joint_safe_lower_(i) = std::max(
          physical_guard_lower(i),
          joint_safe_center_(i) + joint_safe_range_ratio_(i) *
              (position_lower_(i) - joint_safe_center_(i)));
      joint_safe_upper_(i) = std::min(
          physical_guard_upper(i),
          joint_safe_center_(i) + joint_safe_range_ratio_(i) *
              (position_upper_(i) - joint_safe_center_(i)));
      if (joint_safe_lower_(i) >= joint_safe_center_(i) ||
          joint_safe_upper_(i) <= joint_safe_center_(i)) {
        throw std::runtime_error(
            "invalid joint operating envelope after applying safe range ratio");
      }
    }
    posture_position_ = joint_safe_center_;
    session_posture_position_ = posture_position_;
    rigid_posture_target_ = joint_safe_center_;
    if (rigid_posture_target_enabled_) {
      for (int arm = 0; arm < kArmCount; ++arm) {
        for (int joint = 0; joint < kJointsPerArm; ++joint) {
          const int index = armDecisionIndex(arm, joint);
          const double target = rigid_posture_arm_target_requested_.at(
              static_cast<std::size_t>(arm * kJointsPerArm + joint));
          if (target < physical_guard_lower(index) || target > physical_guard_upper(index))
            throw std::invalid_argument("rigid_posture_arm_target entry outside URDF guarded limits");
          rigid_posture_target_(index) = target;
        }
      }
    }
    preparation_position_ = joint_safe_center_;
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      const int index = lowerBodyDecisionIndex(joint);
      const double ready = preparation_lower_position_requested_.at(joint);
      // Invalid endpoints are configuration errors, never silently clamped
      // into a different (raised) posture.
      motion_capture_ik::whole_body_ik::readyJointEnvelope(
          position_lower_(index), position_upper_(index), ready,
          position_limit_margin_, boundary_brake_guard_);
      preparation_position_(index) = ready;
    }
    for (int arm = 0; arm < kArmCount; ++arm) {
      for (int joint = 0; joint < kJointsPerArm; ++joint) {
        const int index = armDecisionIndex(arm, joint);
        const double requested = preparation_arm_position_requested_.at(
            static_cast<std::size_t>(arm * kJointsPerArm + joint));
        preparation_position_(index) = std::clamp(
            requested, joint_safe_lower_(index), joint_safe_upper_(index));
      }
    }
    startup_preparation_position_ = preparation_position_;
    setPlantDecisionPositions(preparation_position_);
    const auto natural_torso_pose =
        plant_->GetFrameByName(torso_frame_name_)
            .CalcPose(*plant_context_,
                      plant_->GetFrameByName(base_frame_name_));
    torso_x_center_ = natural_torso_pose.translation().x();
    torso_z_center_ = natural_torso_pose.translation().z();
    // Calibrate exact leg=0 sagittal bow manifold directly from Pinocchio FK (zero hardcoded URDF constants):
    // On folded-zero robots like S62 (knee_lower >= 0, leg_upper <= 0), leg < 0 lifts the torso UP,
    // whereas bending DOWN lives on the leg=0 manifold (knee >= 0, waist_pitch >= 0).
    torso_zero_folded_leg_ =
        (position_lower_(lowerBodyDecisionIndex(0)) >= -0.05) &&
        (position_upper_(lowerBodyDecisionIndex(1)) <= 0.05);
    if (torso_zero_folded_leg_) {
      DecisionVector q_probe = preparation_position_;
      q_probe(lowerBodyDecisionIndex(0)) = 0.0;
      q_probe(lowerBodyDecisionIndex(1)) = 0.0;
      q_probe(lowerBodyDecisionIndex(2)) = 0.0;
      q_probe(lowerBodyDecisionIndex(3)) = 0.0;
      const Eigen::Vector4d p0 = torsoFeatureInContext(q_probe, plant_context_.get(), &q_full_);
      torso_bow_zero_x_ = p0(0);
      torso_bow_zero_z_ = p0(1);
      q_probe(lowerBodyDecisionIndex(2)) = M_PI / 2.0;
      const Eigen::Vector4d pw = torsoFeatureInContext(q_probe, plant_context_.get(), &q_full_);
      const double dwx = pw(0) - p0(0), dwz = pw(1) - p0(1);
      torso_bow_waist_x_ = -0.5 * (dwx + dwz);
      torso_bow_waist_z_ =  0.5 * (dwx - dwz);
      q_probe(lowerBodyDecisionIndex(0)) = M_PI / 2.0;
      q_probe(lowerBodyDecisionIndex(2)) = -M_PI / 2.0;
      const Eigen::Vector4d pkl = torsoFeatureInContext(q_probe, plant_context_.get(), &q_full_);
      const double dkx = pkl(0) - p0(0), dkz = pkl(1) - p0(1);
      torso_bow_kl_x_ = -0.5 * (dkx + dkz);
      torso_bow_kl_z_ =  0.5 * (dkx - dkz);
      torso_bow_base_x_ = p0(0) - torso_bow_kl_x_ - torso_bow_waist_x_;
      torso_bow_base_z_ = p0(1) - torso_bow_kl_z_ - torso_bow_waist_z_;
      setPlantDecisionPositions(preparation_position_);
    }
    torso_pitch_center_ =
        preparation_position_(lowerBodyDecisionIndex(0)) +
        preparation_position_(lowerBodyDecisionIndex(1)) +
        preparation_position_(lowerBodyDecisionIndex(2));
    torso_yaw_center_ = preparation_position_(lowerBodyDecisionIndex(3));
    const std::array<double, 4> ready_feature{
        torso_x_center_, torso_z_center_, torso_pitch_center_, torso_yaw_center_};
    for (int i = 0; i < 4; ++i) {
      torso_workspace_lower_.at(i) = ready_feature.at(i) + torso_workspace_lower_offset_.at(i);
      torso_workspace_upper_.at(i) = ready_feature.at(i) + torso_workspace_upper_offset_.at(i);
    }
    pnh_.setParam("resolved_torso_workspace_lower",
        std::vector<double>(torso_workspace_lower_.begin(), torso_workspace_lower_.end()));
    pnh_.setParam("resolved_torso_workspace_upper",
        std::vector<double>(torso_workspace_upper_.begin(), torso_workspace_upper_.end()));
    ROS_INFO_STREAM("[VelocityIkShadow] waist_limit_profile=" << waist_limit_profile_
        << " bow_max_knee_rad=" << bow_manifold_max_knee_rad_
        << " bow_knee_pitch_ratio=" << bow_manifold_knee_pitch_ratio_
        << " torso_ws_lower=[" << torso_workspace_lower_[0] << ", " << torso_workspace_lower_[1]
        << ", " << torso_workspace_lower_[2] << ", " << torso_workspace_lower_[3] << "]"
        << " torso_ws_upper=[" << torso_workspace_upper_[0] << ", " << torso_workspace_upper_[1]
        << ", " << torso_workspace_upper_[2] << ", " << torso_workspace_upper_[3] << "]");
    pnh_.setParam("resolved_joint_velocity_limits",
        std::vector<double>(velocity_limit_.data(), velocity_limit_.data() + velocity_limit_.size()));
    pnh_.setParam("resolved_preparation_position",
        std::vector<double>(preparation_position_.data(), preparation_position_.data() + preparation_position_.size()));
    ROS_INFO_STREAM("[VelocityIkShadow] explicit low-ready waist q="
        << preparation_position_.segment(kBaseDof, kLowerBodyDof).transpose()
        << "; operating waist velocity (rad/s)="
        << velocity_limit_.segment(kBaseDof, kLowerBodyDof).transpose());

    ROS_INFO_STREAM("[VelocityIkShadow] Pinocchio model: " << model_path << ", nq=" << plant_->num_positions()
                                                        << ", nv=" << plant_->num_velocities()
                                                        << ", full layout=" << dof_layout_.fullDofCount()
                                                        << ", active decision=" << decisionDofCount()
                                                        << ", sensor arm range=[" << sensor_arm_start_index_
                                                        << ", " << sensor_arm_start_index_ + kDualArmDof << ")");
    ROS_INFO_STREAM(
        "[VelocityIkShadow] torso constraint center [x,z,pitch,yaw]="
        << torso_x_center_ << "," << torso_z_center_ << ","
        << torso_pitch_center_ << "," << torso_yaw_center_);
    ROS_INFO_STREAM(
        "[VelocityIkShadow] active decision names: "
        << [&]() {
             std::string names;
             for (const auto& name : dof_layout_.decisionNames()) {
               if (!names.empty()) {
                 names += ",";
               }
               names += name;
             }
             return names;
           }());
    ROS_INFO_STREAM(
        "[VelocityIkShadow] joint safe range ratios: "
        << joint_safe_range_ratio_.transpose());
    ROS_INFO_STREAM(
        "[VelocityIkShadow] joint safe lower: "
        << joint_safe_lower_.transpose());
    ROS_INFO_STREAM(
        "[VelocityIkShadow] joint safe upper: "
        << joint_safe_upper_.transpose());
  }

  void rigidTargetCallback(const wheel_arm_abs_vel::RigidTeleopTarget::ConstPtr& msg) {
    using Msg=wheel_arm_abs_vel::RigidTeleopTarget;
    const auto now=rigid_teleop::hostTimeNs();
    if (msg->target_frame_mode!=Msg::WORLD_ALIGNED || msg->header.frame_id!=world_frame_name_ ||
        msg->receive_time_ns<=0 || msg->receive_time_ns>now || msg->session_id==0 ||
        msg->stiffness_mode>Msg::STABLE || (msg->control_state!=wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ACTIVE &&
        msg->control_state!=wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_HOLD &&
        msg->control_state!=wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_PREPARE)) {
      ROS_WARN_THROTTLE(1.,"Invalid rigid session, time, frame or command"); return;
    }
    TargetSnapshot next;
    next.target_frame_mode=TargetFrameMode::kWorldAligned;
    next.frame_id=msg->header.frame_id; next.receive_monotonic_ns=msg->receive_time_ns;
    next.receive_time=ros::WallTime::now(); next.source_stamp=msg->header.stamp;
    next.session_id=msg->session_id; next.generation=msg->generation;
    next.source=wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_QUEST_CONTROLLER;
    next.body.coordinate_epoch=msg->tracking_epoch; next.source_frame_seq=msg->frame_seq;
    next.control_state=msg->control_state; next.stiffness_mode=msg->stiffness_mode;
    next.pose_time_domain=msg->pose_time_domain;
    if (msg->base_control_mode > Msg::BASE_MODE_MANUAL_TRANSIT) {
      ROS_WARN_THROTTLE(1.,"Invalid rigid base_control_mode"); return;
    }
    next.base_control_mode=msg->base_control_mode;
    next.manual_base_twist_body=rigid_teleop::xyz(msg->manual_base_twist_body);
    if (!next.manual_base_twist_body.allFinite()) {
      ROS_WARN_THROTTLE(1.,"Invalid rigid manual_base_twist_body"); return;
    }
    next.base_realign_seq=msg->base_realign_seq;
    next.hmd_intent_valid=msg->hmd_intent_valid;
    if (next.hmd_intent_valid) {
      next.hmd_chest_delta_world=rigid_teleop::xyz(msg->hmd_chest_delta_world);
      next.hmd_pitch_delta=msg->hmd_pitch_delta;
      next.hmd_yaw_world=msg->hmd_yaw_world;
      if (!next.hmd_chest_delta_world.allFinite() ||
          !std::isfinite(next.hmd_pitch_delta) || !std::isfinite(next.hmd_yaw_world)) {
        ROS_WARN_THROTTLE(1.,"Invalid rigid HMD intent fields"); return;
      }
    }
    if ((msg->arm_twist_valid[0] || msg->arm_twist_valid[1]) &&
        msg->pose_time_domain!=Msg::POSE_TIME_PREDICTED_DISPLAY && msg->pose_time_domain!=Msg::POSE_TIME_MONOTONIC_NOW) {
      ROS_WARN_THROTTLE(1.,"Rigid hand velocity without a declared pose clock domain"); return;
    }
    next.torso_control_enabled=msg->torso_control_enabled; next.torso_position_hold=msg->torso_position_hold;
    next.torso_twist_valid=msg->torso_twist_valid;
    auto& body=next.body_intent;
    body.torso_valid=msg->torso_pose_valid;
    if (body.torso_valid) body.desired_torso_feature=Eigen::Map<const Eigen::Vector4d>(msg->torso_target.data());
    if (next.torso_twist_valid) body.desired_torso_velocity=Eigen::Map<const Eigen::Vector4d>(msg->torso_velocity.data());
    if (!body.desired_torso_feature.allFinite() || !body.desired_torso_velocity.allFinite()) {
      ROS_WARN_THROTTLE(1.,"Invalid rigid torso feature"); return;
    }
    for (int a=0;a<2;++a) {
      next.arm_release_hold[a]=msg->arm_release_hold[a];
      next.arm_pose_valid[a]=msg->arm_pose_valid[a]; next.arm_twist_valid[a]=msg->arm_twist_valid[a];
      auto& arm=next.arm[a];
      if (next.arm_pose_valid[a] && !next.arm_release_hold[a]) {
        const auto pose=rigid_teleop::readPose(msg->tcp_pose[a]);
        if (!rigid_teleop::validPose(pose)) {ROS_WARN_THROTTLE(1.,"Invalid rigid TCP pose"); return;}
        arm.hand_position=pose.p; arm.hand_orientation=pose.q;
      }
      if (next.arm_twist_valid[a] && !next.arm_release_hold[a]) {
        arm.hand_linear_ff=rigid_teleop::xyz(msg->tcp_twist[a].linear);
        arm.hand_angular_ff=rigid_teleop::xyz(msg->tcp_twist[a].angular);
        if (!arm.hand_linear_ff.allFinite() || !arm.hand_angular_ff.allFinite()) {
          ROS_WARN_THROTTLE(1.,"Invalid rigid TCP twist"); return;
        }
      }
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (next.receive_monotonic_ns<=target_.receive_monotonic_ns) return;
    const bool same=next.session_id==target_.session_id && next.generation==target_.generation;
    if (same && next.body.coordinate_epoch!=target_.body.coordinate_epoch)
      force_confirmation_.store(true);
    next.valid=true; next.sequence=target_.sequence+1; next.unique_sequence=next.sequence;
    next.observation_sequence=next.sequence;
    for (int a=0;a<2;++a) {
      const double occluded_s = (same && target_.observation_ns[a] > 0.)
          ? (next.receive_monotonic_ns - target_.observation_ns[a]) * 1e-9
          : 1e9;
      const bool timed_out = same && occluded_s > target_timeout_;
      next.observation_ns[a]=next.arm_pose_valid[a] ? next.receive_monotonic_ns : target_.observation_ns[a];
      const bool was_release_hold=same && target_.arm_release_hold[a];
      const bool short_optical_glitch =
          same && !was_release_hold && !next.arm_release_hold[a] &&
          !next.arm_pose_valid[a] && !target_.arm_occluded_hold[a] &&
          arm_occlusion_grace_seconds_ > 0. &&
          occluded_s >= 0. && occluded_s <= arm_occlusion_grace_seconds_;
      if (next.arm_release_hold[a]) {
        // Explicit deadman grip release holds the arm cleanly without optical occlusion fault.
        next.recovery_frames[a]=next.arm_pose_valid[a] ? 3u : 0u;
        next.arm_occluded_hold[a]=true;
      } else if (was_release_hold && next.arm_pose_valid[a]) {
        // Intentional re-grip was freshly anchored to current FK by the mapper; resume immediately.
        next.recovery_frames[a]=3u;
        next.arm_occluded_hold[a]=false;
      } else if (short_optical_glitch) {
        // Brief optical flicker (<= arm_occlusion_grace_seconds_): hold the last admitted pose
        // with zero velocity feedforward and NEVER trigger arm_occluded_hold or slow arm_entry.
        next.arm[a].hand_position = target_.arm[a].hand_position;
        next.arm[a].hand_orientation = target_.arm[a].hand_orientation;
        next.arm[a].hand_linear_ff.setZero();
        next.arm[a].hand_angular_ff.setZero();
        next.arm_twist_valid[a] = false;
        next.recovery_frames[a] = target_.recovery_frames[a];
        next.arm_occluded_hold[a] = false;
      } else {
        next.recovery_frames[a]=!next.arm_pose_valid[a] ? 0 : !same ? 3 :
            timed_out ? 1 : std::min(3u,target_.recovery_frames[a]+1);
        next.arm_occluded_hold[a]=next.recovery_frames[a]<3;
      }
      next.arm_entry_until_ns[a]=same ? target_.arm_entry_until_ns[a] : 0.;
      if (same && !was_release_hold && target_.arm_occluded_hold[a] && !next.arm_occluded_hold[a] &&
          occlusion_entry_duration_ > 0.)
        next.arm_entry_until_ns[a]=next.receive_monotonic_ns+occlusion_entry_duration_*1.e9;
    }
    next.observation_ns[2]=body.torso_valid ? next.receive_monotonic_ns : target_.observation_ns[2];
    fixed_prepare_transaction_.observe(
        next.session_id, next.generation, next.body.coordinate_epoch,
        next.source_frame_seq, next.source_stamp.toSec(), next.receive_monotonic_ns,
        0.0, target_timeout_,
        next.control_state == wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_PREPARE,
        true, true);
    target_=std::move(next); target_source_active_=true;
  }

  // Measure stream freshness in host monotonic domain and gate each arm/torso channel
  // independently on optical occlusion or per-channel timeout so single/dual-hand FOV
  // dropouts hold only the occluded arm(s) without triggering a whole-robot HOLD.
  double updateRigidFreshness(TargetSnapshot& t,double now_ns) const {
    const double frame_age=(now_ns-t.receive_monotonic_ns)*1e-9;
    for (int a=0;a<2;++a) {
      if (t.arm_release_hold[a]) {
        t.arm_occluded_hold[a]=true;
        continue;
      }
      const double age=(now_ns-t.observation_ns[a])*1e-9;
      const bool occluded_past_grace = !t.arm_pose_valid[a] && age > arm_occlusion_grace_seconds_;
      t.arm_occluded_hold[a]=t.arm_occluded_hold[a] || occluded_past_grace || age>target_timeout_;
    }
    const double torso_age=(now_ns-t.observation_ns[2])*1e-9;
    t.body_intent.torso_valid=t.torso_control_enabled && t.body_intent.torso_valid && torso_age<=target_timeout_;
    return frame_age;
  }

  void robotStateCallback(const kuavo_msgs::sensorsData::ConstPtr& message) {
    const auto& joint_data = message->joint_data;
    const auto maximum_sensor_index = std::max_element(
        decision_sensor_index_.begin(), decision_sensor_index_.end());
    if (maximum_sensor_index == decision_sensor_index_.end() ||
        *maximum_sensor_index < 0) {
      ROS_ERROR_THROTTLE(
          2.0, "[VelocityIkShadow] active decision layout has no sensor mapping");
      return;
    }
    const std::size_t required_size =
        static_cast<std::size_t>(*maximum_sensor_index + 1);
    if (joint_data.joint_q.size() < required_size || joint_data.joint_v.size() < required_size) {
      ROS_WARN_THROTTLE(
          2.0,
          "[VelocityIkShadow] %s requires at least %zu q/v values, received q=%zu v=%zu",
          robot_state_topic_.c_str(), required_size,
          joint_data.joint_q.size(), joint_data.joint_v.size());
      return;
    }
    DecisionVector q = DecisionVector::Zero(decisionDofCount());
    DecisionVector dq = DecisionVector::Zero(decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i) {
      if (decision_sensor_index_.at(i) < 0) {
        continue;
      }
      const std::size_t source_index =
          static_cast<std::size_t>(decision_sensor_index_.at(i));
      q(i) = joint_data.joint_q.at(source_index);
      dq(i) = joint_data.joint_v.at(source_index);
      if (!std::isfinite(q(i)) || !std::isfinite(dq(i))) {
        ROS_WARN_THROTTLE(
            2.0,
            "[VelocityIkShadow] %s mechanism q/v contains non-finite data",
            robot_state_topic_.c_str());
        return;
      }
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!robot_measurement_freshness_.observe(message->header.stamp.toNSec(),
            ros::Time::now().toNSec(), static_cast<int64_t>(monotonicNs()), robot_state_timeout_)) {
      ROS_WARN_THROTTLE(2.0, "[VelocityIk] stale/repeated/future joint measurement rejected");
      return;
    }
    for (int i = 0; i < decisionDofCount(); ++i) {
      if (decision_sensor_index_.at(i) >= 0) {
        measured_q_(i) = q(i);
        measured_dq_(i) = dq(i);
      }
    }
    robot_state_receive_time_ = ros::WallTime::now();
    sensor_source_stamp_=message->header.stamp;
    sensor_source_seq_=message->header.seq;
    sensor_receive_ns_=monotonicNs();
    robot_state_valid_ = true;
  }

  static double shortestAngularDelta(double from, double to) {
    return std::atan2(std::sin(to - from), std::cos(to - from));
  }

  void baseStateCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (strict_base_state_frame_ &&
        message->header.frame_id != world_frame_name_) {
      ROS_WARN_THROTTLE(
          2.0,
          "[VelocityIkShadow] base state frame must be %s, received %s",
          world_frame_name_.c_str(), message->header.frame_id.c_str());
      return;
    }
    const bool child_frame_ok =
        (message->child_frame_id == base_frame_name_) ||
        (base_frame_name_ == "base_link" && message->child_frame_id == "base_footprint");
    if (strict_base_state_frame_ && !child_frame_ok) {
      ROS_WARN_THROTTLE(
          2.0,
          "[VelocityIkShadow] base state child frame must be %s (or base_footprint) because twist is interpreted in the base frame, received %s",
          base_frame_name_.c_str(), message->child_frame_id.c_str());
      return;
    }
    Eigen::Quaterniond orientation(
        message->pose.pose.orientation.w,
        message->pose.pose.orientation.x,
        message->pose.pose.orientation.y,
        message->pose.pose.orientation.z);
    const Eigen::Vector2d position(
        message->pose.pose.position.x, message->pose.pose.position.y);
    const Eigen::Vector2d velocity_body(
        message->twist.twist.linear.x,
        message->twist.twist.linear.y);
    const double yaw_rate = message->twist.twist.angular.z;
    if (!position.array().isFinite().all() ||
        !velocity_body.array().isFinite().all() ||
        !orientation.coeffs().array().isFinite().all() ||
        orientation.norm() < 0.5 || !std::isfinite(yaw_rate)) {
      ROS_WARN_THROTTLE(
          2.0, "[VelocityIkShadow] %s contains invalid planar base state",
          base_state_topic_.c_str());
      return;
    }
    orientation.normalize();
    const Eigen::Matrix3d rotation = orientation.toRotationMatrix();
    const double wrapped_yaw = std::atan2(rotation(1, 0), rotation(0, 0));

    std::lock_guard<std::mutex> lock(data_mutex_);
    const int64_t base_source_ns = message->header.stamp.toNSec();
    const int64_t base_ros_now_ns = ros::Time::now().toNSec();
    const int64_t base_steady_ns = static_cast<int64_t>(monotonicNs());
    const uint64_t prev_remote_lock_count =
        base_measurement_freshness_.remoteClockOffsetLockCount();
    const bool base_fresh_ok = base_state_allow_clock_offset_
        ? base_measurement_freshness_.observeAllowClockOffset(
              base_source_ns, base_ros_now_ns, base_steady_ns, base_state_timeout_)
        : base_measurement_freshness_.observe(
              base_source_ns, base_ros_now_ns, base_steady_ns, base_state_timeout_);
    if (!base_fresh_ok) {
      ROS_WARN_THROTTLE(2.0, "[VelocityIk] stale/repeated/future base measurement rejected");
      return;
    }
    if (base_measurement_freshness_.remoteClockOffsetLockCount() !=
        prev_remote_lock_count) {
      ROS_WARN_THROTTLE(
          1.0,
          "[VelocityIk] locked cross-host clock offset on %s (ros_now - stamp = %.3f s, locks=%llu)",
          base_state_topic_.c_str(),
          static_cast<double>(base_ros_now_ns - base_source_ns) * 1e-9,
          static_cast<unsigned long long>(
              base_measurement_freshness_.remoteClockOffsetLockCount()));
    }
    bool coordinate_jump = false;
    if (base_yaw_initialized_) {
      const double yaw_delta =
          shortestAngularDelta(last_base_wrapped_yaw_, wrapped_yaw);
      coordinate_jump =
          (position - last_base_position_).norm() >
              base_position_jump_threshold_ ||
          std::abs(yaw_delta) > base_yaw_jump_threshold_;
      if (coordinate_jump) {
        ++base_coordinate_epoch_;
        continuous_base_yaw_ = wrapped_yaw;
        base_coordinate_jump_detected_ = true;
      } else {
        continuous_base_yaw_ += yaw_delta;
      }
    } else {
      continuous_base_yaw_ = wrapped_yaw;
      base_yaw_initialized_ = true;
    }
    last_base_wrapped_yaw_ = wrapped_yaw;
    last_base_position_ = position;

    const double cosine = std::cos(continuous_base_yaw_);
    const double sine = std::sin(continuous_base_yaw_);
    const Eigen::Vector2d velocity_world(
        cosine * velocity_body.x() - sine * velocity_body.y(),
        sine * velocity_body.x() + cosine * velocity_body.y());
    measured_q_(baseDecisionIndex(0)) = position.x();
    measured_q_(baseDecisionIndex(1)) = position.y();
    measured_q_(baseDecisionIndex(2)) = continuous_base_yaw_;
    measured_dq_(baseDecisionIndex(0)) = velocity_world.x();
    measured_dq_(baseDecisionIndex(1)) = velocity_world.y();
    measured_dq_(baseDecisionIndex(2)) = yaw_rate;
    base_state_receive_time_ = ros::WallTime::now();
    base_state_valid_ = true;
    if (coordinate_jump) {
      ROS_ERROR_THROTTLE(
          1.0,
          "[VelocityIkShadow] base coordinate discontinuity detected; "
          "current generation remains unanchored");
    }
  }

  void modeCallback(const std_msgs::Float64MultiArray::ConstPtr& message) {
    if (message->data.size() < 3) {
      return;
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_arm_mode_ = static_cast<int>(std::lround(message->data.at(0)));
    target_arm_mode_ = static_cast<int>(std::lround(message->data.at(1)));
    arm_mode_transitioning_ = std::lround(message->data.at(2)) != 0;
    arm_mode_known_ = true;
  }

  void setPlantDecisionPositionsInContext(
      velocity_ik::ModelContext* context, Eigen::VectorXd* q_full,
      const DecisionVector& q) const {
    if (q.size() != decisionDofCount()) {
      throw std::invalid_argument(
          "decision position size does not match active DoF layout");
    }
    for (int i = 0; i < decisionDofCount(); ++i) {
      (*q_full)(decision_position_index_.at(i)) = q(i);
    }
    plant_->SetPositions(context, *q_full);
  }

  DecisionJacobian3d frameTranslationJacobian(const std::string& frame_name) const {
    return frameTranslationJacobianInContext(*plant_context_, frame_name);
  }

  DecisionJacobian3d frameAngularJacobian(const std::string& frame_name) const {
    return frameAngularJacobianInContext(*plant_context_, frame_name);
  }

  void setPlantDecisionPositions(const DecisionVector& q) {
    setPlantDecisionPositionsInContext(plant_context_.get(), &q_full_, q);
  }

  DecisionJacobian3d frameTranslationJacobianInContext(
      const velocity_ik::ModelContext& context,
      const std::string& frame_name) const {
    Eigen::MatrixXd full(3, plant_->num_velocities());
    plant_->translationJacobian(
        context,
        plant_->GetFrameByName(frame_name), Eigen::Vector3d::Zero(),
        plant_->world_frame(), plant_->world_frame(), &full);
    DecisionJacobian3d selected(3, decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i) {
      selected.col(i) = full.col(decision_velocity_index_.at(i));
    }
    return selected;
  }

  DecisionJacobian3d frameAngularJacobianInContext(
      const velocity_ik::ModelContext& context,
      const std::string& frame_name) const {
    Eigen::MatrixXd full(6, plant_->num_velocities());
    plant_->spatialJacobian(
        context,
        plant_->GetFrameByName(frame_name), Eigen::Vector3d::Zero(),
        plant_->world_frame(), plant_->world_frame(), &full);
    DecisionJacobian3d selected(3, decisionDofCount());
    for (int i = 0; i < decisionDofCount(); ++i) {
      selected.col(i) = full.topRows<3>().col(decision_velocity_index_.at(i));
    }
    return selected;
  }

  DecisionJacobian3d frameTranslationJacobianRelativeInContext(
      const velocity_ik::ModelContext& context,
      const std::string& frame_name,
      const std::string& reference_frame_name,
      const Eigen::Vector3d& local_point = Eigen::Vector3d::Zero()) const {
    Eigen::MatrixXd full(6, plant_->num_velocities());
    const auto& frame = plant_->GetFrameByName(frame_name);
    const auto& reference_frame =
        plant_->GetFrameByName(reference_frame_name);
    plant_->spatialJacobian(
        context,
        frame, local_point, reference_frame, reference_frame,
        &full);
    DecisionJacobian3d selected(3, decisionDofCount());
    for (int index = 0; index < decisionDofCount(); ++index) {
      selected.col(index) =
          full.bottomRows<3>().col(decision_velocity_index_.at(index));
    }
    return selected;
  }

  DecisionJacobian3d frameAngularJacobianRelativeInContext(
      const velocity_ik::ModelContext& context,
      const std::string& frame_name,
      const std::string& reference_frame_name) const {
    Eigen::MatrixXd full(6, plant_->num_velocities());
    const auto& frame = plant_->GetFrameByName(frame_name);
    const auto& reference_frame =
        plant_->GetFrameByName(reference_frame_name);
    plant_->spatialJacobian(
        context,
        frame, Eigen::Vector3d::Zero(), reference_frame, reference_frame,
        &full);
    DecisionJacobian3d selected(3, decisionDofCount());
    for (int index = 0; index < decisionDofCount(); ++index) {
      selected.col(index) =
          full.topRows<3>().col(decision_velocity_index_.at(index));
    }
    return selected;
  }

  DecisionJacobian3d frameTranslationJacobianRelative(
      const std::string& frame_name,
      const std::string& reference_frame_name) const {
    return frameTranslationJacobianRelativeInContext(
        *plant_context_, frame_name, reference_frame_name);
  }

  DecisionJacobian3d frameAngularJacobianRelative(
      const std::string& frame_name,
      const std::string& reference_frame_name) const {
    return frameAngularJacobianRelativeInContext(
        *plant_context_, frame_name, reference_frame_name);
  }

  void addLeastSquaresCost(const DecisionJacobian3d& jacobian, const Eigen::Vector3d& command,
                           double weight, DecisionMatrix* hessian, DecisionVector* gradient) const {
    if (weight <= 0.0) {
      return;
    }
    hessian->noalias() += 2.0 * weight * jacobian.transpose() * jacobian;
    gradient->noalias() -= 2.0 * weight * jacobian.transpose() * command;
  }

  void addDynamicLeastSquaresCost(
      const DecisionMatrix& jacobian, const DecisionVector& command,
      double weight, DecisionMatrix* hessian,
      DecisionVector* gradient) const {
    if (weight <= 0.0 || jacobian.rows() == 0 ||
        jacobian.cols() != decisionDofCount() ||
        command.size() != jacobian.rows()) {
      return;
    }
    hessian->noalias() +=
        2.0 * weight * jacobian.transpose() * jacobian;
    gradient->noalias() -=
        2.0 * weight * jacobian.transpose() * command;
  }

  static std::array<double, kLowerBodyDof> torsoJointPermissions(
      bool enabled, bool position_hold, bool preparing = false) {
    // PREPARE is an explicit full-body operation, independent of follow clutches.
    const double pitch = preparing || (enabled && !position_hold) ? 1.0 : 0.0;
    const double yaw = preparing || enabled ? 1.0 : 0.0;
    return {{pitch, pitch, pitch, yaw}};
  }

  bool calculateBodyTaskTerms(
      const SolverRequest& request, const DecisionVector& kinematic_q,
      DecisionMatrix* task_jacobian, DecisionVector* task_velocity,
      DecisionMatrix* task_hessian, DecisionVector* task_gradient,
      double* torso_error, double* base_error, bool* root_translation_active) {
    task_jacobian->resize(0, decisionDofCount());
    task_velocity->resize(0);
    *torso_error = 0.0;
    *base_error = 0.0;
    *root_translation_active = false;
    if (!request.target.body_intent.torso_valid) {
      return true;
    }
    // The s63 URDF has three parallel +Y pitch axes, then a local +Z yaw.
    // Translation uses the actual Pinocchio Jacobian; the angular feature
    // derivatives below are exact for this verified serial arrangement.
    const Eigen::Vector4d current =
        torsoFeatureInContext(kinematic_q, plant_context_.get(), &q_full_);
    const auto& torso = plant_->GetFrameByName(torso_frame_name_);
    const bool world = request.target.worldAligned();
    const bool mobile_world = world && enable_base_motion_;
    // Keep 4-DOF [x, z, pitch, yaw] torso stabilization even when decouple_waist_from_hands_
    // zeroes arm-to-waist Jacobian columns: on S62's 3-pitch Z-fold leg (knee, leg, waist_pitch),
    // anchoring torso X prevents forward/backward drift and sagittal rocking during Z lift/bow.
    const auto& base = (world && !mobile_world) ? plant_->world_frame() : plant_->GetFrameByName(base_frame_name_);
    Eigen::MatrixXd spatial;
    plant_->spatialJacobian(*plant_context_,torso,Eigen::Vector3d::Zero(),base,base,&spatial);
    const int rows = world ? 4 : 3;
    task_jacobian->setZero(rows, decisionDofCount());
    for (int index : dof_layout_.decisionIndices(DofGroup::kLowerBody)) {
      if (rows == 4) (*task_jacobian)(0,index)=spatial(3,decision_velocity_index_.at(index));
      (*task_jacobian)(rows-3,index)=spatial(5,decision_velocity_index_.at(index));
    }
    for (int j=0;j<3;++j) (*task_jacobian)(rows-2,lowerBodyDecisionIndex(j))=1.;
    (*task_jacobian)(rows-1,lowerBodyDecisionIndex(3))=1.;
    if (mobile_world) {
      (*task_jacobian)(rows-1,baseDecisionIndex(2))=1.;
    }
    Eigen::Vector4d desired_tf = request.target.body_intent.desired_torso_feature;
    const double raw_des_z = desired_tf(1);
    const double raw_des_pitch = desired_tf(2);
    const int i_knee = lowerBodyDecisionIndex(0);
    const int i_leg = lowerBodyDecisionIndex(1);
    const double q_knee_cur = kinematic_q(i_knee);
    const double q_leg_cur = kinematic_q(i_leg);
    // Purely torso-driven bend coordination on the exact leg=0 folded-leg bow manifold (e.g. S62):
    // - Standing upright (z >= z0-2.5cm, pitch <= 11 deg): bend_u == 0 -> knee=0, leg=0, ZERO hand disturbance!
    // - Genuine bend-down: leg stays at 0 (leg<0 lifts S62 UP!), knee & waist_pitch share forward bow
    //   smoothly (waist_pitch ALWAYS >= 0, never hyperextending backward to -7 deg!).
    // - Stand-up: knee unwinds synchronously with waist_pitch back to 0 without backward waist snap.
    // - Manual lift UP (z > z0+8mm): untouched 4-DOF IK lifts cleanly via knee>0, leg<0.
    double bend_u = 0.0;
    double return_u = 0.0;
    double manifold_u = 0.0;
    double sync_u = 0.0;
    double z_band_u = 0.0;
    double leg_zero_u = 0.0;
    double q_knee_des = 0.0;
    double q_wp_des = 0.0;
    double p_eff_manifold = raw_des_pitch;
    double pitch_ff_scale = 1.0;
    double bow_knee_deriv = 0.0;
    if (world && rows == 4 && torso_zero_folded_leg_ && !request.target.torso_position_hold) {
      auto smoothMax = [](double a, double b, double eps) {
        return 0.5 * (a + b + std::hypot(a - b, eps));
      };
      auto smoothMin = [](double a, double b, double eps) {
        return 0.5 * (a + b - std::hypot(a - b, eps));
      };
      // Exact C^2 ramp: f(0)=0, df/dx=smoothStep01(x/w) in [0,1], d2f/dx2 continuous everywhere.
      auto c2Ramp = [](double x, double w) {
        if (x <= 0.0) return 0.0;
        if (x >= w) return x - 0.5 * w;
        const double u = x / w;
        return w * u * u * u * (1.0 - 0.5 * u);
      };
      // Exact C^infty soft cap: exact 0 at val=0, derivative strictly in (0,1), strictly <= cap.
      auto smoothMinZero = [](double cap, double val, double eps) {
        const double a = std::max(0.0, cap - 0.5 * eps * eps / std::max(cap, eps));
        return 0.5 * (val + std::hypot(a, eps) - std::hypot(a - val, eps));
      };
      // Preserve upright chest-mount tolerance (dz <= 12mm, pitch <= 6.6 deg -> knee=0),
      // while using a strictly sub-unity C^2 slope knee curve above 6.6 deg so d(q_wp_des)/d(p_eff)
      // stays strictly positive (>= 0.28) everywhere (mathematically zero mid-descent wp reversal!).
      constexpr double kBowPitchStart = 0.072;
      constexpr double kBowRampW = 0.095;
      const double dz_bend = std::max(0.0, (torso_bow_zero_z_ - 0.012) - raw_des_z);
      const double dp_bend = std::max(0.0, raw_des_pitch - kBowPitchStart);
      bend_u = smoothStep01(std::max(dz_bend / 0.065, dp_bend / 0.16));
      // Smooth C1 activation everywhere (no binary q_knee > 0.01 step!) so slight upright
      // backward lean never triggers a knee <-> waist_pitch bang-bang limit cycle, and leg=0
      // pinning stays engaged through the final 3-6 deg of waist_pitch stand-up after knee=0.
      z_band_u = smoothStep01(((torso_bow_zero_z_ + 0.014) - raw_des_z) / 0.012);
      const double q_wp_cur_m = kinematic_q(lowerBodyDecisionIndex(2));
      leg_zero_u = smoothStep01((q_leg_cur + 0.03) / 0.02);
      const double knee_return_u = smoothStep01((q_knee_cur - 0.004) / 0.030) *
                                   smoothStep01((q_leg_cur + 0.06) / 0.04);
      const double wp_return_u = smoothStep01((q_wp_cur_m - 0.010) / 0.035) * leg_zero_u;
      return_u = std::max(knee_return_u, wp_return_u);
      const double upright_back_u = smoothStep01((-raw_des_pitch + 0.010) / 0.030) *
                                    (1.0 - bend_u) * leg_zero_u;
      // Purely open-loop height gate (zero q_leg state feedback -> mathematically zero limit cycles!)
      // for upright backward-lean floor: active across the full upright chest-mount height band
      // (dz <= +20 mm) and smoothly fades out between +20 mm and +45 mm when intentionally lifting UP.
      const double bm_gate = std::clamp(request.bow_manifold_gate, 0.0, 1.0);
      const double z_back_u = bm_gate * smoothStep01(((torso_bow_zero_z_ + 0.045) - raw_des_z) / 0.025);
      sync_u = bm_gate * z_band_u * std::max(bend_u, return_u);
      manifold_u = bm_gate * z_band_u * std::max({bend_u, return_u, upright_back_u});
      if (manifold_u > 1.0e-4 || z_back_u > 1.0e-4) {
        const double floor_u = (bend_u > 1.0e-4)
            ? std::clamp(request.low_pick_floor_u, 0.0, 1.0)
            : 0.0;
        const double p_ws_base = torso_workspace_upper_.at(2);
        const double p_ws_max = std::max(
            p_ws_base, p_ws_base + floor_u * std::max(0.0, 1.14 - p_ws_base));
        const double p_ws_hi = std::max(0.35, p_ws_max - 0.025);
        // Strictly C1 continuous and bounded inside the active torso pitch envelope (up to 65 deg
        // during low-pick floor reach, 50 deg otherwise) so it NEVER collides with the hard pitch wall!
        const double p_floor = (std::min(1.08, p_ws_hi) * floor_u) * bend_u;
        // Strictly monotonic C1 parabolic floor for upright backward lean:
        // linear above +0.010 rad, zero slope below -0.020 rad, floor at -0.005 rad
        // (cleanly above waist_pitch safe lower -0.012 rad, zero reversal bump!).
        constexpr double kBackLo = -0.020;
        constexpr double kBackHi =  0.010;
        constexpr double kBackFloor = -0.005;
        double f_val = raw_des_pitch;
        double f_der = 1.0;
        if (raw_des_pitch <= kBackLo) {
          f_val = kBackFloor;
          f_der = 0.0;
        } else if (raw_des_pitch < kBackHi) {
          const double t = (raw_des_pitch - kBackLo) / (kBackHi - kBackLo);
          f_val = kBackFloor + 0.5 * (kBackHi - kBackLo) * t * t;
          f_der = t;
        }
        const double p_back_gate = z_back_u * (1.0 - bend_u);
        const double p_back_clamped = (1.0 - p_back_gate) * raw_des_pitch + p_back_gate * f_val;
        pitch_ff_scale = (1.0 - p_back_gate) + p_back_gate * f_der;
        double p_eff = (floor_u > 1.0e-5)
            ? (p_back_clamped + floor_u * (smoothMax(p_back_clamped, p_floor, 0.05) - p_back_clamped))
            : p_back_clamped;
        // Smooth C^infty ceiling inside torso_workspace_upper_[2] with matched FF derivative scaling.
        const double p_pre_cap = p_eff;
        constexpr double kPitchCapEps = 0.04;
        p_eff = smoothMin(p_pre_cap, p_ws_hi, kPitchCapEps);
        const double p_cap_der = 0.5 * (1.0 + (p_ws_hi - p_pre_cap) / std::hypot(p_ws_hi - p_pre_cap, kPitchCapEps));
        pitch_ff_scale *= p_cap_der;
        if (bend_u > 1.0e-4 && p_eff > kBowPitchStart) {
          const double dp_ex = p_eff - kBowPitchStart;
          const double p_excess = c2Ramp(dp_ex, kBowRampW);
          const double p_excess_d = smoothStep01(dp_ex / kBowRampW);
          const double knee_slope = std::clamp(bow_manifold_knee_pitch_ratio_ * 1.28, 0.55, std::clamp(bow_manifold_knee_pitch_ratio_, 0.74, 0.92));
          const double knee_phys_cap = std::max(
              0.0, position_upper_(i_knee) - position_limit_margin_ - boundary_brake_guard_);
          const double knee_hard_cap = std::min(bow_manifold_max_knee_rad_, knee_phys_cap);
          const double raw_knee = knee_slope * p_excess;
          constexpr double kKneeCapEps = 0.035;
          q_knee_des = smoothMinZero(knee_hard_cap, raw_knee, kKneeCapEps);
          const double a_cap = std::max(0.0, knee_hard_cap - 0.5 * kKneeCapEps * kKneeCapEps / std::max(knee_hard_cap, kKneeCapEps));
          const double cap_d = 0.5 * (1.0 + (a_cap - raw_knee) / std::hypot(a_cap - raw_knee, kKneeCapEps));
          bow_knee_deriv = knee_slope * p_excess_d * cap_d;
        }
        // Smooth C1 non-hyperextension stand-up guard (zero step jump at q_knee == 0.015).
        const double unwind_u = smoothStep01((q_knee_cur - 0.006) / 0.024) * (1.0 - bend_u);
        if (unwind_u > 1.0e-4) {
          const double p_unwind = smoothMax(p_eff, q_knee_cur + q_leg_cur, 0.02);
          p_eff = (1.0 - unwind_u) * p_eff + unwind_u * p_unwind;
        }
        p_eff_manifold = p_eff;
        q_wp_des = std::max(0.0, p_eff - q_knee_des);
        const double p_clamp = std::max(0.0, p_eff);
        const double ck = std::cos(q_knee_des), sk = std::sin(q_knee_des);
        const double cp = std::cos(p_clamp), sp = std::sin(p_clamp);
        const double x_ach = torso_bow_base_x_ +
            (torso_bow_kl_x_ * ck + torso_bow_kl_z_ * sk) +
            (torso_bow_waist_x_ * cp + torso_bow_waist_z_ * sp);
        const double z_ach = torso_bow_base_z_ +
            (-torso_bow_kl_x_ * sk + torso_bow_kl_z_ * ck) +
            (-torso_bow_waist_x_ * sp + torso_bow_waist_z_ * cp);
        // Use sync_u (both bend-in and stand-up) so torso_x anchor never pulls knee backward!
        desired_tf(0) = (1.0 - sync_u) * desired_tf(0) + sync_u * std::max(desired_tf(0), x_ach);
        desired_tf(1) = std::max(raw_des_z, z_ach - 0.015 * sync_u);
        desired_tf(2) = p_eff;
      }
    }
    const DecisionVector error=(desired_tf-current).tail(rows);
    Eigen::Vector4d gain;
    gain << torso_tracking_gain_[0],torso_tracking_gain_;
    auto correction=gain.tail(rows).cwiseProduct(error).eval();
    // C1 time-optimal stopping-curve feedback on waist yaw (100% linear for |e| <= a_eff/Kp^2,
    // transitioning C1-smoothly to sqrt(2*a_eff*(|e|-0.5*e_lin)) so high-speed 3+ rad/s turns
    // brake smoothly right onto the target with 0 deg overshoot instead of overshooting +11 deg).
    if (rows >= 1) {
      const int yaw_row = rows - 1;
      const double kp_y = std::max(1.0e-3, gain(3));
      const double a_brake_wy = braking_limit_(lowerBodyDecisionIndex(3));
      const double a_eff = std::max(0.5, 0.80 * a_brake_wy);
      const double e_lin = a_eff / (kp_y * kp_y);
      const double e_y = error(yaw_row);
      const double abs_e_y = std::abs(e_y);
      if (abs_e_y > e_lin) {
        correction(yaw_row) = std::copysign(
            std::sqrt(2.0 * a_eff * (abs_e_y - 0.5 * e_lin)), e_y);
      }
    }
    for (int axis=0;axis<rows;++axis) {
      const double slow=axis<rows-2 ? acquisition_linear_speed_ : acquisition_angular_speed_;
      if (request.catchup_correction) correction[axis]=std::clamp(correction[axis],-slow,slow);
    }
    Eigen::Vector4d torso_vel_ff = request.target.body_intent.desired_torso_velocity;
    torso_vel_ff(2) *= pitch_ff_scale;
    *task_velocity=torso_vel_ff.tail(rows)+correction;
    if (rows >= 1) {
      const int yaw_row = rows - 1;
      const double e_y = error(yaw_row);
      const double abs_e_y = std::abs(e_y);
      const double v_ff_y = torso_vel_ff(3);
      const double v_cmd_y = (*task_velocity)(yaw_row);
      const double a_brake_wy = braking_limit_(lowerBodyDecisionIndex(3));
      const double a_stop_eff = std::max(0.5, 0.72 * a_brake_wy);
      if (e_y * v_cmd_y > 0.0 && abs_e_y > 1.0e-5) {
        const double v_ff_same = (e_y * v_ff_y > 0.0) ? std::abs(v_ff_y) : 0.0;
        const double v_stop_cap = std::sqrt(v_ff_same * v_ff_same + 2.0 * a_stop_eff * abs_e_y);
        if (std::abs(v_cmd_y) > v_stop_cap) {
          (*task_velocity)(yaw_row) = std::copysign(v_stop_cap, v_cmd_y);
        }
      }
    }
    if (request.target.torso_position_hold) {
      task_jacobian->topRows(rows - 1).setZero();
      task_velocity->head(rows - 1).setZero();
    }
    for (int axis=0;axis<rows;++axis) {
      const double normal=std::abs((*task_velocity)(axis));
      const double slow=axis<rows-2 ? acquisition_linear_speed_ : acquisition_angular_speed_;
      const double cap=request.input_budget*((1.-request.acquisition_blend)*std::min(slow,normal)+request.acquisition_blend*normal);
      (*task_velocity)(axis)=std::clamp((*task_velocity)(axis),-cap,cap);
    }
    *torso_error = error.norm();
    DecisionMatrix scaled = *task_jacobian;
    DecisionVector command = *task_velocity;
    if (world && rows == 4 && bend_u > 1.0e-4) {
      // Gently relax torso_x weight during deep forward bow (1.0 -> 0.74) while keeping full torso_z/pitch authority.
      const double sx = std::sqrt(1.0 - 0.45 * bend_u);
      scaled.row(0) *= sx;
      command(0) *= sx;
    }
    scaled.bottomRows(2) *= feasibility_characteristic_length_;
    command.tail(2) *= feasibility_characteristic_length_;
    addDynamicLeastSquaresCost(scaled, command, torso_intent_weight_,
                               task_hessian, task_gradient);
    if (manifold_u > 1.0e-4 &&
        request.lower_joint_recruitment.at(0) >= 0.5 &&
        request.lower_joint_recruitment.at(1) >= 0.5) {
      // C1-smooth lockstep bend & stand-up guidance on the leg=0 bow manifold:
      // keeps leg pinned at 0, shares pitch velocity between knee and waist_pitch so
      // waist_pitch NEVER overshoots and snaps backward on forward bends, and both
      // joints unwind together synchronously on stand-up.
      const int i_wp = lowerBodyDecisionIndex(2);
      const double q_wp_cur = kinematic_q(i_wp);
      const double v_pitch_ff = torso_vel_ff(2);
      const double total_pos = q_knee_cur + std::max(0.0, q_wp_cur);
      const double r_up = (total_pos > 0.02)
          ? std::clamp(q_knee_cur / total_pos, 0.0, 0.85)
          : 0.0;
      const double dir_u = smoothStep01((v_pitch_ff + 0.08) / 0.16);
      const double r_share = (1.0 - dir_u) * r_up + dir_u * bow_knee_deriv;
      const double w_post = 36.0 * manifold_u;
      // Stronger leg=0 manifold pin prevents stand-up torso_z lag from pulling leg_joint negative (-0.8 deg / 128 Nm kick).
      const double w_leg_pin = 120.0 * manifold_u;
      const double dq_knee_des = std::clamp(
          5.0 * (q_knee_des - q_knee_cur) + sync_u * r_share * v_pitch_ff, -1.05, 1.05);
      const double dq_leg_des = std::clamp(6.0 * (0.0 - q_leg_cur), -1.10, 1.10);
      (*task_hessian)(i_knee, i_knee) += 2.0 * w_post;
      (*task_gradient)(i_knee) -= 2.0 * w_post * dq_knee_des;
      (*task_hessian)(i_leg, i_leg) += 2.0 * w_leg_pin;
      (*task_gradient)(i_leg) -= 2.0 * w_leg_pin * dq_leg_des;
      if (sync_u > 1.0e-4 && request.lower_joint_recruitment.at(2) >= 0.5) {
        const double w_wp_sync = 36.0 * sync_u;
        const double dq_wp_des = std::clamp(
            5.0 * (q_wp_des - q_wp_cur) + sync_u * (1.0 - r_share) * v_pitch_ff, -1.35, 1.35);
        (*task_hessian)(i_wp, i_wp) += 2.0 * w_wp_sync;
        (*task_gradient)(i_wp) -= 2.0 * w_wp_sync * dq_wp_des;
      }
      const double wp_floor_u = z_band_u * leg_zero_u *
                                smoothStep01((q_knee_cur - 0.008) / 0.020) *
                                smoothStep01((0.020 - q_wp_cur) / 0.015);
      if (wp_floor_u > 1.0e-4 && request.lower_joint_recruitment.at(2) >= 0.5) {
        const double dq_wp_floor = std::clamp(5.0 * (0.0 - q_wp_cur), 0.0, 0.75);
        const double w_wp = 35.0 * wp_floor_u;
        (*task_hessian)(i_wp, i_wp) += 2.0 * w_wp;
        (*task_gradient)(i_wp) -= 2.0 * w_wp * dq_wp_floor;
      }
    }
    return task_jacobian->array().isFinite().all() &&
           task_velocity->array().isFinite().all();
  }

  LinearConstraints calculateTorsoVelocityConstraintsInContext(
      const SolverRequest& request,
      velocity_ik::ModelContext* context,
      Eigen::VectorXd* q_full) const {
    LinearConstraints result;
    result.matrix = DecisionMatrix::Zero(kTorsoConstraintCount,
                                         decisionDofCount());
    result.lower = DecisionVector::Zero(kTorsoConstraintCount);
    result.upper = DecisionVector::Zero(kTorsoConstraintCount);
    if (request.reference_q.size() != decisionDofCount() ||
        request.reference_dq.size() != decisionDofCount() ||
        !request.reference_q.array().isFinite().all() ||
        !request.reference_dq.array().isFinite().all() ||
        !std::isfinite(request.cycle_dt) || request.cycle_dt <= 0.0) {
      return result;
    }

    setPlantDecisionPositionsInContext(context, q_full, request.reference_q);
    const auto& torso_frame = plant_->GetFrameByName(torso_frame_name_);
    const auto& base_frame = plant_->GetFrameByName(base_frame_name_);
    const auto torso_pose = torso_frame.CalcPose(*context, base_frame);
    Eigen::MatrixXd relative_spatial_jacobian(
        6, plant_->num_velocities());
    plant_->spatialJacobian(
        *context,
        torso_frame, Eigen::Vector3d::Zero(), base_frame, base_frame,
        &relative_spatial_jacobian);
    DecisionJacobian3d translation_jacobian(
        3, decisionDofCount());
    for (int index = 0; index < decisionDofCount(); ++index) {
      translation_jacobian.col(index) =
          relative_spatial_jacobian.bottomRows<3>().col(
              decision_velocity_index_.at(index));
    }
    result.matrix.row(0) = translation_jacobian.row(0);
    result.matrix.row(1) = translation_jacobian.row(2);
    result.matrix(2, lowerBodyDecisionIndex(0)) = 1.0;
    result.matrix(2, lowerBodyDecisionIndex(1)) = 1.0;
    result.matrix(2, lowerBodyDecisionIndex(2)) = 1.0;
    result.matrix(3, lowerBodyDecisionIndex(3)) = 1.0;

    result.value.at(0) = torso_pose.translation().x();
    result.value.at(1) = torso_pose.translation().z();
    result.value.at(2) =
        request.reference_q(lowerBodyDecisionIndex(0)) +
        request.reference_q(lowerBodyDecisionIndex(1)) +
        request.reference_q(lowerBodyDecisionIndex(2));
    result.value.at(3) =
        request.reference_q(lowerBodyDecisionIndex(3));
    result.position_lower = torso_workspace_lower_;
    result.position_upper = torso_workspace_upper_;
    if (torso_zero_folded_leg_ && request.low_pick_floor_u > 1.0e-4) {
      const double low_u = std::clamp(request.low_pick_floor_u, 0.0, 1.0);
      result.position_upper.at(2) = std::max(
          result.position_upper.at(2),
          torso_workspace_upper_.at(2) +
              low_u * std::max(0.0, 1.14 - torso_workspace_upper_.at(2)));
    }

    const DecisionVector current_rate =
        result.matrix * request.reference_dq;
    for (int constraint = 0; constraint < kTorsoConstraintCount;
         ++constraint) {
      // If a session is at or outside the preferred coupled workspace, retain
      // the current boundary and forbid outward velocity cleanly (0.0 instead of
      // -current_rate, eliminating 250 Hz Nyquist boundary sawtooth!).
      if (result.value.at(constraint) <=
          result.position_lower.at(constraint)) {
        result.position_lower.at(constraint) = result.value.at(constraint);
        result.lower(constraint) = 0.0;
      } else {
        result.lower(constraint) =
            2.0 * (result.position_lower.at(constraint) -
                   result.value.at(constraint)) /
                request.cycle_dt -
            current_rate(constraint);
      }
      if (result.value.at(constraint) >=
          result.position_upper.at(constraint)) {
        result.position_upper.at(constraint) = result.value.at(constraint);
        result.upper(constraint) = 0.0;
      } else {
        result.upper(constraint) =
            2.0 * (result.position_upper.at(constraint) -
                   result.value.at(constraint)) /
                request.cycle_dt -
            current_rate(constraint);
      }
      if (!std::isfinite(result.lower(constraint)) ||
          !std::isfinite(result.upper(constraint)) ||
          result.lower(constraint) > result.upper(constraint) + 1.0e-10) {
        return result;
      }
    }
    result.valid = result.matrix.array().isFinite().all();
    return result;
  }

  LinearConstraints makeConstraintsRecursivelyFeasible(
      const LinearConstraints& preferred,
      const DecisionVector& dynamic_lower,
      const DecisionVector& dynamic_upper,
      double* maximum_relaxation) const {
    LinearConstraints result = preferred;
    *maximum_relaxation = 0.0;
    if (!result.valid ||
        result.matrix.cols() != decisionDofCount() ||
        dynamic_lower.size() != decisionDofCount() ||
        dynamic_upper.size() != decisionDofCount() ||
        (dynamic_lower.array() > dynamic_upper.array()).any()) {
      result.valid = false;
      return result;
    }
    // Torso x/z/pitch/yaw are preferred operating envelopes.  The closest
    // dynamically reachable braking point must always remain feasible; URDF
    // joint limits and stopping-distance bounds stay hard in dynamic_lower/
    // dynamic_upper.  Expanding only around this point turns a contradictory
    // comfort envelope into a recoverable soft boundary instead of a QP
    // outage.
    const DecisionVector braking_baseline =
        DecisionVector::Zero(decisionDofCount())
            .cwiseMax(dynamic_lower)
            .cwiseMin(dynamic_upper);
    const DecisionVector baseline_rate =
        result.matrix * braking_baseline;
    for (Eigen::Index row = 0; row < baseline_rate.size(); ++row) {
      const double relaxation = std::max(
          result.lower(row) - baseline_rate(row),
          baseline_rate(row) - result.upper(row));
      *maximum_relaxation = std::max(*maximum_relaxation, relaxation);
      result.lower(row) = std::min(result.lower(row), baseline_rate(row));
      result.upper(row) = std::max(result.upper(row), baseline_rate(row));
    }
    result.valid = result.matrix.array().isFinite().all() &&
        result.lower.array().isFinite().all() &&
        result.upper.array().isFinite().all() &&
        (result.lower.array() <= result.upper.array()).all();
    return result;
  }

  bool armIsControlled(int arm) const {
    return control_arm_index_ == 2 || control_arm_index_ == arm;
  }

  static geometry_msgs::Point toPoint(const Eigen::Vector3d& value) {
    geometry_msgs::Point point;
    point.x = value.x();
    point.y = value.y();
    point.z = value.z();
    return point;
  }

  static geometry_msgs::Quaternion toQuaternion(
      const Eigen::Quaterniond& input) {
    Eigen::Quaterniond value = input;
    if (value.norm() > 1.0e-12) {
      value.normalize();
    } else {
      value = Eigen::Quaterniond::Identity();
    }
    geometry_msgs::Quaternion quaternion;
    quaternion.x = value.x();
    quaternion.y = value.y();
    quaternion.z = value.z();
    quaternion.w = value.w();
    return quaternion;
  }

  static geometry_msgs::Pose toPose(const Eigen::Vector3d& position,
                                    const Eigen::Quaterniond& orientation) {
    geometry_msgs::Pose pose;
    pose.position = toPoint(position);
    pose.orientation = toQuaternion(orientation);
    return pose;
  }

  static ArmTarget transformArmTarget(const Eigen::Isometry3d& transform,
                                      const ArmTarget& source) {
    ArmTarget result = source;
    result.hand_position = transform * source.hand_position;
    result.hand_orientation = Eigen::Quaterniond(transform.linear()) *
        source.hand_orientation;
    result.hand_orientation.normalize();
    result.elbow_position = transform * source.elbow_position;
    result.hand_linear_ff = transform.linear() * source.hand_linear_ff;
    result.hand_angular_ff = transform.linear() * source.hand_angular_ff;
    result.elbow_linear_ff = transform.linear() * source.elbow_linear_ff;
    result.human_elbow.axis = transform.linear() * source.human_elbow.axis;
    result.human_elbow.radial = transform.linear() * source.human_elbow.radial;
    return result;
  }

  Eigen::Isometry3d torsoPoseInWorldInContext(
      const DecisionVector& q, velocity_ik::ModelContext* context,
      Eigen::VectorXd* q_full) const {
    setPlantDecisionPositionsInContext(context, q_full, q);
    const auto pose = plant_->GetFrameByName(torso_frame_name_)
        .CalcPoseInWorld(*context);
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.linear() = pose.rotation().matrix();
    result.translation() = pose.translation();
    return result;
  }

  geometry_msgs::Pose planarBasePose(const DecisionVector& q) const {
    const Eigen::Vector3d position(
        q(baseDecisionIndex(0)), q(baseDecisionIndex(1)), 0.0);
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(q(baseDecisionIndex(2)),
                          Eigen::Vector3d::UnitZ()));
    return toPose(position, orientation);
  }

  geometry_msgs::Pose sessionAnchorPose() const {
    const Eigen::Vector3d position(
        session_anchor_.translation.x(),
        session_anchor_.translation.y(), 0.0);
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(session_anchor_.yaw,
                          Eigen::Vector3d::UnitZ()));
    return toPose(position, orientation);
  }

  Eigen::Vector4d torsoFeatureInContext(
      const DecisionVector& q, velocity_ik::ModelContext* context,
      Eigen::VectorXd* q_full) const {
    setPlantDecisionPositionsInContext(context, q_full, q);
    const auto& torso_ref = (rigid_input_ && !enable_base_motion_)
        ? plant_->world_frame() : plant_->GetFrameByName(base_frame_name_);
    const auto torso_pose = plant_->GetFrameByName(torso_frame_name_)
        .CalcPose(*context, torso_ref);
    Eigen::Vector4d feature;
    feature << torso_pose.translation().x(), torso_pose.translation().z(),
        q(lowerBodyDecisionIndex(0)) + q(lowerBodyDecisionIndex(1)) +
            q(lowerBodyDecisionIndex(2)),
        q(lowerBodyDecisionIndex(3)) + (rigid_input_ ? q(baseDecisionIndex(2)) : 0.);
    return feature;
  }

  bool captureSessionBodyAnchor(const TargetSnapshot& target,
                                const DecisionVector& measured_q,
                                bool preserve_resolved_intent) {
    if (!enable_body_mirroring_ || !target.body.torsoValid() ||
        target.body.frame_id != body_tracking_frame_name_ ||
        measured_q.size() != decisionDofCount() ||
        !measured_q.array().isFinite().all() || !session_anchor_.valid) {
      session_body_anchor_.valid = false;
      return false;
    }
    const SessionBodyAnchor previous = session_body_anchor_;
    SessionBodyAnchor next;
    next.human = target.body;
    next.session_id = target.session_id;
    next.generation = target.generation;
    next.coordinate_epoch = target.body.coordinate_epoch;
    next.base_coordinate_epoch = session_anchor_.base_coordinate_epoch;
    next.source = target.source;
    next.robot_torso_feature =
        preserve_resolved_intent && previous.valid
            ? previous.robot_torso_feature
            : torsoFeatureInContext(
                  measured_q, scratch_context_.get(), &scratch_q_full_);
    if (preserve_resolved_intent && previous.valid &&
        last_body_intent_.torso_valid) {
      next.accumulated_root_translation =
          last_body_intent_.root_translation;
      next.accumulated_torso_delta =
          last_body_intent_.desired_torso_feature -
          next.robot_torso_feature;
      next.robot_torso_pivot_session =
          previous.robot_torso_pivot_session;
      next.robot_torso_pose_session =
          previous.robot_torso_pose_session;
      next.neutral_hand_position = previous.neutral_hand_position;
    } else {
      next.accumulated_root_translation.setZero();
      next.accumulated_torso_delta.setZero();
      setPlantDecisionPositionsInContext(
          scratch_context_.get(), &scratch_q_full_, measured_q);
      const Eigen::Vector3d torso_world =
          plant_->GetFrameByName(torso_frame_name_)
              .CalcPoseInWorld(*scratch_context_)
              .translation();
      const auto torso_pose_world =
          plant_->GetFrameByName(torso_frame_name_)
              .CalcPoseInWorld(*scratch_context_);
      const Eigen::Matrix3d world_from_session =
          Eigen::AngleAxisd(session_anchor_.yaw,
                            Eigen::Vector3d::UnitZ())
              .toRotationMatrix();
      const Eigen::Vector3d session_origin_world(
          session_anchor_.translation.x(),
          session_anchor_.translation.y(), 0.0);
      next.robot_torso_pivot_session =
          world_from_session.transpose() *
          (torso_world - session_origin_world);
      next.robot_torso_pose_session = Eigen::Isometry3d::Identity();
      next.robot_torso_pose_session.linear() =
          world_from_session.transpose() *
          torso_pose_world.rotation().matrix();
      next.robot_torso_pose_session.translation() =
          next.robot_torso_pivot_session;
      for (int arm = 0; arm < kArmCount; ++arm) {
        next.neutral_hand_position.at(arm) =
            target.arm.at(arm).hand_position;
      }
    }
    next.valid = true;
    session_body_anchor_ = next;
    return true;
  }

  TargetSnapshot resolveSessionTargetInWorld(
      const TargetSnapshot& session_target,
      uint64_t base_coordinate_epoch) const {
    TargetSnapshot result = session_target;
    if (!session_anchor_.valid ||
        session_anchor_.session_id != session_target.session_id ||
        session_anchor_.generation != session_target.generation ||
        session_anchor_.base_coordinate_epoch != base_coordinate_epoch) {
      result.valid = false;
      result.frame_id = world_frame_name_;
      result.arm = {};
      return result;
    }
    if (session_target.worldAligned()) return result;
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(session_anchor_.yaw,
                          Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const Eigen::Vector3d translation(
        session_anchor_.translation.x(),
        session_anchor_.translation.y(), 0.0);
    const Eigen::Quaterniond anchor_orientation(rotation);
    // Diagnostic conversion only. Normal hand control remains torso-relative;
    // applying desired body motion here made the arms absorb torso/base lag.
    for (int arm = 0; arm < kArmCount; ++arm) {
      auto& target = result.arm.at(arm);
      target.hand_position =
          rotation * target.hand_position + translation;
      target.hand_orientation =
          anchor_orientation * target.hand_orientation;
      target.hand_orientation.normalize();
      target.elbow_position =
          rotation * target.elbow_position + translation;
      target.hand_linear_ff = rotation * target.hand_linear_ff;
      target.hand_angular_ff = rotation * target.hand_angular_ff;
      target.elbow_linear_ff = rotation * target.elbow_linear_ff;
    }
    result.body_mirror_rotation_world = Eigen::Matrix3d::Identity();
    result.frame_id = world_frame_name_;
    result.target_frame_mode = TargetFrameMode::kUnaligned;
    return result;
  }

  TargetSnapshot applySessionTargetAlignment(
      const TargetSnapshot& session_target) const {
    TargetSnapshot result = session_target;
    if (!session_target.valid || !session_target_alignment_.valid ||
        session_target_alignment_.session_id != session_target.session_id ||
        session_target_alignment_.generation != session_target.generation) {
      result.valid = false;
      return result;
    }
    if (session_target.worldAligned()) return result;
    if (true) {
      for (int arm = 0; arm < kArmCount; ++arm) {
        result.arm.at(arm) = transformArmTarget(
            session_target_alignment_.torso_from_source.at(arm),
            session_target.arm.at(arm));
      }
    }
    result.frame_id = torso_frame_name_;
    result.target_frame_mode = TargetFrameMode::kTorsoRelative;
    return result;
  }

  TargetSnapshot torsoRelativeTargetInWorld(
      const TargetSnapshot& torso_target,
      const DecisionVector& q) {
    TargetSnapshot result = torso_target;
    if (!torso_target.valid || torso_target.target_frame_mode!=TargetFrameMode::kTorsoRelative ||
        q.size() != decisionDofCount() || !q.array().isFinite().all()) {
      result.valid = false;
      return result;
    }
    const Eigen::Isometry3d world_from_torso = torsoPoseInWorldInContext(
        q, scratch_context_.get(), &scratch_q_full_);
    for (int arm = 0; arm < kArmCount; ++arm) {
      result.arm.at(arm) = transformArmTarget(
          world_from_torso, torso_target.arm.at(arm));
    }
    result.frame_id = world_frame_name_;
    result.target_frame_mode = TargetFrameMode::kUnaligned;
    return result;
  }

  bool captureSessionTargetAlignment(
      const TargetSnapshot& session_target, const DecisionVector& measured_q,
      uint64_t base_coordinate_epoch) {
    session_target_alignment_.valid = false;
    if (!session_target.valid || !session_anchor_.valid ||
        session_anchor_.base_coordinate_epoch != base_coordinate_epoch ||
        measured_q.size() != decisionDofCount() ||
        !measured_q.array().isFinite().all()) {
      return false;
    }
    if (!session_target.worldAligned()) {
      // Python has already removed the complete chest motion and applied the
      // common Quest -> robot axes and fixed Palm -> TCP tool calibration.
      // Only translate its configured shoulder anchors into the URDF torso.
      // This depends on robot geometry, NEVER on the hand pose at enable.
      double shoulder_x = 0.0, shoulder_z = 0.42, shoulder_y = 0.15;
      nh_.param("/quest3/base_chest_offset_x", shoulder_x, shoulder_x);
      nh_.param("/quest3/base_height_offset", shoulder_z, shoulder_z);
      nh_.param("/quest3/shoulder_width", shoulder_y, shoulder_y);
      setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, measured_q);
      const auto& torso = plant_->GetFrameByName(torso_frame_name_);
      for (int arm = 0; arm < kArmCount; ++arm) {
        auto& alignment = session_target_alignment_.torso_from_source.at(arm);
        alignment = Eigen::Isometry3d::Identity();
        alignment.translation() =
            plant_->GetFrameByName(shoulder_frame_names_.at(arm))
                .CalcPose(*scratch_context_, torso).translation() -
            Eigen::Vector3d(shoulder_x, arm == 0 ? shoulder_y : -shoulder_y, shoulder_z);
      }
    }
    session_target_alignment_.session_id = session_target.session_id;
    session_target_alignment_.generation = session_target.generation;
    session_target_alignment_.valid = true;
    return true;
  }

  static double stableSigmoid(double value) {
    if (value >= 0.0) {
      const double decay = std::exp(-value);
      return 1.0 / (1.0 + decay);
    }
    const double growth = std::exp(value);
    return growth / (1.0 + growth);
  }

  WorkspaceProjection calculateWorkspaceProjection(
      const Eigen::Vector3d& raw_position,
      const Eigen::Vector3d& shoulder_position, double reach_reserve) const {
    WorkspaceProjection result;
    result.position = raw_position;
    const Eigen::Vector3d shoulder_to_target =
        raw_position - shoulder_position;
    result.raw_distance = shoulder_to_target.norm();
    result.feasible_distance = result.raw_distance;
    if (!std::isfinite(result.raw_distance) || result.raw_distance < 1.0e-9) {
      return result;
    }

    const double safe_radius =
        std::max(0.01, nominal_arm_reach_ - std::max(0.0, reach_reserve));
    const double smoothing = workspace_projection_smoothing_;
    // Smooth minimum of raw_distance and safe_radius.  It is spatial and
    // memoryless, so it adds no streaming/interpolation delay.  Its analytic
    // derivative also projects velocity feedforward consistently.
    const double separation = std::abs(result.raw_distance - safe_radius);
    const double smooth_minimum =
        std::min(result.raw_distance, safe_radius) -
        smoothing * std::log1p(std::exp(-separation / smoothing));
    result.feasible_distance =
        std::clamp(smooth_minimum, 0.0, result.raw_distance);
    result.projection_distance =
        result.raw_distance - result.feasible_distance;

    const Eigen::Vector3d radial_direction =
        shoulder_to_target / result.raw_distance;
    result.position = shoulder_position +
                      result.feasible_distance * radial_direction;
    const double radial_derivative = stableSigmoid(
        (safe_radius - result.raw_distance) / smoothing);
    const Eigen::Matrix3d radial_projector =
        radial_direction * radial_direction.transpose();
    result.velocity_map =
        radial_derivative * radial_projector +
        (result.feasible_distance / result.raw_distance) *
            (Eigen::Matrix3d::Identity() - radial_projector);
    return result;
  }

  double jointSafeMarginRatio(const DecisionVector& q, int index) const {
    const double lower_span = std::max(
        joint_safe_center_(index) - joint_safe_lower_(index), 1.0e-9);
    const double upper_span = std::max(
        joint_safe_upper_(index) - joint_safe_center_(index), 1.0e-9);
    const double lower_ratio =
        (q(index) - joint_safe_lower_(index)) / lower_span;
    const double upper_ratio =
        (joint_safe_upper_(index) - q(index)) / upper_span;
    return std::min(lower_ratio, upper_ratio);
  }

  static double smoothStep01(double value) {
    value = std::clamp(value, 0.0, 1.0);
    return value * value * (3.0 - 2.0 * value);
  }

  double lowerOutwardVelocityScale(double q, int index) const {
    if (q >= joint_safe_lower_(index)) {
      return 1.0;
    }
    const double hard_lower =
        position_lower_(index) + position_limit_margin_ +
        boundary_brake_guard_;
    const double soft_width =
        std::max(joint_safe_lower_(index) - hard_lower, 1.0e-6);
    return smoothStep01((q - hard_lower) / soft_width);
  }

  double upperOutwardVelocityScale(double q, int index) const {
    if (q <= joint_safe_upper_(index)) {
      return 1.0;
    }
    const double hard_upper =
        position_upper_(index) - position_limit_margin_ -
        boundary_brake_guard_;
    const double soft_width =
        std::max(hard_upper - joint_safe_upper_(index), 1.0e-6);
    return smoothStep01((hard_upper - q) / soft_width);
  }

  double jointOutwardVelocityScale(double q, int index) const {
    return std::min(lowerOutwardVelocityScale(q, index),
                    upperOutwardVelocityScale(q, index));
  }

  double jointLimitBarrierDirection(const DecisionVector& q, int index) const {
    const double lower_span = std::max(
        joint_safe_center_(index) - joint_safe_lower_(index), 1.0e-9);
    const double upper_span = std::max(
        joint_safe_upper_(index) - joint_safe_center_(index), 1.0e-9);
    const double lower_ratio =
        (q(index) - joint_safe_lower_(index)) / lower_span;
    const double upper_ratio =
        (joint_safe_upper_(index) - q(index)) / upper_span;
    const double activation_ratio =
        std::max(feasibility_joint_limit_approach_ratio_, 1.0e-9);
    double direction = 0.0;
    if (lower_ratio < feasibility_joint_limit_approach_ratio_) {
      const double activation = std::clamp(
          (feasibility_joint_limit_approach_ratio_ - lower_ratio) /
              activation_ratio,
          0.0, 1.0);
      direction += activation * activation;
    }
    if (upper_ratio < feasibility_joint_limit_approach_ratio_) {
      const double activation = std::clamp(
          (feasibility_joint_limit_approach_ratio_ - upper_ratio) /
              activation_ratio,
          0.0, 1.0);
      direction -= activation * activation;
    }
    return direction;
  }

  double minimumJointMarginRatio(const DecisionVector& q, int arm) const {
    double minimum_ratio = std::numeric_limits<double>::infinity();
    for (int joint = 0; joint < kJointsPerArm; ++joint) {
      const int index = armDecisionIndex(arm, joint);
      const double range =
          std::max(position_upper_(index) - position_lower_(index), 1.0e-9);
      minimum_ratio = std::min(
          minimum_ratio,
          std::min(q(index) - position_lower_(index),
                   position_upper_(index) - q(index)) /
              range);
    }
    return minimum_ratio;
  }

  double elbowPositionWeight(const TargetSnapshot& target,int arm) const {
    // Optical elbow preferences leave controller objectives and joint limits unchanged.
    if(target.source==wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_QUEST_HAND_TRACKING) {
      if(arm==0 && optical_left_elbow_enabled_) return optical_left_elbow_weight_;
      if(arm==1 && optical_right_elbow_enabled_) return optical_right_elbow_weight_;
    }
    return elbow_position_weight_;
  }

  bool usesWristPoint() const { return wrist_v1_.enabled && wrist_v1_.wrist_to_tcp_position_ratio != 1.; }

  // ArmTarget always crosses subsystem boundaries as a physical TCP pose/twist.
  // Only the existing position shaper and the translation residual use the selected point.
  Eigen::Vector3d trackingOffset(int arm, const Eigen::Quaterniond& tcp) const {
    if (!usesWristPoint()) return Eigen::Vector3d::Zero();
    return wrist_points_[arm].torsoOffset(tcp);
  }

  void shiftHandPoint(ArmTarget& hand, int arm, double sign) const {
    if (!usesWristPoint()) return;
    wrist_points_[arm].shift(hand.hand_position, hand.hand_linear_ff, hand.hand_orientation,
                             hand.hand_angular_ff, sign);
  }

  const std::string& handReferenceFrame(const TargetSnapshot& target) const {
    static const std::string world_model_frame="universe";
    return target.worldAligned() ? world_model_frame : torso_frame_name_;
  }

  Eigen::Vector3d actualHandPoint(int arm, const velocity_ik::Pose& tcp,const std::string& reference) const {
    if (!usesWristPoint()) return tcp.translation();
    const auto j7 = plant_->GetFrameByName(wrist_frame_names_[arm])
        .CalcPose(*plant_context_, plant_->GetFrameByName(reference));
    return j7.translation() + j7.rotation().matrix() * wrist_points_[arm].from_j7;
  }

  DecisionJacobian3d handTranslationJacobian(int arm,const std::string& reference) const {
    if (!usesWristPoint()) return frameTranslationJacobianRelative(hand_frame_names_[arm], reference);
    return frameTranslationJacobianRelativeInContext(*plant_context_, wrist_frame_names_[arm],
                                                    reference, wrist_points_[arm].from_j7);
  }

  std::array<double,3> addNaturalElbowSwivelCost(
      int arm, const ArmTarget& goal, double ff_weight,
      const std::string& reference_frame, const DecisionVector& bound_q,
      const DecisionVector& reference_dq,
      const Eigen::Matrix<double, kJointsPerArm, 1>& arm_null_dir,
      const Eigen::Matrix<double, 4, 1>& arm_prox_null_dir,
      double sigma_min, double pivot_attenuation, double j5_margin_gate,
      const Eigen::Vector3d& j5_axis_ref,
      const velocity_ik::WristMarginAllocationResult& wrist_margin,
      DecisionMatrix& h, DecisionVector& g) const {
    const auto& cfg = natural_elbow_swivel_settings_;
    if (!cfg.enabled || cfg.weight <= 0. || pivot_attenuation <= 0.) {
      return {};
    }
    const auto& torso = plant_->GetFrameByName(torso_frame_name_);
    const Eigen::Matrix3d r_torso_world = torso.CalcPoseInWorld(*plant_context_).rotation().matrix();
    const Eigen::Vector3d down_raw = r_torso_world.transpose() * Eigen::Vector3d(0., 0., -1.);
    Eigen::Vector3d down_torso(down_raw.x(), 0., down_raw.z());
    const double down_norm = down_torso.norm();
    down_torso = down_norm > 1.e-6 ? (down_torso / down_norm).eval() : Eigen::Vector3d(0., 0., -1.);
    const auto position = [&](const std::string& frame) -> Eigen::Vector3d {
      return plant_->GetFrameByName(frame).CalcPose(*plant_context_, torso).translation();
    };
    const std::string& shoulder = shoulder_frame_names_[arm];
    const std::string& elbow = elbow_frame_names_[arm];
    const std::string& wrist = sew_wrist_frames_[arm];
    const Eigen::Vector3d s = position(shoulder), e = position(elbow), w = position(wrist);
    const double side = arm == 0 ? 1.0 : -1.0;

    // In incremental mode, gate by active hand motion so re-squeezing Grip never yanks J2.
    const double inc_motion_gate =
        (rigid_input_ && rigid_teleop_mode_ == "incremental")
            ? rigid_inc_clutch_.at(arm).motion_gate
            : 1.0;
    if (cfg.use_stereographic && !cfg.nullspace_projection && inc_motion_gate > 0.0) {
      const int j2 = armDecisionIndex(arm, 1);
      const double q_out = side * bound_q(j2);
      constexpr double kComfortMinOutwardRad = 0.12;  // ~6.9 deg outward abduction
      if (q_out < kComfortMinOutwardRad) {
        const double deficit = kComfortMinOutwardRad - q_out;
        const double w_tuck = 2.0 * std::clamp(deficit / 0.10, 0.0, 1.0) * inc_motion_gate;
        const double v_out = side * std::min(1.5, 6.0 * deficit) * inc_motion_gate;
        h(j2, j2) += 2.0 * w_tuck;
        g(j2) -= 2.0 * w_tuck * v_out;
      }
    }

    const double u = wrist_margin_settings_.enabled ? wrist_margin.wrist_urgency : 0.0;
    const double clearance_gate = velocity_ik::wristMarginClearanceGate(
        last_rt_arm_clearance_m_[arm], wrist_margin_settings_);
    const double u_margin = u * clearance_gate;
    // Keep natural swivel restoring weight strictly active while superposing wrist-margin
    // push so the two terms balance at one unique, Lyapunov-stable equilibrium.
    const double base_weight = cfg.weight +
        u_margin * wrist_margin_settings_.swivel_margin_weight;

    Eigen::RowVectorXd row;
    double psi_cur = 0.0;
    double psi_des = 0.0;
    double admission = 0.0;
    double v_natural = 0.0;

    const auto js = frameTranslationJacobianRelative(shoulder, torso_frame_name_);
    if (cfg.use_stereographic) {
      const auto state = velocity_ik::computeStereoSewState(
          s, e, w, down_torso, side, cfg.min_radius_m, cfg.full_radius_m);

      // Exact torso-frame velocity transport (accounts for moving waist pitch/yaw/lift + gravity rotation).
      const auto& ref = plant_->GetFrameByName(reference_frame);
      const auto X_ref_torso = torso.CalcPose(*plant_context_, ref);
      const Eigen::Matrix3d R_torso_ref = X_ref_torso.rotation().matrix().transpose();
      const Eigen::Vector3d p_rel_ref = goal.hand_position - X_ref_torso.translation();
      const Eigen::Vector3d p_w_des_torso = R_torso_ref * p_rel_ref;
      const Eigen::Matrix3d R_7_des_torso = R_torso_ref * goal.hand_orientation.toRotationMatrix();

      Eigen::Vector3d v_torso_ref = Eigen::Vector3d::Zero();
      Eigen::Vector3d w_torso_ref = Eigen::Vector3d::Zero();
      if (reference_frame != torso_frame_name_ && reference_dq.size() == decisionDofCount()) {
        v_torso_ref = frameTranslationJacobianRelative(torso_frame_name_, reference_frame) * reference_dq;
        w_torso_ref = frameAngularJacobianRelative(torso_frame_name_, reference_frame) * reference_dq;
      }
      const Eigen::Vector3d v_w_des_torso =
          R_torso_ref * (ff_weight * goal.hand_linear_ff - v_torso_ref - w_torso_ref.cross(p_rel_ref));
      const Eigen::Vector3d omega_7_des_torso =
          R_torso_ref * (ff_weight * goal.hand_angular_ff - w_torso_ref);

      Eigen::Vector3d down_torso_dot = Eigen::Vector3d::Zero();
      if (reference_dq.size() == decisionDofCount() && down_norm > 1.e-6) {
        Eigen::MatrixXd sp_torso_world(6, plant_->num_velocities());
        plant_->spatialJacobian(*plant_context_, torso, Eigen::Vector3d::Zero(),
                                plant_->world_frame(), plant_->world_frame(), &sp_torso_world);
        Eigen::Vector3d w_torso_world = Eigen::Vector3d::Zero();
        for (int idx = 0; idx < decisionDofCount(); ++idx) {
          w_torso_world += sp_torso_world.topRows<3>().col(decision_velocity_index_.at(idx)) * reference_dq(idx);
        }
        const Eigen::Vector3d w_torso_body = r_torso_world.transpose() * w_torso_world;
        const Eigen::Vector3d d_raw_dot = -w_torso_body.cross(down_raw);
        const Eigen::Vector3d d_xz_dot(d_raw_dot.x(), 0., d_raw_dot.z());
        down_torso_dot = (d_xz_dot - down_torso * down_torso.dot(d_xz_dot)) / down_norm;
      }

      psi_des = velocity_ik::desiredNaturalSwivelAngle(
          s, p_w_des_torso, R_7_des_torso, down_torso, side, cfg);
      if (rigid_input_ && rigid_teleop_mode_ == "incremental" && rigid_inc_clutch_.at(arm).anchored) {
        const double decayed_offset =
            rigid_inc_clutch_.at(arm).swivel_offset *
            std::exp(-rigid_inc_clutch_.at(arm).cumulative_travel / 0.22);
        psi_des = wrist::wrappedAngle(psi_des + decayed_offset);
      }
      const double v_ff = velocity_ik::desiredNaturalSwivelFeedforward(
          s, p_w_des_torso, R_7_des_torso, v_w_des_torso, omega_7_des_torso,
          down_torso, down_torso_dot, side, cfg);

      if (cfg.nullspace_projection) {
        // Ultra strict 1-DOF nullspace projection along unit n (J_6 * n = 0):
        // ZERO 6D hand crosstalk, ZERO 1/r^2 Hessian blowup, AND S62 7 cm elbow crank-offset aware!
        // Because S62 zarm_*4_link has a ~7 cm anterior crank offset (collinear = -8.93 deg),
        // Cartesian elbow-to-chord radius stays ~7 cm (state.admission = 1.0) even when fully straight.
        // Gating swivel admission by true joint-space J4 flexion margin dq_flex ensures straightness
        // accurately drives both near-extension ergonomic handoff and collinear J3/J5 stabilization!
        double flex_admit = 1.0;
        if (elbow_extension_limit_enabled_) {
          const int j4 = armDecisionIndex(arm, 3);
          const double dq_flex = std::max(0.0, elbow_extension_limit_[arm] - bound_q(j4));
          flex_admit = velocity_ik::wristMarginSmoothStep01((dq_flex - 0.06) / 0.32);
        }
        Eigen::Matrix<double, kJointsPerArm, 1> j_swivel_arm = Eigen::Matrix<double, kJointsPerArm, 1>::Zero();
        if (state.valid) {
          psi_cur = state.psi;
          admission = state.admission * flex_admit;
          row = velocity_ik::stereoSewJacobian(
              e - s, w - s, side, state,
              frameTranslationJacobianRelative(elbow, torso_frame_name_) - js,
              frameTranslationJacobianRelative(wrist, torso_frame_name_) - js);
          for (int j = 0; j < 4; ++j) j_swivel_arm(j) = row(armDecisionIndex(arm, j));
        } else {
          psi_cur = psi_des;
          admission = 0.0;
        }
        Eigen::Matrix<double, kJointsPerArm, 1> arm_q, q_ergo, arm_sc, arm_slo, arm_shi;
        for (int j = 0; j < kJointsPerArm; ++j) {
          const int idx = armDecisionIndex(arm, j);
          arm_q(j) = bound_q(idx);
          arm_sc(j) = joint_safe_center_(idx);
          arm_slo(j) = joint_safe_lower_(idx);
          arm_shi(j) = joint_safe_upper_(idx);
          q_ergo(j) = rigid_posture_target_enabled_ ? rigid_posture_target_(idx) : joint_safe_center_(idx);
        }
        const double sigma_admit = wrist_margin_settings_.enabled
            ? wrist_margin.sigma_admit
            : velocity_ik::wristMarginSmoothStep01((sigma_min - 0.015) / 0.030);
        const double full_motion_speed =
            v_w_des_torso.norm() + 0.35 * omega_7_des_torso.norm();
        const double still_motion_gate =
            velocity_ik::wristMarginSmoothStep01((full_motion_speed - 0.018) / 0.062);
        // Exclude pure axial J5 forearm roll from comfort_motion_gate so in-place wrist flips
        // never wake up proximal comfort/extension/anti-tuck nullspace drift.
        const Eigen::Vector3d j5_axis_torso =
            j5_axis_ref.squaredNorm() > 1.0e-6 ? (R_torso_ref * j5_axis_ref).normalized()
                                               : R_7_des_torso.col(2);
        const Eigen::Vector3d omega_non_axial =
            omega_7_des_torso - j5_axis_torso * j5_axis_torso.dot(omega_7_des_torso);
        const double non_axial_motion_speed =
            v_w_des_torso.norm() + 0.25 * omega_non_axial.norm();
        const double comfort_motion_gate =
            velocity_ik::wristMarginSmoothStep01((non_axial_motion_speed - 0.018) / 0.062);
        // Near-extension collinear J3/J5 redundancy resolution (true S62 J4 straightness!):
        // - Truly stationary (still_motion_gate -> 0): zero-velocity collinear damping prevents
        //   over-extension radial residuals on the 7 cm elbow crank from spinning J3/J5 oppositely,
        //   while immediately releasing on ANY voluntary wrist flip.
        // - Translating/tilting (comfort_motion_gate > 0): gently centers J5 away from +-87.5 deg stops.
        const double straightness = 1.0 - admission;
        if (rigid_input_ && straightness > 0.0) {
          const int j3 = armDecisionIndex(arm, 2);
          const int j5 = armDecisionIndex(arm, 4);
          const double s_sq = straightness * straightness;
          const double w_still = 8.0 * s_sq * (1.0 - still_motion_gate);
          if (w_still > 0.0) {
            h(j3, j3) += 2.0 * w_still;
            h(j5, j5) += 2.0 * w_still;
          }
          if (comfort_motion_gate > 0.0 && inc_motion_gate > 0.0) {
            const double s2 = s_sq * comfort_motion_gate * pivot_attenuation * inc_motion_gate;
            const double w_j5 = 0.035 * s2;
            const double v_j5 = std::clamp(-1.8 * bound_q(j5), -0.75, 0.75);
            h(j5, j5) += 2.0 * w_j5;
            g(j5) -= 2.0 * w_j5 * v_j5;
          }
        }
        // Exact 4-DOF Proximal Nullspace (n_prox in ker(J_{p,4}) x {0}^3):
        // - Zero wrist translation crosstalk (J_p4 * n_prox = 0)
        // - Zero J5/J6/J7 Hessian/gradient entries -> 100% immune to fast wrist flips, J5 braking,
        //   and end-stop saturation (no contradictory conflict, zero elbow twitch!)
        const double active_swivel_scale = pivot_attenuation * j5_margin_gate;
        const auto ns = velocity_ik::computeNullspaceSwivelCommand(
            arm_q, q_ergo, arm_sc, arm_slo, arm_shi, arm_null_dir, j_swivel_arm,
            state.valid, admission, psi_cur, psi_des, v_ff, side,
            sigma_admit, clearance_gate, comfort_motion_gate,
            pivot_attenuation, inc_motion_gate,
            wrist_margin, wrist_margin_settings_, cfg,
            &arm_prox_null_dir, active_swivel_scale);
        if (ns.valid) {
          if (ns.proximal_only) {
            // Strictly proximal 4x4 rank-1 cost on J1..J4 (EXACT ZERO coupling to J5/J6/J7!).
            for (int a = 0; a < 4; ++a) {
              const int ia = armDecisionIndex(arm, a);
              const double na_v = ns.n_prox_aligned(a);
              g(ia) -= (2.0 * ns.weight * ns.v_null) * na_v;
              for (int b = 0; b < 4; ++b) {
                h(ia, armDecisionIndex(arm, b)) += (2.0 * ns.weight) * na_v * ns.n_prox_aligned(b);
              }
            }
          } else {
            const Eigen::Matrix<double, kJointsPerArm, 1> n_unit = arm_null_dir.normalized();
            for (int a = 0; a < kJointsPerArm; ++a) {
              const int ia = armDecisionIndex(arm, a);
              const double na_v = n_unit(a);
              g(ia) -= (2.0 * ns.weight * ns.v_null) * na_v;
              for (int b = 0; b < kJointsPerArm; ++b) {
                h(ia, armDecisionIndex(arm, b)) += (2.0 * ns.weight) * na_v * n_unit(b);
              }
            }
          }
          return {psi_des, psi_cur, ns.weight};
        }
        return {psi_des, psi_cur, 0.0};
      }

      if (!state.valid) return {};
      psi_cur = state.psi;
      admission = state.admission;
      row = velocity_ik::stereoSewJacobian(
          e - s, w - s, side, state,
          frameTranslationJacobianRelative(elbow, torso_frame_name_) - js,
          frameTranslationJacobianRelative(wrist, torso_frame_name_) - js);
      for (int j = 4; j < kJointsPerArm; ++j) row(armDecisionIndex(arm, j)) = 0.0;

      const double err = wrist::wrappedAngle(psi_des - psi_cur);
      const double shaped_err = cfg.linear_error_sat_rad > 1.0e-6
          ? cfg.linear_error_sat_rad * std::tanh(err / cfg.linear_error_sat_rad)
          : std::sin(err);

      double v_comfort = 0.0;
      if (cfg.wrist_comfort_gain > 0.0) {
        Eigen::Matrix<double, kJointsPerArm, 1> arm_q, arm_sc, arm_slo, arm_shi, j_swivel_arm;
        for (int j = 0; j < kJointsPerArm; ++j) {
          const int idx = armDecisionIndex(arm, j);
          arm_q(j) = bound_q(idx);
          arm_sc(j) = joint_safe_center_(idx);
          arm_slo(j) = joint_safe_lower_(idx);
          arm_shi(j) = joint_safe_upper_(idx);
          j_swivel_arm(j) = row(idx);
        }
        const double sigma_admit = wrist_margin_settings_.enabled
            ? wrist_margin.sigma_admit
            : velocity_ik::wristMarginSmoothStep01((sigma_min - 0.015) / 0.030);
        const double hand_motion_speed =
            v_w_des_torso.norm() + 0.15 * omega_7_des_torso.norm();
        const double comfort_motion_gate =
            velocity_ik::wristMarginSmoothStep01((hand_motion_speed - 0.03) / 0.12);
        v_comfort = comfort_motion_gate * velocity_ik::continuousSwivelComfortVelocity(
            arm_q, arm_sc, arm_slo, arm_shi, arm_null_dir, j_swivel_arm,
            sigma_admit, clearance_gate, cfg);
      }
      v_natural = std::clamp(
          v_ff + cfg.gain * shaped_err + v_comfort,
          -cfg.max_speed_rad_s, cfg.max_speed_rad_s);
    } else {
      const double outward_rad = cfg.outward_deg * M_PI / 180.;
      const Eigen::Vector3d out_torso(0., side, 0.);
      const Eigen::Vector3d natural_dir =
          (std::cos(outward_rad) * down_torso + std::sin(outward_rad) * out_torso).normalized();
      const auto plane = wrist::elbowPlane(s, e, w, cfg.min_radius_m);
      const auto robot_angle = wrist::sewAngleWithReference(
          plane, natural_dir, cfg.min_radius_m, cfg.full_radius_m);
      psi_cur = robot_angle.angle;
      admission = robot_angle.admission;
      if (admission <= 0.) return {0., psi_cur, 0.};
      row = wrist::sewJacobianWithReference(
          e - s, w - s, natural_dir, plane, robot_angle,
          frameTranslationJacobianRelative(elbow, torso_frame_name_) - js,
          frameTranslationJacobianRelative(wrist, torso_frame_name_) - js);
      for (int j = 4; j < kJointsPerArm; ++j) row(armDecisionIndex(arm, j)) = 0.0;
      v_natural = std::clamp(
          -cfg.gain * std::sin(robot_angle.angle),
          -cfg.max_speed_rad_s, cfg.max_speed_rad_s);
    }

    const double weight = base_weight * admission * pivot_attenuation;
    if (weight <= 0.) return {psi_des, psi_cur, 0.};

    double v_swivel = v_natural;
    if (u_margin > 0.0 && wrist_margin_settings_.swivel_margin_weight > 0.0) {
      Eigen::Matrix<double, kJointsPerArm, 1> j_swivel_arm;
      for (int j = 0; j < kJointsPerArm; ++j) j_swivel_arm(j) = row(armDecisionIndex(arm, j));
      double v_margin = velocity_ik::swivelWristMarginVelocity(
          j_swivel_arm, wrist_margin, wrist_margin_settings_);
      // Never allow wrist-margin swivel push to tuck the elbow inward past min_swivel_deg.
      const double min_swivel_rad = cfg.min_swivel_deg * M_PI / 180.0;
      if (psi_cur <= min_swivel_rad && v_margin < 0.0) {
        v_margin = 0.0;
      }
      v_swivel = std::clamp(
          v_natural + u_margin * v_margin,
          -cfg.max_speed_rad_s, cfg.max_speed_rad_s);
    }
    v_swivel *= inc_motion_gate;
    h.noalias() += (2. * weight) * row.transpose() * row;
    g.noalias() -= (2. * weight * v_swivel) * row.transpose();
    return {psi_des, psi_cur, weight};
  }

  // Fast 7-DoF damped Levenberg-Marquardt joint solver for per-arm smooth joint-space startup &
  // absolute re-grip interpolation. Embeds natural outward elbow swivel and ergonomic posture prior
  // so the interpolated joint trajectory lands directly at the live 500 Hz IK's natural elbow equilibrium.
  bool solveRigidArmJointGoal(int arm, const TargetSnapshot& target,
                              const DecisionVector& kinematic_q,
                              const Vector7d& seed_arm, const Vector7d& current_arm,
                              int max_iters, Vector7d* out_q) {
    if (!armIsControlled(arm) || target.target_frame_mode == TargetFrameMode::kUnaligned) return false;
    const auto lower_bound = [&](int k) {
      const int i = armDecisionIndex(arm, k);
      return position_lower_[i] + position_limit_margin_ + boundary_brake_guard_;
    };
    const auto upper_bound = [&](int k) {
      const int i = armDecisionIndex(arm, k);
      double hi = position_upper_[i] - position_limit_margin_ - boundary_brake_guard_;
      if (k == 3 && elbow_extension_limit_enabled_) {
        hi = std::min(hi, -elbow_flex_margin_);
      }
      return hi;
    };
    DecisionVector q_work = kinematic_q;
    Vector7d q_pref = Vector7d::Zero();
    for (int k = 0; k < kJointsPerArm; ++k) {
      const int i = armDecisionIndex(arm, k);
      const double lo = lower_bound(k), hi = upper_bound(k);
      q_work(i) = std::clamp(seed_arm(k), lo, hi);
      const double nom = rigid_posture_target_enabled_ ? rigid_posture_target_(i) : joint_safe_center_(i);
      q_pref(k) = (k >= 4) ? std::clamp(0.70 * nom + 0.30 * current_arm(k), lo, hi)
                           : std::clamp(nom, lo, hi);
    }
    ArmTarget goal = target.arm.at(arm);
    shiftHandPoint(goal, arm, 1.0);
    const std::string& ref_name = handReferenceFrame(target);
    const auto& ref_frame = plant_->GetFrameByName(ref_name);
    const auto& torso_frame = plant_->GetFrameByName(torso_frame_name_);
    const double side = (arm == 0) ? 1.0 : -1.0;

    using M7 = Eigen::Matrix<double, kJointsPerArm, kJointsPerArm>;
    for (int iter = 0; iter < max_iters; ++iter) {
      setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, q_work);
      const auto tcp_pose =
          plant_->GetFrameByName(hand_frame_names_.at(arm)).CalcPose(*scratch_context_, ref_frame);
      Eigen::Vector3d actual_pt = tcp_pose.translation();
      if (usesWristPoint()) {
        const auto j7_pose =
            plant_->GetFrameByName(wrist_frame_names_.at(arm)).CalcPose(*scratch_context_, ref_frame);
        actual_pt = j7_pose.translation() + j7_pose.rotation().matrix() * wrist_points_[arm].from_j7;
      }
      const Eigen::Vector3d ep = goal.hand_position - actual_pt;
      const Eigen::Vector3d er = rotationLog(
          goal.hand_orientation.toRotationMatrix() * tcp_pose.rotation().matrix().transpose());
      const Matrix3x7d jp = selectArmColumns(
          usesWristPoint()
              ? frameTranslationJacobianRelativeInContext(
                    *scratch_context_, wrist_frame_names_.at(arm), ref_name, wrist_points_[arm].from_j7)
              : frameTranslationJacobianRelativeInContext(
                    *scratch_context_, hand_frame_names_.at(arm), ref_name),
          arm);
      const Matrix3x7d jr = selectArmColumns(
          frameAngularJacobianRelativeInContext(*scratch_context_, hand_frame_names_.at(arm), ref_name),
          arm);

      constexpr double kWp = 120.0;
      constexpr double kWr = 12.0;
      M7 H = kWp * jp.transpose() * jp + kWr * jr.transpose() * jr;
      Vector7d rhs = kWp * jp.transpose() * ep + kWr * jr.transpose() * er;

      if (natural_elbow_swivel_settings_.enabled && natural_elbow_swivel_settings_.use_stereographic) {
        const auto X_ref_torso = torso_frame.CalcPose(*scratch_context_, ref_frame);
        const Eigen::Matrix3d R_torso_ref = X_ref_torso.rotation().matrix().transpose();
        const Eigen::Matrix3d r_torso_world =
            torso_frame.CalcPoseInWorld(*scratch_context_).rotation().matrix();
        Eigen::Vector3d down_torso = r_torso_world.transpose() * Eigen::Vector3d(0., 0., -1.);
        down_torso.y() = 0.;
        const double dn = down_torso.norm();
        down_torso = dn > 1.e-6 ? (down_torso / dn).eval() : Eigen::Vector3d(0., 0., -1.);
        const Eigen::Vector3d s = plant_->GetFrameByName(shoulder_frame_names_.at(arm))
                                      .CalcPose(*scratch_context_, torso_frame).translation();
        const Eigen::Vector3d e = plant_->GetFrameByName(elbow_frame_names_.at(arm))
                                      .CalcPose(*scratch_context_, torso_frame).translation();
        const Eigen::Vector3d w = plant_->GetFrameByName(sew_wrist_frames_.at(arm))
                                      .CalcPose(*scratch_context_, torso_frame).translation();
        const auto state = velocity_ik::computeStereoSewState(
            s, e, w, down_torso, side,
            natural_elbow_swivel_settings_.min_radius_m,
            natural_elbow_swivel_settings_.full_radius_m);
        if (state.valid) {
          const auto js = selectArmColumns(
              frameTranslationJacobianRelativeInContext(
                  *scratch_context_, shoulder_frame_names_.at(arm), torso_frame_name_),
              arm);
          const auto je = selectArmColumns(
              frameTranslationJacobianRelativeInContext(
                  *scratch_context_, elbow_frame_names_.at(arm), torso_frame_name_),
              arm);
          const auto jw = selectArmColumns(
              frameTranslationJacobianRelativeInContext(
                  *scratch_context_, sew_wrist_frames_.at(arm), torso_frame_name_),
              arm);
          Eigen::Matrix<double, 1, kJointsPerArm> j_swivel =
              velocity_ik::stereoSewJacobian(e - s, w - s, side, state, je - js, jw - js);
          for (int k = 4; k < kJointsPerArm; ++k) j_swivel(k) = 0.0;
          const Eigen::Vector3d p_w_des_torso =
              R_torso_ref * (goal.hand_position - X_ref_torso.translation());
          const Eigen::Matrix3d R_7_des_torso =
              R_torso_ref * goal.hand_orientation.toRotationMatrix();
          const double psi_des = velocity_ik::desiredNaturalSwivelAngle(
              s, p_w_des_torso, R_7_des_torso, down_torso, side, natural_elbow_swivel_settings_);
          const double err_psi = wrist::wrappedAngle(psi_des - state.psi);
          const double w_sw = 1.2 * state.admission;
          H.noalias() += w_sw * j_swivel.transpose() * j_swivel;
          rhs.noalias() += (w_sw * err_psi) * j_swivel.transpose();
        }
      }

      for (int k = 0; k < kJointsPerArm; ++k) {
        const int i = armDecisionIndex(arm, k);
        const double wp = (k < 4) ? 0.08 : 0.03;
        H(k, k) += wp + 0.06;
        rhs(k) += wp * (q_pref(k) - q_work(i));
      }

      const Vector7d step = H.ldlt().solve(rhs);
      if (!step.allFinite()) return false;
      const double max_s = step.cwiseAbs().maxCoeff();
      const double scale = std::min(1.0, 0.14 / std::max(1.0e-12, max_s));
      for (int k = 0; k < kJointsPerArm; ++k) {
        const int i = armDecisionIndex(arm, k);
        q_work(i) = std::clamp(q_work(i) + scale * step(k), lower_bound(k), upper_bound(k));
      }
      if (scale * max_s < 1.0e-4) break;
    }
    for (int k = 0; k < kJointsPerArm; ++k) {
      (*out_q)(k) = q_work(armDecisionIndex(arm, k));
    }
    return out_q->allFinite();
  }

  DecisionVector kinematicReferenceQ() const {
    DecisionVector q = reference_q_;
    if (reachability_base_enabled_ && enable_base_motion_ && active_base_pose_initialized_) {
      q(baseDecisionIndex(0)) = active_base_pose_.x();
      q(baseDecisionIndex(1)) = active_base_pose_.y();
      q(baseDecisionIndex(2)) = active_base_pose_.z();
    }
    return q;
  }

  void seedRigidShaperFromReference(int arm, const TargetSnapshot& world_target, bool with_velocity) {
    setPlantDecisionPositions(kinematicReferenceQ());
    const std::string& ref_name = handReferenceFrame(world_target);
    const auto& ref_frame = plant_->GetFrameByName(ref_name);
    const auto pose = plant_->GetFrameByName(hand_frame_names_.at(arm)).CalcPose(*plant_context_, ref_frame);
    hand_reference_[arm].reset(actualHandPoint(arm, pose, ref_name));
    hand_rotation_reference_[arm].reset(Eigen::Quaterniond(pose.rotation().matrix()));
    if (with_velocity) {
      const DecisionJacobian3d jp = handTranslationJacobian(arm, ref_name);
      const DecisionJacobian3d jr = frameAngularJacobianRelative(hand_frame_names_.at(arm), ref_name);
      hand_reference_[arm].v = jp * reference_dq_;
      hand_rotation_reference_[arm].v = jr * reference_dq_;
      Eigen::Vector3d a_lin = jp * reference_ddq_;
      const double a_lin_n = a_lin.norm();
      if (a_lin_n > 40.0) a_lin *= (40.0 / a_lin_n);
      Eigen::Vector3d a_ang = jr * reference_ddq_;
      const double a_ang_n = a_ang.norm();
      if (a_ang_n > 120.0) a_ang *= (120.0 / a_ang_n);
      hand_reference_[arm].a = a_lin.allFinite() ? a_lin : Eigen::Vector3d::Zero();
      hand_rotation_reference_[arm].a = a_ang.allFinite() ? a_ang : Eigen::Vector3d::Zero();
    }
    rigid_coherent_state_[arm].seed(
        hand_reference_[arm].p, hand_rotation_reference_[arm].q,
        hand_reference_[arm].v, hand_rotation_reference_[arm].v);
    if (with_velocity) {
      // Warm-seed coherent filter activity from actual reference hand velocity so
      // handing off into live tracking while already moving never cold-drops bandwidth
      // to 0.65 Hz and snaps back to 10 Hz 20 ms later.
      const double vn = hand_reference_[arm].v.norm();
      const double wn = hand_rotation_reference_[arm].v.norm();
      const double p_den = std::max(1.0e-4, rigid_bandwidth_.coherent_speed_full - rigid_bandwidth_.coherent_speed_start);
      const double r_den = std::max(1.0e-4, rigid_bandwidth_.coherent_omega_full - rigid_bandwidth_.coherent_omega_start);
      rigid_coherent_state_[arm].pos_activity =
          smoothStep01((vn - rigid_bandwidth_.coherent_speed_start) / p_den);
      rigid_coherent_state_[arm].rot_activity =
          smoothStep01((wn - rigid_bandwidth_.coherent_omega_start) / r_den);
      if (rigid_bandwidth_.coherent_rot_resonance_guard_enabled) {
        const double sp_den = std::max(
            1.0e-4, rigid_bandwidth_.coherent_rot_speed_tier_full - rigid_bandwidth_.coherent_rot_speed_tier_start);
        rigid_coherent_state_[arm].rot_speed_env =
            smoothStep01((wn - rigid_bandwidth_.coherent_rot_speed_tier_start) / sp_den);
      }
    }
    rigid_shaper_held_[arm] = false;
  }

  void captureRigidIncrementalArmAnchor(int arm, const TargetSnapshot& world_target) {
    (void)world_target;
    auto& cl = rigid_inc_clutch_.at(arm);
    cl.cumulative_travel = 0.0;
    cl.motion_gate = 0.0;
    cl.hold_elapsed_s = 0.0;
    for (int k = 0; k < kJointsPerArm; ++k) {
      cl.posture_anchor(k) = reference_q_(armDecisionIndex(arm, k));
    }
    cl.swivel_offset = 0.0;
    if (natural_elbow_swivel_settings_.enabled && natural_elbow_swivel_settings_.use_stereographic) {
      const DecisionVector q_fk = kinematicReferenceQ();
      setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, q_fk);
      const auto& torso = plant_->GetFrameByName(torso_frame_name_);
      const Eigen::Matrix3d r_torso_world = torso.CalcPoseInWorld(*scratch_context_).rotation().matrix();
      const Eigen::Vector3d down_raw = r_torso_world.transpose() * Eigen::Vector3d(0., 0., -1.);
      Eigen::Vector3d down_torso(down_raw.x(), 0., down_raw.z());
      const double dn = down_torso.norm();
      down_torso = dn > 1.e-6 ? (down_torso / dn) : Eigen::Vector3d(0., 0., -1.);
      const Eigen::Vector3d s = plant_->GetFrameByName(shoulder_frame_names_[arm]).CalcPose(*scratch_context_, torso).translation();
      const Eigen::Vector3d e = plant_->GetFrameByName(elbow_frame_names_[arm]).CalcPose(*scratch_context_, torso).translation();
      const Eigen::Vector3d w = plant_->GetFrameByName(sew_wrist_frames_[arm]).CalcPose(*scratch_context_, torso).translation();
      const Eigen::Matrix3d r7 = plant_->GetFrameByName(hand_frame_names_[arm]).CalcPose(*scratch_context_, torso).rotation().matrix();
      const double side = arm == 0 ? 1.0 : -1.0;
      const auto st = velocity_ik::computeStereoSewState(
          s, e, w, down_torso, side,
          natural_elbow_swivel_settings_.min_radius_m,
          natural_elbow_swivel_settings_.full_radius_m);
      if (st.valid) {
        const double psi_des = velocity_ik::desiredNaturalSwivelAngle(
            s, w, r7, down_torso, side, natural_elbow_swivel_settings_);
        cl.swivel_offset = wrist::wrappedAngle(st.psi - psi_des);
      }
    }
    cl.anchored = true;
  }

  double trackingHandOrientationWeight() const {
    return hand_orientation_weight_;
  }

  bool calculateFullPoseTaskTerms(
      const TargetSnapshot& target, const DecisionVector& q, double ff_scale,
      double acquisition_blend, double input_budget,
      bool catchup_correction,
      DecisionMatrix* hessian, DecisionVector* gradient,
      DecisionMatrix* jacobian, DecisionVector* command,
      std::array<double, 6>* task_error,
      std::array<double, kArmCount>* sigma_min,
      std::array<double, kArmCount>* translation_sigma,
      std::array<std::array<double, 3>, kArmCount>* sew) {
    const DecisionVector zeros = DecisionVector::Zero(decisionDofCount());
    return calculateFullPoseTaskTerms(
        target, q, ff_scale, acquisition_blend, input_budget, catchup_correction,
        q, zeros, zeros, zeros, false,
        hessian, gradient, jacobian, command, task_error, sigma_min, translation_sigma, sew);
  }

  bool calculateFullPoseTaskTerms(
      const TargetSnapshot& target, const DecisionVector& q, double ff_scale,
      double acquisition_blend, double input_budget,
      bool catchup_correction,
      const DecisionVector& bound_q, const DecisionVector& reference_dq,
      const DecisionVector& lower, const DecisionVector& upper, bool box_valid,
      DecisionMatrix* hessian, DecisionVector* gradient,
      DecisionMatrix* jacobian, DecisionVector* command,
      std::array<double, 6>* task_error,
      std::array<double, kArmCount>* sigma_min,
      std::array<double, kArmCount>* translation_sigma,
      std::array<std::array<double, 3>, kArmCount>* sew,
      bool allow_waist_hand_coupling = false) {
    if (target.target_frame_mode==TargetFrameMode::kUnaligned) {
      return false;
    }
    const int arms = int(armIsControlled(0) && !target.arm_occluded_hold[0]) + int(armIsControlled(1) && !target.arm_occluded_hold[1]);
    jacobian->setZero(6 * arms, decisionDofCount());
    command->setZero(6 * arms);
    setPlantDecisionPositions(q);
    const auto& reference=handReferenceFrame(target);
    const auto& torso = plant_->GetFrameByName(reference);
    int row = 0;
    for (int arm = 0; arm < kArmCount; ++arm) {
      if (!armIsControlled(arm) || target.arm_occluded_hold[arm]) continue;
      const auto pose = plant_->GetFrameByName(hand_frame_names_.at(arm))
          .CalcPose(*plant_context_, torso);
      auto goal = target.arm.at(arm);
      const Eigen::Vector3d tcp_error = goal.hand_position - pose.translation();
      shiftHandPoint(goal, arm, 1.);
      const Eigen::Vector3d ep = goal.hand_position - actualHandPoint(arm, pose,reference);
      const Eigen::Vector3d er = rotationLog(
          goal.hand_orientation.toRotationMatrix() *
          pose.rotation().matrix().transpose());
      const DecisionJacobian3d jp = handTranslationJacobian(arm,reference);
      const DecisionJacobian3d jr = frameAngularJacobianRelative(
          hand_frame_names_.at(arm), reference);
      const auto budget_twist=[&](Eigen::Vector3d velocity,double slow) -> Eigen::Vector3d {
        const double norm=velocity.norm();
        const double cap=input_budget*((1.-acquisition_blend)*std::min(slow,norm)+acquisition_blend*norm);
        if (norm>cap && norm>1e-12) velocity*=cap/norm;
        return velocity;
      };
      const auto bounded_correction=[&](Eigen::Vector3d velocity,double cap) -> Eigen::Vector3d {
        if (catchup_correction && velocity.norm()>cap) velocity*=cap/velocity.norm();
        return velocity;
      };
      double elbow_near_ext_blend = 0.0;
      double ep_radial_for_unbuckle = 0.0;
      Eigen::Vector3d u_sw_ref = Eigen::Vector3d::UnitX();
      Eigen::Vector3d pos_fb = hand_position_gain_ * ep;
      if (rigid_input_ && elbow_extension_limit_enabled_ && target.worldAligned()) {
        const int j4_idx = armDecisionIndex(arm, 3);
        const double dq_ext = std::max(0.0, elbow_extension_limit_[arm] - bound_q(j4_idx));
        elbow_near_ext_blend = 1.0 - smoothStep01(dq_ext / 0.42);
        if (elbow_near_ext_blend > 0.0) {
          const Eigen::Vector3d p_s_ref =
              plant_->GetFrameByName(shoulder_frame_names_.at(arm)).CalcPose(*plant_context_, torso).translation();
          const Eigen::Vector3d sw_ref = actualHandPoint(arm, pose, reference) - p_s_ref;
          const double sw_norm = sw_ref.norm();
          if (sw_norm > 0.15) {
            u_sw_ref = sw_ref / sw_norm;
            ep_radial_for_unbuckle = u_sw_ref.dot(ep);
            // One-sided inward flexion bowstring clamp: leaves outward extension 100% unclamped
            // while preventing inward radial pullback from storing a snap impulse near straight arm.
            const double fb_rad = hand_position_gain_ * ep_radial_for_unbuckle;
            const double rad_cap = 0.18 + 0.55 * (1.0 - elbow_near_ext_blend);
            const double fb_rad_clamped = std::max(fb_rad, -rad_cap);
            pos_fb += (fb_rad_clamped - fb_rad) * u_sw_ref;
          } else {
            elbow_near_ext_blend = 0.0;
          }
        }
      }
      const Eigen::Vector3d pos_fb_bounded = bounded_correction(pos_fb, acquisition_linear_speed_);
      const Eigen::Vector3d vp = budget_twist(ff_scale * goal.hand_linear_ff + pos_fb_bounded, acquisition_linear_speed_);
      const Eigen::Vector3d vr = budget_twist(ff_scale * goal.hand_angular_ff + bounded_correction(hand_orientation_gain_ * er,acquisition_angular_speed_),acquisition_angular_speed_);
      DecisionJacobian3d jp_task = jp;
      DecisionJacobian3d jr_task = jr;
      Eigen::Vector3d vp_task = vp;
      Eigen::Vector3d vr_task = vr;
      if (reachability_base_enabled_ && target.worldAligned()) {
        for (int b = 0; b < kBaseDof; ++b) {
          const int idx = baseDecisionIndex(b);
          vp_task -= jp_task.col(idx) * reference_dq(idx);
          vr_task -= jr_task.col(idx) * reference_dq(idx);
          jp_task.col(idx).setZero();
          jr_task.col(idx).setZero();
        }
      }
      if (decouple_waist_from_hands_ && target.worldAligned() && !allow_waist_hand_coupling) {
        for (int j = 0; j < kLowerBodyDof; ++j) {
          const int idx = lowerBodyDecisionIndex(j);
          vp_task -= jp_task.col(idx) * reference_dq(idx);
          vr_task -= jr_task.col(idx) * reference_dq(idx);
          jp_task.col(idx).setZero();
          jr_task.col(idx).setZero();
        }
      }
      if (elbow_near_ext_blend > 0.0) {
        const int j4_idx = armDecisionIndex(arm, 3);
        const double jr4 = u_sw_ref.dot(jp_task.col(j4_idx));
        const Eigen::Vector3d vp_ff_arm = vp_task - pos_fb_bounded;
        const double vr_des = u_sw_ref.dot(vp_ff_arm) +
                              6.5 * std::clamp(ep_radial_for_unbuckle, -0.025, 0.0);
        if (vr_des < -0.008 && jr4 > 1.0e-4) {
          const double jr_eff = std::max(jr4, 0.072);
          const double dq4_unb = std::clamp(vr_des / jr_eff, -2.85, 0.0);
          const double w_unb = 2.2 * elbow_near_ext_blend * acquisition_blend;
          (*hessian)(j4_idx, j4_idx) += 2.0 * w_unb;
          (*gradient)(j4_idx) -= 2.0 * w_unb * dq4_unb;
        }
      }
      jacobian->block(row, 0, 3, decisionDofCount()) = jp_task;
      jacobian->block(row + 3, 0, 3, decisionDofCount()) = jr_task;
      command->segment<3>(row) = vp_task;
      velocity_ik::ForearmRollTask roll{vr_task};
      if (roll_settings_.enabled && box_valid) {
        const int j5 = armDecisionIndex(arm, 4);
        roll = velocity_ik::forearmRollTask(
            vr_task, jr_task.col(j5), lower(j5), upper(j5),
            lowerOutwardVelocityScale(bound_q(j5), j5),
            upperOutwardVelocityScale(bound_q(j5), j5),
            roll_settings_, jr_task * reference_dq, reference_dq(j5));
      }
      Matrix6x7d arm_jacobian;
      arm_jacobian.topRows<3>() = selectArmColumns(jp, arm);
      arm_jacobian.bottomRows<3>() =
          feasibility_characteristic_length_ * selectArmColumns(jr, arm);
      const Eigen::JacobiSVD<Matrix6x7d> arm_svd(arm_jacobian, Eigen::ComputeFullV);
      sigma_min->at(arm) = arm_svd.singularValues().minCoeff();
      const Eigen::Matrix<double, kJointsPerArm, 1> arm_null_dir = arm_svd.matrixV().col(6);
      // Exact 4-DOF proximal nullspace n_prox in ker(J_{p,4}) (3x4 SVD < 0.5 us):
      // zero wrist translation AND zero J5/J6/J7 coupling!
      const Eigen::Matrix<double, 3, 4> jp_prox4 = arm_jacobian.topLeftCorner<3, 4>();
      const Eigen::JacobiSVD<Eigen::Matrix<double, 3, 4>> prox_svd(jp_prox4, Eigen::ComputeFullV);
      const Eigen::Matrix<double, 4, 1> arm_prox_null_dir = prox_svd.matrixV().col(3);
      velocity_ik::WristMarginAllocationResult wrist_margin;
      if (wrist_margin_settings_.enabled) {
        Eigen::Matrix<double, kJointsPerArm, 1> arm_q, arm_sc, arm_slo, arm_shi;
        for (int j = 0; j < kJointsPerArm; ++j) {
          const int idx = armDecisionIndex(arm, j);
          arm_q(j) = bound_q(idx);
          arm_sc(j) = joint_safe_center_(idx);
          arm_slo(j) = joint_safe_lower_(idx);
          arm_shi(j) = joint_safe_upper_(idx);
        }
        const auto j5_col = jr.col(armDecisionIndex(arm, 4));
        const double j5_norm = j5_col.norm();
        const double non_axial_er = j5_norm > 1e-6
            ? (er - (j5_col / j5_norm) * ((j5_col / j5_norm).dot(er))).norm()
            : er.norm();
        wrist_margin = velocity_ik::computeWristMarginAllocation(
            arm_q, arm_sc, arm_slo, arm_shi, arm_null_dir,
            sigma_min->at(arm), non_axial_er, wrist_margin_settings_);
      }
      const auto j5_col_ref = jr.col(armDecisionIndex(arm, 4));
      const double j5_col_norm = j5_col_ref.norm();
      const Eigen::Vector3d j5_axis_ref =
          j5_col_norm > 1e-6 ? (j5_col_ref / j5_col_norm).eval() : Eigen::Vector3d::Zero();
      // Purely position-based C^1 smooth J5 margin gate (ZERO velocity sign-flip discontinuities!).
      // Equals 1.0 everywhere inside |q5| < ~72 deg; glides smoothly to 0.0 only in the final ~15 deg
      // before J5's +-87.5 deg physical end-stop so proximal assist hands over smoothly without twitching.
      const int j5_gate_idx = armDecisionIndex(arm, 4);
      const double m5_ratio = velocity_ik::wristMarginJointSafeRatio(
          bound_q(j5_gate_idx), joint_safe_center_(j5_gate_idx),
          joint_safe_lower_(j5_gate_idx), joint_safe_upper_(j5_gate_idx));
      const double j5_margin_gate = velocity_ik::wristMarginSmoothStep01((m5_ratio - 0.02) / 0.16);
      double pivot_attenuation = 1.0;
      if (roll_settings_.enabled &&
          (roll_settings_.wrist_pivot_proximal_weight > 0. ||
           roll_settings_.roll_catchup_j2_weight > 0.)) {
        if (j5_col_norm > 1e-6) {
          const Eigen::Vector3d& axis = j5_axis_ref;
          const double source_scale = ff_scale * input_budget * acquisition_blend;
          // goal.hand_linear_ff has already been shifted from TCP to the active
          // translation point (J7 + from_j7). Recover exact wrist-center speed.
          const Eigen::Vector3d wrist_to_point = usesWristPoint()
              ? Eigen::Vector3d((goal.hand_orientation * wrist_tools_[arm].orientation.conjugate()) *
                                wrist_points_[arm].from_j7)
              : Eigen::Vector3d::Zero();
          const Eigen::Vector3d elbow_err = goal.elbow_valid
              ? (goal.elbow_position -
                 plant_->GetFrameByName(elbow_frame_names_.at(arm))
                     .CalcPose(*plant_context_, torso).translation()).eval()
              : Eigen::Vector3d::Zero().eval();
          const Eigen::Vector3d elbow_ff = goal.elbow_valid
              ? Eigen::Vector3d(source_scale * goal.elbow_linear_ff)
              : Eigen::Vector3d::Zero().eval();
          auto weights = velocity_ik::proximalRollWeights(
              source_scale * goal.hand_linear_ff,
              source_scale * goal.hand_angular_ff,
              wrist_to_point, axis, hand_orientation_gain_ * axis.dot(er),
              roll_settings_, elbow_ff, elbow_err);
          const double proximal_roll_gate = wrist_margin.proximal_lock_scale * j5_margin_gate;
          weights.pivot *= proximal_roll_gate;
          weights.axial_pivot *= proximal_roll_gate;
          weights.shoulder_catchup *= proximal_roll_gate;
          for (int joint = 0; joint < 4; ++joint) {
            const int index = armDecisionIndex(arm, joint);
            const double projection = axis.dot(jr.col(index));
            // In stereographic wrist-coupled swivel mode, damp proximal joints ONLY during
            // axial J5 forearm rolls (weights.axial_pivot ~ fraction^2); never brake J1..J4
            // during non-axial wrist pitch/yaw tilts so elbow and hand move synchronously.
            const double cost = natural_elbow_swivel_settings_.use_stereographic
                ? weights.axial_pivot * (0.35 + 0.65 * projection * projection)
                : std::max(weights.pivot, weights.axial_pivot * projection * projection);
            (*hessian)(index, index) += 2. * cost;
          }
          const int shoulder_roll = armDecisionIndex(arm, 1);
          (*hessian)(shoulder_roll, shoulder_roll) += 2. * weights.shoulder_catchup;
          // Attenuate elbow swivel during pure axial J5 forearm rolls so shoulder/elbow stay
          // rock-steady inside J5's +-72 deg comfort zone, automatically restoring to 1.0 once
          // J5 approaches its +-87.5 deg stop (j5_limit_release -> 0) or during non-axial tilts.
          pivot_attenuation = natural_elbow_swivel_settings_.use_stereographic
              ? (1.0 / (1.0 + 2.0 * weights.axial_pivot))
              : (1.0 / (1.0 + weights.pivot + weights.axial_pivot));
        }
      }
      command->segment<3>(row + 3) = roll.velocity;
      addLeastSquaresCost(jp_task, vp_task, hand_position_weight_, hessian, gradient);
      const double orientation_weight = trackingHandOrientationWeight();
      if (roll.saturated) {
        if (roll_settings_.j5_allocation_weight > 0.) {
          const int j5 = armDecisionIndex(arm, 4);
          const double weight = roll_settings_.j5_allocation_weight * roll.activation *
              orientation_weight * feasibility_characteristic_length_ * feasibility_characteristic_length_;
          // Target the full requested J5 speed (clamped to velocity_limit_, NOT the 1-step
          // accel/jerk box): the QP hard box [effective_lower, effective_upper] enforces exact
          // position/vel/accel/jerk limits without creating a temporal_cost contraction deadlock.
          const double j5_target =
              std::clamp(roll.desired_joint_speed, -velocity_limit_(j5), velocity_limit_(j5));
          (*hessian)(j5, j5) += 2. * weight;
          (*gradient)(j5) -= 2. * weight * j5_target;
        }
        addLeastSquaresCost(
            feasibility_characteristic_length_ * (roll.sqrt_weight * jr_task),
            feasibility_characteristic_length_ * (roll.sqrt_weight * roll.velocity),
            orientation_weight, hessian, gradient);
      } else {
        addLeastSquaresCost(
            feasibility_characteristic_length_ * jr_task,
            feasibility_characteristic_length_ * vr_task,
            orientation_weight, hessian, gradient);
      }
      task_error->at(arm * 3) = tcp_error.norm();
      task_error->at(arm * 3 + 1) = er.norm();
      translation_sigma->at(arm) = Eigen::JacobiSVD<Matrix3x7d>(
          selectArmColumns(jp, arm)).singularValues().minCoeff();
      const bool incremental_rigid = rigid_input_ && rigid_teleop_mode_ == "incremental";
      if (incremental_rigid && !natural_elbow_swivel_settings_.enabled) {
        (*sew)[arm] = {0., 0., 0.};
      } else if (natural_elbow_swivel_settings_.enabled) {
        (*sew)[arm] = addNaturalElbowSwivelCost(
            arm, goal, ff_scale * input_budget * acquisition_blend,
            reference, bound_q, reference_dq, arm_null_dir, arm_prox_null_dir,
            sigma_min->at(arm), pivot_attenuation, j5_margin_gate,
            j5_axis_ref, wrist_margin, *hessian, *gradient);
      } else if (goal.elbow_valid) {
        const Eigen::Vector3d ee = goal.elbow_position -
            plant_->GetFrameByName(elbow_frame_names_.at(arm))
                .CalcPose(*plant_context_, torso).translation();
        task_error->at(arm * 3 + 2) = ee.norm();
        // Unlock starts at the ready pose while the operator's arm is already
        // raised. The elbow hint then lies behind the hand path and, at full
        // weight, tucks the elbow backward before the hand can move. Admit
        // the hint only as the hand closes; farther away the 6-D hand task
        // owns the motion.
        constexpr double kElbowHintFullMeters = 0.05;
        constexpr double kElbowHintZeroMeters = 0.20;
        const double elbow_admit = 1.0 - smoothStep01(
            (ep.norm() - kElbowHintFullMeters) /
            (kElbowHintZeroMeters - kElbowHintFullMeters));
        addLeastSquaresCost(
            frameTranslationJacobianRelative(elbow_frame_names_.at(arm), torso_frame_name_),
            budget_twist(ff_scale * goal.elbow_linear_ff + bounded_correction(elbow_position_gain_ * ee,acquisition_linear_speed_),acquisition_linear_speed_),
            elbowPositionWeight(target,arm) * elbow_admit, hessian, gradient);
      }
      row += 6;
    }
    return jacobian->array().isFinite().all() && command->array().isFinite().all();
  }

  double primaryRegularizationForArm(
      const std::array<double, kArmCount>& sigma_min, int arm) const {
    const double singularity_activation = std::clamp(
        (singularity_soft_threshold_ - sigma_min.at(arm)) /
            std::max(singularity_soft_threshold_ -
                         singularity_hard_threshold_,
                     1.0e-6),
        0.0, 1.0);

    const double increment =
        primary_regularization_max_weight_ - primary_regularization_weight_;
    return primary_regularization_weight_ + increment*singularity_activation*singularity_activation;
  }

  const velocity_ik::TemporalCost& trackingTemporalCost(int index, bool /*entry*/) const {
    return temporal_cost_[index];
  }

  bool calculatePositionVelocityBounds(
      const SolverRequest& request, bool apply_operational_envelope,
      DecisionVector* lower, DecisionVector* upper) const {
    *lower = -velocity_limit_;
    *upper = velocity_limit_;
    DecisionVector safe_lower = position_lower_.array() + position_limit_margin_;
    DecisionVector safe_upper = position_upper_.array() - position_limit_margin_;
    for (int i = 0; i < decisionDofCount(); ++i) {
      const bool base = isDecisionGroup(i, DofGroup::kBase);
      const bool lower_body = isDecisionGroup(i, DofGroup::kLowerBody);
      const int arm = dof_layout_.armForDecisionIndex(i);
      const bool held_arm = arm>=0 && (request.target.arm_hold || request.target.arm_occluded_hold[arm]);
      const bool held_waist = lower_body && request.target.worldAligned() &&
          (!request.target.torso_control_enabled || !request.target.body_intent.torso_valid ||
           (request.target.torso_position_hold && lowerBodyJointForDecisionIndex(i) < 3));
      if (base && (!enable_base_motion_ || (request.target.worldAligned() && !reachability_base_enabled_))) {
        // Fixed-base operation is an equality in every task/braking QP.
        // Root intent, recruitment and nullspace tasks cannot override it.
        (*lower)(i) = 0.0;
        (*upper)(i) = 0.0;
        continue;
      }
      if (lower_body) {
        const auto envelope = motion_capture_ik::whole_body_ik::readyJointEnvelope(
            position_lower_(i), position_upper_(i), preparation_position_(i),
            position_limit_margin_, boundary_brake_guard_);
        safe_lower(i) = envelope.lower;
        safe_upper(i) = envelope.upper;
      }
      double recruitment = 1.0;
      if (base) {
        recruitment = request.base_session_bounds_valid
            ? std::clamp(request.base_recruitment, 0.0, 1.0)
            : 0.0;
      } else if (held_waist) {
        recruitment=0.;
      } else if (lower_body) {
        recruitment = std::clamp(
            request.lower_joint_recruitment.at(
                lowerBodyJointForDecisionIndex(i)),
            0.0, 1.0);
      } else if (held_arm) {
        recruitment = 0.0;
      }
      if (recruitment >= 0.5) {
        const double limit = velocity_limit_(i);
        (*lower)(i) = -limit;
        (*upper)(i) = limit;
      } else {
        const double v0 = request.reference_dq(i);
        const double a_max = acceleration_limit_(i);
        const double braking_delta = a_max * request.cycle_dt;
        double braking_velocity = std::clamp(
            0.0, v0 - braking_delta, v0 + braking_delta);
        if (v0 * braking_velocity <= 0.0) {
          braking_velocity = 0.0;
        }
        double s_curve_velocity = braking_velocity;
        if (joint_jerk_enabled_ && !base &&
            joint_jerk_limits_(i) > 0.0 && std::isfinite(joint_jerk_limits_(i)) &&
            std::abs(v0) > 1.0e-9) {
          const double J = joint_jerk_limits_(i);
          const double dt = request.cycle_dt;
          const double a0 = request.reference_ddq(i);
          const double sgn = (v0 >= 0.0) ? 1.0 : -1.0;
          const double a_env = std::min(
              a_max, 0.5 * J * dt * (std::sqrt(1.0 + 8.0 * std::abs(v0) / (J * dt * dt)) - 1.0));
          const double a_lo = std::max(-a_max, a0 - J * dt);
          const double a_hi = std::min(a_max, a0 + J * dt);
          const double a_step = std::clamp(-sgn * a_env, a_lo, a_hi);
          s_curve_velocity = v0 + a_step * dt;
          if (v0 * s_curve_velocity <= 0.0) {
            const double v_j_lo = v0 + a_lo * dt;
            const double v_j_hi = v0 + a_hi * dt;
            s_curve_velocity = std::clamp(0.0, v_j_lo, v_j_hi);
          }
          s_curve_velocity = std::clamp(s_curve_velocity, -velocity_limit_(i), velocity_limit_(i));
        }
        double lo_b = std::min(braking_velocity, s_curve_velocity);
        double hi_b = std::max(braking_velocity, s_curve_velocity);
        if (arm >= 0 && !request.target.arm_hold &&
            (request.target.arm_release_hold.at(arm) || request.target.arm_occluded_hold.at(arm))) {
          // Voluntary Grip release / brief FOV hold: keep hard braking_velocity inside the box for
          // recursive safety feasibility while admitting comfortable 14/24 rad/s^2 soft deceleration.
          const int j_local = i - armDecisionIndex(arm, 0);
          const double a_soft = std::min(a_max, (j_local >= 4) ? 24.0 : 14.0);
          const double soft_delta = a_soft * request.cycle_dt;
          double soft_v = std::clamp(0.0, v0 - soft_delta, v0 + soft_delta);
          if (v0 * soft_v <= 0.0) soft_v = 0.0;
          lo_b = std::min(lo_b, soft_v);
          hi_b = std::max(hi_b, soft_v);
        }
        (*lower)(i) = lo_b;
        (*upper)(i) = hi_b;
      }

      if (base) {
        if (!request.base_session_bounds_valid) {
          continue;
        }
        const int base_dof = baseDofForDecisionIndex(i);
        safe_lower(i) = request.base_position_lower.at(base_dof) +
                        position_limit_margin_;
        safe_upper(i) = request.base_position_upper.at(base_dof) -
                        position_limit_margin_;
      }
      if (request.reference_q(i) < safe_lower(i)) {
        safe_lower(i) = base
            ? request.base_position_lower.at(
                  baseDofForDecisionIndex(i))
            : position_lower_(i);
      }
      if (request.reference_q(i) > safe_upper(i)) {
        safe_upper(i) = base
            ? request.base_position_upper.at(
                  baseDofForDecisionIndex(i))
            : position_upper_(i);
      }
      if ((base || lower_body || held_arm) && recruitment < 0.5) {
        // A certified QP can leave a boundary joint a few floating-point ulps
        // outside its endpoint. Do not turn that roundoff into an impossible
        // intersection with the exact brake/hold equality. Admit only a 1e-9
        // rad endpoint seam; material position violations still fail closed.
        const double endpoint = request.reference_q(i) + 0.5 * request.cycle_dt *
            (request.reference_dq(i) + (*lower)(i));
        if (safe_lower(i) > endpoint && safe_lower(i) - endpoint <= 1.0e-9)
          safe_lower(i) = endpoint;
        if (safe_upper(i) < endpoint && endpoint - safe_upper(i) <= 1.0e-9)
          safe_upper(i) = endpoint;
      }
      const double position_dq_lower =
          2.0 * (safe_lower(i) - request.reference_q(i)) / request.cycle_dt - request.reference_dq(i);
      const double position_dq_upper =
          2.0 * (safe_upper(i) - request.reference_q(i)) / request.cycle_dt - request.reference_dq(i);
      (*lower)(i) = std::max((*lower)(i), position_dq_lower);
      (*upper)(i) = std::min((*upper)(i), position_dq_upper);

      // The configured 80% envelope starts a per-joint soft region.  Only the
      // velocity farther toward that joint's physical limit is attenuated;
      // all other joints and the inward direction remain fully available.
      if (apply_operational_envelope &&
          feasibility_mode_ == FeasibilityMode::kActive && !base) {
        const int arm = dof_layout_.armForDecisionIndex(i);
        const bool decision_controlled = arm < 0 || armIsControlled(arm);
        if (decision_controlled) {
          const double lower_scale =
              lowerOutwardVelocityScale(request.reference_q(i), i);
          const double upper_scale =
              upperOutwardVelocityScale(request.reference_q(i), i);
          (*lower)(i) = std::max(
              (*lower)(i), -velocity_limit_(i) * lower_scale);
          (*upper)(i) = std::min(
              (*upper)(i), velocity_limit_(i) * upper_scale);
        }
      }
      if ((*lower)(i) > (*upper)(i) + 1.0e-10) {
        return false;
      }
    }
    return true;
  }

  HardBounds calculateHardBounds(const SolverRequest& request) const {
    HardBounds result;
    result.lower = DecisionVector::Zero(decisionDofCount());
    result.upper = DecisionVector::Zero(decisionDofCount());
    DecisionVector safety_lower;
    DecisionVector safety_upper;
    if (!calculatePositionVelocityBounds(
            request, false, &safety_lower, &safety_upper)) {
      return result;
    }

    DecisionVector physical_lower_position =
        position_lower_.array() + position_limit_margin_;
    DecisionVector physical_upper_position =
        position_upper_.array() - position_limit_margin_;
    for (int i = 0; i < decisionDofCount(); ++i) {
      const bool base = isDecisionGroup(i, DofGroup::kBase);
      double lower_stopping_guard = boundary_brake_guard_;
      double upper_stopping_guard = boundary_brake_guard_;
      if (isDecisionGroup(i, DofGroup::kLowerBody)) {
        const auto envelope = motion_capture_ik::whole_body_ik::readyJointEnvelope(
            position_lower_(i), position_upper_(i), preparation_position_(i),
            position_limit_margin_, boundary_brake_guard_);
        physical_lower_position(i) = envelope.lower;
        physical_upper_position(i) = envelope.upper;
        lower_stopping_guard = envelope.lower_stopping_guard;
        upper_stopping_guard = envelope.upper_stopping_guard;
      }
      if (base && request.base_session_bounds_valid) {
        const int base_dof = baseDofForDecisionIndex(i);
        physical_lower_position(i) =
            request.base_position_lower.at(base_dof) +
            position_limit_margin_;
        physical_upper_position(i) =
            request.base_position_upper.at(base_dof) -
            position_limit_margin_;
      }
      if (request.reference_q(i) < physical_lower_position(i)) {
        physical_lower_position(i) =
            base && request.base_session_bounds_valid
                ? request.base_position_lower.at(
                      baseDofForDecisionIndex(i))
                : position_lower_(i);
      }
      if (request.reference_q(i) > physical_upper_position(i)) {
        physical_upper_position(i) =
            base && request.base_session_bounds_valid
                ? request.base_position_upper.at(
                      baseDofForDecisionIndex(i))
                : position_upper_(i);
      }

      const int arm = dof_layout_.armForDecisionIndex(i);
      int arm_joint = -1;
      if (arm >= 0) {
        for (int joint = 0; joint < kJointsPerArm; ++joint) {
          if (armDecisionIndex(arm, joint) == i) {
            arm_joint = joint;
            break;
          }
        }
      }
      const double execution_delay = armBoundaryExecutionDelay(arm_joint);

      const auto tighten_to_position_envelope =
          [&](double lower_position, double upper_position,
              double lower_guard, double upper_guard) {
            // A held lower-body joint can retain a <=1e-9 rad endpoint
            // roundoff. On release, every trapezoid includes that initial
            // point, even when moving inward. Admit only the existing seam
            // in the segment check; endpoint and stopping-distance bounds
            // still require recovery and forbid any further outward motion.
            double segment_lower = lower_position;
            double segment_upper = upper_position;
            if (isDecisionGroup(i, DofGroup::kLowerBody)) {
              if (request.reference_q(i) < lower_position &&
                  lower_position - request.reference_q(i) <= 1.0e-9)
                segment_lower = request.reference_q(i);
              if (request.reference_q(i) > upper_position &&
                  request.reference_q(i) - upper_position <= 1.0e-9)
                segment_upper = request.reference_q(i);
            }
            const auto stopping_guard_for_velocity =
                [&](double next_velocity, double fixed_stopping_guard) {
                  // The delay reserve belongs to dq[k+1], not dq[k]. If a
                  // candidate accelerates toward a limit, accounting only for
                  // the old velocity makes the reserve jump on the next tick
                  // and destroys recursive feasibility.
                  if (separate_stopping_contract_) {
                    // The complete distance (including braking) is placed in
                    // this reserve. The legacy quadratic below is then zero.
                    return fixed_stopping_guard + velocity_ik::discreteStopDistance(
                        std::abs(next_velocity), execution_delay,
                        outward_acceleration_limit_(i), braking_limit_(i),
                        request.cycle_dt);
                  }
                  return fixed_stopping_guard +
                      execution_delay * std::abs(next_velocity) +
                      0.5 * acceleration_limit_(i) * execution_delay *
                          execution_delay;
                };
            const auto upper_state_is_stoppable =
                [&](double next_velocity) {
                  if (velocity_ik::trapezoidSegmentBounds(request.reference_q(i),
                          request.reference_dq(i), next_velocity,
                          request.cycle_dt).second > segment_upper + 1.0e-12)
                    return false;
                  if (next_velocity <= 0.0) {
                    return true;
                  }
                  const double next_position = request.reference_q(i) +
                      0.5 * request.cycle_dt *
                          (request.reference_dq(i) + next_velocity);
                  const double available_distance =
                      upper_position - next_position -
                      stopping_guard_for_velocity(next_velocity, upper_guard);
                  if (separate_stopping_contract_) return available_distance + 1.0e-12 >= 0.0;
                  return available_distance + 1.0e-12 >=
                      velocity_ik::discreteStopDistance(next_velocity, 0.0, 0.0,
                          std::max(acceleration_limit_(i), 1.0e-6), request.cycle_dt);
                };
            if (!upper_state_is_stoppable(safety_upper(i))) {
              double infeasible_upper = safety_upper(i);
              double feasible_lower = safety_lower(i);
              if (!upper_state_is_stoppable(feasible_lower)) {
                safety_upper(i) = feasible_lower;
              } else {
                feasible_lower = velocity_ik::certifiedUpperZeroSeed(
                    feasible_lower, infeasible_upper, upper_state_is_stoppable(0.0));
                for (int iteration = 0; iteration < 40; ++iteration) {
                  const double middle =
                      0.5 * (feasible_lower + infeasible_upper);
                  if (upper_state_is_stoppable(middle)) {
                    feasible_lower = middle;
                  } else {
                    infeasible_upper = middle;
                  }
                }
                safety_upper(i) = feasible_lower;
              }
            }
            const auto lower_state_is_stoppable =
                [&](double next_velocity) {
                  if (velocity_ik::trapezoidSegmentBounds(request.reference_q(i),
                          request.reference_dq(i), next_velocity,
                          request.cycle_dt).first < segment_lower - 1.0e-12)
                    return false;
                  if (next_velocity >= 0.0) {
                    return true;
                  }
                  const double next_position = request.reference_q(i) +
                      0.5 * request.cycle_dt *
                          (request.reference_dq(i) + next_velocity);
                  const double available_distance =
                      next_position - lower_position -
                      stopping_guard_for_velocity(next_velocity, lower_guard);
                  if (separate_stopping_contract_) return available_distance + 1.0e-12 >= 0.0;
                  return available_distance + 1.0e-12 >=
                      velocity_ik::discreteStopDistance(-next_velocity, 0.0, 0.0,
                          std::max(acceleration_limit_(i), 1.0e-6), request.cycle_dt);
                };
            if (!lower_state_is_stoppable(safety_lower(i))) {
              double infeasible_lower = safety_lower(i);
              double feasible_upper = safety_upper(i);
              if (!lower_state_is_stoppable(feasible_upper)) {
                safety_lower(i) = feasible_upper;
              } else {
                feasible_upper = velocity_ik::certifiedLowerZeroSeed(
                    infeasible_lower, feasible_upper, lower_state_is_stoppable(0.0));
                for (int iteration = 0; iteration < 40; ++iteration) {
                  const double middle =
                      0.5 * (infeasible_lower + feasible_upper);
                  if (lower_state_is_stoppable(middle)) {
                    feasible_upper = middle;
                  } else {
                    infeasible_lower = middle;
                  }
                }
                safety_lower(i) = feasible_upper;
              }
            }
          };

      // URDF bounds are the final non-negotiable guard. The per-candidate
      // delay reserve above changes only the feasible joint velocity; it does
      // not filter or rate-limit the Cartesian target.
      tighten_to_position_envelope(
          physical_lower_position(i), physical_upper_position(i),
          lower_stopping_guard, upper_stopping_guard);

      // The 80% envelope is deliberately absent here: it is a soft operating
      // preference, not a stopping boundary.  Predictive hard braking is tied
      // only to the guarded URDF interval above.
    }

    for (int i = 0; i < decisionDofCount(); ++i) {
      // This is the sole normal-path hard temporal constraint. It is imposed in
      // the same QP that allocates the Cartesian task, so a slow waist/base
      // joint cannot be clipped after the solver has chosen a task direction.
      const double acceleration = acceleration_limit_(i);
      const double velocity_delta = acceleration * request.cycle_dt;
      result.lower(i) = std::max(
          safety_lower(i), request.reference_dq(i) - velocity_delta);
      result.upper(i) = std::min(
          safety_upper(i), request.reference_dq(i) + velocity_delta);

      // A measured plant can enter the nominal stopping envelope between two
      // samples (tracking lag, contact or estimator latency).  In that state
      // rejecting the complete QP and latching a global fault is the least
      // safe response: it discards the only command that can point the joint
      // back inward.  Open only the minimum local emergency acceleration
      // interval needed to intersect the already-computed hard position and
      // velocity safety box.  The hard box still removes every outward
      // command, so this extra authority cannot be spent on Cartesian task
      // progress.
      if (result.lower(i) > result.upper(i)) {
        const double emergency_delta = emergency_acceleration_scale_ *
            acceleration_limit_(i) * request.cycle_dt;
        const double emergency_lower = std::max(
            safety_lower(i), request.reference_dq(i) - emergency_delta);
        const double emergency_upper = std::min(
            safety_upper(i), request.reference_dq(i) + emergency_delta);
        // At a stopping singleton, sampling/timestamp quantization can put
        // the two analytically identical interval edges a few 1e-5 rad/s
        // apart.  Accept only this scale-relative numerical seam and clamp it
        // back into the hard safety box; larger gaps remain a real fault.
        const double emergency_seam_tolerance =
            std::max(1.0e-10, 1.0e-3 * emergency_delta);
        if (emergency_lower <=
            emergency_upper + emergency_seam_tolerance) {
          const double seam_value = std::clamp(
              0.5 * (emergency_lower + emergency_upper),
              safety_lower(i), safety_upper(i));
          result.lower(i) = emergency_lower <= emergency_upper
              ? emergency_lower
              : seam_value;
          result.upper(i) = emergency_lower <= emergency_upper
              ? emergency_upper
              : seam_value;
          result.emergency_acceleration_used = true;
        }
      }

      // Measured/reference tracking is intentionally not fed back into this
      // normal-path feasible set.  The plant state is delayed relative to the
      // command; making it a moving q boundary makes the command chase its own
      // delayed response and can create wrist oscillation.  The solver owns one
      // trajectory state constrained by q/dq/ddq here.  A delay-aware output
      // watchdog independently brakes only a genuine sustained execution
      // failure.
      // At the stopping boundary the analytically tightened velocity and the
      // maximum one-cycle braking velocity describe the same singleton.  The
      // former is obtained by bisection, however, so their floating-point
      // representations can cross by a few ulps.  Treat that numerical seam
      // as the intended singleton instead of turning a healthy ACTIVE session
      // into a latched dynamic fault.
      const double interval_roundoff_tolerance = 1.0e-8 * std::max(
          {1.0, std::abs(result.lower(i)), std::abs(result.upper(i))});
      if (result.lower(i) > result.upper(i) &&
          result.lower(i) - result.upper(i) <=
              interval_roundoff_tolerance) {
        const double singleton =
            0.5 * (result.lower(i) + result.upper(i));
        result.lower(i) = singleton;
        result.upper(i) = singleton;
      }
      if (result.lower(i) > result.upper(i) + 1.0e-10) {
        ROS_ERROR_THROTTLE(
            1.0,
            "[VelocityIkShadow] dynamic interval empty at dof=%d (%s): "
            "q=%.9f dq=%.9f safety=[%.9f,%.9f] "
            "dynamic=[%.9f,%.9f]",
            i, dof_layout_.decisionSpec(i).name.c_str(),
            request.reference_q(i), request.reference_dq(i),
            safety_lower(i), safety_upper(i), result.lower(i),
            result.upper(i));
        return result;
      }
    }
    result.valid = true;
    return result;
  }

  bool solveGeneralQp(
      const SolverRequest& request,
      const DecisionMatrix& task_hessian,
      const DecisionVector& task_gradient,
      const DecisionVector& lower, const DecisionVector& upper,
      const DecisionMatrix& constraint_matrix,
      const DecisionVector& constraint_lower,
      const DecisionVector& constraint_upper,
      DecisionVector* solution, int* return_code) const {
    velocity_ik::WeightedQp::Stats stats;
    const bool valid = weighted_qp_.solve(task_hessian, task_gradient, lower, upper,
                              constraint_matrix, constraint_lower, constraint_upper,
                              solution, return_code, &stats);
    last_qp_finish_ns_=stats.end_ns;
#ifdef VELOCITY_IK_OFFLINE_TEST
    if (!valid && offline_first_qp_failure_.is_null()) {
      const auto vector=[](const auto& v) {
        return std::vector<double>(v.data(),v.data()+v.size());
      };
      const auto matrix=[](const auto& m) {
        nlohmann::json rows=nlohmann::json::array();
        for (int i=0;i<m.rows();++i) {
          std::vector<double> row(m.cols());
          for(int j=0;j<m.cols();++j) row[j]=m(i,j);
          rows.push_back(row);
        }
        return rows;
      };
      offline_first_qp_failure_={
        {"H",matrix(task_hessian)},{"g",vector(task_gradient)},
        {"A",matrix(constraint_matrix)},{"lower",vector(lower)},{"upper",vector(upper)},
        {"constraint_lower",vector(constraint_lower)},{"constraint_upper",vector(constraint_upper)},
        {"q",vector(request.reference_q)},{"dq",vector(request.reference_dq)},
        {"ddq",vector(request.reference_ddq)},{"dt",request.cycle_dt},
        {"sequence",request.base_reference_seq},
        {"return_code",*return_code},{"native_status",stats.native_status},
        {"acceptance_status",stats.acceptance_status},{"primal",stats.primal},
        {"dual",stats.dual},{"violation",stats.violation},
        {"stationarity",stats.stationarity},{"complementarity",stats.complementarity},
        {"iterations",stats.iterations},{"solution",vector(*solution)}};
    }
#else
    if (velocity_ik::diagnosticPhaseDue(diagnostic_tick_.load(std::memory_order_relaxed),
                                       envelope_diagnostics_stride_, 1) &&
        qp_stats_pub_.getNumSubscribers() > 0) {
    std_msgs::Float64MultiArray message;
    message.data={ros::Time::now().toSec(), double(task_gradient.size()), double(constraint_matrix.rows()),
                  double(*return_code), double(stats.native_status), double(stats.iterations),
                  stats.primal, stats.dual, stats.solve_us, stats.violation,
                  stats.stationarity, stats.complementarity};
    message.data.insert(message.data.end(),{stats.update_us,stats.check_us,stats.total_us,stats.begin_ns,stats.end_ns,double(stats.acceptance_status),stats.accepted?1.0:0.0});
    message.data.insert(message.data.end(),{stats.lock_wait_us,stats.prepare_us,
                                            stats.workspace_created?1.0:0.0});
    const auto publisher=qp_stats_pub_;
    diagnostics_.submit([publisher,message]{publisher.publish(message);});
    }
#endif
    return valid;
  }

  void controllerTargetQposCallback(const std_msgs::Float64MultiArray::ConstPtr& msg) {
    if (!msg || msg->data.size() != static_cast<size_t>((kLowerBodyDof + kDualArmDof))) return;
    Eigen::Matrix<double, (kLowerBodyDof + kDualArmDof), 1> q;
    for (int j = 0; j < (kLowerBodyDof + kDualArmDof); ++j) {
      if (!std::isfinite(msg->data[j])) return;
      q(j) = msg->data[j];
    }
    std::lock_guard<std::mutex> lock(controller_hold_q_mutex_);
    controller_hold_q_ = q;
    controller_hold_q_ns_ = velocity_ik_execution::executionSteadyNs();
    controller_hold_q_valid_ = true;
  }

  // Align initial standstill reference_q_ with the controller's active idle-hold setpoint
  // when they differ only by small static gravity/PD droop (<= 0.04 rad), eliminating the
  // single-tick wrist command jump on first authority grant.
  void alignReferenceWithControllerHold(DecisionVector* q) const {
    if (!q) return;
    Eigen::Matrix<double, (kLowerBodyDof + kDualArmDof), 1> hold_q;
    int64_t hold_ns = 0;
    bool valid = false;
    {
      std::lock_guard<std::mutex> lock(controller_hold_q_mutex_);
      hold_q = controller_hold_q_;
      hold_ns = controller_hold_q_ns_;
      valid = controller_hold_q_valid_;
    }
    if (!valid || hold_ns <= 0) return;
    const int64_t age_ns = velocity_ik_execution::executionSteadyNs() - hold_ns;
    if (age_ns < 0 || age_ns > 150'000'000LL) return;
    constexpr double kMaxStaticDroopAlignRad = 0.04;
    for (int j = 0; j < (kLowerBodyDof + kDualArmDof); ++j) {
      const int idx = kBaseDof + j;
      if (idx >= q->size()) break;
      const double candidate = hold_q(j);
      if (candidate >= position_lower_(idx) && candidate <= position_upper_(idx) &&
          std::abs(candidate - (*q)(idx)) <= kMaxStaticDroopAlignRad) {
        (*q)(idx) = candidate;
      }
    }
  }

  void resetReference(const DecisionVector& measured_q, const DecisionVector& measured_dq) {
    reference_q_ = measured_q.cwiseMax(position_lower_).cwiseMin(position_upper_);
    alignReferenceWithControllerHold(&reference_q_);
    session_posture_position_ = reference_q_;
    // The captured low posture is valid. ACTIVE body tracking has no spring
    // toward calibration/ready q; PREPARE alone commands that explicit pose.
    // Caller must have established short-window measured standstill. Raw
    // instantaneous encoder-speed noise is not a reason to reject that window.
    if (!measured_dq.array().isFinite().all() || !startup_readiness_.ready) {
      throw std::logic_error("resetReference requires measured standstill");
    }
    reference_dq_.setZero();
    reference_ddq_.setZero();
    reference_initialized_ = true;
    fallback_active_ = true;
    tracking_ramp_scale_ = 0.0;
    reference_history_.clear();
  }

  void recordReferenceHistory(const ros::WallTime& stamp) {
    if (!reference_initialized_ ||
        reference_q_.size() != decisionDofCount() ||
        !reference_q_.array().isFinite().all()) {
      reference_history_.clear();
      return;
    }
    reference_history_.push_back({stamp, reference_q_});
    const double maximum_age = std::max(
        0.20, reference_tracking_delay_compensation_ +
                  reference_tracking_delay_window_ + 0.05);
    while (!reference_history_.empty() &&
           (stamp - reference_history_.front().stamp).toSec() > maximum_age) {
      reference_history_.pop_front();
    }
  }

  bool referenceHistoryReady(const ros::WallTime& now) const {
    if (reference_history_.empty()) {
      return false;
    }
    const double maximum_delay = std::min(
        0.15, reference_tracking_delay_compensation_ +
                  reference_tracking_delay_window_);
    return (now - reference_history_.front().stamp).toSec() >= maximum_delay;
  }

  double minimumDelayedReferenceError(
      const ros::WallTime& now, int index, double measured_position,
      double* matched_q = nullptr, double* matched_wall_s = nullptr) const {
    if (matched_q) *matched_q = std::numeric_limits<double>::quiet_NaN();
    if (matched_wall_s) *matched_wall_s = std::numeric_limits<double>::quiet_NaN();
    const double minimum_delay = std::max(
        0.0, reference_tracking_delay_compensation_ -
                 reference_tracking_delay_window_);
    const double maximum_delay = std::min(
        0.15, reference_tracking_delay_compensation_ +
                  reference_tracking_delay_window_);
    double minimum_error = std::numeric_limits<double>::infinity();
    for (auto iterator = reference_history_.rbegin();
         iterator != reference_history_.rend(); ++iterator) {
      const double age = (now - iterator->stamp).toSec();
      if (age + 1.0e-9 < minimum_delay) {
        continue;
      }
      if (age > maximum_delay + 1.0e-9) {
        break;
      }
      if (iterator->q.size() == decisionDofCount() &&
          std::isfinite(iterator->q(index))) {
        if (std::abs(iterator->q(index) - measured_position) < minimum_error) {
          if (matched_q) *matched_q = iterator->q(index);
          if (matched_wall_s) *matched_wall_s = iterator->stamp.toSec();
        }
        minimum_error = std::min(
            minimum_error,
            std::abs(iterator->q(index) - measured_position));
      }
    }
    return minimum_error;
  }

  velocity_ik::OperatingJoint operatingJoint(const SolverRequest& request, int i) const {
    velocity_ik::OperatingJoint p;
    p.q = request.reference_q(i); p.v = request.reference_dq(i); p.dt = request.cycle_dt;
    p.lower = position_lower_(i) + position_limit_margin_;
    p.upper = position_upper_(i) - position_limit_margin_;
    p.lower_guard = p.upper_guard = boundary_brake_guard_;
    if (isDecisionGroup(i, DofGroup::kLowerBody)) {
      const auto ready = motion_capture_ik::whole_body_ik::readyJointEnvelope(
          position_lower_(i), position_upper_(i), preparation_position_(i),
          position_limit_margin_, boundary_brake_guard_);
      p.lower = ready.lower; p.upper = ready.upper;
      p.lower_guard = ready.lower_stopping_guard; p.upper_guard = ready.upper_stopping_guard;
      p.lower_comfort = preparation_position_(i) > position_lower_(i) +
          position_limit_margin_ + boundary_brake_guard_;
      p.upper_comfort = preparation_position_(i) < position_upper_(i) -
          position_limit_margin_ - boundary_brake_guard_;
    }
    // Exactly the same recovery envelope and delay contract as hard bounds.
    if (p.q < p.lower) p.lower = position_lower_(i);
    if (p.q > p.upper) p.upper = position_upper_(i);
    const int arm = dof_layout_.armForDecisionIndex(i);
    if (arm >= 0) {
      for (int joint = 0; joint < kJointsPerArm; ++joint)
        if (armDecisionIndex(arm, joint) == i)
          p.delay = armBoundaryExecutionDelay(joint);
    }
    p.vmax = velocity_limit_(i); p.acceleration = acceleration_limit_(i);
    p.braking = braking_limit_(i); p.outward = outward_acceleration_limit_(i);
    p.separate_stop = separate_stopping_contract_;
    if(!isDecisionGroup(i, DofGroup::kBase) && joint_jerk_enabled_ && joint_jerk_limits_(i) > 0.0) {
      p.current_acceleration=request.reference_ddq(i);
      p.jerk=joint_jerk_limits_(i);
    }
    p.extra_position = operating_extra_position_(i); p.extra_time = operating_extra_time_(i);
    if (wrist_v1_.enabled && !request.arm_entry && arm >= 0 && armIsControlled(arm) &&
        i >= armDecisionIndex(arm, 4)) {
      p.scaleExtraReserve(wrist_v1_.wrist_extra_reserve_scale);
    }
    p.lower_scale = lowerOutwardVelocityScale(p.q, i);
    p.upper_scale = upperOutwardVelocityScale(p.q, i);
    return p;
  }

  // Bound attribution is geometric, NOT a claim about a nonzero QP dual.
  int hardBoundReason(const HardBounds& h, const SolverRequest& r, int i, bool upper) const {
    const double edge = upper ? h.upper(i) : h.lower(i);
    const auto near = [edge](double x) { return std::abs(edge - x) <= 2.e-8; };
    int bits = near(upper ? velocity_limit_(i) : -velocity_limit_(i)) ? 1 : 0;
    const double pv = upper ? h.position_velocity_upper(i) : h.position_velocity_lower(i);
    const double stop = upper ? h.stopping_upper(i) : h.stopping_lower(i);
    if (near(pv) && std::abs(pv) < velocity_limit_(i) - 2.e-8) bits |= 2;
    if (near(stop) && std::abs(stop - pv) > 2.e-8) bits |= 4;
    if (near(r.reference_dq(i) + (upper ? 1. : -1.) * acceleration_limit_(i) * r.cycle_dt)) bits |= 8;
    if (std::abs(edge - r.reference_dq(i)) > acceleration_limit_(i) * r.cycle_dt + 2.e-8) bits |= 16;
    return bits;
  }

  // Legacy mode-2 joint interpolation: start at the executing arm reference,
  // keep updating the endpoint, and use one progress value for both arms.
  // Only a new follow operation captures a start; ordinary VR frames do not.

  SolverCandidate solveRequest(const SolverRequest& request) {
    velocity_ik::runtime_probe::point(41);
    const auto start = std::chrono::steady_clock::now();
    SolverCandidate candidate;
    const int n = decisionDofCount();
    candidate.task_dq = candidate.primary_dq = candidate.secondary_dq = DecisionVector::Zero(n);
    candidate.base_reference_seq = request.base_reference_seq;
    // This candidate identity is also used at publication after adoption.
    candidate.diagnostics_due = velocity_ik::diagnosticPhaseDue(request.diagnostic_tick, envelope_diagnostics_stride_, 1);
    candidate.jerk_diagnostics_due = velocity_ik::diagnosticPhaseDue(request.diagnostic_tick, envelope_diagnostics_stride_, 2);
    candidate.session_id = request.target.session_id;
    candidate.generation = request.target.generation;
    candidate.target_seq = request.target.sequence;
    candidate.solver_lower_joint_recruitment = request.lower_joint_recruitment;
    candidate.solver_lower_body_recruitment = request.lower_body_recruitment;
    candidate.solver_base_recruitment = 0.0;
    candidate.position_task_weight_scale.fill(1.0);
    candidate.orientation_task_scale.fill(0.0);
    candidate.translation_task_scale.fill(0.0);
    candidate.secondary_return_code = 0;  // No secondary QP exists.
    candidate.return_code = -1002;
    if (request.tracking) {
      DecisionMatrix h = DecisionMatrix::Zero(n, n);
      DecisionVector g = DecisionVector::Zero(n);
      DecisionMatrix hands_j, body_j;
      DecisionVector hands_v, body_v;
      const double ff_scale = 1.0;
      DecisionVector kinematic_q = request.reference_q;
      if (request.use_kinematic_base_pose) {
        kinematic_q(baseDecisionIndex(0)) = request.kinematic_base_pose.x();
        kinematic_q(baseDecisionIndex(1)) = request.kinematic_base_pose.y();
        kinematic_q(baseDecisionIndex(2)) = request.kinematic_base_pose.z();
      }
      const auto bounds_begin = std::chrono::steady_clock::now();
      velocity_ik::runtime_probe::point(43);
      const HardBounds bounds = calculateHardBounds(request);
      candidate.emergency_acceleration_used = bounds.emergency_acceleration_used;
      DecisionVector effective_lower = bounds.lower, effective_upper = bounds.upper;
      // Hard physical bounds take precedence. Preserve every feasible jerk
      // interval BEFORE applying comfort, acquisition or input preferences.
      std::vector<velocity_ik::JointJerkInterval> hard_jerk(n);
      bool jerk_valid = true;
      candidate.joint_jerk_active = joint_jerk_enabled_;
      if (bounds.valid && candidate.joint_jerk_active) {
        for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          const int i = lowerBodyDecisionIndex(joint);
          if (joint_jerk_limits_(i) <= 0.0) continue;
          hard_jerk[i] = velocity_ik::jointJerkInterval(
              bounds.lower(i), bounds.upper(i),
              request.reference_dq(i), request.reference_ddq(i),
              request.cycle_dt, joint_jerk_limits_(i));
          jerk_valid &= hard_jerk[i].valid;
          if (hard_jerk[i].valid) {
            effective_lower(i) = hard_jerk[i].lower;
            effective_upper(i) = hard_jerk[i].upper;
          }
        }
        for (int arm=0; arm<kArmCount; ++arm) {
          if (!armIsControlled(arm)) continue;
          for (int joint=0; joint<kJointsPerArm; ++joint) {
            const int i=armDecisionIndex(arm,joint);
            hard_jerk[i]=velocity_ik::jointJerkInterval(bounds.lower(i),bounds.upper(i),
                request.reference_dq(i),request.reference_ddq(i),request.cycle_dt,
                joint_jerk_limits_(i));
            jerk_valid &= hard_jerk[i].valid;
            if (hard_jerk[i].valid) {
              effective_lower(i)=hard_jerk[i].lower;
              effective_upper(i)=hard_jerk[i].upper;
            }
          }
        }
      }
      std::vector<velocity_ik::OperatingInterval> operating;
      bool operating_valid = jerk_valid;
      if (bounds.valid && operating_envelope_enabled_) {
        operating.resize(n);
        for (int i = 0; i < n; ++i) {
          if (isDecisionGroup(i, DofGroup::kBase)) {
            operating[i] = velocity_ik::feasibleOperatingInterval(bounds.lower(i), bounds.upper(i),
                                                                 bounds.lower(i), bounds.upper(i));
            continue;
          }
          operating[i] = velocity_ik::operatingInterval(operatingJoint(request, i), effective_lower(i), effective_upper(i));
          if (operating_envelope_enabled_) {
            operating_valid &= operating[i].valid;
            effective_lower(i) = operating[i].lower;
            effective_upper(i) = operating[i].upper;
          }
        }
      }
      if (bounds.valid && operating_valid && jerk_valid) {
        // C1 piecewise linear-quadratic soft landing for lower-body sagittal joints approaching
        // exact physical stops (knee=0, leg=0, waist_pitch=0, plus opposite ends): drives BOTH
        // dq->0 and ddq->0 smoothly (peak decel 0.55*a_brake, peak jerk <= 26 rad/s^3) right onto
        // exact boundary without losing reachability or triggering 71 Hz hard-stop <-> joint_jerk chatter!
        auto softLandingSpeed = [](double dist, double a_soft, double k_arr) -> double {
          if (dist <= 0.0) return 0.0;
          const double d1 = a_soft / (k_arr * k_arr);
          if (dist <= d1) return k_arr * dist;
          return std::sqrt(2.0 * a_soft * (dist - 0.5 * d1));
        };
        // Elevation-adaptive sagittal envelope (100% unchanged when folded, bow_manifold_gate==1):
        // When the folding arm is raised (elev_u -> 1), knee reflected inertia rises to ~106 kg*m^2
        // and aggressive folded-mode accel (2.35/2.60/3.40 rad/s^2) slams knee into its 668 Nm peak
        // torque wall, slingshotting into a 1.75 Hz limit cycle. Smoothly tightening sagittal caps
        // keeps knee torque < 320 Nm (< 50% peak) while leaving waist_yaw 100% untouched.
        const double elev_u = std::clamp(1.0 - request.bow_manifold_gate, 0.0, 1.0);
        constexpr std::array<double, 3> kElevVelCaps{{0.52, 0.68, 1.10}};
        constexpr std::array<double, 3> kElevAccCaps{{1.15, 1.40, 2.00}};
        for (int j = 0; j < 3; ++j) {
          const int i = lowerBodyDecisionIndex(j);
          const auto p = operatingJoint(request, i);
          double v_eff = p.vmax;
          double a_eff = p.braking;
          if (elev_u > 1.0e-4) {
            v_eff = p.vmax + elev_u * (std::min(p.vmax, kElevVelCaps[j]) - p.vmax);
            const double a_lim = p.acceleration + elev_u * (std::min(p.acceleration, kElevAccCaps[j]) - p.acceleration);
            a_eff = p.braking + elev_u * (std::min(p.braking, kElevAccCaps[j]) - p.braking);
            const double v_cur = request.reference_dq(i);
            const double a_cur = request.reference_ddq(i);
            const double j_lim = std::min(55.0, (joint_jerk_enabled_ && joint_jerk_limits_(i) > 0.0)
                                                    ? joint_jerk_limits_(i)
                                                    : 55.0);
            // Zero-containing C1 jerk-bounded flare into +-v_eff & +-a_lim (never forces continued accel!):
            const double dv_hi = std::max(0.0, v_eff - v_cur);
            const double dv_lo = std::max(0.0, v_cur + v_eff);
            const double a_cap_hi = std::min(a_lim, std::sqrt(2.0 * j_lim * dv_hi));
            const double a_cap_lo = std::min(a_lim, std::sqrt(2.0 * j_lim * dv_lo));
            const double a_hi = (v_cur > v_eff)
                ? -std::min(a_lim, (v_cur - v_eff) / request.cycle_dt)
                : ((a_cur > a_cap_hi) ? std::max(a_cap_hi, a_cur - j_lim * request.cycle_dt) : a_cap_hi);
            const double a_lo = (v_cur < -v_eff)
                ?  std::min(a_lim, (-v_eff - v_cur) / request.cycle_dt)
                : ((a_cur < -a_cap_lo) ? std::min(-a_cap_lo, a_cur + j_lim * request.cycle_dt) : -a_cap_lo);
            const double v_lo_j = v_cur + a_lo * request.cycle_dt;
            const double v_hi_j = v_cur + a_hi * request.cycle_dt;
            const auto elev_box = velocity_ik::feasibleOperatingInterval(
                effective_lower(i), effective_upper(i),
                std::min(v_lo_j, v_hi_j), std::max(v_lo_j, v_hi_j));
            if (elev_box.valid) {
              effective_lower(i) = elev_box.lower;
              effective_upper(i) = elev_box.upper;
            }
          }
          const double a_soft = std::max(0.25, 0.55 * a_eff);
          constexpr double kArr = 14.0;
          const double d_lo = std::max(0.0, p.q - (p.lower + p.lower_guard));
          const double d_hi = std::max(0.0, (p.upper - p.upper_guard) - p.q);
          const double soft_lo = -std::min(v_eff, softLandingSpeed(d_lo, a_soft, kArr));
          const double soft_hi =  std::min(v_eff, softLandingSpeed(d_hi, a_soft, kArr));
          const auto landed = velocity_ik::feasibleOperatingInterval(
              effective_lower(i), effective_upper(i), soft_lo, soft_hi);
          if (landed.valid) {
            effective_lower(i) = landed.lower;
            effective_upper(i) = landed.upper;
          }
        }
        // Closed-loop 14-DoF predictive outward execution guard (RIGID_WORLD_6D):
        // Prevents IK reference windup & obstacle-release slingshot across all 7 joints per arm
        // (PA81 J1, PA72 J2/J4, PA60 J3, PA43 J5/J6/J7) during box contact, body collision, or violent
        // reversals; 100% inactive inside normal voluntary tracking envelopes.
        if (rigid_input_ && request.measured_state_valid &&
            !request.arm_entry && !request.target.arm_hold &&
            request.measured_q.size() == n && request.measured_dq.size() == n &&
            request.measured_q.allFinite() && request.measured_dq.allFinite()) {
          constexpr double kHorizonSec = 0.035;
          for (int arm = 0; arm < kArmCount; ++arm) {
            if (!armIsControlled(arm) || request.target.arm_release_hold.at(arm) ||
                request.target.arm_occluded_hold.at(arm)) continue;
            for (int j = 0; j < kJointsPerArm; ++j) {
              if (j != 2 && !arm_closed_loop_leash_enabled_) continue;
              double pred_time = 0.025;
              double onset_rad = 0.082;  // 4.7 deg (PA81/PA72 J1, J2, J4)
              double tube_rad = 0.106;   // 6.07 deg (keeps discrete windup strictly <= 6.5 deg)
              if (j == 2) {
                pred_time = 0.030;
                onset_rad = 0.052;       // 3.0 deg (PA60 J3)
                tube_rad = 0.068;        // 3.9 deg
              } else if (j >= 4) {
                pred_time = 0.018;
                onset_rad = 0.180;       // 10.3 deg (PA43 J5, J6, J7: 100% transparent to 7-9 rad/s flicks)
                tube_rad = 0.218;        // 12.5 deg (keeps discrete windup strictly <= 13.8 deg)
              }
              const int i = armDecisionIndex(arm, j);
              const double e = request.reference_q(i) - request.measured_q(i);
              const double ve = request.reference_dq(i) - request.measured_dq(i);
              const double e_pred = e + pred_time * ve;
              if (e > onset_rad || e_pred > onset_rad) {
                const double v_hi = std::max(0.0, request.measured_dq(i) + (tube_rad - e) / kHorizonSec);
                effective_upper(i) = std::clamp(v_hi, effective_lower(i), effective_upper(i));
              } else if (e < -onset_rad || e_pred < -onset_rad) {
                const double v_lo = std::min(0.0, request.measured_dq(i) + (-tube_rad - e) / kHorizonSec);
                effective_lower(i) = std::clamp(v_lo, effective_lower(i), effective_upper(i));
              }
            }
          }
        }
      }
      if (request.target.worldAligned() && bounds.valid && operating_valid) {
        for (int a=0;a<2;++a) if (request.target.arm_entry_until_ns[a]>request.target.receive_monotonic_ns) {
          for (int j=0;j<kJointsPerArm;++j) {
            const int i=armDecisionIndex(a,j);
            const auto entry=velocity_ik::feasibleOperatingInterval(effective_lower[i],effective_upper[i],-entry_speed_,entry_speed_);
            effective_lower[i]=entry.lower; effective_upper[i]=entry.upper;
          }
        }
      }
      if (bounds.valid && operating_valid && request.measured_state_valid &&
          lower_reference_elastic_leash_rad_ > 0.0 && !lower_tracking_fault_hold_enabled_) {
        // C1 predictive horizon soft leash on lower-body joints: smoothly converges reference_dq
        // toward measured_dq as lead approaches leash (instead of bang-bang clamping to 0.0),
        // eliminating sawtooth waist yaw/squat torque chatter while never freezing upper-body arms.
        constexpr double kLowerPredSec = 0.030;
        constexpr double kLowerHorizonSec = 0.050;
        const double leash = lower_reference_elastic_leash_rad_;
        const double onset = 0.78 * leash;
        for (int j = 0; j < kLowerBodyDof; ++j) {
          const int i = lowerBodyDecisionIndex(j);
          const double lead = request.reference_q(i) - request.measured_q(i);
          const double v_meas =
              (request.measured_dq.size() > i && std::isfinite(request.measured_dq(i)))
                  ? request.measured_dq(i)
                  : 0.0;
          const double ve = request.reference_dq(i) - v_meas;
          const double lead_pred = lead + kLowerPredSec * ve;
          if (lead > onset || lead_pred > onset) {
            const double v_hi = std::max(0.0, v_meas + (leash - lead) / kLowerHorizonSec);
            effective_upper(i) = std::clamp(v_hi, effective_lower(i), effective_upper(i));
          } else if (lead < -onset || lead_pred < -onset) {
            const double v_lo = std::min(0.0, v_meas + (-leash - lead) / kLowerHorizonSec);
            effective_lower(i) = std::clamp(v_lo, effective_lower(i), effective_upper(i));
          }
        }
      }
      const bool restricted=request.acquisition_blend<1. || request.input_budget<1.;
      if (bounds.valid && operating_valid && restricted) {
        // Intersect behavioral budgets inside the QP. Always retain the
        // current hard-domain braking endpoint: lowering a budget at speed
        // must not demand an impossible instantaneous velocity change.
        const double blend=std::clamp(request.acquisition_blend,0.,1.);
        for (int i=0;i<n;++i) {
          if (isDecisionGroup(i,DofGroup::kBase)) continue;
          const double cap=request.input_budget*((1.-blend)*std::min(velocity_limit_(i),request.arm_entry && dof_layout_.armForDecisionIndex(i)>=0 ? entry_speed_ : acquisition_joint_speed_)+blend*velocity_limit_(i));
          const auto speed=velocity_ik::feasibleOperatingInterval(effective_lower(i),effective_upper(i),-cap,cap);
          const double accel=(1.-blend)*std::min(acceleration_limit_(i),acquisition_acceleration_)+blend*acceleration_limit_(i);
          const auto rate=velocity_ik::feasibleOperatingInterval(speed.lower,speed.upper,
              request.reference_dq(i)-accel*request.cycle_dt,
              request.reference_dq(i)+accel*request.cycle_dt);
          operating_valid &= speed.valid && rate.valid;
          effective_lower(i)=rate.lower; effective_upper(i)=rate.upper;
          candidate.continuity_relaxation=std::max(candidate.continuity_relaxation,
              std::max({speed.lower_relaxation,speed.upper_relaxation,rate.lower_relaxation,rate.upper_relaxation}));
        }
        // No all-joint worst-case Jacobian shrink: that budget reduced actual
        // hardware motion to ~0.02 rad/s and coupled both hands unnecessarily.
        // Initial offset correction is bounded in the task; each joint keeps
        // its own feasible velocity/acceleration budget and all hard guards.
      }
      if (rigid_input_ && rigid_teleop_mode_ != "incremental" && bounds.valid && operating_valid) {
        // C2 smooth acceleration/velocity envelope during absolute-mode joint entry and
        // for 0.35 s after handing off to live Cartesian tracking: guarantees zero violent
        // 100+ rad/s^2 / 10 rad/s whiplash even if the operator moves rapidly during X+A recovery.
        constexpr double kEntryAccelProx = 16.0;
        constexpr double kEntryAccelWrist = 28.0;
        constexpr double kHandoffAccelProx = 12.0;
        constexpr double kHandoffAccelWrist = 25.0;
        constexpr double kHandoffSpeedProx = 2.80;
        constexpr double kHandoffSpeedWrist = 4.80;
        for (int a = 0; a < kArmCount; ++a) {
          if (!armIsControlled(a) || request.target.arm_occluded_hold.at(a) ||
              request.target.arm_release_hold.at(a)) {
            continue;
          }
          const bool in_entry = request.rigid_arm_joint_entry.at(a);
          const double h_blend = std::clamp(request.rigid_arm_handoff_blend.at(a), 0.0, 1.0);
          if (!in_entry && h_blend >= 1.0) continue;
          for (int k = 0; k < kJointsPerArm; ++k) {
            const int i = armDecisionIndex(a, k);
            double a_cap = acceleration_limit_(i);
            double v_cap = velocity_limit_(i);
            if (in_entry) {
              a_cap = std::min(a_cap, (k >= 4) ? kEntryAccelWrist : kEntryAccelProx);
            } else {
              const double a0 = std::min(a_cap, (k >= 4) ? kHandoffAccelWrist : kHandoffAccelProx);
              const double v0 = std::min(v_cap, (k >= 4) ? kHandoffSpeedWrist : kHandoffSpeedProx);
              a_cap = a0 + (a_cap - a0) * h_blend;
              v_cap = v0 + (v_cap - v0) * h_blend;
            }
            const auto sp = velocity_ik::feasibleOperatingInterval(
                effective_lower(i), effective_upper(i), -v_cap, v_cap);
            if (sp.valid) {
              const double lo_a = std::max(sp.lower, request.reference_dq(i) - a_cap * request.cycle_dt);
              const double hi_a = std::min(sp.upper, request.reference_dq(i) + a_cap * request.cycle_dt);
              if (lo_a <= hi_a) {
                effective_lower(i) = lo_a;
                effective_upper(i) = hi_a;
              } else {
                const auto rt = velocity_ik::feasibleOperatingInterval(
                    sp.lower, sp.upper,
                    request.reference_dq(i) - a_cap * request.cycle_dt,
                    request.reference_dq(i) + a_cap * request.cycle_dt);
                if (rt.valid) {
                  effective_lower(i) = rt.lower;
                  effective_upper(i) = rt.upper;
                }
              }
            }
          }
        }
      }
      if (rigid_input_ && rigid_teleop_mode_ == "incremental" && bounds.valid && operating_valid) {
        // Per-arm C1 clutch soft-start envelope on incremental re-grip: prevents sudden
        // 45-65 rad/s^2 mechanical shock if Side Grip is squeezed mid-swing, opening smoothly
        // to full joint velocity & acceleration limits within 200 ms while preserving braking safety.
        constexpr double kIncSoftStartSec = 0.12;
        constexpr double kIncStartSpeedProxRadS = 1.60;
        constexpr double kIncStartAccelProxRadS2 = 12.0;
        constexpr double kIncStartSpeedWristRadS = 3.50;
        constexpr double kIncStartAccelWristRadS2 = 28.0;
        for (int a = 0; a < kArmCount; ++a) {
          if (!armIsControlled(a) || request.target.arm_occluded_hold.at(a) ||
              request.target.arm_release_hold.at(a) || !rigid_inc_clutch_.at(a).anchored) {
            continue;
          }
          const double t_hold = rigid_inc_clutch_.at(a).hold_elapsed_s;
          if (t_hold >= kIncSoftStartSec) continue;
          const double u = std::clamp(t_hold / kIncSoftStartSec, 0.0, 1.0);
          const double b = u * u * (3.0 - 2.0 * u);
          for (int k = 0; k < kJointsPerArm; ++k) {
            const int i = armDecisionIndex(a, k);
            const double v_start = (k >= 4) ? kIncStartSpeedWristRadS : kIncStartSpeedProxRadS;
            const double a_start = (k >= 4) ? kIncStartAccelWristRadS2 : kIncStartAccelProxRadS2;
            const double v_cap = request.input_budget *
                ((1.0 - b) * std::min(velocity_limit_(i), v_start) + b * velocity_limit_(i));
            const auto sp = velocity_ik::feasibleOperatingInterval(
                effective_lower(i), effective_upper(i), -v_cap, v_cap);
            const double a_cap =
                (1.0 - b) * std::min(acceleration_limit_(i), a_start) +
                b * acceleration_limit_(i);
            const auto rt = velocity_ik::feasibleOperatingInterval(
                sp.lower, sp.upper,
                request.reference_dq(i) - a_cap * request.cycle_dt,
                request.reference_dq(i) + a_cap * request.cycle_dt);
            operating_valid &= sp.valid && rt.valid;
            effective_lower(i) = rt.lower;
            effective_upper(i) = rt.upper;
          }
        }
      }
      if (elbow_extension_limit_enabled_ && bounds.valid && operating_valid && jerk_valid) {
        for (int arm = 0; arm < kArmCount; ++arm) {
          if (!armIsControlled(arm)) continue;
          const int i = armDecisionIndex(arm, 3);
          auto joint = operatingJoint(request, i);
          // This boundary is in the commanded reference. The mechanical braking
          // envelope and any feasible jerk/acceleration limits were intersected above.
          joint.upper = elbow_extension_limit_[arm];
          joint.upper_guard = 0.;
          joint.extra_position = 0.;
          joint.extra_time = 0.;
          joint.delay = rigid_input_ ? 0.018 : 0.;
          const double excess = joint.q - joint.upper;
          double upper_velocity = excess > 0.
              ? -std::min(joint.vmax, std::sqrt(2. * joint.braking * excess))
              : velocity_ik::predictiveOutwardCap(joint, true);
          if (rigid_input_ && excess <= 0. &&
              !request.arm_entry && !request.rigid_arm_joint_entry.at(arm)) {
            // C1 tangent viscous-parabolic approach barrier: preserves 100% full straight-arm reach,
            // exponential ddq -> 0 settle into straight-arm extension limit (zero -52 rad/s^2 slam).
            constexpr double kExtApproachGain = 18.0;    // s^-1
            constexpr double kExtComfortDecel = 34.0;    // rad/s^2
            constexpr double kSwitchDq = kExtComfortDecel / (kExtApproachGain * kExtApproachGain);
            constexpr double kSwitchVel = kExtComfortDecel / kExtApproachGain;
            const double dq_rem = std::max(0.0, joint.upper - joint.q);
            const double c1_cap = (dq_rem <= kSwitchDq)
                ? (kExtApproachGain * dq_rem)
                : std::sqrt(kSwitchVel * kSwitchVel + 2.0 * kExtComfortDecel * (dq_rem - kSwitchDq));
            upper_velocity = std::min(upper_velocity, c1_cap);
          }
          effective_upper(i) = std::clamp(upper_velocity, effective_lower(i), effective_upper(i));
          if (rigid_input_ && elbow_extension_limit_enabled_ &&
              !request.arm_entry && !request.rigid_arm_joint_entry.at(arm)) {
            const double dq_ext = std::max(0.0, joint.upper - joint.q);
            const double u_flex = smoothStep01(dq_ext / 0.35);
            const double flex_cap = 2.35 + (std::max(2.35, velocity_limit_(i)) - 2.35) * u_flex;
            effective_lower(i) = std::clamp(-flex_cap, effective_lower(i), effective_upper(i));
          }
        }
      }
      if (torso_zero_folded_leg_ && request.target.worldAligned() &&
          request.target.body_intent.torso_valid &&
          !request.target.torso_position_hold &&
          bounds.valid && operating_valid && jerk_valid) {
        const double q_knee_r = request.reference_q(lowerBodyDecisionIndex(0));
        const double q_leg_r = request.reference_q(lowerBodyDecisionIndex(1));
        const double des_z_r = request.target.body_intent.desired_torso_feature(1);
        if (request.bow_manifold_gate > 0.5 && q_knee_r > 0.012 && q_leg_r > -0.05 && des_z_r <= torso_bow_zero_z_ + 0.002) {
          // Non-hyperextension guard on waist_pitch (>= -0.008 rad) & anti-upward-pump guard
          // on leg_joint (>= -0.012 rad) during bend and stand-up recovery (strictly <= 0 vel
          // floor so it never conflicts with QP feasibility or upward lift des_z > z0+8mm!).
          for (const auto& cfg : std::array<std::pair<int, double>, 2>{{
                   {lowerBodyDecisionIndex(1), -0.012},
                   {lowerBodyDecisionIndex(2), -0.008}}}) {
            auto j = operatingJoint(request, cfg.first);
            j.lower = cfg.second;
            j.lower_guard = 0.0;
            j.extra_position = 0.0;
            j.extra_time = 0.0;
            j.delay = 0.0;
            const double below = j.lower - j.q;
            const double lower_vel = (below > 0.0)
                ? 0.0
                : -std::max(0.0, velocity_ik::predictiveOutwardCap(j, false));
            effective_lower(cfg.first) =
                std::clamp(lower_vel, effective_lower(cfg.first), effective_upper(cfg.first));
          }
        }
      }
      const double box_bounds_us = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - bounds_begin).count();
      const auto task_begin = std::chrono::steady_clock::now();
      // FK, constraints, integration and WBC all use ONE command trajectory
      // (with optional closed-loop base pose while the chassis is moving).
      TargetSnapshot cartesian_target = request.target;
      for (int a = 0; a < kArmCount; ++a) {
        if (request.rigid_arm_joint_entry.at(a)) {
          cartesian_target.arm_occluded_hold.at(a) = true;
        }
      }
      // Evaluate body/waist task FIRST so when waist is strictly decoupled from hands, we can solve
      // the exact 4x4 lower-body preview velocity (~1.5 us) for the SAME 500 Hz tick instead of
      // feeding 1-tick stale reference_dq into world-frame hand & elbow feedforward transport!
      const bool body_valid = calculateBodyTaskTerms(
          request, kinematic_q, &body_j, &body_v, &h, &g,
          &candidate.torso_task_error, &candidate.base_intent_error,
          &candidate.root_translation_intent_active);
      DecisionVector dq_for_hands = request.reference_dq;
      double dq_base_yaw_cmd_preview = 0.0;
      if (reachability_base_enabled_ && enable_base_motion_ && request.target.worldAligned() &&
          bounds.valid && operating_valid && jerk_valid) {
        const bool base_motion_live =
            (request.base_velocity_task_active && request.base_recruitment > 0.5) ||
            request.reference_dq.head<3>().norm() > 1.0e-4 ||
            reachability_relocating_ || base_needs_standstill_sync_;
        for (int b = 0; b < kBaseDof; ++b) {
          const int ib = baseDecisionIndex(b);
          const double v_des = (request.base_velocity_task_active && request.base_recruitment > 0.5)
              ? request.base_desired_velocity_world(b)
              : 0.0;
          const double v_cmd = std::clamp(v_des, effective_lower(ib), effective_upper(ib));
          if (b == 2) dq_base_yaw_cmd_preview = v_cmd;
          if (base_motion_live) {
            dq_for_hands(ib) = request.measured_state_valid
                ? (0.75 * request.measured_dq(ib) + 0.25 * v_cmd)
                : v_cmd;
          } else {
            dq_for_hands(ib) = 0.0;
          }
          candidate.base_vel_for_hands(b) = dq_for_hands(ib);
        }
      }
      if (body_valid && decouple_waist_from_hands_ && request.target.worldAligned() &&
          request.target.body_intent.torso_valid &&
          bounds.valid && operating_valid && jerk_valid) {
        Eigen::Matrix4d hw = Eigen::Matrix4d::Zero();
        Eigen::Vector4d gw = Eigen::Vector4d::Zero();
        for (int r = 0; r < kLowerBodyDof; ++r) {
          const int ir = lowerBodyDecisionIndex(r);
          gw(r) = g(ir);
          if (reachability_base_enabled_ && enable_base_motion_) {
            const int ib_yaw = baseDecisionIndex(2);
            gw(r) += h(ir, ib_yaw) * dq_base_yaw_cmd_preview;
          }
          for (int c = 0; c < kLowerBodyDof; ++c) {
            hw(r, c) = h(ir, lowerBodyDecisionIndex(c));
          }
          const bool unrecruited_w =
              (!request.target.torso_control_enabled || !request.target.body_intent.torso_valid ||
               request.lower_joint_recruitment.at(r) < 0.5);
          double w_reg = 1.0e-6;
          if (request.target.stiffness_mode == wheel_arm_abs_vel::RigidTeleopTarget::STABLE &&
              has_rigid_torso_velocity_penalty_stable_) {
            w_reg = rigid_torso_velocity_penalty_stable_.at(r);
          } else if (request.target.stiffness_mode != wheel_arm_abs_vel::RigidTeleopTarget::STABLE &&
                     has_rigid_torso_velocity_penalty_flexible_) {
            w_reg = rigid_torso_velocity_penalty_flexible_.at(r);
          } else {
            const auto& effort = (request.target.stiffness_mode == wheel_arm_abs_vel::RigidTeleopTarget::STABLE)
                ? velocity_ik::kStableTorsoEffort : velocity_ik::kFlexibleTorsoEffort;
            w_reg = motion_capture_ik::whole_body_ik::driveRegularization(
                effort.at(r), lower_joint_cost_velocity_scale_.at(r));
          }
          if (unrecruited_w) w_reg = std::max(w_reg, 50.0);
          hw(r, r) += 2.0 * w_reg;
          if (temporal_cost_enabled_) {
            velocity_ik::addTemporalCost(
                trackingTemporalCost(ir, request.arm_entry), request.cycle_dt,
                request.reference_dq(ir), request.reference_ddq(ir), &hw(r, r), &gw(r));
          }
        }
        const Eigen::Vector4d dq_w_preview = hw.ldlt().solve(-gw);
        if (dq_w_preview.allFinite()) {
          for (int r = 0; r < kLowerBodyDof; ++r) {
            const int ir = lowerBodyDecisionIndex(r);
            dq_for_hands(ir) = std::clamp(dq_w_preview(r), effective_lower(ir), effective_upper(ir));
          }
        }
      }
      // Exact SE(2) Waist-Lag Co-Rotation Compensation (rigid_world_6d decoupled waist):
      {
        const bool co_rot_eligible =
            decouple_waist_from_hands_ &&
            request.target.worldAligned() &&
            body_valid &&
            request.target.torso_control_enabled &&
            request.target.body_intent.torso_valid &&
            !request.arm_entry &&
            request.lower_joint_recruitment.at(3) >= 0.5 &&
            bounds.valid && operating_valid && jerk_valid;
        double dpsi_lag = 0.0;
        double dpsi_lag_rate = 0.0;
        if (co_rot_eligible) {
          const Eigen::Vector4d torso_cur =
              torsoFeatureInContext(kinematic_q, plant_context_.get(), &q_full_);
          const double psi_ref = torso_cur(3);
          const double psi_tgt = request.target.body_intent.desired_torso_feature(3);
          const int i_wy = lowerBodyDecisionIndex(3);
          const double dpsi_ref = dq_for_hands(i_wy) +
              (rigid_input_ ? dq_for_hands(baseDecisionIndex(2)) : 0.0);
          const double dpsi_tgt = request.target.body_intent.desired_torso_velocity(3);
          dpsi_lag = std::clamp(
              shortestAngularDelta(psi_tgt, psi_ref), -0.75 * M_PI, 0.75 * M_PI);
          dpsi_lag_rate = std::clamp(dpsi_ref - dpsi_tgt, -12.0, 12.0);
          waist_lag_corot_yaw_ = dpsi_lag;
        } else if (std::abs(waist_lag_corot_yaw_) > 1.0e-6) {
          const double dt_safe = std::clamp(request.cycle_dt, 1.0e-4, 0.05);
          const double alpha = 1.0 - std::exp(-dt_safe / 0.08);
          const double next_lag = waist_lag_corot_yaw_ * (1.0 - alpha);
          dpsi_lag_rate = (next_lag - waist_lag_corot_yaw_) / dt_safe;
          dpsi_lag = next_lag;
          waist_lag_corot_yaw_ = (std::abs(next_lag) > 1.0e-6) ? next_lag : 0.0;
        } else {
          waist_lag_corot_yaw_ = 0.0;
        }

        if (std::abs(dpsi_lag) > 1.0e-7 || std::abs(dpsi_lag_rate) > 1.0e-6) {
          setPlantDecisionPositions(kinematic_q);
          const auto& ref_name = handReferenceFrame(cartesian_target);
          const auto& torso_f = plant_->GetFrameByName(torso_frame_name_);
          const auto& ref_f = plant_->GetFrameByName(ref_name);
          const Eigen::Vector3d p_pivot =
              torso_f.CalcPose(*plant_context_, ref_f).translation();
          const Eigen::Vector3d v_pivot =
              frameTranslationJacobianRelative(torso_frame_name_, ref_name) * dq_for_hands;
          const double c = std::cos(dpsi_lag);
          const double s = std::sin(dpsi_lag);
          Eigen::Matrix3d R_lag;
          R_lag << c, -s, 0.0,
                   s,  c, 0.0,
                   0.0, 0.0, 1.0;
          const Eigen::Quaterniond q_lag(
              Eigen::AngleAxisd(dpsi_lag, Eigen::Vector3d::UnitZ()));
          const Eigen::Vector3d omega_lag(0.0, 0.0, dpsi_lag_rate);
          const Eigen::Vector3d v_pivot_rot_diff = v_pivot - R_lag * v_pivot;
          for (int a = 0; a < kArmCount; ++a) {
            if (!armIsControlled(a) || cartesian_target.arm_occluded_hold.at(a)) continue;
            auto& arm_t = cartesian_target.arm.at(a);
            const Eigen::Vector3d r_orig = arm_t.hand_position - p_pivot;
            const Eigen::Vector3d r_eff = R_lag * r_orig;
            arm_t.hand_position = p_pivot + r_eff;
            arm_t.hand_orientation = (q_lag * arm_t.hand_orientation).normalized();
            arm_t.hand_linear_ff = R_lag * arm_t.hand_linear_ff +
                                   omega_lag.cross(r_eff) + v_pivot_rot_diff;
            arm_t.hand_angular_ff = R_lag * arm_t.hand_angular_ff + omega_lag;
            if (arm_t.elbow_valid) {
              const Eigen::Vector3d re_orig = arm_t.elbow_position - p_pivot;
              const Eigen::Vector3d re_eff = R_lag * re_orig;
              arm_t.elbow_position = p_pivot + re_eff;
              arm_t.elbow_linear_ff = R_lag * arm_t.elbow_linear_ff +
                                      omega_lag.cross(re_eff) + v_pivot_rot_diff;
            }
          }
        }
      }
      const bool hands_valid = calculateFullPoseTaskTerms(
          cartesian_target, kinematic_q, ff_scale,
          request.acquisition_blend, request.input_budget,
          request.catchup_correction,
          request.reference_q, dq_for_hands,
          effective_lower, effective_upper, bounds.valid && operating_valid && jerk_valid,
          &h, &g, &hands_j, &hands_v, &candidate.task_error,
          &candidate.sigma_min, &candidate.translation_sigma, &candidate.sew,
          false);
      if (!request.arm_entry && (request.rigid_arm_joint_entry[0] || request.rigid_arm_joint_entry[1])) {
        const int entry_arms =
            int(request.rigid_arm_joint_entry[0] && armIsControlled(0) && !request.target.arm_occluded_hold[0]) +
            int(request.rigid_arm_joint_entry[1] && armIsControlled(1) && !request.target.arm_occluded_hold[1]);
        if (entry_arms > 0) {
          const int old_rows = static_cast<int>(hands_j.rows());
          const int extra_rows = entry_arms * kJointsPerArm;
          DecisionMatrix j_ext = DecisionMatrix::Zero(old_rows + extra_rows, n);
          DecisionVector v_ext = DecisionVector::Zero(old_rows + extra_rows);
          if (old_rows > 0) {
            j_ext.topRows(old_rows) = hands_j;
            v_ext.head(old_rows) = hands_v;
          }
          int r_off = old_rows;
          setPlantDecisionPositions(kinematic_q);
          const std::string& ref_name = handReferenceFrame(request.target);
          const auto& ref_frame = plant_->GetFrameByName(ref_name);
          constexpr double kJointEntryWeight = 20.0;
          for (int a = 0; a < kArmCount; ++a) {
            if (!request.rigid_arm_joint_entry.at(a) || !armIsControlled(a) ||
                request.target.arm_occluded_hold.at(a)) {
              continue;
            }
            for (int k = 0; k < kJointsPerArm; ++k, ++r_off) {
              const int idx = armDecisionIndex(a, k);
              const double dq_d = request.rigid_arm_joint_dq_des.at(a)(k);
              j_ext(r_off, idx) = 1.0;
              v_ext(r_off) = dq_d;
              h(idx, idx) += 2.0 * kJointEntryWeight;
              g(idx) -= 2.0 * kJointEntryWeight * dq_d;
            }
            const auto pose =
                plant_->GetFrameByName(hand_frame_names_.at(a)).CalcPose(*plant_context_, ref_frame);
            const auto& goal = request.target.arm.at(a);
            candidate.task_error.at(a * 3) = (goal.hand_position - actualHandPoint(a, pose, ref_name)).norm();
            candidate.task_error.at(a * 3 + 1) = rotationLog(
                goal.hand_orientation.toRotationMatrix() * pose.rotation().matrix().transpose()).norm();
          }
          hands_j = std::move(j_ext);
          hands_v = std::move(v_ext);
        }
      }
      const bool tasks_valid = body_valid && hands_valid;
      if (request.base_velocity_task_active && request.base_velocity_weight > 0.0) {
        for (int d = 0; d < kBaseDof; ++d) {
          const int idx = baseDecisionIndex(d);
          h(idx, idx) += 2.0 * request.base_velocity_weight;
          g(idx) -= 2.0 * request.base_velocity_weight * request.base_desired_velocity_world(d);
        }
      }
      if (request.has_q_guide && request.q_guide_weight > 0.0 && !request.arm_entry &&
          request.q_guide.size() == n) {
        for (int i = 0; i < n; ++i) {
          if (isDecisionGroup(i, DofGroup::kBase)) continue;
          const int arm = dof_layout_.armForDecisionIndex(i);
          if (arm >= 0 && (!armIsControlled(arm) || request.target.arm_occluded_hold[arm])) continue;
          if (isDecisionGroup(i, DofGroup::kLowerBody)) {
            if (request.lower_joint_recruitment.at(lowerBodyJointForDecisionIndex(i)) < 0.5) {
              continue;
            }
            if (decouple_waist_from_hands_) {
              continue;
            }
          }
          const double err = std::clamp(request.q_guide(i) - request.reference_q(i), -0.5, 0.5);
          h(i, i) += 2.0 * request.q_guide_weight;
          g(i) -= 2.0 * request.q_guide_weight * (2.5 * err);
        }
      }
      for (int i = 0; i < n; ++i) {
        const int arm = dof_layout_.armForDecisionIndex(i);
        const bool unrecruited_brake =
            (isDecisionGroup(i, DofGroup::kLowerBody) &&
             (!request.target.torso_control_enabled || !request.target.body_intent.torso_valid ||
              request.lower_joint_recruitment.at(lowerBodyJointForDecisionIndex(i)) < 0.5)) ||
            (arm >= 0 && (request.target.arm_hold || request.target.arm_occluded_hold.at(arm) ||
                          request.target.arm_release_hold.at(arm)));
        double weight = 1.0e-6;
        double preferred_velocity = 0.0;
        if (arm >= 0) {
          const bool arm_in_entry = request.arm_entry || request.rigid_arm_joint_entry.at(arm);
          weight = arm_in_entry ? 1.e-6 : primaryRegularizationForArm(candidate.sigma_min, arm);
          candidate.primary_regularization.at(arm) = weight;
          const bool incremental_rigid = rigid_input_ && rigid_teleop_mode_ == "incremental";
          if (incremental_rigid && !arm_in_entry && !unrecruited_brake && armIsControlled(arm)) {
            // Balanced damped minimum-velocity redundancy resolution for incremental clutch mode:
            // zero global posture spring and zero limit-barrier kick on re-grip, with natural 1.5:1.2:1.0
            // proximal:elbow:wrist weighting so shoulder & elbow coordinate smoothly with wrist turns.
            const int j_local = i - armDecisionIndex(arm, 0);
            const double inc_scale = (j_local < 3) ? 1.5 : ((j_local == 3) ? 1.2 : 1.0);
            weight = std::max(weight, 2.0e-4) * inc_scale;
          } else {
            if (wrist_v1_.enabled && !arm_in_entry && !unrecruited_brake && armIsControlled(arm)) {
              const double scale = wrist_v1_.velocityCost(i - armDecisionIndex(arm, 0));
              weight *= scale;
              const double nominal_center =
                  rigid_posture_target_enabled_ ? rigid_posture_target_(i) : joint_safe_center_(i);
              if (wrist_v1_.w_posture > 0.0) {
                wrist::addPostureSpring(request.reference_q(i), nominal_center, request.cycle_dt,
                                        wrist_v1_.w_posture, h(i,i), g(i));
              }
            }
            // Local soft avoidance only; never mute an entire hand task.
            if (!arm_in_entry && !unrecruited_brake) {
              const double barrier = jointLimitBarrierDirection(request.reference_q, i);
              g(i) -= 2.0e-4 * barrier;
            }
          }
        } else if (isDecisionGroup(i, DofGroup::kLowerBody)) {
          const int joint = lowerBodyJointForDecisionIndex(i);
          if (request.target.worldAligned() &&
              request.target.stiffness_mode == wheel_arm_abs_vel::RigidTeleopTarget::STABLE &&
              has_rigid_torso_velocity_penalty_stable_) {
            weight = rigid_torso_velocity_penalty_stable_.at(joint);
          } else if (request.target.worldAligned() &&
                     request.target.stiffness_mode != wheel_arm_abs_vel::RigidTeleopTarget::STABLE &&
                     has_rigid_torso_velocity_penalty_flexible_) {
            weight = rigid_torso_velocity_penalty_flexible_.at(joint);
          } else {
            const auto& effort = request.target.worldAligned()
                ? (request.target.stiffness_mode == wheel_arm_abs_vel::RigidTeleopTarget::STABLE
                       ? velocity_ik::kStableTorsoEffort : velocity_ik::kFlexibleTorsoEffort)
                : lower_joint_effort_multiplier_;
            weight = motion_capture_ik::whole_body_ik::driveRegularization(
                effort.at(joint),
                lower_joint_cost_velocity_scale_.at(joint));
          }
          // Minimum-effort redundancy resolution, not a ready-pose spring.
        }
        if (unrecruited_brake) {
          // Drive unrecruited braking joints to stop; for voluntary Grip release or brief FOV
          // occlusion (not hardware/safety arm_hold), decelerate along a comfortable 14/24 rad/s^2
          // target instead of slamming -40/-62 rad/s^2 through the zero-preserving operating box.
          weight = std::max(weight, 50.0);
          if (arm >= 0 && !request.target.arm_hold &&
              (request.target.arm_release_hold.at(arm) || request.target.arm_occluded_hold.at(arm))) {
            const int j_local = i - armDecisionIndex(arm, 0);
            const double a_rel = (j_local >= 4) ? 24.0 : 14.0;
            const double v_cur = request.reference_dq(i);
            preferred_velocity =
                v_cur - std::copysign(std::min(std::abs(v_cur), a_rel * request.cycle_dt), v_cur);
          }
        }
        h(i, i) += 2.0 * weight;
        g(i) -= 2.0 * weight * preferred_velocity;
      }
      bool temporal_valid = true;
      if (temporal_cost_enabled_) {
        for (int i = 0; i < n; ++i) {
          if (isDecisionGroup(i, DofGroup::kBase)) continue;
          temporal_valid &= velocity_ik::addTemporalCost(trackingTemporalCost(i,request.arm_entry), request.cycle_dt,
              request.reference_dq(i), request.reference_ddq(i), &h(i, i), &g(i));
        }
      }
      // Smooth 7-DOF redundancy-redirect penalty across all arm joints before hitting closed-loop tubes:
      if (rigid_input_ && request.measured_state_valid &&
          !request.arm_entry && !request.target.arm_hold &&
          request.measured_q.size() == n && request.measured_dq.size() == n &&
          request.measured_q.allFinite() && request.measured_dq.allFinite()) {
        for (int arm = 0; arm < kArmCount; ++arm) {
          if (!armIsControlled(arm) || request.target.arm_release_hold.at(arm) ||
              request.target.arm_occluded_hold.at(arm)) continue;
          for (int j = 0; j < kJointsPerArm; ++j) {
            if (j != 2 && !arm_closed_loop_leash_enabled_) continue;
            double pred_t = 0.025;
            double e_thr = 0.075;
            double ep_thr = 0.083;
            double span = 0.050;
            double catch_lim = 2.0;
            double gain_w = 8.0;
            if (j == 2) {
              pred_t = 0.030;
              e_thr = 0.042;
              ep_thr = 0.050;
              span = 0.045;
              catch_lim = 1.6;
              gain_w = 14.0;
            } else if (j >= 4) {
              pred_t = 0.015;
              e_thr = 0.185;
              ep_thr = 0.195;
              span = 0.060;
              catch_lim = 2.8;
              gain_w = 6.0;
            }
            const int i = armDecisionIndex(arm, j);
            const double e = request.reference_q(i) - request.measured_q(i);
            const double ve = request.reference_dq(i) - request.measured_dq(i);
            const double e_pred = e + pred_t * ve;
            const double excess = std::max(std::abs(e) - e_thr, std::abs(e_pred) - ep_thr);
            if (excess > 0.0) {
              const double risk = smoothStep01(excess / span);
              if (risk > 1.0e-4) {
                const double v_catch = std::clamp(
                    request.measured_dq(i) + std::clamp(-e / 0.045, -catch_lim, catch_lim),
                    effective_lower(i), effective_upper(i));
                const double w_leash = gain_w * risk * std::max(h(i, i), 1.0);
                h(i, i) += 2.0 * w_leash;
                g(i) -= 2.0 * w_leash * v_catch;
              }
            }
          }
        }
      }
      last_task_us_=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-task_begin).count();
      velocity_ik::runtime_probe::point(42);
      if (tasks_valid && bounds.valid && temporal_valid && operating_valid) {
        const auto torso_bounds_begin = std::chrono::steady_clock::now();
        // Comfort budgets preserve the closest-to-zero point of the hard
        // AND jerk domain. Torso preferences admit that same reachable
        // braking baseline; physical joint bounds are never expanded.
        LinearConstraints torso = makeConstraintsRecursivelyFeasible(
            calculateTorsoVelocityConstraintsInContext(
                request, plant_context_.get(), &q_full_),
            effective_lower, effective_upper, &candidate.torso_viability_relaxation);
        last_bounds_us_ = box_bounds_us + std::chrono::duration<double,std::micro>(
            std::chrono::steady_clock::now() - torso_bounds_begin).count();
        velocity_ik::runtime_probe::point(44);
        if (torso.valid) {
          // The rigid QP retains all 21 columns, with three base box equalities.
          // The legacy solver uses its original reduced decision vector.
          std::vector<int> active;
          for (int i = 0; i < n; ++i) {
            if (request.target.worldAligned() || !isDecisionGroup(i, DofGroup::kBase)) active.push_back(i);
          }
          const int na = static_cast<int>(active.size());
          DecisionMatrix ha(na, na), aa(torso.matrix.rows(), na);
          DecisionVector ga(na), lo(na), hi(na), va;
          for (int i = 0; i < na; ++i) {
            ga(i) = g(active[i]);
            lo(i) = effective_lower(active[i]);
            hi(i) = effective_upper(active[i]);
            aa.col(i) = torso.matrix.col(active[i]);
            for (int j = 0; j < na; ++j) ha(i, j) = h(active[i], active[j]);
          }
          DecisionVector constraint_lower=torso.lower, constraint_upper=torso.upper;

          std::array<int,14> jerk_indices{};
          if(candidate.joint_jerk_active) {
            // Inactive rows carry no measurements; row index -1 distinguishes them.
            if (candidate.jerk_diagnostics_due) {
              candidate.joint_jerk_diagnostics.fill(std::numeric_limits<double>::quiet_NaN());
              for(int row=0;row<14;++row)candidate.joint_jerk_diagnostics[9*row]=-1.;
            }
            for(int arm=0;arm<kArmCount;++arm)for(int joint=0;joint<kJointsPerArm;++joint) {
              const int row=arm*kJointsPerArm+joint,i=armDecisionIndex(arm,joint);
              const auto found=std::find(active.begin(),active.end(),i);
              jerk_indices[row]=found==active.end()?-1:std::distance(active.begin(),found);
              if(!armIsControlled(arm)||jerk_indices[row]<0)continue;
              // Relaxation reports a conflict with the original physical
              // box only. Later behavioral budgets cannot cause jerk excess.
              if (candidate.jerk_diagnostics_due) candidate.joint_jerk_diagnostics[9*row+6]=hard_jerk[i].safety_relaxed;
            }
          }
          bool cbf_augmented = false;
          if (request.target.worldAligned() &&
              clearance_barrier_enabled_ && scratch_context_ && na == n) {
            setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, kinematic_q);
            const std::array<bool, 2> active_arms{
                armIsControlled(0) && !request.target.arm_occluded_hold[0],
                armIsControlled(1) && !request.target.arm_occluded_hold[1]};
            const auto clr = rt_clearance_model_.evaluate(
                *plant_, *scratch_context_, active_arms, false,
                std::array<bool, 2>{true, true}, clearance_barrier_activation_m_);
            candidate.rt_min_clearance_m = clr.min_signed_distance;
            for (int arm = 0; arm < kArmCount; ++arm) {
              last_rt_arm_clearance_m_[arm] = clr.worst_per_arm[arm].valid
                  ? clr.worst_per_arm[arm].signed_distance
                  : std::numeric_limits<double>::infinity();
            }
            const bool need_cbf = clr.active_contact_count > 0;
            if (need_cbf) {
              // Multi-contact smooth CBF with fixed row count (m0 + kMaxActiveCbfContacts):
              // enforces ALL simultaneously close link pairs (e.g., forearm-torso AND wrist-wrist)
              // with ZERO 500 Hz active-set chattering and persistent ProxQP warm-start cache!
              constexpr int kCbfRows = velocity_ik::kMaxActiveCbfContacts;
              const int m0 = static_cast<int>(aa.rows());
              DecisionMatrix h_aug = DecisionMatrix::Zero(na + 2, na + 2);
              h_aug.topLeftCorner(na, na) = ha;
              DecisionVector g_aug = DecisionVector::Zero(na + 2);
              g_aug.head(na) = ga;
              DecisionVector lo_aug(na + 2), hi_aug(na + 2);
              lo_aug.head(na) = lo; hi_aug.head(na) = hi;
              DecisionMatrix a_aug = DecisionMatrix::Zero(m0 + kCbfRows, na + 2);
              a_aug.topLeftCorner(m0, na) = aa;
              DecisionVector cl_aug(m0 + kCbfRows), cu_aug(m0 + kCbfRows);
              cl_aug.head(m0) = constraint_lower; cu_aug.head(m0) = constraint_upper;
              for (int arm = 0; arm < 2; ++arm) {
                h_aug(na + arm, na + arm) = 2.0 * clearance_barrier_slack_weight_;
                g_aug(na + arm) = 200.0;
                lo_aug(na + arm) = 0.0;
                hi_aug(na + arm) = 10.0;
              }
              const auto& world_f = plant_->world_frame();
              Eigen::MatrixXd j_arm, j_body;
              for (int r = 0; r < kCbfRows; ++r) {
                if (r < clr.active_contact_count) {
                  const auto& c = clr.active_contacts[r];
                  if (c.valid && c.arm_frame && c.body_frame) {
                    const int s_col = na + std::clamp(c.arm_index, 0, 1);
                    a_aug(m0 + r, s_col) = 1.0;
                    plant_->translationJacobian(*scratch_context_, *c.arm_frame,
                                                c.arm_point_local, world_f, world_f, &j_arm);
                    plant_->translationJacobian(*scratch_context_, *c.body_frame,
                                                c.body_point_local, world_f, world_f, &j_body);
                    for (int k = 0; k < na; ++k) {
                      const int v_col = decision_velocity_index_.at(active[k]);
                      a_aug(m0 + r, k) = c.normal_world.dot(j_arm.col(v_col) - j_body.col(v_col));
                    }
                    cl_aug(m0 + r) = -clearance_barrier_alpha_ *
                        (c.signed_distance - clearance_barrier_safe_m_);
                    cu_aug(m0 + r) = 1.0e6;
                    continue;
                  }
                }
                a_aug(m0 + r, na + (r % 2)) = 1.0;
                cl_aug(m0 + r) = 0.0;
                cu_aug(m0 + r) = 1.0e6;
              }
              ha = std::move(h_aug);
              ga = std::move(g_aug);
              lo = std::move(lo_aug);
              hi = std::move(hi_aug);
              aa = std::move(a_aug);
              constraint_lower = std::move(cl_aug);
              constraint_upper = std::move(cu_aug);
              cbf_augmented = true;
              candidate.clearance_cbf_active = true;
            }
          }
          if(jerk_valid)candidate.solver_valid=solveGeneralQp(
              request,ha,ga,lo,hi,aa,constraint_lower,constraint_upper,&va,&candidate.return_code);
          else candidate.return_code=-1012;
#ifdef VELOCITY_IK_OFFLINE_TEST
          if(candidate.joint_jerk_active && offline_reject_jerk_solve_) {
            candidate.solver_valid=false;candidate.return_code=-1999;
          }
#endif
          if(candidate.joint_jerk_active && jerk_valid && !candidate.solver_valid) {
            // One bounded numerical retry of the SAME certified problem.
            // Restoring a pre-jerk comfort box here would reintroduce exactly
            // the acceleration discontinuity this ordering prevents.
            candidate.joint_jerk_retry=true;candidate.joint_jerk_first_code=candidate.return_code;
            candidate.solver_valid=solveGeneralQp(
                request,ha,ga,lo,hi,aa,constraint_lower,constraint_upper,&va,&candidate.return_code);
          }
          (void)cbf_augmented;
          if(candidate.joint_jerk_active && candidate.solver_valid) {
            for(int arm=0;arm<kArmCount;++arm)for(int joint=0;joint<kJointsPerArm;++joint) {
              const int row=arm*kJointsPerArm+joint,i=armDecisionIndex(arm,joint),ai=jerk_indices[row];
              if(!armIsControlled(arm)||ai<0)continue;
              if (candidate.jerk_diagnostics_due) {
              const double a=(va(ai)-request.reference_dq(i))/request.cycle_dt;
              const double j=(a-request.reference_ddq(i))/request.cycle_dt;
              auto& d=candidate.joint_jerk_diagnostics;const int b=9*row;
              d[b]=i;d[b+1]=joint_jerk_limits_(i);d[b+2]=request.reference_ddq(i);
              d[b+3]=a;d[b+4]=j;d[b+5]=std::max(0.,std::abs(j)-d[b+1]);
              d[b+7]=lo(ai);d[b+8]=hi(ai);
              }
              // The commit certificate uses precisely the accepted QP box.
              effective_lower(i)=lo(ai);effective_upper(i)=hi(ai);
            }
          }

          if (candidate.solver_valid) {
            for (int i = 0; i < na; ++i) candidate.task_dq(active[i]) = va(i);
            candidate.primary_dq = candidate.task_dq;
            candidate.primary_task_jacobian.resize(hands_j.rows() + body_j.rows(), n);
            candidate.primary_task_jacobian.topRows(hands_j.rows()) = hands_j;
            candidate.primary_task_jacobian.bottomRows(body_j.rows()) = body_j;
            candidate.primary_task_velocity.resize(hands_v.size() + body_v.size());
            candidate.primary_task_velocity.head(hands_v.size()) = hands_v;
            candidate.primary_task_velocity.tail(body_v.size()) = body_v;
            candidate.body_task_jacobian = body_j;
            candidate.body_task_velocity = body_v;
            const auto progress = [](const DecisionVector& desired, const DecisionVector& actual) {
              // Zero request has no defined progress; report zero, not success.
              return desired.squaredNorm() > 1.0e-12
                  ? std::clamp(actual.dot(desired) / desired.squaredNorm(), 0.0, 1.0)
                  : 0.0;
            };
            int row = 0;
            for (int arm = 0; arm < kArmCount; ++arm) {
              if (!armIsControlled(arm) || request.target.arm_occluded_hold[arm]) continue;
              if (request.arm_entry || request.rigid_arm_joint_entry.at(arm)) continue;  // entry rows are joint angles, not TCP twists
              candidate.translation_task_scale.at(arm) = progress(
                  hands_v.segment(row, 3),
                  hands_j.middleRows(row, 3) * candidate.task_dq);
              candidate.orientation_task_scale.at(arm) = progress(
                  hands_v.segment(row + 3, 3),
                  hands_j.middleRows(row + 3, 3) * candidate.task_dq);
              row += 6;
            }
            if (body_v.size()) candidate.torso_task_scale =
                progress(body_v, body_j * candidate.task_dq);
            candidate.primary_task_scale = progress(
                candidate.primary_task_velocity,
                candidate.primary_task_jacobian * candidate.task_dq);
            // These fields are telemetry only and never resize a task.
            candidate.certified_dynamic_lower = effective_lower;
            candidate.certified_dynamic_upper = effective_upper;
            candidate.certified_constraint_matrix = torso.matrix;
            candidate.certified_constraint_lower = torso.lower;
            candidate.certified_constraint_upper = torso.upper;
            candidate.dynamic_certificate_valid = true;
          }
        } else {
          candidate.return_code = -1005;
        }
      } else {
        candidate.return_code = !temporal_valid ? -1010 :
            (!operating_valid ? -1011 : (tasks_valid ? -1001 : -1002));
      }
    }
    candidate.finish_time = ros::WallTime::now();
    candidate.solve_time_us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - start).count();

    return candidate;
  }

  DecisionVector calculateEmergencyBrakingVelocity(
      const SolverRequest& request) const {
    DecisionVector result = request.reference_dq;
    for (int i = 0; i < decisionDofCount(); ++i) {
      const double maximum_acceleration =
          emergency_acceleration_scale_ * acceleration_limit_(i);
      const double desired_acceleration = std::clamp(
          -request.reference_dq(i) / request.cycle_dt,
          -maximum_acceleration, maximum_acceleration);
      double next_velocity = request.reference_dq(i) +
          request.cycle_dt * desired_acceleration;
      if (request.reference_dq(i) * next_velocity <= 0.0) {
        next_velocity = 0.0;
      }
      result(i) = std::clamp(
          next_velocity, -velocity_limit_(i), velocity_limit_(i));
    }
    return result;
  }

  DecisionVector calculateSupervisedVelocity(const SolverRequest& request,
                                        const DecisionVector& desired_velocity,
                                        bool stabilize_joint_target,
                                        const DecisionMatrix& primary_task_jacobian,
                                        const DecisionVector& primary_task_velocity,
                                        DecisionVector* jerk_slack,
                                        DecisionVector* boundary_brake,
                                        DecisionVector* operational_boundary_brake,
                                        bool* emergency_acceleration_used,
                                        double* task_scale,
                                        double* task_scaling_residual,
                                        DecisionVector* task_scaling_baseline,
                                        DecisionVector* task_scaling_unscaled,
                                        bool* task_scaling_qp_valid,
                                        double* torso_viability_relaxation) {
    HardBounds bounds = calculateHardBounds(request);
    boundary_brake->setZero();
    operational_boundary_brake->setZero();
    *emergency_acceleration_used = bounds.emergency_acceleration_used;
    *task_scaling_qp_valid = false;
    *torso_viability_relaxation = 0.0;
    task_scaling_baseline->resize(0);
    task_scaling_unscaled->resize(0);

    (void)stabilize_joint_target;
    DecisionVector nominal_velocity(decisionDofCount());
    jerk_slack->setZero();
    for (int i = 0; i < decisionDofCount(); ++i) {
      const double target_velocity = std::clamp(
          desired_velocity(i), -velocity_limit_(i), velocity_limit_(i));
      nominal_velocity(i) = target_velocity;
    }

    const LinearConstraints torso_constraints =
        calculateTorsoVelocityConstraintsInContext(
            request, scratch_context_.get(), &scratch_q_full_);
    // Zero velocity is not necessarily reachable within one acceleration
    // step. Use the closest-to-zero point of the dynamic box as a guaranteed
    // braking baseline. Coupled torso limits are preferred
    // workspace limits (URDF limits remain hard), so admit exactly the
    // unavoidable baseline rate when one-step dynamics cannot satisfy the
    // nominal coupled interval.  This makes every supervisor cycle recursively
    // feasible without opening any individual position/velocity/dynamic bound.
    DecisionVector projection_lower = bounds.lower;
    DecisionVector projection_upper = bounds.upper;
    if (bounds.valid) {
      // Keep the optimization away from the exact hard boundary.  The guard
      // is relative for narrow lower-body/base acceleration intervals and capped for
      // wider arm intervals; it never consumes more than 40% of the interval.
      for (int i = 0; i < decisionDofCount(); ++i) {
        const double guard = std::min(
            1.0e-4, 0.20 * (bounds.upper(i) - bounds.lower(i)));
        projection_lower(i) += guard;
        projection_upper(i) -= guard;
      }
    }
    DecisionVector braking_baseline = DecisionVector::Zero(decisionDofCount());
    if (bounds.valid) {
      braking_baseline = braking_baseline.cwiseMax(projection_lower).cwiseMin(
          projection_upper);
    }
    LinearConstraints viable_torso_constraints = torso_constraints;
    if (bounds.valid && viable_torso_constraints.valid &&
        viable_torso_constraints.matrix.cols() == decisionDofCount()) {
      const DecisionVector baseline_rate =
          viable_torso_constraints.matrix * braking_baseline;
      for (Eigen::Index row = 0; row < baseline_rate.size(); ++row) {
        *torso_viability_relaxation = std::max(
            *torso_viability_relaxation,
            std::max(viable_torso_constraints.lower(row) -
                         baseline_rate(row),
                     baseline_rate(row) -
                         viable_torso_constraints.upper(row)));
        viable_torso_constraints.lower(row) = std::min(
            viable_torso_constraints.lower(row), baseline_rate(row));
        viable_torso_constraints.upper(row) = std::max(
            viable_torso_constraints.upper(row), baseline_rate(row));
      }
    }
    const bool has_primary_task =
        primary_task_velocity.size() > 0 &&
        primary_task_jacobian.rows() == primary_task_velocity.size() &&
        primary_task_jacobian.cols() == decisionDofCount();

    // This helper is used only for PREPARE/HOLD/fault braking. Normal tracking
    // is solved directly inside the same dynamic feasible domain and bypasses
    // this projection completely.
    DecisionVector result = braking_baseline;
    bool projection_valid = bounds.valid && viable_torso_constraints.valid;
    bool torso_projection_qp_valid = projection_valid;
    if (projection_valid) {
      DecisionVector box_target =
          nominal_velocity.cwiseMax(projection_lower).cwiseMin(
              projection_upper);
      // Coupled torso constraints involve only the four lower-body joints.
      // Project those four coordinates locally; arms and base keep their own
      // independently followable commands.  The previous single 21-D ray
      // scalar let one waist constraint collapse both arm commands to zero.
      DecisionMatrix lower_constraint_matrix(
          viable_torso_constraints.matrix.rows(), kLowerBodyDof);
      DecisionVector fixed_rate =
          viable_torso_constraints.matrix * box_target;
      DecisionVector lower_target(kLowerBodyDof);
      DecisionVector lower_bound(kLowerBodyDof);
      DecisionVector upper_bound(kLowerBodyDof);
      for (int joint = 0; joint < kLowerBodyDof; ++joint) {
        const int index = lowerBodyDecisionIndex(joint);
        lower_constraint_matrix.col(joint) =
            viable_torso_constraints.matrix.col(index);
        fixed_rate.noalias() -=
            viable_torso_constraints.matrix.col(index) * box_target(index);
        lower_target(joint) = box_target(index);
        lower_bound(joint) = projection_lower(index);
        upper_bound(joint) = projection_upper(index);
      }
      const DecisionMatrix projection_hessian =
          2.0 * DecisionMatrix::Identity(kLowerBodyDof, kLowerBodyDof);
      const DecisionVector projection_gradient = -2.0 * lower_target;
      const DecisionVector constraint_lower =
          viable_torso_constraints.lower - fixed_rate;
      const DecisionVector constraint_upper =
          viable_torso_constraints.upper - fixed_rate;
      DecisionVector projected_lower_body;
      int projection_return_code = -1200;
      torso_projection_qp_valid = solveGeneralQp(
          request,projection_hessian, projection_gradient, lower_bound, upper_bound,
          lower_constraint_matrix, constraint_lower, constraint_upper,
          &projected_lower_body, &projection_return_code);
      if (torso_projection_qp_valid) {
        for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          box_target(lowerBodyDecisionIndex(joint)) =
              projected_lower_body(joint);
        }
      } else {
        // Numerical trouble in the optional four-variable preferred-workspace
        // projection is local: use the already proven-feasible braking point
        // for those four joints, while preserving arm/base progress.  A waist
        // QP must never latch a global 21-D braking fault.
        ROS_WARN_THROTTLE(
            1.0,
            "[VelocityIkShadow] lower-body torso projection QP failed "
            "(code=%d); braking lower body only",
            projection_return_code);
        for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          const int index = lowerBodyDecisionIndex(joint);
          box_target(index) = braking_baseline(index);
        }
      }
      result = box_target.cwiseMax(bounds.lower).cwiseMin(bounds.upper);
    }
    *task_scale = 1.0;
    *task_scaling_residual = 0.0;
    *task_scaling_qp_valid = projection_valid && torso_projection_qp_valid;
    if (has_primary_task) {
      *task_scaling_baseline =
          primary_task_jacobian * braking_baseline;
      *task_scaling_unscaled =
          primary_task_jacobian * nominal_velocity;
      const DecisionVector achieved = primary_task_jacobian * result;
      const DecisionVector task_direction =
          *task_scaling_unscaled - *task_scaling_baseline;
      const double direction_norm_squared = task_direction.squaredNorm();
      if (direction_norm_squared > 1.0e-12) {
        *task_scale = std::clamp(
            (achieved - *task_scaling_baseline).dot(task_direction) /
                direction_norm_squared,
            0.0, 1.0);
      }
      *task_scaling_residual = maxAbs(
          achieved - (*task_scaling_baseline +
                      *task_scale * task_direction));
    }
    if (!projection_valid) {
      result = calculateEmergencyBrakingVelocity(request);
      *emergency_acceleration_used = true;
      dynamic_supervisor_valid_ = false;
      if (dynamic_fault_self_heal_) {
        ROS_WARN_THROTTLE(
            1.0,
            "[VelocityIkShadow] dynamic supervisor transient infeasibility; "
            "applying single-tick emergency braking with automatic next-tick recovery");
      } else {
        ROS_ERROR_THROTTLE(
            1.0,
            "[VelocityIkShadow] dynamic supervisor became infeasible; "
            "latching emergency braking until a new session/generation");
        dynamic_fault_latched_ = true;
      }
    } else if (dynamic_fault_self_heal_) {
      dynamic_supervisor_valid_ = true;
      dynamic_fault_latched_ = false;
    }
    for (int i = 0; i < decisionDofCount(); ++i) {
      if (std::abs(result(i) - nominal_velocity(i)) > 1.0e-10) {
        (*boundary_brake)(i) = 1.0;
      }
      const double next_ddq =
          (result(i) - request.reference_dq(i)) / request.cycle_dt;
      if (std::abs(next_ddq) > acceleration_limit_(i) + 1.0e-8) {
        *emergency_acceleration_used = true;
      }
    }
    return result;
  }

  void initializeUnlockPlanner() {
    pnh_.param("unlock_transition_enabled", unlock_enabled_, false);
    if (!unlock_enabled_) return;
    pnh_.param("arm_follow_entry/return_gain", ready_return_gain_, preparation_gain_);
    pnh_.param("arm_follow_entry/return_joint_speed", ready_return_speed_, preparation_arm_velocity_limit_);
    if (!std::isfinite(ready_return_gain_) || ready_return_gain_ <= 0. ||
        !std::isfinite(ready_return_speed_) || ready_return_speed_ <= 0.)
      throw std::runtime_error("invalid ready-pose arm interpolation limits");
  }

  void updateUnlockLifecycle(const TargetSnapshot& raw, const TargetSnapshot& /*live*/,
      uint64_t base_epoch, bool /*allowed*/, bool prepare, bool admitted_prepare, const DecisionVector& /*measured*/,
      const DecisionVector& /*measured_dq*/, double /*dt*/) {
    if (!unlock_enabled_) return;
    if (prepare) {
      if (admitted_prepare) {
        unlock_epoch_ = raw.body.coordinate_epoch;
        unlock_base_epoch_ = base_epoch;
      }
      unlock_phase_ = UnlockPhase::Idle; unlock_key_valid_ = false;
      return;
    }
    unlock_phase_ = UnlockPhase::Done;
  }

  double maxArmAbs(const DecisionVector& vector) const {
    double result=0.;
    for(int a=0;a<2;++a)for(int j=0;j<7;++j)
      result=std::max(result,std::abs(vector[armDecisionIndex(a,j)]));
    return result;
  }

  void cancelReturnPath() {
    return_phase_=UnlockPhase::Idle;
  }

  void blockReturnPath(const char* reason) {
    if(return_phase_!=UnlockPhase::Blocked) {
      return_phase_=UnlockPhase::Blocked;
      ROS_ERROR_STREAM("[UnlockReturn] stopped: "<<reason<<"; reset/re-arm required");
    }
  }

  DecisionVector returnPathVelocity(const DecisionVector& goal,const DecisionVector& measured,
      const DecisionVector& measured_dq,double dt) {
    DecisionVector stopped=DecisionVector::Zero(decisionDofCount());
    const bool start = return_phase_ == UnlockPhase::Idle;
    if (start) {
      return_goal_ = goal;
      return_total_ = 0.;
    }
    if (return_phase_ == UnlockPhase::Blocked) return stopped;
    if (maxArmAbs(return_goal_ - goal) > 1e-8) { blockReturnPath("ready goal changed during return"); return stopped; }
    if (return_phase_ == UnlockPhase::Done) return stopped;
    return_total_ += dt;
    if (return_total_ > 30.) { blockReturnPath("return timeout"); return stopped; }

    // Advance toward the known ready angles on this very tick. TEST uses
    // preparation_gain and preparation_arm_velocity_limit for this operation.
    // A bounded interpolation fraction gives the same rate envelope while
    // the executing reference retains its velocity and acceleration.
    if (start) ROS_INFO("[UnlockReturn] interpolating directly to the ready joint angles");
    return_phase_ = UnlockPhase::Executing;
    if (maxArmAbs(reference_q_-goal) <= preparation_position_tolerance_ &&
        maxArmAbs(measured-goal) <= preparation_measured_position_tolerance_ &&
        maxArmAbs(reference_dq_) <= preparation_velocity_tolerance_ &&
        maxArmAbs(measured_dq) <= preparation_velocity_tolerance_) {
      return_phase_ = UnlockPhase::Done;
      return stopped;
    }
    DecisionVector desired = stopped;
    // Provably stable C^2 stopping-envelope + critically-damped terminal catch:
    // linear-zone characteristic poly tau_a*s^3 + s^2 + k_v*s + k_v*k_p = 0 has 3 strictly real
    // negative poles (tau_a*k_p <= 0.066 << 1) -> 0% overshoot, ZERO 3 Hz limit-cycle oscillation,
    // and smooth jerk-free transition even when X+A is pressed mid-swing!
    const double k_p = std::clamp(ready_return_gain_ * ready_entry_rate_scale_, 2.0, 5.5);
    const double k_v = std::max(14.0, 3.0 * k_p);
    const double alpha_a = -std::expm1(-dt / 0.012);
    for (int arm = 0; arm < kArmCount; ++arm) {
      for (int joint = 0; joint < kJointsPerArm; ++joint) {
        const int i = armDecisionIndex(arm, joint);
        const double v_max = std::min(velocity_limit_[i], ready_return_speed_ * ready_entry_rate_scale_);
        const double a_max = std::min(unlock_acceleration_, acceleration_limit_[i]);
        const double a_eff = 0.65 * a_max;
        const double e = goal[i] - reference_q_[i];
        const double e_abs = std::abs(e);
        const double e_c = a_eff / (k_p * k_p);
        double v_des = (e_abs <= e_c)
            ? (k_p * e)
            : std::copysign(std::sqrt(std::max(0.0, 2.0 * a_eff * (e_abs - 0.5 * e_c))), e);
        v_des = std::clamp(v_des, -v_max, v_max);
        const double a_target = std::clamp(k_v * (v_des - reference_dq_[i]), -a_max, a_max);
        const double a_bound = std::max(a_max, std::abs(reference_ddq_[i]));
        const double a_cmd = std::clamp(
            reference_ddq_[i] + alpha_a * (a_target - reference_ddq_[i]), -a_bound, a_bound);
        desired[i] = std::clamp(reference_dq_[i] + a_cmd * dt, -v_max, v_max);
      }
    }
    return desired;
  }

  bool automaticHoldEnabled() const {
    return automatic_hold_enabled_ || !takeover_started_;
  }

  bool baseTrackingRequiresHold(double translation_error, double yaw_error) const {
    return automaticHoldEnabled() &&
        (translation_error > base_tracking_translation_limit_ ||
         yaw_error > base_tracking_yaw_limit_);
  }

  bool executionTrackingRequiresHold() const {
    // Arm servo lag is diagnostic only; when lower_tracking_fault_hold_enabled_ is false
    // (production rigid default), lower-body servo lag is bounded via the soft elastic QP
    // leash instead of freezing the entire robot.
    if (!lower_tracking_fault_hold_enabled_) return false;
    return automaticHoldEnabled() &&
        lower_reference_tracking_error_ > lower_reference_tracking_hard_limit_;
  }

  void prepareTargetForTracking(TargetSnapshot& world_target,double target_age) {
    const double ff_budget=acquisition_.blend()*input_continuity_.budget;
    world_target.body_intent.desired_torso_velocity *= ff_budget;
    if(target_age>input_continuity_.config.grace)
      world_target.body_intent.desired_torso_velocity.setZero();
  }

  void shapeRigidTorso(TargetSnapshot& target,double dt) {
    auto& body=target.body_intent;
    if (!body.torso_valid) {
      rigid_torso_shaper_valid_=false;
      rigid_torso_accel_.setZero();
      rigid_torso_ff_smooth_.setZero();
      rigid_torso_activity_=0.0;
      rigid_torso_sag_vel_slow_=0.0;
      rigid_torso_sag_brake_scale_=1.0;
      rigid_torso_notch_valid_=false;
      rigid_torso_notch_p_.fill(0.0);
      rigid_torso_notch_v_.fill(0.0);
      rigid_torso_yaw_activity_=0.0;
      rigid_torso_yaw_vel_slow_=0.0;
      rigid_torso_yaw_vel_coh_=0.0;
      rigid_torso_yaw_brake_scale_=1.0;
      return;
    }
    if (!rigid_torso_shaper_valid_) {
      rigid_torso_position_=torsoFeatureInContext(kinematicReferenceQ(),plant_context_.get(),&q_full_);
      rigid_torso_velocity_.setZero();
      rigid_torso_accel_.setZero();
      rigid_torso_ff_smooth_.setZero();
      rigid_torso_activity_=0.0;
      rigid_torso_sag_vel_slow_=0.0;
      rigid_torso_sag_brake_scale_=1.0;
      rigid_torso_notch_valid_=false;
      rigid_torso_notch_p_.fill(0.0);
      rigid_torso_notch_v_.fill(0.0);
      rigid_torso_yaw_activity_=0.0;
      rigid_torso_yaw_vel_slow_=0.0;
      rigid_torso_yaw_vel_coh_=0.0;
      rigid_torso_yaw_brake_scale_=1.0;
      if (torso_zero_folded_leg_ && reference_initialized_) {
        const double q_kn0 = reference_q_(lowerBodyDecisionIndex(0));
        const double q_lg0 = reference_q_(lowerBodyDecisionIndex(1));
        if (q_lg0 < -0.040) {
          bow_manifold_armed_ = false;
          bow_manifold_gate_ = 0.0;
        } else if (q_lg0 > -0.022 && q_kn0 < 0.045) {
          bow_manifold_armed_ = true;
          bow_manifold_gate_ = 1.0;
        }
      }
      rigid_torso_shaper_valid_=true;
    }
    Eigen::Vector4d goal=body.desired_torso_feature;
    goal[3]=rigid_torso_position_[3]+shortestAngularDelta(rigid_torso_position_[3],goal[3]);

    // Decoupled 2-channel 3rd-order C^2 critically damped torso shaper:
    // 1) Sagittal (x, z, pitch): calm 1.15 Hz -> 2.15 Hz below the ~2.55 Hz torso/chest-strap
    //    cantilever resonance, paired with a unit-DC-gain 2.55 Hz soft anti-resonance notch (Q=1.11,
    //    depth=0.78 -> -13.2 dB notch + 3rd-order rolloff = -21 dB at 2.55 Hz), 50 ms FF LPF,
    //    causal deceleration brake, and passivity-bounded g_ff <= 0.24 (0% overshoot, silky bends).
    // 2) Yaw (pure rotation, zero gravity load): dedicated ultra-agile C^2 channel with 16 ms FF
    //    smoothing, 1.8 Hz -> max(5.5, 1.8*f_ref) (~6.5 Hz) bandwidth, causal deceleration guard,
    //    and passivity-bounded g_ff <= 0.48 -> ~0 ms lag, 0% overshoot, zero jerk!
    const double a_ff_sag=1.0-std::exp(-dt/0.050);
    const double a_ff_yaw=1.0-std::exp(-dt/0.008);
    for (int i=0; i<3; ++i) {
      rigid_torso_ff_smooth_[i] += a_ff_sag * (body.desired_torso_velocity[i] - rigid_torso_ff_smooth_[i]);
    }
    const double vy_raw = body.desired_torso_velocity[3];
    rigid_torso_ff_smooth_[3] += a_ff_yaw * (vy_raw - rigid_torso_ff_smooth_[3]);

    // Elevation-adaptive structural anti-resonance parameters:
    const double elev_u = std::clamp(1.0 - bow_manifold_gate_, 0.0, 1.0);
    const double sag_notch_hz = 2.55 - 0.80 * elev_u;
    const double sag_notch_zeta = 0.35 + 0.07 * elev_u;
    const double sag_notch_depth = 0.78 + 0.08 * elev_u;
    const double sag_cap_hz = 2.45 - 0.95 * elev_u;
    const double sag_static_cap_hz = 1.20 - 0.25 * elev_u;
    const double sag_ff_cap = 0.30 - 0.20 * elev_u;

    // Exact analytical ZOH bandpass-subtraction soft notch (H(0)=1, dt-jitter-invariant, zero startup kick):
    auto applySagNotch = [&](int ch, double u) -> double {
      const double kW0 = 2.0 * M_PI * sag_notch_hz;
      const double wd = kW0 * std::sqrt(1.0 - sag_notch_zeta * sag_notch_zeta);
      const double sigma = sag_notch_zeta * kW0;
      if (!rigid_torso_notch_valid_) {
        rigid_torso_notch_p_[ch] = u;
        rigid_torso_notch_v_[ch] = 0.0;
        return u;
      }
      const double e0 = rigid_torso_notch_p_[ch] - u;
      const double v0 = rigid_torso_notch_v_[ch];
      const double decay = std::exp(-sigma * dt);
      const double c = std::cos(wd * dt);
      const double s = std::sin(wd * dt);
      rigid_torso_notch_p_[ch] = u + decay * (e0 * c + ((v0 + sigma * e0) / wd) * s);
      rigid_torso_notch_v_[ch] = decay * (v0 * c - ((sigma * v0 + kW0 * kW0 * e0) / wd) * s);
      return u - sag_notch_depth * (2.0 * sag_notch_zeta / kW0) * rigid_torso_notch_v_[ch];
    };
    const double goal_z_notched = applySagNotch(0, goal[1]);
    const double goal_p_notched = applySagNotch(1, goal[2]);
    const double ff_z_notched = applySagNotch(2, rigid_torso_ff_smooth_[1]);
    const double ff_p_notched = applySagNotch(3, rigid_torso_ff_smooth_[2]);
    rigid_torso_notch_valid_ = true;

    const Eigen::Vector4d err_now=goal-rigid_torso_position_;
    const double err_sag=std::max({
        std::abs(err_now[0])/0.018, std::abs(goal_z_notched - rigid_torso_position_[1])/0.018,
        std::abs(goal_p_notched - rigid_torso_position_[2])/0.042});
    const double vel_sag=std::max({
        std::abs(rigid_torso_ff_smooth_[0])/0.06, std::abs(ff_z_notched)/0.06,
        std::abs(ff_p_notched)/0.14});
    const double raw_sag=std::clamp(std::max(err_sag, vel_sag), 0.0, 1.0);
    const double sm_sag=raw_sag*raw_sag*(3.0-2.0*raw_sag);
    const double a_act_sag=1.0-std::exp(-dt/(sm_sag>rigid_torso_activity_ ? 0.040 : 0.220));
    rigid_torso_activity_=std::clamp(
        rigid_torso_activity_+a_act_sag*(sm_sag-rigid_torso_activity_), 0.0, 1.0);

    // Causal sagittal pitch deceleration/reversal brake (twin of yaw guard): cuts FF cleanly on
    // bend bottom-out and stand-up arrival so the 30 kg upper body settles with zero rebound wobble.
    constexpr double kSagSlowTau = 0.045;
    const double vp_raw = body.desired_torso_velocity[2];
    const double vp_sm = ff_p_notched;
    rigid_torso_sag_vel_slow_ += (1.0 - std::exp(-dt / kSagSlowTau)) * (vp_sm - rigid_torso_sag_vel_slow_);
    double sag_brake_des = 1.0;
    const double vp_sm_abs = std::abs(vp_sm);
    if (vp_sm_abs > 0.05) {
      const double vp_sl_abs = std::max(std::abs(rigid_torso_sag_vel_slow_), 0.05);
      const double cur_abs = std::min(vp_sm_abs, std::abs(vp_raw));
      const double rel_drop = std::max(0.0, (vp_sl_abs - cur_abs) / vp_sl_abs);
      const double sag_hz_nom = std::min(sag_cap_hz, torso_reference_frequency_);
      const double t_lead_nom = (3.0 * sag_ff_cap) / (2.0 * M_PI * velocity_ik::thirdOrderPositionNaturalHz(sag_hz_nom));
      const double excess_decel = std::max(0.0, (rel_drop / kSagSlowTau) * t_lead_nom - 0.04);
      const double des_decel = std::clamp(1.0 - 2.0 * excess_decel, 0.0, 1.0);
      const double same_dir_ratio = (vp_raw * vp_sm) / (vp_sm * vp_sm);
      const double des_dir = (same_dir_ratio < 0.55) ? std::clamp(same_dir_ratio / 0.55, 0.0, 1.0) : 1.0;
      sag_brake_des = std::min(des_decel, des_dir);
    }
    const double a_sb = 1.0 - std::exp(-dt / (sag_brake_des < rigid_torso_sag_brake_scale_ ? 0.010 : 0.030));
    rigid_torso_sag_brake_scale_ += a_sb * (sag_brake_des - rigid_torso_sag_brake_scale_);

    const double a_coh_yaw = 1.0 - std::exp(-dt / 0.045);
    rigid_torso_yaw_vel_coh_ += a_coh_yaw * (vy_raw - rigid_torso_yaw_vel_coh_);
    const double err_yaw = std::clamp((std::abs(err_now[3]) - 0.0085) / 0.016, 0.0, 1.0);
    const double vel_yaw = std::clamp((std::abs(rigid_torso_yaw_vel_coh_) - 0.115) / 0.12, 0.0, 1.0);
    const double raw_yaw = std::max(err_yaw, vel_yaw);
    const double sm_yaw=raw_yaw*raw_yaw*(3.0-2.0*raw_yaw);
    const double a_act_yaw=1.0-std::exp(-dt/(sm_yaw>rigid_torso_yaw_activity_ ? 0.018 : 0.160));
    rigid_torso_yaw_activity_=std::clamp(
        rigid_torso_yaw_activity_+a_act_yaw*(sm_yaw-rigid_torso_yaw_activity_), 0.0, 1.0);

    // De-noised causal yaw deceleration guard: driven by smoothed vy_sm (16 ms LPF) vs 30 ms slow
    // envelope with a small speed-ripple deadzone so noisy chest-strap turns NEVER stutter mid-turn,
    // while genuine stops & reversals still cut FF smoothly for 0% overshoot.
    constexpr double kYawSlowTau = 0.030;
    const double vy_sm = rigid_torso_ff_smooth_[3];
    rigid_torso_yaw_vel_slow_ += (1.0 - std::exp(-dt / kYawSlowTau)) * (vy_sm - rigid_torso_yaw_vel_slow_);
    double yaw_brake_des = 1.0;
    const double vy_sm_abs = std::abs(vy_sm);
    if (vy_sm_abs > 0.08) {
      const double vy_sl_abs = std::max(std::abs(rigid_torso_yaw_vel_slow_), 0.08);
      const double cur_abs = std::min(vy_sm_abs, std::abs(vy_raw));
      const double rel_drop = std::max(0.0, (vy_sl_abs - cur_abs) / vy_sl_abs);
      const double yaw_hz_nom = std::max(9.8, 2.70 * torso_reference_frequency_);
      const double t_lead_nom = (3.0 * 0.48) / (2.0 * M_PI * velocity_ik::thirdOrderPositionNaturalHz(yaw_hz_nom));
      const double excess_decel = std::max(0.0, (rel_drop / kYawSlowTau) * t_lead_nom - 0.03);
      const double des_decel = std::clamp(1.0 - 2.6 * excess_decel, 0.0, 1.0);
      const double same_dir_ratio = (vy_raw * vy_sm) / (vy_sm * vy_sm);
      const double des_dir = (same_dir_ratio < 0.68) ? std::clamp(same_dir_ratio / 0.68, 0.0, 1.0) : 1.0;
      yaw_brake_des = std::min(des_decel, des_dir);
    }
    const double a_yb = 1.0 - std::exp(-dt / (yaw_brake_des < rigid_torso_yaw_brake_scale_ ? 0.0040 : 0.020));
    rigid_torso_yaw_brake_scale_ += a_yb * (yaw_brake_des - rigid_torso_yaw_brake_scale_);

    const double sag_max_hz=std::min(sag_cap_hz, torso_reference_frequency_);
    const double sag_static_hz=std::min(sag_static_cap_hz, sag_max_hz);
    const double sag_hz=sag_static_hz+(sag_max_hz-sag_static_hz)*rigid_torso_activity_*rigid_torso_activity_;
    const double w_sag=2.0*M_PI*velocity_ik::thirdOrderPositionNaturalHz(sag_hz);
    const double g_ff_sag=sag_ff_cap*rigid_torso_activity_*rigid_torso_activity_*rigid_torso_sag_brake_scale_;

    const double yaw_static_hz=std::min(1.80, torso_reference_frequency_);
    const double yaw_max_hz=std::max(9.8, 2.70 * torso_reference_frequency_);
    const double yaw_hz=yaw_static_hz+(yaw_max_hz-yaw_static_hz)*rigid_torso_yaw_activity_*rigid_torso_yaw_activity_;
    const double w_yaw=2.0*M_PI*velocity_ik::thirdOrderPositionNaturalHz(yaw_hz);
    double g_ff_yaw=0.48*rigid_torso_yaw_activity_*rigid_torso_yaw_activity_*rigid_torso_yaw_brake_scale_;
    if (vy_raw * rigid_torso_yaw_vel_slow_ <= 0.0) {
      g_ff_yaw = 0.0;
    } else if (std::abs(vy_raw) < 0.94 * std::abs(rigid_torso_yaw_vel_slow_)) {
      const double r_dec = std::clamp(std::abs(vy_raw) / std::max(std::abs(rigid_torso_yaw_vel_slow_), 0.08), 0.0, 1.0);
      g_ff_yaw *= r_dec * r_dec;
    }

    // All-angle C^infinity standstill quartic tremor well on yaw (radius ~0.57 deg, gated ONLY when
    // rigid_torso_yaw_activity_ < 0.08): keeps waist rock-solid at ANY heading (0 deg, +-45 deg, +-90 deg)
    // while collapsing smoothly to exact 1:1 linear with ZERO zero-crossing pause during active turns!
    const double yaw_well_gate = smoothStep01((0.08 - rigid_torso_yaw_activity_) / 0.08);
    const double r_yaw_well = yaw_well_gate * 0.010;
    double goal_yaw_eff = goal[3];
    if (r_yaw_well > 1.0e-6) {
      const double dy = goal[3] - rigid_torso_position_[3];
      const double dy2 = dy * dy;
      const double d4 = dy2 * dy2;
      const double r2 = r_yaw_well * r_yaw_well;
      const double r4 = r2 * r2;
      const double g4_yaw = (d4 + 0.08 * r4) / (d4 + r4);
      goal_yaw_eff = rigid_torso_position_[3] + g4_yaw * dy;
    }

    auto stepAxis = [&](int idx, double g_axis, double ff_axis, double w, double g_ff) {
      const double teff = g_axis + (3.0 / w) * (g_ff * ff_axis);
      const double A = rigid_torso_position_[idx] - teff;
      const double B = rigid_torso_velocity_[idx] + w * A;
      const double C = 0.5 * (rigid_torso_accel_[idx] + 2.0 * w * rigid_torso_velocity_[idx] + w * w * A);
      const double S = A + B * dt + C * dt * dt;
      const double D = B + 2.0 * C * dt;
      const double decay = std::exp(-w * dt);
      rigid_torso_position_[idx] = teff + S * decay;
      rigid_torso_velocity_[idx] = (D - w * S) * decay;
      rigid_torso_accel_[idx] = (2.0 * C - 2.0 * w * D + w * w * S) * decay;
    };
    stepAxis(0, goal[0], rigid_torso_ff_smooth_[0], w_sag, g_ff_sag);
    stepAxis(1, goal_z_notched, ff_z_notched, w_sag, g_ff_sag);
    stepAxis(2, goal_p_notched, ff_p_notched, w_sag, g_ff_sag);
    stepAxis(3, goal_yaw_eff, rigid_torso_ff_smooth_[3], w_yaw, g_ff_yaw);
    body.desired_torso_feature=rigid_torso_position_;
    body.desired_torso_velocity=rigid_torso_velocity_;
  }

  void shapeContinuousTarget(TargetSnapshot& world_target,const TargetSnapshot& target,
      double tick_start_ns,double cycle_dt) {
      {
        const bool optical_hand = target.source ==
            wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_QUEST_HAND_TRACKING;
        if(optical_hand!=last_optical_shaper_source_) {
          last_optical_shaper_source_=optical_hand;
        }
        const double position_cutoff_hz = optical_hand ?
            optical_hand_position_cutoff_hz_ : hand_position_cutoff_hz_;
        const double orientation_cutoff_hz = optical_hand ?
            optical_hand_orientation_cutoff_hz_ : hand_orientation_cutoff_hz_;
        const bool raw_torso_valid = world_target.body_intent.torso_valid;
        const double raw_torso_yaw = world_target.body_intent.desired_torso_feature(3);
        const double raw_torso_yaw_vel = world_target.body_intent.desired_torso_velocity(3);
        if (world_target.worldAligned()) shapeRigidTorso(world_target, cycle_dt);
        const bool co_rot_shaper_active =
            decouple_waist_from_hands_ &&
            world_target.worldAligned() &&
            raw_torso_valid &&
            world_target.torso_control_enabled &&
            world_target.torso_twist_valid &&
            rigid_bandwidth_.coherent_filter_enabled;
        double base_delta_psi_sh = 0.0;
        double base_dpsi_pre = 0.0;
        double base_dpsi_sh_out = 0.0;
        double base_raw_yaw_vel = 0.0;
        double base_yaw_act = 0.0;
        Eigen::Vector3d p_pivot_sh = Eigen::Vector3d::Zero();
        if (co_rot_shaper_active) {
          const double psi_sh = world_target.body_intent.desired_torso_feature(3);
          base_yaw_act = smoothStep01((rigid_torso_yaw_activity_ - 0.05) / 0.15);
          if (!hand_corot_shaper_yaw_valid_) {
            hand_corot_shaper_yaw_ = psi_sh;
            hand_corot_shaper_yaw_valid_ = true;
            hand_corot_blend_ = {{0.0, 0.0}};
          }
          base_delta_psi_sh = shortestAngularDelta(hand_corot_shaper_yaw_, psi_sh);
          hand_corot_shaper_yaw_ = psi_sh;
          base_dpsi_pre = std::clamp(
              shortestAngularDelta(raw_torso_yaw, psi_sh), -0.5 * M_PI, 0.5 * M_PI);
          base_dpsi_sh_out = world_target.body_intent.desired_torso_velocity(3);
          base_raw_yaw_vel = raw_torso_yaw_vel;
          if (std::abs(base_delta_psi_sh) > 1.0e-9 || std::abs(base_dpsi_pre) > 1.0e-7 ||
              std::abs(base_dpsi_sh_out) > 1.0e-6 || std::abs(base_raw_yaw_vel) > 1.0e-6) {
            setPlantDecisionPositions(kinematicReferenceQ());
            const std::string& ref_name = handReferenceFrame(world_target);
            p_pivot_sh = plant_->GetFrameByName(torso_frame_name_)
                .CalcPose(*plant_context_, plant_->GetFrameByName(ref_name)).translation();
          }
        } else {
          hand_corot_shaper_yaw_valid_ = false;
          hand_corot_blend_ = {{0.0, 0.0}};
        }
        for(int arm=0;arm<kArmCount;++arm) {
          auto& a=world_target.arm[arm];
          bool just_unheld = false;
          if (world_target.worldAligned()) {
            if (world_target.arm_occluded_hold[arm]) {
              rigid_shaper_held_[arm]=true;
              rigid_coherent_state_[arm].reset();
              rigid_inc_clutch_[arm].ipc_offset_valid = false;
              continue;
            }
            if (rigid_shaper_held_[arm]) {
              setPlantDecisionPositions(kinematicReferenceQ());
              const std::string& ref_name = handReferenceFrame(world_target);
              const auto& ref_frame = plant_->GetFrameByName(ref_name);
              const auto pose=plant_->GetFrameByName(hand_frame_names_[arm]).CalcPose(*plant_context_, ref_frame);
              hand_reference_[arm].reset(actualHandPoint(arm,pose,ref_name));
              hand_rotation_reference_[arm].reset(Eigen::Quaterniond(pose.rotation().matrix()));
              if (rigid_input_ && rigid_teleop_mode_ == "incremental") {
                const DecisionJacobian3d jp = handTranslationJacobian(arm, ref_name);
                const DecisionJacobian3d jr = frameAngularJacobianRelative(hand_frame_names_[arm], ref_name);
                hand_reference_[arm].v = jp * reference_dq_;
                hand_rotation_reference_[arm].v = jr * reference_dq_;
                hand_reference_[arm].a = jp * reference_ddq_;
                hand_rotation_reference_[arm].a = jr * reference_ddq_;
              }
              rigid_coherent_state_[arm].seed(
                  hand_reference_[arm].p, hand_rotation_reference_[arm].q,
                  hand_reference_[arm].v, hand_rotation_reference_[arm].v);
              rigid_shaper_held_[arm]=false;
              just_unheld = true;
            }
          }
          shiftHandPoint(a, arm, 1.);
          if (world_target.worldAligned() && rigid_input_ && rigid_teleop_mode_ == "incremental") {
            auto& cl = rigid_inc_clutch_[arm];
            if (just_unheld) {
              const Eigen::Vector3d pos_diff = hand_reference_[arm].p - a.hand_position;
              const double ori_diff =
                  hand_rotation_reference_[arm].q.angularDistance(a.hand_orientation);
              if (pos_diff.norm() <= 0.08 && ori_diff <= 0.35) {
                cl.ipc_ctrl_offset = pos_diff;
                Eigen::Quaterniond q_in = a.hand_orientation.normalized();
                Eigen::Quaterniond q_fk = hand_rotation_reference_[arm].q.normalized();
                if (q_in.coeffs().dot(q_fk.coeffs()) < 0.0) q_fk.coeffs() *= -1.0;
                cl.ipc_rot_offset = (q_in.conjugate() * q_fk).normalized();
              } else {
                cl.ipc_ctrl_offset.setZero();
                cl.ipc_rot_offset = Eigen::Quaterniond::Identity();
              }
              cl.ipc_offset_valid = true;
            }
            if (cl.ipc_offset_valid) {
              a.hand_position += cl.ipc_ctrl_offset;
              a.hand_orientation = (a.hand_orientation * cl.ipc_rot_offset).normalized();
            }
            if (just_unheld) {
              // Zero any in-flight IPC twist on tick 0 of incremental re-grip so the hand starts
              // at exact FK pose with zero velocity impulse, then ramps in smoothly via quintic clutch.
              a.hand_linear_ff.setZero();
              a.hand_angular_ff.setZero();
            }
          }
          // Match test's default fixed-bandwidth path: shape the immutable
          // observation directly, with no source-age extrapolation.
          double arm_corot_gain = 0.0;
          if (co_rot_shaper_active && world_target.arm_twist_valid[arm] && !just_unheld) {
            const Eigen::Vector3d v_waist_rot =
                Eigen::Vector3d(0.0, 0.0, base_raw_yaw_vel).cross(a.hand_position - p_pivot_sh);
            const double v_rot_sq = v_waist_rot.squaredNorm();
            if (v_rot_sq > 1.0e-4) {
              const double proj = a.hand_linear_ff.dot(v_waist_rot) / v_rot_sq;
              const double des_blend = smoothStep01((proj - 0.20) / 0.40);
              const double tau_b = (base_yaw_act < 0.05) ? 0.003 : 0.015;
              const double alpha_b = 1.0 - std::exp(-cycle_dt / tau_b);
              hand_corot_blend_[arm] += alpha_b * (des_blend - hand_corot_blend_[arm]);
            } else if (base_yaw_act < 0.01) {
              hand_corot_blend_[arm] = 0.0;
            }
            arm_corot_gain = base_yaw_act * hand_corot_blend_[arm];
          } else {
            hand_corot_blend_[arm] = 0.0;
          }
          const double delta_psi_sh = arm_corot_gain * base_delta_psi_sh;
          const double dpsi_pre = arm_corot_gain * base_dpsi_pre;
          const double dpsi_sh_out = arm_corot_gain * base_dpsi_sh_out;
          const double raw_yaw_vel_eff = arm_corot_gain * base_raw_yaw_vel;
          const bool co_rot_arm =
              arm_corot_gain > 1.0e-4 &&
              (std::abs(delta_psi_sh) > 1.0e-9 || std::abs(dpsi_pre) > 1.0e-7 ||
               std::abs(dpsi_sh_out) > 1.0e-6 || std::abs(raw_yaw_vel_eff) > 1.0e-6);
          if (world_target.worldAligned()) {
            const double age = (tick_start_ns - world_target.observation_ns[arm]) * 1.e-9;
            if (co_rot_arm) {
              if (std::abs(delta_psi_sh) > 1.0e-9) {
                const double cd = std::cos(delta_psi_sh), sd = std::sin(delta_psi_sh);
                Eigen::Matrix3d Rd;
                Rd << cd, -sd, 0.0,
                      sd,  cd, 0.0,
                      0.0, 0.0, 1.0;
                const Eigen::Quaterniond qd(
                    Eigen::AngleAxisd(delta_psi_sh, Eigen::Vector3d::UnitZ()));
                auto rotPt = [&](Eigen::Vector3d& pt) { pt = p_pivot_sh + Rd * (pt - p_pivot_sh); };
                auto rotVec = [&](Eigen::Vector3d& v) { v = Rd * v; };
                auto rotQ = [&](Eigen::Quaterniond& q) { q = (qd * q).normalized(); };
                auto& hr = hand_reference_[arm];
                auto& hrr = hand_rotation_reference_[arm];
                auto& st = rigid_coherent_state_[arm];
                rotPt(hr.p); rotVec(hr.v); rotVec(hr.a);
                rotQ(hrr.q); rotVec(hrr.v); rotVec(hrr.a);
                if (st.initialized) {
                  rotPt(st.pos_fast.p); rotVec(st.pos_fast.v);
                  rotPt(st.pos_base.p); rotVec(st.pos_base.v);
                  rotQ(st.rot_fast.q);  rotVec(st.rot_fast.v);
                  rotQ(st.rot_base.q);  rotVec(st.rot_base.v);
                  rotVec(st.v_ff_smooth); rotVec(st.w_ff_smooth);
                  rotVec(st.v_dir_s1); rotVec(st.v_dir_vec);
                  rotVec(st.w_dir_s1); rotVec(st.w_dir_vec);
                  rotVec(st.v_brake_slow); rotVec(st.w_brake_slow);
                  st.coRotateResonanceStates(Rd);
                  if (st.prop_valid) {
                    rotPt(st.last_raw_pos); rotPt(st.last_prop_pos);
                    rotQ(st.last_raw_rot);  rotQ(st.last_prop_rot);
                    rotVec(st.arrival_pos_offset); rotVec(st.arrival_rot_offset);
                  }
                }
              }
              const double cp = std::cos(dpsi_pre), sp = std::sin(dpsi_pre);
              Eigen::Matrix3d R_pre;
              R_pre << cp, -sp, 0.0,
                       sp,  cp, 0.0,
                       0.0, 0.0, 1.0;
              const Eigen::Quaterniond q_pre(
                  Eigen::AngleAxisd(dpsi_pre, Eigen::Vector3d::UnitZ()));
              const Eigen::Vector3d r_in = R_pre * (a.hand_position - p_pivot_sh);
              const Eigen::Vector3d p_in = p_pivot_sh + r_in;
              const Eigen::Quaterniond q_in = (q_pre * a.hand_orientation).normalized();
              const Eigen::Vector3d omega_raw(0.0, 0.0, raw_yaw_vel_eff);
              const Eigen::Vector3d v_rel = R_pre * a.hand_linear_ff - omega_raw.cross(r_in);
              const Eigen::Vector3d w_rel = R_pre * a.hand_angular_ff - omega_raw;
              rigid_bandwidth_.stepCoherent(hand_reference_[arm], hand_rotation_reference_[arm],
                  rigid_coherent_state_[arm],
                  p_in, q_in, v_rel, w_rel,
                  world_target.arm_twist_valid[arm],
                  world_target.pose_time_domain==wheel_arm_abs_vel::RigidTeleopTarget::POSE_TIME_PREDICTED_DISPLAY,
                  age, cycle_dt);
            } else {
              rigid_bandwidth_.stepCoherent(hand_reference_[arm], hand_rotation_reference_[arm],
                  rigid_coherent_state_[arm],
                  a.hand_position, a.hand_orientation, a.hand_linear_ff, a.hand_angular_ff,
                  world_target.arm_twist_valid[arm],
                  world_target.pose_time_domain==wheel_arm_abs_vel::RigidTeleopTarget::POSE_TIME_PREDICTED_DISPLAY,
                  age, cycle_dt);
            }
          } else {
            if(!optical_hand && hand_position_filter_order_==3)
              velocity_ik::stepThirdOrderPosition(hand_reference_[arm],a.hand_position,cycle_dt,position_cutoff_hz);
            else
              velocity_ik::stepFixedVector(hand_reference_[arm],a.hand_position,cycle_dt,position_cutoff_hz);
            if(!optical_hand && hand_orientation_filter_order_==3)
              velocity_ik::stepThirdOrderRotation(hand_rotation_reference_[arm],a.hand_orientation,cycle_dt,orientation_cutoff_hz);
            else
              velocity_ik::stepFixedRotation(hand_rotation_reference_[arm],a.hand_orientation,cycle_dt,orientation_cutoff_hz);
          }
          a.hand_position=hand_reference_[arm].p;
          a.hand_orientation=hand_rotation_reference_[arm].q;
          if (co_rot_arm) {
            const Eigen::Vector3d omega_sh(0.0, 0.0, dpsi_sh_out);
            a.hand_linear_ff=hand_reference_[arm].v + omega_sh.cross(a.hand_position - p_pivot_sh);
            a.hand_angular_ff=hand_rotation_reference_[arm].v + omega_sh;
          } else {
            a.hand_linear_ff=hand_reference_[arm].v;
            a.hand_angular_ff=hand_rotation_reference_[arm].v;
          }
          shiftHandPoint(a, arm, -1.);
          if (a.elbow_valid) {
            if(!optical_hand && hand_position_filter_order_==3)
              velocity_ik::stepThirdOrderPosition(elbow_reference_[arm],a.elbow_position,cycle_dt,position_cutoff_hz);
            else
              velocity_ik::stepFixedVector(elbow_reference_[arm],a.elbow_position,cycle_dt,position_cutoff_hz);
            a.elbow_position=elbow_reference_[arm].p;
            a.elbow_linear_ff=elbow_reference_[arm].v;
          } else {
            elbow_reference_[arm].valid=false;
            a.elbow_linear_ff.setZero();
          }
        }
        if (!world_target.worldAligned() && world_target.body_intent.torso_valid) {
          auto& body=world_target.body_intent;
          if(!torso_reference_.valid)
            torso_reference_.reset(torsoFeatureInContext(reference_q_,plant_context_.get(),&q_full_).tail<3>());
          Eigen::Vector3d p=body.desired_torso_feature.tail<3>();
          p.z()=torso_reference_.p.z()+shortestAngularDelta(torso_reference_.p.z(),p.z());
          // Deliberately low-bandwidth execution, NOT the chest measurement
          // used for hand geometry. Raw body FF must not bypass this shaper.
          torso_reference_.step(p,Eigen::Vector3d::Zero(),cycle_dt,torso_reference_frequency_);
          if (world_target.torso_position_hold) {
            torso_reference_.p.head<2>() =
                torsoFeatureInContext(reference_q_,plant_context_.get(),&q_full_).segment<2>(1);
            torso_reference_.v.head<2>().setZero();
          }
          body.desired_torso_feature.tail<3>()=torso_reference_.p;
          body.desired_torso_velocity.tail<3>()=torso_reference_.v;
        }
      }
  }

  void acceptExecutionFeedback(const wheel_arm_abs_vel::WholeBodyIkReference::ConstPtr& msg) {
          if (!msg || msg->producer_instance != execution_instance_ ||
              msg->q.size() != static_cast<std::size_t>(decisionDofCount()) ||
              msg->dq.size() != msg->q.size() || msg->ddq.size() != msg->q.size()) return;
          std::lock_guard<std::mutex> lock(data_mutex_);
          if (execution_feedback_freshness_.accept(msg->execution_clock_domain,
                  msg->execution_owner_instance, 0, 0, msg->owner_feedback_seq,
                  msg->generated_monotonic_ns, velocity_ik_execution::executionSteadyNs(),
                  msg->header.stamp.toNSec(), ros::Time::now().toNSec(), 50000000) !=
              velocity_ik_execution::ClockedReferenceFreshness::Result::NewSample) return;
          execution_feedback_ = msg;
          execution_feedback_receive_ns_ = monotonicNs();
          if (msg->execution_clock_domain == execution_clock_domain_ &&
              msg->generated_monotonic_ns > 0) {
            last_owner_feedback_steady_ns_.store(
                msg->generated_monotonic_ns, std::memory_order_relaxed);
          }

  }

  void controllerStartupArmPoseCallback(const sensor_msgs::JointState::ConstPtr& pose) {
    if (!pose || !use_controller_startup_arm_pose_ ||
        pose->header.frame_id != "robot_version/" + std::to_string(robot_version_) ||
        pose->position.size() != kDualArmDof || pose->name.size() != kDualArmDof) {
      ROS_ERROR_THROTTLE(2.0, "[VelocityIk] Rejecting controller startup pose with mismatched model/layout");
      return;
    }
    for (int joint = 0; joint < kDualArmDof; ++joint) {
      const int index = armDecisionIndex(joint / kJointsPerArm, joint % kJointsPerArm);
      const double q = pose->position.at(joint);
      if (pose->name.at(joint) != dof_layout_.decisionNames().at(index) ||
          !std::isfinite(q) || q < joint_safe_lower_(index) || q > joint_safe_upper_(index)) {
        ROS_ERROR_THROTTLE(2.0, "[VelocityIk] Rejecting controller startup pose outside the arm safety envelope or joint ordering");
        return;
      }
    }
    std::lock_guard<std::mutex> lock(controller_startup_arm_pose_mutex_);
    if (controller_startup_arm_pose_) {
      if (pose->position != controller_startup_arm_pose_->position)
        ROS_ERROR_THROTTLE(2.0, "[VelocityIk] Controller startup arm pose changed; restart IK to adopt a new endpoint");
      return;
    }
    controller_startup_arm_pose_ = pose;
  }

  wheel_arm_abs_vel::RigidTeleopAnchor rigidAnchor(const DecisionVector& q,const DecisionVector& measured,
                                                    const TargetSnapshot& target) {
    wheel_arm_abs_vel::RigidTeleopAnchor anchor;
    anchor.header.frame_id=world_frame_name_; anchor.header.stamp=ros::Time::now();
    anchor.generated_monotonic_ns=rigid_teleop::hostTimeNs();
    DecisionVector q_fk = q;
    if (reachability_base_enabled_ && enable_base_motion_ && active_base_pose_initialized_) {
      q_fk(baseDecisionIndex(0)) = active_base_pose_.x();
      q_fk(baseDecisionIndex(1)) = active_base_pose_.y();
      q_fk(baseDecisionIndex(2)) = active_base_pose_.z();
    }
    const auto torso=torsoFeatureInContext(q_fk,scratch_context_.get(),&scratch_q_full_);
    std::copy_n(torso.data(),4,anchor.torso_feature.begin());
    for (int a=0;a<2;++a) {
      const auto fk=plant_->GetFrameByName(hand_frame_names_[a]).CalcPoseInWorld(*scratch_context_);
      anchor.tcp_pose[a]=toPose(fk.translation(),Eigen::Quaterniond(fk.rotation().matrix()));
      rigid_teleop::setXyz(anchor.control_to_tcp_local[a],-wrist_points_[a].from_tcp);
      anchor.error_valid[a]=target.worldAligned() && target.arm_pose_valid[a] && !target.arm_occluded_hold[a];
      if (anchor.error_valid[a]) anchor.reference_position_error[a]=(fk.p-target.arm[a].hand_position).norm();
    }
    const auto measured_feature=torsoFeatureInContext(measured,scratch_context_.get(),&scratch_q_full_);
    std::copy_n(measured_feature.data(),4,anchor.measured_torso_feature.begin());
    const auto torso_measured=plant_->GetFrameByName(torso_frame_name_).CalcPoseInWorld(*scratch_context_);
    anchor.measured_torso_orientation=toPose(torso_measured.translation(),
        Eigen::Quaterniond(torso_measured.rotation().matrix())).orientation;
    anchor.source_frame_seq=target.source_frame_seq;
    anchor.session_id=target.session_id;
    anchor.base_realign_seq=target.base_realign_seq;
    const Eigen::Vector3d report_base = (reachability_base_enabled_ && enable_base_motion_)
        ? (active_base_pose_initialized_
               ? active_base_pose_
               : Eigen::Vector3d(measured(baseDecisionIndex(0)), measured(baseDecisionIndex(1)),
                                 measured(baseDecisionIndex(2))))
        : Eigen::Vector3d(q(baseDecisionIndex(0)), q(baseDecisionIndex(1)), q(baseDecisionIndex(2)));
    const Eigen::Vector3d report_base_vel = (reachability_base_enabled_ && enable_base_motion_)
        ? last_base_vel_for_hands_
        : Eigen::Vector3d(reference_dq_(baseDecisionIndex(0)), reference_dq_(baseDecisionIndex(1)),
                          reference_dq_(baseDecisionIndex(2)));
    for (int d=0;d<3;++d) {
      anchor.base_pose[d]=report_base(d);
      anchor.base_velocity[d]=report_base_vel(d);
    }
    const bool base_ref_moving =
        reference_dq_.head<2>().norm() > 1.0e-4 || std::abs(reference_dq_(2)) > 2.0e-4;
    const bool base_vel_moving =
        last_base_vel_for_hands_.head<2>().norm() > 0.020 ||
        std::abs(last_base_vel_for_hands_(2)) > 0.060;
    anchor.base_moving = reachability_base_enabled_ && enable_base_motion_ &&
        (base_ref_moving || reachability_relocating_ || base_needs_standstill_sync_ ||
         (base_vel_moving && (base_ref_moving || reachability_relocating_)));
    for (int a=0;a<2;++a) {
      const auto fk=plant_->GetFrameByName(hand_frame_names_[a]).CalcPoseInWorld(*scratch_context_);
      anchor.measured_tcp_pose[a]=toPose(fk.translation(),Eigen::Quaterniond(fk.rotation().matrix()));
      const auto elbow=plant_->GetFrameByName(elbow_frame_names_[a]).CalcPoseInWorld(*scratch_context_);
      rigid_teleop::setXyz(anchor.measured_elbow[a],elbow.translation());
      if (anchor.error_valid[a]) anchor.measured_position_error[a]=(fk.p-target.arm[a].hand_position).norm();
    }
    return anchor;
  }

  void publishOnce() {
    if (use_controller_startup_arm_pose_ && !controller_startup_arm_pose_applied_) {
      sensor_msgs::JointState::ConstPtr pose;
      {
        std::lock_guard<std::mutex> lock(controller_startup_arm_pose_mutex_);
        pose = controller_startup_arm_pose_;
      }
      if (!pose) {
        ROS_WARN_THROTTLE(2.0, "[VelocityIk] Waiting for the controller startup arm pose before acquiring IK authority");
        return;
      }
      for (int joint = 0; joint < kDualArmDof; ++joint) {
        const int index = armDecisionIndex(joint / kJointsPerArm, joint % kJointsPerArm);
        preparation_position_(index) = pose->position.at(joint);
        startup_preparation_position_(index) = pose->position.at(joint);
      }
      controller_startup_arm_pose_applied_ = true;
      pnh_.setParam("resolved_preparation_position",
          std::vector<double>(preparation_position_.data(), preparation_position_.data() + preparation_position_.size()));
      ROS_INFO("[VelocityIk] PREPARE arms now use the controller startup pose");
    }
    ++diagnostic_tick_;
    velocity_ik::runtime_probe::point(10);
    if(reference_transport_.shm()){
      wheel_arm_abs_vel::WholeBodyIkReference::ConstPtr feedback;
      if(reference_transport_.readOwner(feedback))acceptExecutionFeedback(feedback);
    }
    velocity_ik::runtime_probe::point(11);
    if (terminal_stop_requested_.load(std::memory_order_acquire)) return;
    const double tick_start_ns=monotonicNs();
    velocity_ik::runtime_probe::point(12);
    last_task_us_=last_bounds_us_=last_qp_finish_ns_=0;
    const ros::WallTime now = ros::WallTime::now();
    const double cycle_dt = dt_;
    double wall_cycle_dt = dt_;
    if (!last_cycle_time_.isZero()) {
      const double measured_cycle_dt = (now - last_cycle_time_).toSec();
      if (std::isfinite(measured_cycle_dt) && measured_cycle_dt > 0.0) {
        wall_cycle_dt = measured_cycle_dt;
      }
    }
    last_cycle_time_ = now;
    TargetSnapshot target;
    velocity_ik::FixedPrepareTransaction fixed_prepare_transaction;
    DecisionVector measured_q;
    DecisionVector measured_dq;
    bool robot_valid = false;
    bool base_valid = false;
    bool base_coordinate_jump = false;
    uint64_t base_coordinate_epoch = 0;
    bool mode_known = false;
    int current_mode = 0;
    int target_mode = 0;
    bool mode_transitioning = false;
    bool target_source_active = false;
    double robot_measurement_age;
    double base_measurement_age;
    double sensor_stamp=0,sensor_receive_ns=0;uint32_t sensor_seq=0;
    velocity_ik::runtime_probe::point(20);
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      velocity_ik::runtime_probe::point(21);
      target = target_;
      fixed_prepare_transaction = fixed_prepare_transaction_;
      measured_q = measured_q_;
      measured_dq = measured_dq_;
      robot_valid = robot_state_valid_;
      // Fixed-base operation has no mobile-base state to qualify. Its three
      // base decision variables are hard equality-constrained to zero, so an
      // absent /odom publisher must not block the 18 actuated DoFs.
      base_valid = !enable_base_motion_ || base_state_valid_;
      base_coordinate_jump = base_coordinate_jump_detected_;
      base_coordinate_epoch = base_coordinate_epoch_;
      mode_known = arm_mode_known_;
      current_mode = current_arm_mode_;
      target_mode = target_arm_mode_;
      mode_transitioning = arm_mode_transitioning_;
      target_source_active = target_source_active_;
      const auto measurement_now_ns = static_cast<int64_t>(monotonicNs());
      robot_measurement_age = robot_measurement_freshness_.age(measurement_now_ns);
      base_measurement_age = enable_base_motion_
          ? base_measurement_freshness_.age(measurement_now_ns)
          : 0.0;
      sensor_stamp=sensor_source_stamp_.toSec();sensor_seq=sensor_source_seq_;sensor_receive_ns=sensor_receive_ns_;
    }

    velocity_ik::runtime_probe::point(22);
    wheel_arm_abs_vel::WholeBodyIkReference::ConstPtr execution_feedback;
    velocity_ik::runtime_probe::point(23);
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      velocity_ik::runtime_probe::point(24);
      execution_feedback = execution_feedback_;
    }
    velocity_ik::runtime_probe::point(25);
    if (enable_takeover_ && execution_feedback &&
        execution_feedback->owner_feedback_seq != execution_feedback_applied_seq_ &&
        velocity_ik_execution::executionSteadyNs() - execution_feedback->generated_monotonic_ns <= 50000000) {
      execution_feedback_applied_seq_ = execution_feedback->owner_feedback_seq;
      const auto& f = *execution_feedback;
      const DecisionVector q = Eigen::Map<const DecisionVector>(f.q.data(), f.q.size());
      const DecisionVector v = Eigen::Map<const DecisionVector>(f.dq.data(), f.dq.size());
      const DecisionVector a = Eigen::Map<const DecisionVector>(f.ddq.data(), f.ddq.size());
      const bool stopped = q.allFinite() && v.allFinite() && a.allFinite() &&
          maxAbs(v) == 0.0 && maxAbs(a) == 0.0 &&
          (q.array() >= position_lower_.array() - 1e-10).all() &&
          (q.array() <= position_upper_.array() + 1e-10).all();
      const bool matches = stopped && reference_initialized_ &&
          maxAbs(reference_dq_) == 0.0 && maxAbs(reference_ddq_) == 0.0 &&
          maxAbs(q - reference_q_) <= 1e-10;
      using Lease = velocity_ik_execution::ExecutionProducerLease;
      Lease::Feedback feedback;
      feedback.producer=f.producer_instance;feedback.owner=f.execution_owner_instance;
      feedback.epoch=f.execution_epoch;feedback.anchor=f.recovery_anchor_seq;
      feedback.generated_ns=f.generated_monotonic_ns;feedback.lease_until_ns=f.producer_lease_deadline_ns;
      feedback.valid=f.valid;
      feedback.phase=f.authority_state == wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_ACTIVE
          ? Lease::Phase::Active : (f.authority_state == wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_HOLD
          ? Lease::Phase::Hold : Lease::Phase::Braking);
      const auto result = execution_lease_.observe(feedback, stopped, matches);
      if (result == Lease::Result::InstallAnchor) {
        reference_q_=q;reference_dq_=v;reference_ddq_=a;
        reference_initialized_=true;reference_history_.clear();
      } else if (result == Lease::Result::OwnerRestart) {
        ROS_ERROR("[VelocityIk] execution owner instance changed; motion inhibited; coordinated standstill restart required");
      }
    }
    execution_epoch_=execution_lease_.epoch();
    execution_anchor_seq_=execution_lease_.anchor();
    execution_waiting_=enable_takeover_ && (execution_lease_.initialPending() ||
        execution_lease_.waiting() || execution_lease_.restartRequired());

    const double target_read_ns=monotonicNs();
    velocity_ik::runtime_probe::point(26);
    if(velocity_ik::runtime_probe::current()) velocity_ik::runtime_probe::current()->identity(target.session_id,target.generation,reference_sequence_);
    bool odom_absent_fallback = false;
    if (rigid_input_ && enable_base_motion_) {
      if (!base_valid) {
        odom_absent_fallback = true;
        if (reference_initialized_ && !odom_absent_fallback_latched_) {
          odom_absent_fallback_latched_ = true;
          odom_fallback_session_id_ = target.session_id;
        }
      } else if (odom_absent_fallback_latched_) {
        if (reference_initialized_ && target.session_id == odom_fallback_session_id_) {
          odom_absent_fallback = true;
        } else {
          odom_absent_fallback_latched_ = false;
        }
      }
    } else {
      odom_absent_fallback_latched_ = false;
    }
    if (odom_absent_fallback) {
      measured_q.head<3>().setZero();
      measured_dq.head<3>().setZero();
      ROS_WARN_THROTTLE(
          5.0,
          "[VelocityIk] 21D base enabled but /odom unavailable; holding base locked while running 18D upper-body (rigid_anchor active)");
    }
    const bool effective_base_valid = base_valid || odom_absent_fallback;
    const double robot_age = robot_valid ? robot_measurement_age : std::numeric_limits<double>::infinity();
    const double base_state_age = odom_absent_fallback
        ? 0.0
        : (base_valid ? base_measurement_age : std::numeric_limits<double>::infinity());
    double target_age;
    if (target.worldAligned()) {
      target_age=updateRigidFreshness(target,target_read_ns);
    } else {
      const auto age=[&](int channel) {
        return target.observation_ns[channel]>0. ? (target_read_ns-target.observation_ns[channel])*1e-9
                                                 : std::numeric_limits<double>::infinity();
      };
      target_age=age(2);
      for (int a=0;a<kArmCount;++a) if (armIsControlled(a)) target_age=std::max(target_age,age(a));
    }
    const double feedforward_age = target.feedforward_sample_valid
        ? (now - target.feedforward_sample_receive_time).toSec()
        : std::numeric_limits<double>::infinity();
    const double body_feedforward_age = target.body_feedforward_sample_valid
        ? (now - target.body_feedforward_sample_receive_time).toSec()
        : std::numeric_limits<double>::infinity();
    const bool robot_fresh = robot_valid && robot_age <= robot_state_timeout_ &&
        effective_base_valid && base_state_age <= base_state_timeout_;
    const bool source_target_fresh = target.valid && target_source_active && target_age >= 0.0 &&
                                     target_age <= target_timeout_;
    // Disable automatic pauses only after the first startup takeover.
    // Preserve actual age and cached pose; do not extrapolate stale velocity.
    const bool automatic_hold_enabled = automaticHoldEnabled();
    const bool source_target_admissible = target.valid && target_source_active &&
        input_continuity_.admitsAge(target_age, automatic_hold_enabled);
    const bool mode_ok = !require_external_arm_mode_ ||
                         (mode_known && current_mode == required_arm_mode_ &&
                          target_mode == required_arm_mode_ && !mode_transitioning);
    const bool contract_active =
        target.control_state == wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ACTIVE;
    const bool contract_prepare =
        target.control_state ==
        wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_PREPARE;
    const bool stopped_for_recovery = robot_fresh && reference_initialized_ &&
        maxAbs(reference_dq_)<=hold_velocity_threshold_ &&
        maxAbs(measured_dq)<=preparation_velocity_tolerance_;
    const bool coordinate_confirmation = force_confirmation_.exchange(false);
    if (coordinate_confirmation) input_continuity_.confirmation_required=true;
    // X+A follow starts a new mapper session: it is an explicit operator
    // confirmation of a previous input loss, just like confirm_reacquire.
    // Keep that intent only until the existing stable-input/standstill checks
    // can consume it. X+B and generation-only changes are not confirmations.
    const std::array<uint64_t,5> confirmation_key{{target.session_id,
        target.generation, target.body.coordinate_epoch, base_coordinate_epoch,
        target.source}};
    if (!contract_active || coordinate_confirmation || !source_target_fresh ||
        confirmation_key != session_confirmation_key_) {
      session_confirmation_pending_ = false;
    }
    if (contract_active && target.session_id != 0 &&
        target.session_id != continuity_active_session_) {
      continuity_active_session_ = target.session_id;
      session_confirmation_pending_ = input_continuity_.confirmation_required &&
          source_target_fresh && !coordinate_confirmation;
      session_confirmation_key_ = confirmation_key;
    }
    const bool confirm=confirm_requested_.exchange(false) || session_confirmation_pending_;
    // PREPARE and the following ARMED handshake keep publishing live Quest
    // observations. Carry their qualification only across the same source and
    // coordinate frames, and never use a fixed PREPARE command as a VR frame.
    const std::array<uint64_t,3> stream_key{{target.source, target.body.coordinate_epoch, base_coordinate_epoch}};
    if (prepared_stream_valid_ && (prepared_stream_key_ != stream_key ||
        !source_target_fresh || target_age > input_continuity_.config.grace))
      input_continuity_.suspend();
    const bool starting_return = contract_prepare && unlock_key_valid_ &&
        target.session_id == unlock_session_ && input_continuity_.canTrack();
    const bool ready_stream = (ready_follow_pending_ || starting_return) && mode_ok && robot_fresh &&
        !coordinate_confirmation && !input_continuity_.confirmation_required &&
        (contract_prepare || target.control_state == wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ARMED) &&
        source_target_fresh && target_age <= input_continuity_.config.grace &&
        target.body.coordinate_epoch == unlock_epoch_ && base_coordinate_epoch == unlock_base_epoch_;
    prepared_stream_valid_ = ready_stream;
    if (ready_stream) {
      prepared_stream_key_ = stream_key;
      input_continuity_.observePrepared(target_read_ns*1e-9, target.observation_sequence);
    } else if (!contract_active) input_continuity_.suspend();
    else input_continuity_.update(target_read_ns*1e-9,target_age,target.observation_sequence,
        target.valid && target_source_active,
        confirm && mode_ok && !dynamic_fault_latched_ && !reference_tracking_fault_latched_,
        stopped_for_recovery, automatic_hold_enabled);
    if (!input_continuity_.confirmation_required) session_confirmation_pending_ = false;
    confirm_ready_=input_continuity_.confirmation_required && input_continuity_.stable &&
        stopped_for_recovery && contract_active && mode_ok &&
        !dynamic_fault_latched_ && !reference_tracking_fault_latched_;

    if (contract_prepare || dynamic_fault_latched_ ||
        reference_tracking_fault_latched_) {
      session_body_anchor_.resume_mapping_valid = false;
    }
    const bool new_coordinate_contract = source_target_fresh &&
        (!session_anchor_.valid ||
         session_anchor_.session_id != target.session_id ||
         session_anchor_.generation != target.generation);
    if (new_coordinate_contract && robot_fresh) {
      acquisition_.reset();
      // X+A changes the input transaction, not the owner of the executing
      // trajectory. Under retained healthy mode-2 ownership, preserve q/dq/ddq
      // even across PREPARE/ARMED transitions. Recapturing measured q here
      // injected the arm's static tracking error as a command step on resume.
      const bool retain_owned_reference = reference_initialized_ && enable_takeover_ &&
          mode_ok && session_anchor_.valid &&
          execution_lease_.canAdvance(velocity_ik_execution::executionSteadyNs(),
              static_cast<int64_t>(cycle_dt * 1e9)) &&
          session_anchor_.base_coordinate_epoch == base_coordinate_epoch &&
          !dynamic_fault_latched_ && !reference_tracking_fault_latched_;
      const bool retain_body_mapping = session_anchor_.valid &&
          session_body_anchor_.valid && session_body_anchor_.resume_mapping_valid &&
          enable_body_mirroring_ && target.body.torsoValid() &&
          target.body.frame_id == body_tracking_frame_name_ &&
          target.body.frame_id == session_body_anchor_.human.frame_id &&
          target.source != wheel_arm_abs_vel::rigid_teleop::ControlStateContract::SOURCE_UNKNOWN &&
          target.source == session_body_anchor_.source &&
          target.body.coordinate_epoch == session_body_anchor_.coordinate_epoch &&
          base_coordinate_epoch == session_body_anchor_.base_coordinate_epoch;
      const DecisionVector& base_anchor_q = retain_owned_reference ? reference_q_ : measured_q;
      session_anchor_.translation = Eigen::Vector2d(
          base_anchor_q(baseDecisionIndex(0)),
          base_anchor_q(baseDecisionIndex(1)));
      session_anchor_.yaw = base_anchor_q(baseDecisionIndex(2));
      session_anchor_.session_id = target.session_id;
      session_anchor_.generation = target.generation;
      session_anchor_.base_coordinate_epoch = base_coordinate_epoch;
      session_anchor_.valid = true;
      if (retain_body_mapping) {
        // Rebind transaction identity only. Recapturing human pose here (even
        // with preserve_resolved_intent=true) clutches the body map at resume
        // and discards absolute human displacement during HOLD.
        session_body_anchor_.session_id = target.session_id;
        session_body_anchor_.generation = target.generation;
      } else {
        session_body_anchor_ = SessionBodyAnchor{};
        last_body_intent_ = BodyIntent{};
        if (!target.worldAligned()) captureSessionBodyAnchor(target, measured_q, false);
      }
      if (!captureSessionTargetAlignment(
              target, measured_q, base_coordinate_epoch)) {
        session_anchor_.valid = false;
        ROS_ERROR_THROTTLE(
            1.0,
          "[VelocityIkShadow] failed to initialize the direct Cartesian session alignment");
      }
      base_coordinate_jump = false;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        base_coordinate_jump_detected_ = false;
      }
      if (!retain_owned_reference || target.worldAligned()) {
        rigid_torso_shaper_valid_=false;
        waist_lag_corot_yaw_=0.0;
        hand_corot_shaper_yaw_valid_=false;
        rigid_torso_accel_.setZero();
        rigid_torso_ff_smooth_.setZero();
        rigid_torso_activity_=0.0;
        rigid_torso_sag_vel_slow_=0.0;
        rigid_torso_sag_brake_scale_=1.0;
        rigid_torso_notch_valid_=false;
        rigid_torso_notch_p_.fill(0.0);
        rigid_torso_notch_v_.fill(0.0);
        rigid_shaper_held_={{true, true}};
        rigid_arm_was_held_={{true, true}};
        for (auto& s : rigid_coherent_state_) s.reset();
        for (auto& e : rigid_arm_entry_) e.active = false;
        rigid_arm_handoff_active_ = {{false, false}};
        rigid_arm_handoff_elapsed_ = {{0.0, 0.0}};
        for (auto& cl : rigid_inc_clutch_) cl = RigidIncrementalArmClutch{};
        for (auto& r:hand_reference_) r.valid=false;
        for (auto& r:elbow_reference_) r.valid=false;
        for (auto& r:hand_rotation_reference_) r.valid=false;
        torso_reference_.valid=false;
      }
      reference_initialized_ = retain_owned_reference;
      fallback_active_ = true;
      tracking_ramp_scale_ = 0.0;
      active_lower_body_recruitment_ = 0.0;
      active_reach_assist_demand_ = 0.0;
      active_lower_joint_recruitment_.fill(0.0);
      lower_joint_stage_active_.fill(false);
      lower_joint_admission_elapsed_.fill(0.0);
      lower_joint_release_elapsed_.fill(0.0);
      cascade_stage_ = 0;
      active_base_recruitment_ = 0.0;
      base_admission_elapsed_ = 0.0;
      base_release_elapsed_ = 0.0;
      base_admission_active_ = false;
      if (reachability_base_enabled_) {
        reachability_relocating_ = false;
        reachability_has_prev_goal_ = false;
        reachability_last_plan_submit_ns_ = 0.0;
        clearReachabilityState();
        resetContinuousFootprintState();
        if (!retain_owned_reference || !active_base_pose_initialized_) {
          active_base_pose_ = Eigen::Vector3d(
              base_anchor_q(baseDecisionIndex(0)),
              base_anchor_q(baseDecisionIndex(1)),
              base_anchor_q(baseDecisionIndex(2)));
          active_base_pose_initialized_ = true;
          auto_assist_origin_base_ = active_base_pose_;
          auto_assist_origin_initialized_ = true;
          hmd_yaw_origin_initialized_ = false;
          hmd_yaw_ever_turned_ = false;
          hmd_rest_xy_initialized_ = false;
          hmd_still_ticks_ = 0;
          hmd_post_reloc_stop_ticks_ = 0;
          hmd_post_reloc_pending_ = false;
          base_standstill_cycles_ = 10;
          base_needs_standstill_sync_ = false;
        }
        last_live_sigma_min_.fill(0.0);
        live_saturation_stall_cycles_ = 0;
      }
      preparation_active_ = false;
      preparation_complete_ = false;
      preparation_initial_error_ = 0.0;
      preparation_progress_ = 0.0;
      preparation_settle_cycles_ = 0;
      dynamic_supervisor_valid_ = true;
      dynamic_fault_latched_ = false;
      reference_tracking_soft_limited_ = false;
      reference_tracking_fault_latched_ = false;
      reference_tracking_fault_elapsed_ = 0.0;
      reference_tracking_recovery_elapsed_ = 0.0;
      arm_reference_tracking_error_ = 0.0;
      lower_reference_tracking_error_ = 0.0;
      arm_reference_tracking_error_by_arm_.fill(0.0);
      bool natural_hang = true;
      for (int arm = 0; arm < kArmCount; ++arm) {
        for (int joint = 0; joint < kJointsPerArm; ++joint) {
          natural_hang = natural_hang &&
              std::abs(measured_q(armDecisionIndex(arm, joint))) <=
                  natural_hang_arm_threshold_;
        }
      }
      startup_bootstrap_active_ = enable_natural_hang_bootstrap_ &&
          target.control_state ==
              wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ARMED &&
          natural_hang;
      if (startup_bootstrap_active_) {
        // The startup bootstrap exists only to move the arms away from the
        // vertical natural-hang singularity.  Do not pull a healthy lower
        // body all the way to the fixed safe centre: that used its deliberately
        // small ACTIVE velocity budgets and delayed the first usable Cartesian
        // command by more than eight seconds.  A lower joint already inside
        // its operating envelope stays where it is; a boundary start moves
        // only to the nearest envelope edge.  Explicit CONTROL_PREPARE still
        // returns all controlled joints to the configured ready posture.
        startup_preparation_position_ = preparation_position_;
        for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          const int index = lowerBodyDecisionIndex(joint);
          startup_preparation_position_(index) = std::clamp(
              measured_q(index), joint_safe_lower_(index),
              joint_safe_upper_(index));
          session_posture_position_(index) =
              startup_preparation_position_(index);
        }
      }
      ROS_INFO_STREAM(
          "[VelocityIkShadow] anchored session " << target.session_id
          << " generation " << target.generation << " at ["
          << session_anchor_.translation.transpose() << ","
          << session_anchor_.yaw << "] in " << world_frame_name_
          << "; direct Cartesian alignment="
          << (session_target_alignment_.valid ? "ready" : "invalid")
          << ", body mapping=" << (retain_body_mapping ? "retained" : "recaptured")
          << ", natural-hang bootstrap="
          << (startup_bootstrap_active_ ? "pending" : "not-required"));
    }
    if (!target.worldAligned() && session_anchor_.valid && target.body.torsoValid() &&
        target.session_id == session_anchor_.session_id &&
        target.generation == session_anchor_.generation &&
        (!session_body_anchor_.valid ||
         target.body.coordinate_epoch !=
             session_body_anchor_.coordinate_epoch)) {
      const bool preserve_body_target = session_body_anchor_.valid;
      if (captureSessionBodyAnchor(
              target, measured_q, preserve_body_target)) {
        ROS_WARN_STREAM(
            "[VelocityIkShadow] anchored body-intent epoch "
            << target.body.coordinate_epoch
            << (preserve_body_target
                    ? " while preserving the resolved body target"
                    : " after body tracking became valid"));
      }
    }
    const TargetSnapshot raw_world_target =
        resolveSessionTargetInWorld(
            target, base_coordinate_epoch);
    TargetSnapshot aligned_torso_target = applySessionTargetAlignment(target);

    TargetSnapshot aligned_world_target =
        target.worldAligned() ? aligned_torso_target : torsoRelativeTargetInWorld(aligned_torso_target, measured_q);
    auto& active_target=target.worldAligned() ? aligned_world_target : aligned_torso_target;
    const bool target_fresh = source_target_admissible &&
        raw_world_target.valid && aligned_torso_target.valid &&
        aligned_world_target.valid;

    ShadowState state = ShadowState::kWaitingForInput;
    bool reference_valid = reference_initialized_;
    bool raw_solver_valid = false;
    bool candidate_accepted = false;
    bool emergency_acceleration_used = false;
    int qp_return_code = -1003;
    double solve_time_us = 0.0;
    double candidate_age = -1.0;
    uint64_t solver_base_seq = 0;
    uint8_t candidate_decision =
        wheel_arm_abs_vel::VelocityIkShadow::CANDIDATE_UNAVAILABLE;
    uint64_t candidate_session_id = 0;
    uint64_t candidate_generation = 0;
    uint64_t candidate_target_seq = 0;
    uint32_t candidate_reference_lag = 0;
    uint64_t candidate_target_lag = 0;
    std::array<double, kArmCount> sigma_min{0.0, 0.0};
    std::array<double, kArmCount> translation_sigma{0.0, 0.0};
    std::array<bool, kArmCount> singularity_escape_constraint_active{
        false, false};
    bool singularity_escape_constraint_fallback = false;
    std::array<double, kArmCount> primary_regularization{0.0, 0.0};
    std::array<double, kArmCount> orientation_task_scale{1.0, 1.0};
    std::array<double, kArmCount> position_task_weight_scale{1.0, 1.0};
    std::array<ArmPressure, kArmCount> arm_pressure{};
    Recruitment recruitment_target{};
    std::array<double, kLowerBodyDof> lower_joint_recruitment_target{
        0.0, 0.0, 0.0, 0.0};
    std::array<double, kLowerBodyDof> lower_joint_directional_effectiveness{
        0.0, 0.0, 0.0, 0.0};
    std::array<double, kLowerBodyDof> solver_lower_joint_recruitment{
        0.0, 0.0, 0.0, 0.0};
    double geometric_reach_demand = 0.0;
    double solver_lower_body_recruitment = 0.0;
    double solver_base_recruitment = 0.0;
    double arm_only_task_residual = 0.0;
    double arm_lower_task_residual = 0.0;
    double lower_body_saturation = 0.0;
    double primary_task_scale = 1.0;
    std::array<double, kArmCount> translation_task_scale{1.0, 1.0};
    int primary_task_rank = 0;
    int nullspace_dimension = 0;
    double nullspace_residual = 0.0;
    double primary_task_leakage = 0.0;
    double task_scale = 0.0;
    double task_scaling_residual = 0.0;
    DecisionVector task_scaling_baseline;
    DecisionVector task_scaling_unscaled;
    bool task_scaling_qp_valid = false;
    double torso_viability_relaxation = 0.0;
    double torso_task_scale = 0.0;
    double base_intent_task_scale = 0.0;
    double torso_task_error = 0.0;
    double base_intent_error = 0.0;
    bool root_translation_intent_active = false;
    int secondary_return_code = -1100;
    std::array<double, 6> task_error{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    DecisionVector task_dq = DecisionVector::Zero(decisionDofCount());
    DecisionVector primary_dq = DecisionVector::Zero(decisionDofCount());
    DecisionVector secondary_dq = DecisionVector::Zero(decisionDofCount());
    DecisionMatrix primary_task_jacobian;
    DecisionVector primary_task_velocity;
    DecisionVector jerk_slack = DecisionVector::Zero(decisionDofCount());
    DecisionVector boundary_brake = DecisionVector::Zero(decisionDofCount());
    DecisionVector operational_boundary_brake =
        DecisionVector::Zero(decisionDofCount());

    // Before the first trackable target arrives, the reference is only a
    // non-valid mirror of the latest measured state.  This prevents startup
    // motion from opening a q offset while the VR stream is not ready.  Once
    // initialized, reference_initialized_ is never cleared: later target
    // dropouts therefore brake the internal trajectory instead of snapping it
    // back to the measured robot state.
    const bool contract_prepared =
        target.control_state ==
            wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ARMED ||
        contract_active || contract_prepare;
    // First acquisition uses unique sensor samples, not 50 all-joint raw-speed
    // comparisons. PREPARE completion and recovery remain unchanged.
    if (!takeover_started_) {
      velocity_ik::StartupReadiness::Values q{}, v{};
      for (int i=0;i<decisionDofCount();++i) {q[i]=measured_q(i);v[i]=measured_dq(i);}
      startup_readiness_.update(sensor_stamp,q,v,robot_fresh && effective_base_valid);
      if (output_sequence_%5==0) {
        const auto& s=startup_readiness_;
        publishStdVector(startup_readiness_pub_, {1.,ros::Time::now().toSec(),
            double(s.ready),s.span,double(s.joint),s.position_range,s.speed_rms,
            s.raw_max,double(s.reason)});
      }
      if (mode_ok && (contract_active || contract_prepare) && !startup_readiness_.ready)
        ROS_INFO_THROTTLE(1., "[StartupReadiness] waiting: reason=%d joint=%d range=%.6f rms=%.6f window=%.3f",
            startup_readiness_.reason,startup_readiness_.joint,startup_readiness_.position_range,
            startup_readiness_.speed_rms,startup_readiness_.span);
    }
    if (!reference_initialized_ && robot_fresh && target_fresh && mode_ok &&
        (contract_active || contract_prepare) &&
        startup_readiness_.ready) {
      resetReference(measured_q, measured_dq);
      takeover_started_ = true;
      reference_valid = true;
    }
    if (!takeover_started_ && reference_initialized_ && execution_waiting_ &&
        execution_anchor_seq_ &&
        startup_readiness_.ready) {
      // A restarted producer receives the stopped owner state itself.
      // It must not rebase that handoff to measured q.
      takeover_started_ = true;
    }
    if (!reference_initialized_) {
      if (robot_valid && base_valid) {
        reference_q_ = measured_q.cwiseMax(position_lower_).cwiseMin(position_upper_);
        reference_dq_ = measured_dq.cwiseMax(-velocity_limit_).cwiseMin(velocity_limit_);
        lockBaseVelocity(&reference_dq_);
        reference_ddq_.setZero();
      } else {
        reference_q_.setZero();
        reference_dq_.setZero();
        reference_ddq_.setZero();
      }
    }
    if (reference_initialized_ && robot_fresh && !enable_takeover_) {
      // Step 4 still has no command authority.  Base position is exogenous
      // odometry state, while dq is now an explicitly diagnostic, continuously
      // recruited suggestion.  Formal takeover replaces this per-cycle
      // position synchronization with one 21-D reference integration path.
      synchronizeExogenousBasePosition(measured_q, &reference_q_);
    }

    arm_reference_tracking_error_ = 0.0;
    lower_reference_tracking_error_ = 0.0;
    arm_reference_tracking_error_by_arm_.fill(0.0);
    reference_tracking_scale_ = 1.0;
    const bool execution_watchdog_enabled =
        reference_initialized_ && robot_fresh && enable_takeover_ &&
        !execution_waiting_ && contract_active && !startup_bootstrap_active_;
    const bool tracking_history_ready = referenceHistoryReady(now);
    uint32_t numeric_recovery_mask = 64; // not evaluated by the watchdog this tick
    double diagnostic_recovery_good_s = 0.0;
    if (execution_watchdog_enabled && tracking_history_ready) {
      // Different arm joints have different transport/servo delay, and the
      // delay itself changes under load. Compare measured q against the
      // actual reference samples published over the admissible delay window.
      // The previous quadratic extrapolation of current q/dq/ddq generated
      // fictitious errors during fast reversals. Arm errors remain telemetry;
      // only lower-body execution error participates in this hold watchdog.
      for (int arm = 0; arm < kArmCount; ++arm) {
        for (int joint = 0; joint < kJointsPerArm; ++joint) {
          const int index = armDecisionIndex(arm, joint);
          const double tracking_error = minimumDelayedReferenceError(
              now, index, measured_q(index));
          arm_reference_tracking_error_by_arm_.at(arm) = std::max(
              arm_reference_tracking_error_by_arm_.at(arm), tracking_error);
          arm_reference_tracking_error_ = std::max(
              arm_reference_tracking_error_, tracking_error);
        }
      }
      for (int joint = 0; joint < kLowerBodyDof; ++joint) {
          const int index = lowerBodyDecisionIndex(joint);
          lower_reference_tracking_error_ = std::max(
              lower_reference_tracking_error_,
              minimumDelayedReferenceError(now, index, measured_q(index)));
      }
      // Normal servo phase error is health telemetry, never Cartesian
      // backpressure. Only a persistent hard execution fault can brake the
      // session; one joint cannot continuously slow both hands.
      reference_tracking_scale_ = 1.0;
      reference_tracking_soft_limited_ =
          arm_reference_tracking_error_ >
              orientation_tracking_full_error_ ||
          lower_reference_tracking_error_ >
              lower_reference_tracking_qp_limit_;
      const bool hard_tracking_error = executionTrackingRequiresHold();
      reference_tracking_fault_elapsed_ = hard_tracking_error
          ? reference_tracking_fault_elapsed_ + cycle_dt
          : 0.0;
      if (hard_tracking_error && reference_tracking_fault_elapsed_ >=
          reference_tracking_fault_dwell_) {
        if (!reference_tracking_fault_latched_) {
          // Capture the actual minimum-error history sample, not the current
          // reference or an unrelated topic row. Formatting runs off the tick.
          for (int index = 0; index < decisionDofCount(); ++index) {
            const int sensor_index = decision_sensor_index_.at(index);
            if (sensor_index < 0 || sensor_index >= sensor_arm_start_index_) continue;
            const double limit = lower_reference_tracking_hard_limit_;
            double closest_q, closest_wall_s;
            const double qm = measured_q(index);
            const double error = minimumDelayedReferenceError(now,index,qm,&closest_q,&closest_wall_s);
            if (!(error > limit)) continue;
            const auto name = dof_layout_.decisionSpec(index).name;
            const double elapsed = reference_tracking_fault_elapsed_;
            const double dwell = reference_tracking_fault_dwell_;
            const double wall_s = now.toSec();
            diagnostics_.submit([name,index,sensor_index,qm,closest_q,closest_wall_s,error,limit,elapsed,dwell,wall_s]{
              ROS_WARN_STREAM(std::setprecision(17)<<"[HoldReason] tracking joint="<<name<<" reference_index="<<index
                  <<" sensor/cmd/wbc_index="<<sensor_index<<" q_meas="<<qm
                  <<" closest_history_q="<<closest_q<<" history_wall_s="<<closest_wall_s
                  <<" event_wall_s="<<wall_s<<" error="<<error<<" limit="<<limit
                  <<" aggregate_hard_elapsed="<<elapsed<<" dwell="<<dwell);
            });
          }
          ROS_ERROR_STREAM(
              "[VelocityIkShadow] lower-body measured/reference tracking fault latched: "
              "arm=" << arm_reference_tracking_error_
              << " rad, lower=" << lower_reference_tracking_error_
              << " rad; braking until the plant catches the reference or a "
                 "new session/generation is requested");
        }
        reference_tracking_fault_latched_ = true;
      }
      if (reference_tracking_fault_latched_) {
        numeric_recovery_mask = velocity_ik::recoveryReasons(
            true, // arm lag is diagnostic, including while recovering a lower-body fault
            lower_reference_tracking_error_ <= reference_tracking_recovery_lower_limit_,
            maxAbs(reference_dq_) <= hold_velocity_threshold_,
            maxAbs(measured_dq) <= preparation_velocity_tolerance_,true,true);
        const bool recovered =
            lower_reference_tracking_error_ <=
                reference_tracking_recovery_lower_limit_ &&
            maxAbs(reference_dq_) <= hold_velocity_threshold_ &&
            maxAbs(measured_dq) <= preparation_velocity_tolerance_;
        reference_tracking_recovery_elapsed_ = recovered
            ? reference_tracking_recovery_elapsed_ + cycle_dt
            : 0.0;
        diagnostic_recovery_good_s = reference_tracking_recovery_elapsed_;
        if (reference_tracking_recovery_elapsed_ >=
            reference_tracking_recovery_dwell_) {
          // The fault source is ordinary reference tracking saturation, not
          // an actuator/communication fault bit.  Once the measured plant has
          // caught the dynamically braked command for a sustained interval,
          // retain the stopped command and resume the same valid session.
          // Keep the stopped reference state; rebasing q to feedback
          // would introduce an unnecessary position discontinuity.
          reference_tracking_fault_latched_ = false;
          reference_tracking_fault_elapsed_ = 0.0;
          reference_tracking_recovery_elapsed_ = 0.0;
          ROS_WARN(
              "[VelocityIkShadow] measured/reference tracking recovered; "
              "retained the stopped reference and resumed the current session");
        }
      } else {
        reference_tracking_recovery_elapsed_ = 0.0;
      }
    } else {
      reference_tracking_scale_ = 1.0;
      reference_tracking_soft_limited_ = false;
      reference_tracking_fault_elapsed_ = 0.0;
      reference_tracking_recovery_elapsed_ = 0.0;
    }

    const Eigen::Vector2d reference_base_translation(
        reference_q_(baseDecisionIndex(0)),
        reference_q_(baseDecisionIndex(1)));
    const Eigen::Vector2d measured_base_translation(
        measured_q(baseDecisionIndex(0)), measured_q(baseDecisionIndex(1)));
    const double base_translation_tracking_error =
        (reference_base_translation - measured_base_translation).norm();
    const double base_yaw_tracking_error = std::abs(shortestAngularDelta(
        measured_q(baseDecisionIndex(2)),
        reference_q_(baseDecisionIndex(2))));
    const bool base_reference_tracking_ok = !enable_takeover_ ||
        !reference_initialized_ ||
        !baseTrackingRequiresHold(base_translation_tracking_error, base_yaw_tracking_error);
    if (!base_reference_tracking_ok) {
      ROS_ERROR_THROTTLE(
          1.0,
          "[VelocityIkShadow] base reference tracking exceeded takeover limits; braking all 21 DoFs");
    }
    const bool startup_preparing = reference_initialized_ && robot_fresh &&
        target_fresh && mode_ok && contract_active &&
        startup_bootstrap_active_ && base_reference_tracking_ok;
    if (enable_takeover_ && !execution_lease_.canAdvance(
            velocity_ik_execution::executionSteadyNs(), static_cast<int64_t>(cycle_dt * 1e9))) {
      execution_waiting_=true;execution_anchor_seq_=execution_lease_.anchor();
    }
    const bool tracking = !execution_waiting_ && takeover_started_ && reference_initialized_ && robot_fresh &&
        target_fresh && mode_ok && contract_active &&
        input_continuity_.canTrack() &&
        base_reference_tracking_ok &&
        !startup_bootstrap_active_ &&
        !reference_tracking_fault_latched_ && !dynamic_fault_latched_;
    if (!tracking) {
      acquisition_.reset();
      reachability_relocating_ = false;
    }
    const bool fixed_prepare_fresh = contract_prepare && session_anchor_.valid &&
        session_anchor_.session_id == target.session_id &&
        session_anchor_.generation == target.generation &&
        session_anchor_.base_coordinate_epoch == base_coordinate_epoch &&
        fixed_prepare_transaction.fresh(target.session_id, target.generation,
                                        target.body.coordinate_epoch, target_read_ns);
    const bool preparing = !execution_waiting_ && takeover_started_ && reference_initialized_ && robot_fresh &&
        mode_ok && (fixed_prepare_fresh || startup_preparing) &&
        base_reference_tracking_ok && !reference_tracking_fault_latched_ &&
        !dynamic_fault_latched_;
    if (contract_prepare && takeover_started_ && !fixed_prepare_fresh) {
      ROS_WARN_THROTTLE(1.0,
          "[VelocityIk] fixed PREPARE waiting for an admitted fresh command with matching session/epoch; pose loss alone does not authorize it");
    }
    const bool manual_moving = false;
    DecisionVector manual_velocity;
    const bool manual_override = false;
    if (!preparing || !contract_prepare || manual_override) cancelReturnPath();
    // tracking already applies input continuity, coordinates, feedback,
    // execution ownership and fault policy. Do not impose a second timeout.
    updateUnlockLifecycle(target, active_target, base_coordinate_epoch,
                          tracking && !manual_override && !target.arm_hold,
                          contract_prepare, preparing && !manual_override, measured_q, measured_dq, cycle_dt);
    // A new torso permission captures the CURRENT robot reference and human
    // pose, so movement accumulated while locked cannot cause a target jump.
    const bool torso_was_requested = torso_control_requested_;
    if (target.worldAligned()) {
      torso_control_requested_=target.body_intent.torso_valid && !manual_override;
    } else if (!target.torso_control_enabled || manual_override) {
      if (torso_control_requested_) torso_reference_.valid = false;
      torso_control_requested_ = false;
    } else if (!torso_control_requested_ && source_target_fresh && robot_fresh && mode_ok && contract_active) {
      const DecisionVector& anchor_q = reference_initialized_ ? reference_q_ : measured_q;
      torso_control_requested_ = captureSessionBodyAnchor(target, anchor_q, false);
      torso_reference_.valid = false;
      last_body_intent_ = BodyIntent{};
    }
    const bool torso_control_allowed = target.torso_control_enabled && torso_control_requested_;
    BodyIntent body_intent = torso_control_allowed ? target.body_intent : BodyIntent{};
    if (!target.worldAligned() && torso_control_allowed && body_intent.torso_valid && source_target_fresh && contract_active) {
      const Eigen::Vector4d current_torso =
          torsoFeatureInContext(reference_q_, scratch_context_.get(), &scratch_q_full_);
      if (torso_was_requested && torso_position_hold_requested_ && !target.torso_position_hold) {
        // Discard only height/pitch motion accumulated while locked. Reusing
        // captureSessionBodyAnchor here would also clutch the live yaw channel.
        session_body_anchor_.position_resume_offset +=
            current_torso.segment<2>(1) - body_intent.desired_torso_feature.segment<2>(1);
        body_intent.desired_torso_feature.segment<2>(1) = current_torso.segment<2>(1);
        body_intent.desired_torso_velocity.segment<2>(1).setZero();
        if (torso_reference_.valid) {
          torso_reference_.p.head<2>() = current_torso.segment<2>(1);
          torso_reference_.v.head<2>().setZero();
        }
      }
      if (target.torso_position_hold) {
        body_intent.desired_torso_feature.segment<2>(1) = current_torso.segment<2>(1);
        body_intent.desired_torso_velocity.segment<2>(1).setZero();
      }
      torso_position_hold_requested_ = target.torso_position_hold;
    }
    if (body_intent.torso_valid && source_target_fresh && contract_active &&
        !dynamic_fault_latched_ && !reference_tracking_fault_latched_) {
      session_body_anchor_.resume_mapping_valid = true;
    }
    if (body_intent.torso_valid) {
      last_body_intent_ = body_intent;
    }
    aligned_torso_target.body_intent = body_intent;
    aligned_world_target.body_intent = body_intent;
    TargetSnapshot world_target = active_target;
    prepareTargetForTracking(world_target, target_age);
    if (!tracking || manual_override || preparing) {
      if (rigid_input_) {
        rigid_shaper_held_ = {{true, true}};
        rigid_arm_was_held_ = {{true, true}};
        rigid_torso_shaper_valid_ = false;
        waist_lag_corot_yaw_ = 0.0;
        hand_corot_shaper_yaw_valid_ = false;
        for (auto& e : rigid_arm_entry_) e.active = false;
        rigid_arm_handoff_active_ = {{false, false}};
        rigid_arm_handoff_elapsed_ = {{0.0, 0.0}};
        for (auto& cl : rigid_inc_clutch_) cl = RigidIncrementalArmClutch{};
      }
    }
    const bool unlock_owns = false;
    const bool allow_join_torso = torso_control_allowed;
    const bool arm_entry = false;
    const double entry_progress_before_solve = entry_progress_;
    const double entry_tail_before_solve = entry_tail_time_;
    SolverCandidate candidate;
    bool candidate_matches = false;
    if (tracking) {
      shapeContinuousTarget(world_target,target,tick_start_ns,cycle_dt);

      std::array<bool, kArmCount> rigid_joint_entry_active{{false, false}};
      std::array<Vector7d, kArmCount> rigid_joint_entry_dq{Vector7d::Zero(), Vector7d::Zero()};
      std::array<double, kArmCount> rigid_arm_handoff_blend{{1.0, 1.0}};
      constexpr double kRigidHandoffDurationSec = 0.45;
      if (rigid_input_ && world_target.worldAligned()) {
        DecisionVector kinematic_q_entry = kinematicReferenceQ();
        for (int a = 0; a < kArmCount; ++a) {
          if (!armIsControlled(a) || world_target.arm_occluded_hold[a] || world_target.arm_release_hold[a]) {
            rigid_arm_entry_[a].active = false;
            rigid_arm_handoff_active_[a] = false;
            rigid_arm_handoff_elapsed_[a] = 0.0;
            rigid_arm_was_held_[a] = true;
            rigid_inc_clutch_[a].anchored = false;
            rigid_inc_clutch_[a].ipc_offset_valid = false;
            rigid_inc_clutch_[a].motion_gate = 0.0;
            rigid_inc_clutch_[a].hold_elapsed_s = 0.0;
            continue;
          }
          if (rigid_teleop_mode_ == "incremental") {
            rigid_arm_entry_[a].active = false;
            if (rigid_arm_was_held_[a] || !rigid_inc_clutch_[a].anchored) {
              captureRigidIncrementalArmAnchor(a, world_target);
              rigid_arm_was_held_[a] = false;
            } else {
              rigid_inc_clutch_[a].hold_elapsed_s =
                  std::min(1.0, rigid_inc_clutch_[a].hold_elapsed_s + cycle_dt);
            }
            const double hand_speed =
                world_target.arm[a].hand_linear_ff.norm() +
                0.35 * world_target.arm[a].hand_angular_ff.norm();
            rigid_inc_clutch_[a].motion_gate =
                velocity_ik::wristMarginSmoothStep01((hand_speed - 0.015) / 0.065);
            if (hand_speed > 0.020) {
              rigid_inc_clutch_[a].cumulative_travel += (hand_speed - 0.020) * cycle_dt;
            }
            continue;
          }
          // Absolute mode: per-arm quintic joint-space interpolation on startup & Grip engagement.
          Vector7d q_cur_arm = Vector7d::Zero();
          for (int k = 0; k < kJointsPerArm; ++k) {
            q_cur_arm(k) = reference_q_(armDecisionIndex(a, k));
          }
          auto& entry = rigid_arm_entry_[a];
          if (rigid_arm_was_held_[a]) {
            rigid_arm_was_held_[a] = false;
            setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, kinematic_q_entry);
            const std::string& ref_name = handReferenceFrame(active_target);
            const auto& ref_frame = plant_->GetFrameByName(ref_name);
            const auto fk_pose =
                plant_->GetFrameByName(hand_frame_names_.at(a)).CalcPose(*scratch_context_, ref_frame);
            Eigen::Vector3d fk_pt = fk_pose.translation();
            if (usesWristPoint()) {
              const auto j7_pose =
                  plant_->GetFrameByName(wrist_frame_names_.at(a)).CalcPose(*scratch_context_, ref_frame);
              fk_pt = j7_pose.translation() + j7_pose.rotation().matrix() * wrist_points_[a].from_j7;
            }
            ArmTarget goal_chk = active_target.arm.at(a);
            shiftHandPoint(goal_chk, a, 1.0);
            const double pos_err = (goal_chk.hand_position - fk_pt).norm();
            const double ori_err =
                fk_pose.rotation().matrix().isApprox(goal_chk.hand_orientation.toRotationMatrix(), 1e-6)
                    ? 0.0
                    : rotationLog(goal_chk.hand_orientation.toRotationMatrix() *
                                  fk_pose.rotation().matrix().transpose()).norm();
            if (pos_err > 0.010 || ori_err > 0.035) {
              Vector7d ergo_seed = q_cur_arm;
              for (int k = 0; k < kJointsPerArm; ++k) {
                const int idx = armDecisionIndex(a, k);
                const double nom =
                    rigid_posture_target_enabled_ ? rigid_posture_target_(idx) : joint_safe_center_(idx);
                ergo_seed(k) = (k < 4) ? (0.30 * q_cur_arm(k) + 0.70 * nom)
                                       : (0.70 * q_cur_arm(k) + 0.30 * nom);
              }
              Vector7d q_goal = q_cur_arm;
              if (solveRigidArmJointGoal(a, active_target, kinematic_q_entry, ergo_seed, q_cur_arm, 32, &q_goal)) {
                const double max_dq = (q_goal - q_cur_arm).cwiseAbs().maxCoeff();
                if (max_dq > 0.015) {
                  entry.active = true;
                  entry.elapsed = 0.0;
                  entry.tail_elapsed = 0.0;
                  entry.q_start = q_cur_arm;
                  for (int k = 0; k < kJointsPerArm; ++k) {
                    entry.dq_start(k) = reference_dq_(armDecisionIndex(a, k));
                  }
                  entry.q_goal = q_goal;
                  entry.dq_goal_filt.setZero();
                  entry.duration = std::clamp(
                      std::max(rigid_joint_entry_min_duration_,
                               1.875 * max_dq / std::max(rigid_joint_entry_speed_, 0.2)),
                      rigid_joint_entry_min_duration_, rigid_joint_entry_max_duration_);
                  rigid_arm_handoff_active_[a] = false;
                  rigid_arm_handoff_elapsed_[a] = 0.0;
                }
              }
            }
            if (!entry.active) {
              // Near-aligned engage: still apply a brief 200 ms C2 soft handoff so moving at
              // engage time never causes a sharp velocity/acceleration jerk.
              rigid_arm_handoff_active_[a] = true;
              rigid_arm_handoff_elapsed_[a] = 0.25;
            }
          }
          if (entry.active) {
            entry.elapsed += cycle_dt;
            const double dur = std::max(entry.duration, 1.0e-3);
            const double u = std::clamp(entry.elapsed / dur, 0.0, 1.0);
            const double u2 = u * u;
            const double u3 = u2 * u;
            const double u4 = u3 * u;
            const double u5 = u4 * u;
            const double S = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
            const double dS = (u < 1.0) ? ((30.0 * u2 - 60.0 * u3 + 30.0 * u4) / dur) : 0.0;
            // Exact C^2 Hermite initial-velocity basis: H1(0)=H1(1)=0, H1'(0)=1, H1'(1)=H1''(0)=H1''(1)=0.
            const double H1 = u - 6.0 * u3 + 8.0 * u4 - 3.0 * u5;
            const double dH1 = (u < 1.0) ? (1.0 - 18.0 * u2 + 32.0 * u3 - 15.0 * u4) : 0.0;
            const double s2 = S * S;
            Vector7d q_goal_next = entry.q_goal;
            if (solveRigidArmJointGoal(a, active_target, kinematic_q_entry, entry.q_goal, q_cur_arm, 5, &q_goal_next)) {
              Vector7d delta_goal = q_goal_next - entry.q_goal;
              // Per-joint moving-target goal tracking envelope: opens smoothly with S^2 so
              // wrists & proximal joints NEVER lag behind an actively moving operator hand!
              for (int k = 0; k < kJointsPerArm; ++k) {
                const int idx = armDecisionIndex(a, k);
                const double base_v = (k >= 4)
                    ? std::max(3.2, 1.8 * rigid_joint_entry_speed_)
                    : rigid_joint_entry_speed_;
                const double live_v = std::max(base_v, 0.85 * velocity_limit_(idx));
                const double max_step_k = (base_v + (live_v - base_v) * s2) * cycle_dt;
                delta_goal(k) = std::clamp(delta_goal(k), -max_step_k, max_step_k);
              }
              entry.q_goal += delta_goal;
              const Vector7d raw_dq_goal = delta_goal / std::max(cycle_dt, 1.0e-4);
              const double alpha = 1.0 - std::exp(-cycle_dt / 0.025);
              entry.dq_goal_filt += alpha * (raw_dq_goal - entry.dq_goal_filt);
            }
            const Vector7d q_des =
                (1.0 - S) * entry.q_start + S * entry.q_goal + (dur * H1) * entry.dq_start;
            Vector7d dq_des = dS * (entry.q_goal - entry.q_start) +
                              dH1 * entry.dq_start +
                              S * entry.dq_goal_filt +
                              rigid_joint_entry_gain_ * (q_des - q_cur_arm);
            // Smooth per-joint speed envelope opening toward normal agility as S -> 1.
            double cap_ratio = 1.0;
            for (int k = 0; k < kJointsPerArm; ++k) {
              const int idx = armDecisionIndex(a, k);
              const double cap0 = (k >= 4)
                  ? std::max(3.5, 1.8 * rigid_joint_entry_speed_)
                  : 1.25 * rigid_joint_entry_speed_;
              const double cap1 = std::max(cap0, 0.72 * velocity_limit_(idx));
              const double cap_k = cap0 + (cap1 - cap0) * s2;
              if (std::abs(dq_des(k)) > cap_k && std::abs(dq_des(k)) > 1.0e-12) {
                cap_ratio = std::min(cap_ratio, cap_k / std::abs(dq_des(k)));
              }
            }
            dq_des *= cap_ratio;
            // Slew-rate limit dq_des against reference_dq_ so mid-motion re-engage (non-zero
            // dq_start, speed-cap clamping, or moving-target reversal) glides smoothly at
            // <=16/28 rad/s^2 instead of slamming the 40/62 rad/s^2 hard acceleration wall.
            for (int k = 0; k < kJointsPerArm; ++k) {
              const int idx = armDecisionIndex(a, k);
              const double a_entry_k = (k >= 4) ? 28.0 : 16.0;
              const double v_ref = reference_dq_(idx);
              const double max_dv = a_entry_k * cycle_dt;
              dq_des(k) = std::clamp(dq_des(k), v_ref - max_dv, v_ref + max_dv);
            }
            rigid_joint_entry_active[a] = true;
            rigid_joint_entry_dq[a] = dq_des;
            seedRigidShaperFromReference(a, world_target, true);

            // Evaluate live Cartesian FK vs live operator target so handoff triggers the
            // exact moment the arm catches the moving hand (zero 0.35s trap, zero snap!).
            setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, kinematic_q_entry);
            const std::string& ref_name_live = handReferenceFrame(active_target);
            const auto& ref_frame_live = plant_->GetFrameByName(ref_name_live);
            const auto fk_live =
                plant_->GetFrameByName(hand_frame_names_.at(a)).CalcPose(*scratch_context_, ref_frame_live);
            Eigen::Vector3d fk_pt_live = fk_live.translation();
            if (usesWristPoint()) {
              const auto j7_live =
                  plant_->GetFrameByName(wrist_frame_names_.at(a)).CalcPose(*scratch_context_, ref_frame_live);
              fk_pt_live = j7_live.translation() + j7_live.rotation().matrix() * wrist_points_[a].from_j7;
            }
            ArmTarget goal_live = active_target.arm.at(a);
            shiftHandPoint(goal_live, a, 1.0);
            const double pos_err_live = (goal_live.hand_position - fk_pt_live).norm();
            const double ori_err_live =
                fk_live.rotation().matrix().isApprox(goal_live.hand_orientation.toRotationMatrix(), 1e-6)
                    ? 0.0
                    : rotationLog(goal_live.hand_orientation.toRotationMatrix() *
                                  fk_live.rotation().matrix().transpose()).norm();
            const double v_diff_live =
                (hand_reference_[a].v - goal_live.hand_linear_ff).norm();
            const double w_diff_live =
                (hand_rotation_reference_[a].v - goal_live.hand_angular_ff).norm();
            const bool early_vel_aligned_catch =
                (u >= 0.45 && pos_err_live <= 0.014 && ori_err_live <= 0.050 &&
                 v_diff_live <= 0.30 && w_diff_live <= 1.40);
            const bool late_live_catch =
                (u >= 0.85 && pos_err_live <= 0.022 && ori_err_live <= 0.075);
            bool exit_entry = early_vel_aligned_catch || late_live_catch;
            if (u >= 1.0) {
              entry.tail_elapsed += cycle_dt;
              const double rem = (entry.q_goal - q_cur_arm).cwiseAbs().maxCoeff();
              if (rem <= 0.025 || entry.tail_elapsed >= 1.50) {
                exit_entry = true;
              }
            }
            if (exit_entry) {
              entry.active = false;
              rigid_arm_handoff_active_[a] = true;
              rigid_arm_handoff_elapsed_[a] = 0.0;
            }
          } else if (rigid_arm_handoff_active_[a]) {
            rigid_arm_handoff_elapsed_[a] += cycle_dt;
            if (rigid_arm_handoff_elapsed_[a] >= kRigidHandoffDurationSec) {
              rigid_arm_handoff_active_[a] = false;
              rigid_arm_handoff_blend[a] = 1.0;
            } else {
              const double hs = smoothStep01(rigid_arm_handoff_elapsed_[a] / kRigidHandoffDurationSec);
              rigid_arm_handoff_blend[a] = hs * hs;
            }
          }
        }
      }
      // Solve and commit against one immutable 500 Hz snapshot.  The previous
      // asynchronous pipeline solved around q/dq/ddq at tick k and validated that
      // answer against a separately rebuilt domain at tick k+1.  A 2 ms
      // acceleration box is intentionally narrow, so even a sub-millisecond
      // result could alternate between ACCEPTED and BRAKING.  Keeping the
      // solve on the reference owner's clock removes that second temporal
      // owner and makes the solver constraints the commit constraints.
      SolverRequest request;
      // Bound feedback during startup acquisition; once live (blend >= 1),
      // disabling post_acquisition_feedback_clamp_ removes the slow-follow soft-hold
      // creep after fast motion encounters a velocity or joint limit.
      request.catchup_correction = post_acquisition_feedback_clamp_ || (acquisition_.blend() < 1.0);
      request.arm_entry=arm_entry;
      request.rigid_arm_joint_entry=rigid_joint_entry_active;
      request.rigid_arm_joint_dq_des=rigid_joint_entry_dq;
      request.rigid_arm_handoff_blend=rigid_arm_handoff_blend;
      request.acquisition_blend=acquisition_.blend();
      request.input_budget=input_continuity_.budget;
      request.target = world_target;
      // One reference state defines both the task and the committed command.
      request.reference_q = reference_q_;
      request.reference_dq = reference_dq_;
      request.reference_ddq = reference_ddq_;
      request.measured_q = measured_q;
      request.measured_dq = measured_dq;
      request.arm_tracking_error = arm_reference_tracking_error_by_arm_;
      request.measured_state_valid = robot_fresh;
      request.diagnostic_tick = diagnostic_tick_;
      request.base_reference_seq = reference_sequence_;
      request.cycle_dt = cycle_dt;
      request.target_age = target_age;
      request.feedforward_age = 0.0;  // per-channel decay already applied
      request.body_feedforward_age =
          std::max(0.0, body_feedforward_age);
      request.lower_body_recruitment = allow_join_torso ? 1.0 : 0.0;
      request.lower_joint_recruitment = torsoJointPermissions(
          allow_join_torso, target.torso_position_hold);
      request.base_recruitment = 0.0;
      populateBaseSessionBounds(&request);

      velocity_ik::PlannerResult active_plan;
      bool has_active_plan = false;
      if (reachability_base_enabled_ && enable_base_motion_ && !odom_absent_fallback && world_target.worldAligned()) {
        const Eigen::Vector3d measured_base(
            measured_q(baseDecisionIndex(0)),
            measured_q(baseDecisionIndex(1)),
            measured_q(baseDecisionIndex(2)));
        if (target.base_realign_seq != reachability_last_realign_seq_) {
          reachability_last_realign_seq_ = target.base_realign_seq;
          session_anchor_.translation = Eigen::Vector2d(measured_base.x(), measured_base.y());
          session_anchor_.yaw = measured_base.z();
          auto_assist_origin_base_ = measured_base;
          auto_assist_origin_initialized_ = true;
          hmd_yaw_origin_initialized_ = false;
          hmd_yaw_ever_turned_ = false;
          hmd_rest_xy_initialized_ = false;
          hmd_still_ticks_ = 0;
          hmd_post_reloc_stop_ticks_ = 0;
          hmd_post_reloc_pending_ = false;
          populateBaseSessionBounds(&request);
          reachability_relocating_ = false;
          reachability_has_prev_goal_ = false;
          clearReachabilityState();
          resetContinuousFootprintState();
        }
        if (!active_base_pose_initialized_) {
          active_base_pose_ = measured_base;
          active_base_pose_initialized_ = true;
          base_standstill_cycles_ = 10;
        }
        if (!auto_assist_origin_initialized_) {
          auto_assist_origin_base_ = measured_base;
          auto_assist_origin_initialized_ = true;
          hmd_yaw_origin_initialized_ = false;
          hmd_yaw_ever_turned_ = false;
          hmd_rest_xy_initialized_ = false;
          hmd_still_ticks_ = 0;
          hmd_post_reloc_stop_ticks_ = 0;
          hmd_post_reloc_pending_ = false;
        }
        const bool base_cmd_nonzero = reference_dq_.head<3>().norm() > 1.0e-5;
        const bool manual_mode =
            target.base_control_mode == wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_MANUAL_TRANSIT;
        const bool manual_drive_cmd = manual_mode && source_target_fresh &&
                                      target.manual_base_twist_body.norm() > 1.0e-5;
        const bool auto_mode =
            target.base_control_mode == wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_AUTO_ASSIST;

        if (base_cmd_nonzero || reachability_relocating_ || cont_base_active_ || manual_drive_cmd) {
          const double a = std::clamp(reachability_odom_blend_alpha_, 0.01, 1.0);
          active_base_pose_.head<2>() += a * (measured_base.head<2>() - active_base_pose_.head<2>());
          active_base_pose_.z() += a * shortestAngularDelta(active_base_pose_.z(), measured_base.z());
          base_standstill_cycles_ = 0;
          base_needs_standstill_sync_ = true;
        } else if (base_needs_standstill_sync_) {
          if (measured_dq.head<3>().norm() < 0.015) {
            if (base_standstill_cycles_ < 10) {
              active_base_pose_.head<2>() += 0.2 * (measured_base.head<2>() - active_base_pose_.head<2>());
              active_base_pose_.z() += 0.2 * shortestAngularDelta(active_base_pose_.z(), measured_base.z());
              ++base_standstill_cycles_;
            } else {
              active_base_pose_ = measured_base;
              reference_q_(baseDecisionIndex(0)) = measured_base.x();
              reference_q_(baseDecisionIndex(1)) = measured_base.y();
              reference_q_(baseDecisionIndex(2)) = measured_base.z();
              request.reference_q = reference_q_;
              base_needs_standstill_sync_ = false;
            }
          } else {
            active_base_pose_.head<2>() += 0.1 * (measured_base.head<2>() - active_base_pose_.head<2>());
            active_base_pose_.z() += 0.1 * shortestAngularDelta(active_base_pose_.z(), measured_base.z());
            base_standstill_cycles_ = 0;
          }
        }
        request.kinematic_base_pose = active_base_pose_;
        request.use_kinematic_base_pose = true;

        if (manual_mode) {
          reachability_relocating_ = false;
          reachability_has_prev_goal_ = false;
          clearReachabilityState();
          resetContinuousFootprintState();
          const Eigen::Vector3d v_body =
              source_target_fresh ? target.manual_base_twist_body : Eigen::Vector3d::Zero();
          if (v_body.norm() > 1.0e-5) {
            request.base_recruitment = 1.0;
            request.base_velocity_task_active = true;
            request.base_desired_velocity_world =
                velocity_ik::bodyToWorldPlanarVelocity(active_base_pose_.z(), v_body);
            request.base_velocity_weight = reachability_base_weight_manual_;
          }
        } else if (auto_mode && !arm_entry && !rigid_joint_entry_active[0] && !rigid_joint_entry_active[1]) {
          // Evaluate live 500 Hz arm/waist limit saturation & HMD posture intent gate
          DecisionVector eval_q = reference_q_;
          eval_q(baseDecisionIndex(0)) = active_base_pose_.x();
          eval_q(baseDecisionIndex(1)) = active_base_pose_.y();
          eval_q(baseDecisionIndex(2)) = active_base_pose_.z();
          setPlantDecisionPositionsInContext(scratch_context_.get(), &scratch_q_full_, eval_q);
          double max_ctrl_arm_pos_err = 0.0;
          double min_ctrl_hand_z = std::numeric_limits<double>::infinity();
          Eigen::Vector2d avg_ctrl_hand_xy = Eigen::Vector2d::Zero();
          int num_ctrl_arms = 0;
          bool any_saturated_stalled_arm = false;
          bool lower_near_limit = false;
          if (allow_join_torso) {
            for (int j = 0; j < kLowerBodyDof; ++j) {
              const int idx = lowerBodyDecisionIndex(j);
              const auto env = motion_capture_ik::whole_body_ik::readyJointEnvelope(
                  position_lower_(idx), position_upper_(idx), preparation_position_(idx),
                  position_limit_margin_, boundary_brake_guard_);
              if (reference_q_(idx) <= env.lower + 0.065 ||
                  reference_q_(idx) >= env.upper - 0.065) {
                lower_near_limit = true;
              }
            }
          }
          for (int arm = 0; arm < kArmCount; ++arm) {
            const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                              !target.arm_occluded_hold[arm] && !target.arm_hold;
            if (!ctrl) continue;
            const Eigen::Vector3d& p_raw = active_target.arm[arm].hand_position;
            const Eigen::Vector3d& p_shaped = world_target.arm[arm].hand_position;
            const auto tcp_pose =
                plant_->GetFrameByName(hand_frame_names_.at(arm)).CalcPoseInWorld(*scratch_context_);
            // Measure 500 Hz solver residual against shaped world_target (immune to 5 Hz filter lag during fast stand-up/waves)
            const double shaped_err = (p_shaped - tcp_pose.translation()).norm();
            max_ctrl_arm_pos_err = std::max(max_ctrl_arm_pos_err, shaped_err);
            min_ctrl_hand_z = std::min(min_ctrl_hand_z, p_raw.z());
            avg_ctrl_hand_xy += p_raw.head<2>();
            ++num_ctrl_arms;

            bool arm_near_limit = lower_near_limit;
            double max_arm_dq = 0.0;
            for (int j = 0; j < kJointsPerArm; ++j) {
              const int idx = armDecisionIndex(arm, j);
              max_arm_dq = std::max(max_arm_dq, std::abs(reference_dq_(idx)));
              const double lo = position_lower_(idx) + position_limit_margin_;
              double hi = position_upper_(idx) - position_limit_margin_;
              if (j == 3 && elbow_extension_limit_enabled_) {
                hi = std::min(hi, elbow_extension_limit_[arm]);
              }
              if (reference_q_(idx) <= lo + 0.065 || reference_q_(idx) >= hi - 0.065) {
                arm_near_limit = true;
              }
            }
            if (last_live_sigma_min_[arm] > 0.0 && last_live_sigma_min_[arm] < 0.032) {
              arm_near_limit = true;
            }
            if (last_rt_arm_clearance_m_[arm] < 0.024) {
              arm_near_limit = true;
            }
            double max_lower_dq = 0.0;
            if (allow_join_torso) {
              for (int j = 0; j < kLowerBodyDof; ++j) {
                max_lower_dq = std::max(max_lower_dq, std::abs(reference_dq_(lowerBodyDecisionIndex(j))));
              }
            }
            // Check true 3D Cartesian TCP progress in addition to max_arm_dq so pure 1-DOF
            // nullspace elbow adjustment (J_6 * n = 0) never masks a workspace-stalled hand!
            Eigen::MatrixXd j_tcp_world(3, plant_->num_velocities());
            plant_->translationJacobian(
                *scratch_context_, plant_->GetFrameByName(hand_frame_names_.at(arm)),
                Eigen::Vector3d::Zero(), plant_->world_frame(), plant_->world_frame(), &j_tcp_world);
            Eigen::Vector3d v_tcp_world = Eigen::Vector3d::Zero();
            for (int k = 0; k < kJointsPerArm; ++k) {
              const int idx = armDecisionIndex(arm, k);
              v_tcp_world += j_tcp_world.col(decision_velocity_index_.at(idx)) * reference_dq_(idx);
            }
            const bool arm_cartesian_stalled = (max_arm_dq < 0.08) || (v_tcp_world.norm() < 0.025);
            if (shaped_err > live_saturation_pos_err_m_ &&
                arm_cartesian_stalled && max_lower_dq < 0.08 &&
                (arm_near_limit || shaped_err > 1.5 * live_saturation_pos_err_m_)) {
              any_saturated_stalled_arm = true;
            }
          }
          if (num_ctrl_arms > 0) {
            avg_ctrl_hand_xy /= static_cast<double>(num_ctrl_arms);
          }
          if (acquisition_.blend() >= 0.99 && any_saturated_stalled_arm) {
            live_saturation_stall_cycles_ = std::min(live_saturation_stall_cycles_ + 1, 1000);
          } else if (!reachability_relocating_) {
            live_saturation_stall_cycles_ = 0;
          }
          const bool live_limit_saturated = (live_saturation_stall_cycles_ >= 8);
          double min_rt_arm_clearance = std::numeric_limits<double>::infinity();
          for (int arm = 0; arm < kArmCount; ++arm) {
            if (armIsControlled(arm) && target.arm_pose_valid[arm] &&
                !target.arm_occluded_hold[arm] && !target.arm_hold) {
              min_rt_arm_clearance = std::min(min_rt_arm_clearance, last_rt_arm_clearance_m_[arm]);
            }
          }
          if (target.hmd_intent_valid) {
            const Eigen::Vector2d hmd_xy = target.hmd_chest_delta_world.head<2>();
            if (!hmd_rest_xy_initialized_) {
              hmd_rest_xy_ = hmd_xy;
              foot_origin_base_xy_ = measured_base.head<2>();
              hmd_still_ref_xy_ = hmd_xy;
              hmd_still_ticks_ = 0;
              hmd_post_reloc_stop_ticks_ = 0;
              hmd_post_reloc_pending_ = false;
              hmd_rest_xy_initialized_ = true;
            }
            // Anti-fight geometric invariant: if planner or low-pick bumper retreat drove XY
            // beyond hmd_step_xy (or away from it), absorb that extra base displacement into
            // foot_origin_base_xy_ so continuous footprint NEVER pulls backward against a reach/retreat!
            if (prev_measured_base_xy_initialized_) {
              const Eigen::Vector2d db = measured_base.head<2>() - prev_measured_base_xy_;
              if ((last_tick_planner_dominated_xy_ || last_tick_hand_comfort_dominated_xy_) &&
                  db.squaredNorm() > 1.0e-12) {
                const Eigen::Vector2d d_before =
                    (hmd_xy - hmd_rest_xy_) - (prev_measured_base_xy_ - foot_origin_base_xy_);
                if (d_before.dot(db) <= 0.0) {
                  foot_origin_base_xy_ += db;
                }
              }
            }
            prev_measured_base_xy_ = measured_base.head<2>();
            prev_measured_base_xy_initialized_ = true;

            // Event-driven 90 Hz -> 500 Hz chest velocity & yaw-rate estimator (zero 5x aliasing spikes,
            // instant glitch/teleport rejection, fast standstill decay).
            if (!hmd_vel_initialized_) {
              hmd_vel_prev_xy_ = hmd_xy;
              hmd_vel_prev_yaw_ = target.hmd_yaw_world;
              hmd_vel_xy_filt_.setZero();
              hmd_yaw_vel_filt_ = 0.0;
              hmd_vel_elapsed_s_ = 0.0;
              hmd_yaw_vel_elapsed_s_ = 0.0;
              hmd_vel_initialized_ = true;
            } else {
              hmd_vel_elapsed_s_ += dt_;
              hmd_yaw_vel_elapsed_s_ += dt_;
              const Eigen::Vector2d dh_xy = hmd_xy - hmd_vel_prev_xy_;
              const double dh_n = dh_xy.norm();
              if (dh_n > 1.0e-6) {
                if (dh_n < 0.08) {
                  const double sample_dt = std::clamp(hmd_vel_elapsed_s_, dt_, 0.12);
                  Eigen::Vector2d v_inst = dh_xy / sample_dt;
                  const double v_n = v_inst.norm();
                  if (v_n > 1.25) v_inst *= (1.25 / v_n);
                  const double a_v = -std::expm1(-sample_dt / std::max(cont_hmd_vel_tau_s_, 0.005));
                  hmd_vel_xy_filt_ += a_v * (v_inst - hmd_vel_xy_filt_);
                }
                hmd_vel_prev_xy_ = hmd_xy;
                hmd_vel_elapsed_s_ = 0.0;
              } else if (hmd_vel_elapsed_s_ >= cont_hmd_vel_stop_timeout_s_) {
                const double a_decay = -std::expm1(-dt_ / 0.018);
                hmd_vel_xy_filt_ *= (1.0 - a_decay);
                if (hmd_vel_xy_filt_.norm() < 0.005) hmd_vel_xy_filt_.setZero();
              }

              const double dyaw = shortestAngularDelta(hmd_vel_prev_yaw_, target.hmd_yaw_world);
              if (std::abs(dyaw) > 1.0e-5) {
                if (std::abs(dyaw) < 0.35) {
                  const double sample_dt = std::clamp(hmd_yaw_vel_elapsed_s_, dt_, 0.12);
                  const double w_inst = std::clamp(dyaw / sample_dt, -2.5, 2.5);
                  const double a_w = -std::expm1(-sample_dt / std::max(cont_hmd_vel_tau_s_, 0.005));
                  hmd_yaw_vel_filt_ += a_w * (w_inst - hmd_yaw_vel_filt_);
                }
                hmd_vel_prev_yaw_ = target.hmd_yaw_world;
                hmd_yaw_vel_elapsed_s_ = 0.0;
              } else if (hmd_yaw_vel_elapsed_s_ >= cont_hmd_vel_stop_timeout_s_) {
                const double a_decay = -std::expm1(-dt_ / 0.018);
                hmd_yaw_vel_filt_ *= (1.0 - a_decay);
                if (std::abs(hmd_yaw_vel_filt_) < 0.008) hmd_yaw_vel_filt_ = 0.0;
              }
            }

            if (reachability_relocating_ || cont_base_active_) {
              hmd_post_reloc_pending_ = true;
              hmd_post_reloc_stop_ticks_ = 0;
              hmd_still_ref_xy_ = hmd_xy;
              hmd_still_ticks_ = 0;
            } else if (hmd_post_reloc_pending_) {
              // Only re-anchor standing spot once upright (never latch forward pitch overhang
              // while bent over picking off the floor, otherwise standing back up looks like a step back!).
              const bool upright_now =
                  std::abs(target.hmd_pitch_delta) < 0.14 &&
                  target.hmd_chest_delta_world.z() > -0.05;
              if (measured_dq.head<3>().norm() < 0.025 &&
                  reference_dq_.head<3>().norm() < 0.01) {
                ++hmd_post_reloc_stop_ticks_;
                if (upright_now && hmd_post_reloc_stop_ticks_ * dt_ >= 0.25) {
                  hmd_rest_xy_ = hmd_xy;
                  foot_origin_base_xy_ = measured_base.head<2>();
                  hmd_still_ref_xy_ = hmd_xy;
                  hmd_still_ticks_ = 0;
                  hmd_post_reloc_pending_ = false;
                }
              } else {
                hmd_post_reloc_stop_ticks_ = 0;
              }
            } else if (reachability_last_consumed_result_.valid &&
                       reachability_last_consumed_result_.fixed_verdict ==
                           velocity_ik::FixedBaseVerdict::kFeasible &&
                       std::abs(target.hmd_pitch_delta) < 0.14 &&
                       target.hmd_chest_delta_world.z() > -0.05) {
              if ((hmd_xy - hmd_still_ref_xy_).norm() > 0.025 ||
                  hmd_vel_xy_filt_.norm() >= cont_hmd_vel_deadband_mps_) {
                hmd_still_ref_xy_ = hmd_xy;
                hmd_still_ticks_ = 0;
              } else {
                ++hmd_still_ticks_;
                if (hmd_still_ticks_ * dt_ >= 0.45) {
                  hmd_rest_xy_ = hmd_xy;
                  foot_origin_base_xy_ = measured_base.head<2>();
                }
              }
            } else {
              hmd_still_ref_xy_ = hmd_xy;
              hmd_still_ticks_ = 0;
            }
          }
          Eigen::Vector2d hmd_step_xy = target.hmd_intent_valid
              ? Eigen::Vector2d(target.hmd_chest_delta_world.head<2>() - hmd_rest_xy_)
              : Eigen::Vector2d::Zero();
          Eigen::Vector2d d_chest_base = target.hmd_intent_valid
              ? Eigen::Vector2d(hmd_step_xy - (measured_base.head<2>() - foot_origin_base_xy_))
              : Eigen::Vector2d::Zero();

          bool bend_pick_ok = false;
          bool codir_reach_ok = false;
          bool yaw_cascade_ok = false;
          if (target.hmd_intent_valid) {
            const bool moving_any = reachability_relocating_ || cont_base_active_;
            const double pitch_th = hmd_was_bent_over_
                ? hmd_bend_pitch_release_rad_ : hmd_bend_pitch_trigger_rad_;
            const double crouch_th = hmd_was_bent_over_
                ? hmd_crouch_z_release_m_ : hmd_crouch_z_trigger_m_;
            const double low_pitch_th = hmd_was_bent_over_
                ? 0.78 * hmd_low_pick_pitch_trigger_rad_ : hmd_low_pick_pitch_trigger_rad_;
            const double low_crouch_th = hmd_was_bent_over_
                ? 0.70 * hmd_low_pick_crouch_z_m_ : hmd_low_pick_crouch_z_m_;
            const bool in_low_hand_zone =
                (num_ctrl_arms > 0 && min_ctrl_hand_z <= hmd_low_pick_hand_z_m_);
            const bool joint_bend_confirm =
                (target.hmd_pitch_delta >= 0.185) &&
                (target.hmd_chest_delta_world.z() <= -0.055);
            bend_pick_ok =
                joint_bend_confirm ||
                (target.hmd_pitch_delta >= pitch_th) ||
                (target.hmd_chest_delta_world.z() <= crouch_th) ||
                (in_low_hand_zone &&
                 (target.hmd_pitch_delta >= low_pitch_th ||
                  target.hmd_chest_delta_world.z() <= low_crouch_th));

            // Bend & Lift-Up Anchor Guard:
            // When bending down to pick up a box (or slowly lifting it back up), the operator's
            // head/torso swings +20..40 cm forward while feet stay planted, and hands hold the box
            // out at x=0.55..0.72 m while rising through z=0.56 m. Continuously re-anchor HMD XY
            // during stand-up and keep the base rock-solid (only allowing safety retreat if hands
            // crowd the chassis, or emergency far-reach if truly unreachable).
            const bool bent_deep_now =
                bend_pick_ok || (target.hmd_pitch_delta >= hmd_bend_pitch_trigger_rad_) ||
                (target.hmd_chest_delta_world.z() <= hmd_crouch_z_trigger_m_);
            if (bent_deep_now) {
              hmd_was_bent_over_ = true;
              hmd_standup_guard_s_ = cont_standup_reanchor_guard_s_;
            } else if (hmd_was_bent_over_) {
              const bool upright_settled_now =
                  std::abs(target.hmd_pitch_delta) < hmd_bend_pitch_release_rad_ &&
                  target.hmd_chest_delta_world.z() > hmd_crouch_z_release_m_;
              if (upright_settled_now) {
                hmd_standup_guard_s_ = std::max(0.0, hmd_standup_guard_s_ - dt_);
              } else {
                // Still straightening up from a slow heavy box lift: keep guard topped up!
                hmd_standup_guard_s_ = std::max(hmd_standup_guard_s_, 0.55 * cont_standup_reanchor_guard_s_);
              }
              if (!reachability_relocating_) {
                hmd_rest_xy_ = target.hmd_chest_delta_world.head<2>();
                foot_origin_base_xy_ = measured_base.head<2>();
                hmd_still_ref_xy_ = hmd_rest_xy_;
                hmd_still_ticks_ = 0;
                cont_xy_engaged_ = false;
                cont_xy_blend_ = 0.0;
                cont_xy_approach_dir_.setZero();
                cont_hand_xy_engaged_ = false;
                cont_hand_xy_blend_ = 0.0;
                cont_hand_xy_approach_dir_.setZero();
                hmd_step_xy.setZero();
                d_chest_base.setZero();
              }
              if (hmd_standup_guard_s_ <= 0.0 && upright_settled_now) {
                hmd_was_bent_over_ = false;
              }
            }

            if (num_ctrl_arms > 0) {
              const Eigen::Vector2d hand_rel = avg_ctrl_hand_xy - measured_base.head<2>();
              const double hand_rel_n = hand_rel.norm();
              if (hand_rel_n > 0.05) {
                const Eigen::Vector2d dir = hand_rel / hand_rel_n;
                // Measure true live chest displacement from operator resting standing spot
                // so standing still after prior base moves NEVER jams hmd_gate open!
                const double proj = hmd_step_xy.dot(dir);
                const double codir_th = moving_any
                    ? hmd_codir_xy_release_m_ : hmd_codir_xy_trigger_m_;
                codir_reach_ok = (proj >= codir_th);
              }
            }

            if (!hmd_yaw_origin_initialized_) {
              hmd_yaw_origin_ = target.hmd_yaw_world;
              hmd_yaw_origin_initialized_ = true;
              hmd_yaw_ever_turned_ = false;
            }
            const double arm_yaw_th = cont_footprint_enabled_
                ? std::min(hmd_yaw_cascade_release_rad_, cont_yaw_turn_intent_rad_)
                : hmd_yaw_cascade_release_rad_;
            if (std::abs(shortestAngularDelta(hmd_yaw_origin_, target.hmd_yaw_world)) >= arm_yaw_th) {
              hmd_yaw_ever_turned_ = true;
            }
            const double hmd_yaw_rel_base =
                std::abs(shortestAngularDelta(measured_base.z(), target.hmd_yaw_world));
            const double yaw_th = moving_any
                ? hmd_yaw_cascade_release_rad_ : hmd_yaw_cascade_trigger_rad_;
            // Prevent self-exciting positive feedback: only unlock yaw cascade when the
            // operator has actually turned HMD/chest since last realign (still supports
            // turning back to origin once turned!).
            yaw_cascade_ok = hmd_yaw_ever_turned_ && (hmd_yaw_rel_base >= yaw_th);
          }

          if (allow_join_torso && !target.torso_position_hold && num_ctrl_arms > 0) {
            if (cont_footprint_enabled_ && target.hmd_intent_valid && bend_pick_ok &&
                min_ctrl_hand_z <= cont_low_squat_start_hand_z_m_) {
              const double z_span = std::max(0.12, cont_low_squat_start_hand_z_m_ - 0.34);
              const double u_z = smoothStep01((cont_low_squat_start_hand_z_m_ - min_ctrl_hand_z) / z_span);
              const double u_p = smoothStep01((target.hmd_pitch_delta - 0.16) / 0.34);
              request.bend_squat_assist_blend = std::clamp(std::max(u_z, 0.55 * u_p * (min_ctrl_hand_z <= 0.62 ? 1.0 : 0.0)), 0.0, 1.0);
              request.bend_squat_min_hand_z = min_ctrl_hand_z;
              request.bend_squat_pitch_delta = target.hmd_pitch_delta;
            }
            if (cont_footprint_enabled_ && cont_hand_squat_synergy_enabled_ &&
                acquisition_.blend() >= 0.95) {
              const double cyaw_sq = (allow_join_torso && active_target.body_intent.torso_valid)
                  ? active_target.body_intent.desired_torso_feature(3)
                  : (target.hmd_intent_valid ? target.hmd_yaw_world : measured_base.z());
              const double cb_sq = std::cos(cyaw_sq), sb_sq = std::sin(cyaw_sq);
              double min_work_low_z = 10.0;
              double max_work_dx_b = -10.0;
              for (int arm = 0; arm < kArmCount; ++arm) {
                const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                                  !target.arm_occluded_hold[arm] && !target.arm_hold;
                if (!ctrl) continue;
                const Eigen::Vector3d& p_raw = active_target.arm[arm].hand_position;
                const double rx = p_raw.x() - measured_base.x();
                const double ry = p_raw.y() - measured_base.y();
                const double dx_b = cb_sq * rx + sb_sq * ry;
                if (dx_b >= cont_hand_squat_min_dx_b_m_ || bend_pick_ok) {
                  min_work_low_z = std::min(min_work_low_z, p_raw.z());
                }
                if (p_raw.z() > cont_low_retreat_hand_z_m_) {
                  max_work_dx_b = std::max(max_work_dx_b, dx_b);
                }
              }
              const double z_span_h = std::max(0.16, cont_low_squat_start_hand_z_m_ - 0.42);
              const double u_hand_z_raw =
                  (min_work_low_z < cont_low_squat_start_hand_z_m_)
                      ? smoothStep01((cont_low_squat_start_hand_z_m_ - min_work_low_z) / z_span_h)
                      : 0.0;
              const double sq_tau = (u_hand_z_raw > cont_hand_squat_blend_filt_) ? 0.08 : 0.10;
              cont_hand_squat_blend_filt_ +=
                  (-std::expm1(-dt_ / sq_tau)) * (u_hand_z_raw - cont_hand_squat_blend_filt_);
              if (cont_hand_squat_blend_filt_ < 1.0e-4) cont_hand_squat_blend_filt_ = 0.0;
              if (cont_hand_squat_blend_filt_ > 1.0e-4) {
                request.bend_squat_assist_blend =
                    std::max(request.bend_squat_assist_blend, cont_hand_squat_blend_filt_);
                request.bend_squat_min_hand_z =
                    std::min(request.bend_squat_min_hand_z,
                             std::min(min_work_low_z, cont_low_squat_start_hand_z_m_));
                if (target.hmd_intent_valid) {
                  request.bend_squat_pitch_delta =
                      std::max(request.bend_squat_pitch_delta, target.hmd_pitch_delta);
                }
              }
              const double u_reach_raw =
                  (max_work_dx_b > cont_hand_comfort_x_max_m_)
                      ? smoothStep01((max_work_dx_b - cont_hand_comfort_x_max_m_) / 0.18)
                      : 0.0;
              const double lean_alpha = -std::expm1(-dt_ / 0.08);
              cont_hand_lean_dx_filt_ +=
                  lean_alpha * (u_reach_raw * cont_hand_lean_assist_max_dx_m_ - cont_hand_lean_dx_filt_);
              cont_hand_lean_pitch_filt_ +=
                  lean_alpha * (u_reach_raw * cont_hand_lean_assist_max_pitch_rad_ - cont_hand_lean_pitch_filt_);
              if (cont_hand_lean_dx_filt_ < 1.0e-4) cont_hand_lean_dx_filt_ = 0.0;
              if (cont_hand_lean_pitch_filt_ < 1.0e-4) cont_hand_lean_pitch_filt_ = 0.0;
              request.hand_lean_assist_dx = cont_hand_lean_dx_filt_;
              request.hand_lean_assist_pitch = cont_hand_lean_pitch_filt_;
            } else {
              const double dec = -std::expm1(-dt_ / 0.10);
              cont_hand_squat_blend_filt_ *= (1.0 - dec);
              cont_hand_lean_dx_filt_ *= (1.0 - dec);
              cont_hand_lean_pitch_filt_ *= (1.0 - dec);
            }
            if (min_ctrl_hand_z <= hmd_low_pick_hand_z_m_ &&
                (!target.hmd_intent_valid || bend_pick_ok)) {
              request.low_pick_waist_assist = true;
              request.low_pick_min_hand_z = min_ctrl_hand_z;
            }
          } else {
            const double dec = -std::expm1(-dt_ / 0.10);
            cont_hand_squat_blend_filt_ *= (1.0 - dec);
            cont_hand_lean_dx_filt_ *= (1.0 - dec);
            cont_hand_lean_pitch_filt_ *= (1.0 - dec);
          }
          {
            const double low_pick_u_raw = request.low_pick_waist_assist
                ? smoothStep01((hmd_low_pick_hand_z_m_ - request.low_pick_min_hand_z) / 0.22)
                : 0.0;
            // Critically damped 2nd-order C1 filter (1.75 Hz, 0% overshoot) eliminates any
            // step jump when bend_pick_ok activates while hands are already low.
            constexpr double kLowPickW = 11.0;
            const double lp_a = kLowPickW * kLowPickW * (low_pick_u_raw - low_pick_floor_u_filt_) -
                                2.0 * kLowPickW * low_pick_floor_u_vel_;
            low_pick_floor_u_vel_ += lp_a * dt_;
            low_pick_floor_u_filt_ = std::clamp(
                low_pick_floor_u_filt_ + low_pick_floor_u_vel_ * dt_, 0.0, 1.0);
            if (low_pick_floor_u_filt_ < 1.0e-5 && low_pick_u_raw == 0.0) {
              low_pick_floor_u_filt_ = 0.0;
              low_pick_floor_u_vel_ = 0.0;
            }
            request.low_pick_floor_u = low_pick_floor_u_filt_;
          }

          const double now_plan_ns = monotonicNs();
          bool period_due = (reachability_last_plan_submit_ns_ == 0.0) ||
              ((now_plan_ns - reachability_last_plan_submit_ns_) * 1.0e-9 >= reachability_replan_period_s_);
#ifdef VELOCITY_IK_OFFLINE_TEST
          if (offline_capture_messages_) {
            const uint64_t stride = std::max<uint64_t>(
                1, static_cast<uint64_t>(std::lround(reachability_replan_period_s_ / std::max(dt_, 1.0e-4))));
            period_due = (reachability_offline_plan_tick_++ % stride) == 0;
          }
#endif
          if (period_due) {
            velocity_ik::PlannerQuery pq;
            pq.session_id = target.session_id;
            pq.generation = target.generation;
            pq.base_coordinate_epoch = base_coordinate_epoch;
            pq.query_seq = ++reachability_query_seq_;
            pq.q_curr = Eigen::VectorXd::Zero(plant_->num_positions());
            for (int i = 0; i < decisionDofCount(); ++i) {
              pq.q_curr(decision_position_index_.at(i)) = reference_q_(i);
            }
            // Planner always evaluates from real measured /odom base pose!
            pq.q_curr(decision_position_index_.at(baseDecisionIndex(0))) = measured_base.x();
            pq.q_curr(decision_position_index_.at(baseDecisionIndex(1))) = measured_base.y();
            pq.q_curr(decision_position_index_.at(baseDecisionIndex(2))) = measured_base.z();
            for (int arm = 0; arm < kArmCount; ++arm) {
              const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                  !target.arm_occluded_hold[arm] && !target.arm_hold;
              pq.arms[arm].controlled = ctrl;
              if (ctrl) {
                // Use raw unshaped world TCP pose for zero-lag reachability decision.
                pq.arms[arm].position = active_target.arm[arm].hand_position;
                pq.arms[arm].rotation = active_target.arm[arm].hand_orientation.toRotationMatrix();
              }
            }
            pq.torso_intent_valid = torso_control_allowed && active_target.body_intent.torso_valid;
            if (pq.torso_intent_valid) {
              pq.torso_intent_zpy = Eigen::Vector3d(
                  active_target.body_intent.desired_torso_feature(1),
                  active_target.body_intent.desired_torso_feature(2),
                  active_target.body_intent.desired_torso_feature(3));
              pq.torso_intent_yaw_world = true;
              pq.waist_intent_x_valid = true;
              pq.waist_intent_x_ref_m = active_target.body_intent.desired_torso_feature(0);
            }
            pq.waist_mode = !allow_join_torso
                ? velocity_ik::WaistMode::kLocked
                : (target.torso_position_hold ? velocity_ik::WaistMode::kYawOnly
                                              : velocity_ik::WaistMode::kFullFollow);
            pq.live_limit_saturated = live_limit_saturated;
            pq.constrain_waist_to_intent =
                decouple_waist_from_hands_ && !request.low_pick_waist_assist;
            pq.clamp_low_pick_height =
                request.low_pick_waist_assist && target.hmd_intent_valid && bend_pick_ok;
            pq.low_pick_active = request.low_pick_waist_assist;
            pq.rt_min_clearance_m = min_rt_arm_clearance;
            pq.hmd_step_offset_xy_m = target.hmd_intent_valid ? hmd_step_xy.norm() : 0.0;
            pq.has_hmd_yaw_world = target.hmd_intent_valid;
            pq.hmd_yaw_world = target.hmd_yaw_world;
            pq.base_session_bounds_valid = request.base_session_bounds_valid;
            pq.base_lower = request.base_position_lower;
            pq.base_upper = request.base_position_upper;
            if (target.hmd_intent_valid && reachability_hmd_gate_enabled_) {
              const std::array<double, 3> local_lo{
                  auto_assist_origin_base_.x() - max_auto_assist_radius_xy_m_ - 0.015,
                  auto_assist_origin_base_.y() - max_auto_assist_radius_xy_m_ - 0.015,
                  auto_assist_origin_base_.z() - max_auto_assist_yaw_rad_ - 0.025};
              const std::array<double, 3> local_hi{
                  auto_assist_origin_base_.x() + max_auto_assist_radius_xy_m_ + 0.015,
                  auto_assist_origin_base_.y() + max_auto_assist_radius_xy_m_ + 0.015,
                  auto_assist_origin_base_.z() + max_auto_assist_yaw_rad_ + 0.025};
              if (pq.base_session_bounds_valid) {
                for (int d = 0; d < 3; ++d) {
                  pq.base_lower[d] = std::max(pq.base_lower[d], local_lo[d]);
                  pq.base_upper[d] = std::min(pq.base_upper[d], local_hi[d]);
                }
              } else {
                pq.base_session_bounds_valid = true;
                pq.base_lower = local_lo;
                pq.base_upper = local_hi;
              }
            }
            pq.currently_relocating = reachability_relocating_;
            pq.has_prev_goal_base = reachability_has_prev_goal_;
            pq.prev_goal_base = reachability_prev_goal_base_;
#ifdef VELOCITY_IK_OFFLINE_TEST
            const bool sync_plan = true;
#else
            const bool sync_plan = !reachability_worker_running_;
#endif
            submitReachabilityQuery(pq, sync_plan);
            reachability_last_plan_submit_ns_ = now_plan_ns;
          }

          has_active_plan = !base_coordinate_jump &&
              consumeReachabilityResult(target.session_id, target.generation,
                                        base_coordinate_epoch, monotonicNs(), &active_plan);
          if (has_active_plan) {
            reachability_last_consumed_result_ = active_plan;
            if (target.hmd_intent_valid && !codir_reach_ok &&
                active_plan.action == velocity_ik::BasePlanAction::kRelocateBaseTo) {
              const Eigen::Vector2d plan_rel =
                  active_plan.target_base.head<2>() - measured_base.head<2>();
              const double plan_rel_n = plan_rel.norm();
              if (plan_rel_n > 0.02) {
                const Eigen::Vector2d dir = plan_rel / plan_rel_n;
                const double proj = hmd_step_xy.dot(dir);
                const double codir_th = reachability_relocating_
                    ? hmd_codir_xy_release_m_ : hmd_codir_xy_trigger_m_;
                if (proj >= codir_th) codir_reach_ok = true;
              }
            }
            // Safety override: never let HMD gate block an active LOW-PICK chassis-collision retreat,
            // while NEVER letting chest/waist-height arm proximity bypass HMD gate when standing still!
            const bool in_low_hand_zone_now =
                (num_ctrl_arms > 0 && min_ctrl_hand_z <= hmd_low_pick_hand_z_m_);
            // Standing upright and relaxing hands to thigh height (z~0.46m) must NOT bypass hmd_gate;
            // only active bend/crouch floor pick OR deep low zone (z<=0.36m) unlocks clearance escape!
            const bool clearance_escape_ok =
                (in_low_hand_zone_now && (bend_pick_ok || min_ctrl_hand_z <= 0.36) &&
                 active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kClearanceBlocked) ||
                (request.low_pick_waist_assist && min_rt_arm_clearance < 0.025);
            const bool hand_synergy_oor_ok =
                cont_hand_comfort_enabled_ && cont_hand_xy_engaged_ &&
                (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kWorkspaceOutOfReach);
            const bool hmd_gate_ok =
                !reachability_hmd_gate_enabled_ || !target.hmd_intent_valid ||
                bend_pick_ok || codir_reach_ok || yaw_cascade_ok || clearance_escape_ok ||
                hand_synergy_oor_ok;
            last_hmd_gate_ok_ = hmd_gate_ok;
            last_bend_pick_ok_ = bend_pick_ok;
            last_codir_reach_ok_ = codir_reach_ok;
            last_yaw_cascade_ok_ = yaw_cascade_ok;
            last_live_limit_saturated_ = live_limit_saturated;

            const double plan_d_xy =
                (active_plan.target_base.head<2>() - measured_base.head<2>()).norm();
            const double plan_d_yaw =
                std::abs(shortestAngularDelta(measured_base.z(), active_plan.target_base.z()));
            // Schmitt-trigger entry deadband: never wake the chassis from standstill for a
            // <4.5 cm / <7 deg micro-twitch, while keeping tight 1.2 cm stop accuracy once moving.
            const bool plan_entry_worthy =
                reachability_relocating_ || clearance_escape_ok ||
                (plan_d_xy >= 0.045) || (plan_d_yaw >= 0.12);

            // During active bend-over low-pick (z <= 0.54 m) with ample 3D clearance (> 4.5 cm),
            // Channel C owns smooth hysteretic low-pick X positioning; only allow
            // BaseReachabilityPlanner to intervene on hard safety/reachability failures
            // (ClearanceBlocked / WorkspaceOutOfReach / ComUnsupported / clearance_escape_ok),
            // NEVER on soft JointLimitBlocked (V=6) which caused tug-of-war sawing (EP#13/#22)!
            const bool bend_work_anchor =
                target.hmd_intent_valid && (bend_pick_ok || hmd_was_bent_over_);
            const bool planner_hard_oor_while_bent =
                (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kWorkspaceOutOfReach) &&
                std::isfinite(active_plan.fixed_pos_error_m) &&
                (active_plan.fixed_pos_error_m > 0.055);
            const bool low_pick_soft_jlim_suppress =
                cont_footprint_enabled_ && bend_work_anchor &&
                !clearance_escape_ok && min_rt_arm_clearance > 0.045 &&
                active_plan.fixed_verdict != velocity_ik::FixedBaseVerdict::kClearanceBlocked &&
                active_plan.fixed_verdict != velocity_ik::FixedBaseVerdict::kComUnsupported &&
                !planner_hard_oor_while_bent &&
                (!reachability_relocating_ || cont_low_approach_latched_);

            bool planner_active = false;
            Eigen::Vector3d v_plan_world = Eigen::Vector3d::Zero();
            if (active_plan.action == velocity_ik::BasePlanAction::kRelocateBaseTo &&
                hmd_gate_ok && plan_entry_worthy && !low_pick_soft_jlim_suppress) {
              if (active_plan.query_seq != reachability_last_counted_query_seq_) {
                reachability_last_counted_query_seq_ = active_plan.query_seq;
                ++reachability_relocate_confirm_count_;
              }
              v_plan_world = velocity_ik::computeRelocationBaseVelocityWorld(
                  measured_base, active_plan.target_base, reachability_planner_cfg_);
              reachability_prev_goal_base_ = active_plan.target_base;
              reachability_has_prev_goal_ = true;
              const bool urgent_reloc =
                  clearance_escape_ok ||
                  (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kWorkspaceOutOfReach) ||
                  (std::isfinite(active_plan.fixed_pos_error_m) && active_plan.fixed_pos_error_m > 0.055);
              const int confirm_needed = clearance_escape_ok ? 1 : (urgent_reloc ? 3 : 5);
              const bool entry_confirmed =
                  reachability_relocating_ ||
                  reachability_relocate_confirm_count_ >= confirm_needed;
              if (entry_confirmed && v_plan_world.norm() > 1.0e-4) {
                planner_active = true;
                reachability_relocating_ = true;
              } else if (v_plan_world.norm() <= 1.0e-4) {
                reachability_relocating_ = false;
              }
            } else {
              reachability_relocating_ = false;
              reachability_has_prev_goal_ = false;
              reachability_relocate_confirm_count_ = 0;
            }

            // -----------------------------------------------------------------
            // 500 Hz Continuous URR Soft-Zone Footprint + Velocity/Yaw Feedforward
            // + Unified Continuous Low-Pick Bumper Standoff Retreat
            // (Strict IEEE 0.0 inside in-place deadzone!)
            // -----------------------------------------------------------------
            Eigen::Vector3d v_cont_world = Eigen::Vector3d::Zero();
            cont_low_retreat_active_ = false;
            bool hand_comfort_dominated_xy = false;
            if (cont_footprint_enabled_ && target.hmd_intent_valid && !base_coordinate_jump) {
              const double byaw = measured_base.z();
              const double cb = std::cos(byaw), sb = std::sin(byaw);

              // Assess live 500 Hz arm/reachability comfort pressure (direction-aware demand-first gate!).
              // During low-pick bend-over (z<=0.54m), Channel C owns X positioning with wide
              // hysteretic band [0.49, 0.82m] so natural +12..18cm head overhang never lunges Channel A.
              const bool in_low_pick_band_regime =
                  bend_pick_ok && num_ctrl_arms > 0 && min_ctrl_hand_z <= cont_low_retreat_hand_z_m_;
              const double d_cb_bx = cb * d_chest_base.x() + sb * d_chest_base.y();
              const double d_cb_by = -sb * d_chest_base.x() + cb * d_chest_base.y();
              bool arm_reach_pressure = false;
              if (!in_low_pick_band_regime) {
                // Pure geometric/kinematic pressure (never trigger XY shift on dynamic-filter wave lag,
                // HeightUnreachable, UncertainHold, or transient flexion joint-limit touch!)
                const bool hard_planar_infeasible =
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kWorkspaceOutOfReach) ||
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kClearanceBlocked) ||
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kPathBlocked) ||
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kComUnsupported);
                arm_reach_pressure = hard_planar_infeasible || (min_rt_arm_clearance < 0.045);
              }
              double max_ctrl_j4 = -3.0;
              double sum_dx_b = 0.0;
              int count_dx_b = 0;
              for (int arm = 0; arm < kArmCount; ++arm) {
                const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                                  !target.arm_occluded_hold[arm] && !target.arm_hold;
                if (!ctrl) continue;
                const double j4 = reference_q_(armDecisionIndex(arm, 3));
                max_ctrl_j4 = std::max(max_ctrl_j4, j4);
                const Eigen::Vector3d& p_raw = active_target.arm[arm].hand_position;
                const double rx = p_raw.x() - measured_base.x();
                const double ry = p_raw.y() - measured_base.y();
                const double dx_b = cb * rx + sb * ry;
                const double dy_b = -sb * rx + cb * ry;
                sum_dx_b += dx_b;
                ++count_dx_b;
                if (!in_low_pick_band_regime) {
                  if (j4 > -0.46) arm_reach_pressure = true;
                  // Co-directional forward reach, single-hand severe chest crowd, or lateral reach
                  if ((dx_b > 0.61 && d_cb_bx > 0.04) ||
                      (dx_b < 0.30 && d_cb_bx < -0.04) ||
                      (std::abs(dy_b) > 0.58 && (dy_b * d_cb_by > 0.0))) {
                    arm_reach_pressure = true;
                  }
                }
              }
              if (!in_low_pick_band_regime && count_dx_b > 0) {
                const double avg_dx_b = sum_dx_b / static_cast<double>(count_dx_b);
                // Bimanual/average backward walk into chest triggers early catch-up, while
                // in-place alternating bimanual tabletop work (avg_dx_b >= 0.415) stays calm!
                if (avg_dx_b < 0.412 && d_cb_bx < -0.04) {
                  arm_reach_pressure = true;
                }
              }

              // Channel C: Wide hysteretic low-pick calm band [0.49 m, 0.82 m] during active bend-over:
              // - Close (<0.49 m): latch retreat and smoothly glide to 0.56 m, then release (7 cm hysteresis)
              // - Mid [0.49, 0.82 m]: strict 0.0 base velocity so low fine manipulation NEVER saws back and forth!
              // - Far (>0.82 m & demand/deep-far): latch approach and smoothly glide to 0.74 m (8 cm hysteresis)
              double v_retreat_bx = 0.0;
              double v_low_approach_bx = 0.0;
              bool close_low_hand_in_front = false;
              if (bend_pick_ok && num_ctrl_arms > 0 && min_ctrl_hand_z <= cont_low_retreat_hand_z_m_) {
                double max_enter_pen = 0.0;
                double max_goal_pen = 0.0;
                double max_low_u = 0.0;
                double max_far_enter = 0.0;
                double max_far_goal = 0.0;
                double max_far_low_u = 0.0;
                for (int arm = 0; arm < kArmCount; ++arm) {
                  const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                                    !target.arm_occluded_hold[arm] && !target.arm_hold;
                  if (!ctrl) continue;
                  const Eigen::Vector3d& p_raw = active_target.arm[arm].hand_position;
                  if (p_raw.z() > cont_low_retreat_hand_z_m_) continue;
                  const double rx = p_raw.x() - measured_base.x();
                  const double ry = p_raw.y() - measured_base.y();
                  const double dx_b = cb * rx + sb * ry;
                  const double dy_b = -sb * rx + cb * ry;
                  if (dx_b < -0.10 || std::abs(dy_b) > 0.48) continue;
                  const double low_u = smoothStep01(
                      (cont_low_retreat_hand_z_m_ - p_raw.z()) /
                      std::max(0.10, cont_low_retreat_hand_z_m_ - 0.30));
                  const double standoff_enter =
                      cont_low_retreat_standoff_near_m_ +
                      (cont_low_retreat_standoff_low_m_ - cont_low_retreat_standoff_near_m_) * low_u;
                  const double standoff_goal = standoff_enter + cont_low_retreat_goal_margin_m_;
                  if (dx_b < standoff_goal + 0.06) close_low_hand_in_front = true;
                  max_enter_pen = std::max(max_enter_pen, standoff_enter - dx_b);
                  if (standoff_goal - dx_b > max_goal_pen) {
                    max_goal_pen = standoff_goal - dx_b;
                    max_low_u = low_u;
                  }
                  if (p_raw.z() <= hmd_low_pick_hand_z_m_) {
                    const double far_u = smoothStep01((hmd_low_pick_hand_z_m_ - p_raw.z()) / 0.18);
                    max_far_enter = std::max(max_far_enter, dx_b - cont_low_approach_enter_m_);
                    if (dx_b - cont_low_approach_goal_m_ > max_far_goal) {
                      max_far_goal = dx_b - cont_low_approach_goal_m_;
                      max_far_low_u = far_u;
                    }
                  }
                }
                if (!cont_low_retreat_latched_) {
                  if (max_enter_pen > 0.0 && max_low_u > 0.05) {
                    cont_low_retreat_latched_ = true;
                    cont_low_approach_latched_ = false;
                  }
                } else if (max_goal_pen <= cont_low_retreat_deadband_m_ || max_low_u <= 0.02) {
                  cont_low_retreat_latched_ = false;
                }
                if (!cont_low_retreat_latched_) {
                  const bool far_demand_ok =
                      (max_ctrl_j4 > -0.32) || (max_ctrl_arm_pos_err > 0.050) || (max_far_enter > 0.06);
                  if (!cont_low_approach_latched_) {
                    if (!close_low_hand_in_front && max_far_enter > 0.0 && max_far_low_u > 0.08 && far_demand_ok) {
                      cont_low_approach_latched_ = true;
                    }
                  } else if (close_low_hand_in_front ||
                             max_far_goal <= cont_low_retreat_deadband_m_ ||
                             max_far_low_u <= 0.03 ||
                             (max_far_enter <= 0.0 && max_ctrl_j4 < -0.52 && max_ctrl_arm_pos_err < 0.025)) {
                    cont_low_approach_latched_ = false;
                  }
                }
                if (cont_low_retreat_latched_ && max_goal_pen > cont_low_retreat_deadband_m_) {
                  const double eff_pen = max_goal_pen - cont_low_retreat_deadband_m_;
                  const double a_bx = std::max(reachability_planner_cfg_.base_brake_accel.x(), 0.25);
                  const double v_mag = std::min({
                      cont_low_retreat_kp_ * eff_pen * std::max(max_low_u, 0.25),
                      std::sqrt(2.0 * 0.60 * a_bx * eff_pen),
                      0.78 * reachability_planner_cfg_.base_speed_cap.x()});
                  if (v_mag > 0.008) {
                    v_retreat_bx = -v_mag;
                    cont_low_retreat_active_ = true;
                  }
                } else if (cont_low_approach_latched_ && max_far_goal > cont_low_retreat_deadband_m_) {
                  const double eff_far = max_far_goal - cont_low_retreat_deadband_m_;
                  const double a_bx = std::max(reachability_planner_cfg_.base_brake_accel.x(), 0.25);
                  const double v_mag = std::min({
                      cont_low_retreat_kp_ * eff_far * std::max(max_far_low_u, 0.25),
                      std::sqrt(2.0 * 0.60 * a_bx * eff_far),
                      0.72 * reachability_planner_cfg_.base_speed_cap.x()});
                  if (v_mag > 0.008) {
                    v_low_approach_bx = v_mag;
                    cont_low_retreat_active_ = true;
                  }
                }
              } else {
                cont_low_retreat_latched_ = false;
                cont_low_approach_latched_ = false;
              }

              // Channel A: Demand-First Dual-Track Continuous XY Footprint
              // - Track 1 (arm_reach_pressure): early 11 cm engagement so elbows NEVER lock straight
              // - Track 2 (arms comfortable): wide 20 cm workstation deadzone (zero casual-sway disturbance!)
              // - Suppressed during stand-up transition (!bend_pick_ok && hmd_was_bent_over_)
              const double d_xy_norm = d_chest_base.norm();
              const double active_xy_enter_m =
                  arm_reach_pressure ? cont_xy_deadzone_m_ : cont_xy_walk_deadzone_m_;
              // While bent over or lifting a box (bend_work_anchor), HMD horizontal displacement is
              // dominated by torso pitch overhang (+20..40 cm), NOT walking! Suppress Channel A so
              // bending to pick up or lift a box NEVER lunges forward or fights Channel C retreat.
              if (bend_work_anchor) {
                cont_xy_engaged_ = false;
                cont_xy_blend_ = 0.0;
                cont_xy_idle_ticks_ = 0;
                cont_xy_approach_dir_.setZero();
              } else if (!cont_xy_engaged_) {
                if (d_xy_norm > active_xy_enter_m &&
                    !cont_low_retreat_active_ && !(bend_pick_ok && close_low_hand_in_front)) {
                  cont_xy_engaged_ = true;
                  cont_xy_enter_latched_m_ = active_xy_enter_m;
                  cont_xy_blend_ = 0.0;
                  cont_xy_idle_ticks_ = 0;
                  cont_xy_approach_dir_ = d_chest_base / std::max(d_xy_norm, 1.0e-6);
                }
              }
              if (cont_xy_engaged_) {
                cont_xy_enter_latched_m_ = std::min(cont_xy_enter_latched_m_, active_xy_enter_m);
                const bool xy_active_opposite =
                    (d_xy_norm >= active_xy_enter_m) ||
                    (hmd_vel_xy_filt_.dot(d_chest_base) > 0.04 * std::max(d_xy_norm, 1.0e-3));
                if (xy_active_opposite && d_xy_norm > 1.0e-5) {
                  cont_xy_approach_dir_ = d_chest_base / d_xy_norm;
                }
                const bool xy_crossed_zero_overshoot =
                    (cont_xy_approach_dir_.squaredNorm() > 0.5) &&
                    (d_chest_base.dot(cont_xy_approach_dir_) <= 0.0) &&
                    !xy_active_opposite;
                // Monotonic relative-velocity Smith predictor (matched to real 80ms VX lag):
                // - During acceleration: leads catch-up (zero walk lag!)
                // - During steady walk (v_hmd == v_base): zero steady-state bias!
                // - During stop (v_hmd == 0): if coasting already reaches target (d_pred . d_chest_base <= 0),
                //   command pure 0.0 (never snap-reverse!) -> literal 0.000m overshoot & zero bounce!
                const double xy_coast_lead_s = std::clamp(cont_xy_coast_lead_s_, 0.0, 0.30);
                const Eigen::Vector2d v_hmd_eff =
                    (hmd_vel_xy_filt_.norm() > cont_hmd_vel_deadband_mps_)
                        ? hmd_vel_xy_filt_
                        : Eigen::Vector2d::Zero();
                const Eigen::Vector2d d_pred =
                    d_chest_base + xy_coast_lead_s * (v_hmd_eff - measured_dq.head<2>());
                const bool xy_coast_reaches = (d_pred.dot(d_chest_base) <= 0.0);
                const double d_pred_norm = xy_coast_reaches ? 0.0 : d_pred.norm();
                const double u_out = smoothStep01(
                    (d_xy_norm - cont_xy_enter_latched_m_) / std::max(cont_xy_ramp_width_m_, 0.02));
                cont_xy_blend_ = std::min(1.0, std::max(cont_xy_blend_ + dt_ / 0.10, u_out));
                const double r_eff =
                    (1.0 - cont_xy_blend_) * cont_xy_enter_latched_m_ + cont_xy_blend_ * cont_xy_release_m_;
                const double e_norm = std::max(0.0, d_pred_norm - r_eff);
                Eigen::Vector2d v_xy_w = Eigen::Vector2d::Zero();
                if (d_pred_norm > 1.0e-5) {
                  const Eigen::Vector2d d_hat = d_pred / d_pred_norm;
                  const double dx_hat_b = cb * d_hat.x() + sb * d_hat.y();
                  const double dy_hat_b = -sb * d_hat.x() + cb * d_hat.y();
                  const double dir_vmax = 1.0 / std::hypot(
                      dx_hat_b / std::max(reachability_planner_cfg_.base_speed_cap.x(), 1.0e-3),
                      dy_hat_b / std::max(reachability_planner_cfg_.base_speed_cap.y(), 1.0e-3));
                  const double dir_amax = 1.0 / std::hypot(
                      dx_hat_b / std::max(reachability_planner_cfg_.base_brake_accel.x(), 1.0e-3),
                      dy_hat_b / std::max(reachability_planner_cfg_.base_brake_accel.y(), 1.0e-3));
                  const double v_fb = (!xy_coast_reaches && e_norm > 1.0e-4)
                      ? std::min(cont_xy_kp_ * e_norm, std::sqrt(2.0 * 0.65 * dir_amax * e_norm))
                      : 0.0;
                  Eigen::Vector2d v_ff = Eigen::Vector2d::Zero();
                  const double vh_norm = hmd_vel_xy_filt_.norm();
                  if (vh_norm > cont_hmd_vel_deadband_mps_) {
                    const Eigen::Vector2d d_raw_hat = (d_xy_norm > 1.0e-5) ? (d_chest_base / d_xy_norm) : d_hat;
                    const double v_out = hmd_vel_xy_filt_.dot(d_raw_hat);
                    if (v_out > 0.0) {
                      const double ff_alpha = smoothStep01(
                          (d_xy_norm - 0.035) / std::max(0.065, 0.65 * cont_xy_ramp_width_m_));
                      v_ff = (cont_xy_ff_gain_ * ff_alpha * v_out) * d_raw_hat;
                    }
                  }
                  v_xy_w = v_fb * d_hat + v_ff;
                  const double v_xy_n = v_xy_w.norm();
                  if (v_xy_n > dir_vmax) v_xy_w *= (dir_vmax / v_xy_n);
                }
                // Suppress forward pull into a close low floor object during bend-over pick
                if (close_low_hand_in_front || cont_low_retreat_active_) {
                  const double vx_b = cb * v_xy_w.x() + sb * v_xy_w.y();
                  const double vy_b = -sb * v_xy_w.x() + cb * v_xy_w.y();
                  if (vx_b > 0.0) {
                    v_xy_w.x() = -sb * vy_b;
                    v_xy_w.y() = cb * vy_b;
                  }
                }
                if (xy_crossed_zero_overshoot) {
                  // Real-chassis 120ms coast slightly crossed target (< enter deadband): release
                  // cleanly instead of snap-reversing into a 1.2 Hz limit-cycle bounce!
                  cont_xy_engaged_ = false;
                  cont_xy_blend_ = 0.0;
                  cont_xy_idle_ticks_ = 0;
                  cont_xy_approach_dir_.setZero();
                  v_xy_w.setZero();
                } else if (e_norm <= 0.012 && d_xy_norm <= cont_xy_release_m_ + 0.012 &&
                    hmd_vel_xy_filt_.norm() < cont_hmd_vel_deadband_mps_) {
                  v_xy_w.setZero();
                  ++cont_xy_idle_ticks_;
                  if (cont_xy_idle_ticks_ * dt_ >= 0.04) {
                    cont_xy_engaged_ = false;
                    cont_xy_blend_ = 0.0;
                    cont_xy_idle_ticks_ = 0;
                    cont_xy_approach_dir_.setZero();
                    v_xy_w.setZero();
                  }
                } else {
                  cont_xy_idle_ticks_ = 0;
                }
                v_cont_world.head<2>() = v_xy_w;
              }

              // Channel A2 (Synergy mode): Hand-Comfort-Space Continuous Base XY Follow
              // Keeps active hands & elbows inside ergonomic sweet spot [x_min, x_max] x [-y_half, +y_half]
              // even when reaching without stepping feet/HMD; uses exact 85ms monotonic Smith brake!
              if (cont_hand_comfort_enabled_ && !in_low_pick_band_regime && !bend_work_anchor &&
                  num_ctrl_arms > 0 && acquisition_.blend() >= 0.95) {
                // Evaluate hand comfort box in CHEST-HEADING frame so turning torso in place
                // (while real 0.54 rad/s swerve catches up) NEVER triggers parasitic lateral crab-walk!
                const double cyaw_hc = (allow_join_torso && active_target.body_intent.torso_valid)
                    ? active_target.body_intent.desired_torso_feature(3)
                    : target.hmd_yaw_world;
                const double cc_hc = std::cos(cyaw_hc), sc_hc = std::sin(cyaw_hc);
                constexpr double kShoulderY[kArmCount] = {0.23, -0.23};
                double hc_min_dx = 10.0, hc_max_dx = -10.0, hc_sum_dx = 0.0, hc_sum_dy_rel = 0.0;
                double hc_max_elbow_push = 0.0;
                double hc_single_lat_excess = 0.0;
                Eigen::Vector2d hc_avg_vel = Eigen::Vector2d::Zero();
                int hc_count = 0;
                for (int arm = 0; arm < kArmCount; ++arm) {
                  const bool ctrl = armIsControlled(arm) && target.arm_pose_valid[arm] &&
                                    !target.arm_occluded_hold[arm] && !target.arm_hold;
                  if (!ctrl) continue;
                  const Eigen::Vector3d& p_raw = active_target.arm[arm].hand_position;
                  const double rx = p_raw.x() - measured_base.x();
                  const double ry = p_raw.y() - measured_base.y();
                  const double dx_b = cc_hc * rx + sc_hc * ry;
                  const double dy_b = -sc_hc * rx + cc_hc * ry;
                  const double dy_rel = dy_b - kShoulderY[arm];
                  hc_min_dx = std::min(hc_min_dx, dx_b);
                  hc_max_dx = std::max(hc_max_dx, dx_b);
                  hc_sum_dx += dx_b;
                  hc_sum_dy_rel += dy_rel;
                  const double j4 = reference_q_(armDecisionIndex(arm, 3));
                  if (j4 > cont_hand_comfort_elbow_j4_rad_ && dx_b > 0.46) {
                    const double ep = 0.16 * smoothStep01((j4 - cont_hand_comfort_elbow_j4_rad_) / 0.28);
                    hc_max_elbow_push = std::max(hc_max_elbow_push, ep);
                  }
                  if (std::abs(dy_rel) > 0.26) {
                    const double ex = std::copysign(std::abs(dy_rel) - 0.26, dy_rel);
                    if (std::abs(ex) > std::abs(hc_single_lat_excess)) hc_single_lat_excess = ex;
                  }
                  if (target.arm_twist_valid[arm]) {
                    hc_avg_vel += active_target.arm[arm].hand_linear_ff.head<2>();
                  }
                  ++hc_count;
                }
                if (hc_count > 0) {
                  const double hc_avg_dx = hc_sum_dx / static_cast<double>(hc_count);
                  const double hc_avg_dy_rel = hc_sum_dy_rel / static_cast<double>(hc_count);
                  hc_avg_vel /= static_cast<double>(hc_count);
                  double push_fwd = std::max(0.0, hc_max_dx - cont_hand_comfort_x_max_m_);
                  push_fwd = std::max(push_fwd, hc_max_elbow_push);
                  push_fwd = std::min(push_fwd, std::max(0.0, hc_min_dx - (cont_hand_comfort_x_min_m_ - 0.03)));
                  if (close_low_hand_in_front || cont_low_retreat_active_) push_fwd = 0.0;

                  const bool standup_hand_guard = (!bend_pick_ok && hmd_was_bent_over_);
                  const double near_avg_th =
                      standup_hand_guard ? (cont_hand_comfort_x_min_m_ - 0.09) : cont_hand_comfort_x_min_m_;
                  const double near_min_th = cont_hand_comfort_x_min_m_ - 0.07;
                  double push_back = std::max(
                      std::max(0.0, near_avg_th - hc_avg_dx),
                      std::max(0.0, near_min_th - hc_min_dx));
                  push_back = std::min(push_back, std::max(0.0, (cont_hand_comfort_x_max_m_ + 0.04) - hc_max_dx));

                  const double e_hand_bx = push_fwd - push_back;
                  double e_hand_by = 0.0;
                  if (std::abs(hc_avg_dy_rel) > cont_hand_comfort_y_half_m_) {
                    e_hand_by = std::copysign(
                        std::abs(hc_avg_dy_rel) - cont_hand_comfort_y_half_m_, hc_avg_dy_rel);
                  } else if (std::abs(hc_single_lat_excess) > 0.0) {
                    e_hand_by = 0.65 * hc_single_lat_excess;
                  }
                  const Eigen::Vector2d e_hand_world(
                      cc_hc * e_hand_bx - sc_hc * e_hand_by,
                      sc_hc * e_hand_bx + cc_hc * e_hand_by);
                  const double e_hand_norm = e_hand_world.norm();
                  if (!cont_hand_xy_engaged_) {
                    if (e_hand_norm > cont_hand_comfort_enter_m_) {
                      cont_hand_xy_engaged_ = true;
                      cont_hand_xy_blend_ = 0.0;
                      cont_hand_xy_idle_ticks_ = 0;
                      cont_hand_xy_approach_dir_ = e_hand_world / std::max(e_hand_norm, 1.0e-6);
                    }
                  }
                  if (cont_hand_xy_engaged_) {
                    const double xy_coast_lead_s = std::clamp(cont_xy_coast_lead_s_, 0.0, 0.30);
                    const Eigen::Vector2d v_hand_eff =
                        (hc_avg_vel.norm() > 0.04) ? hc_avg_vel : Eigen::Vector2d::Zero();
                    const bool hc_active_opposite =
                        (e_hand_norm >= cont_hand_comfort_enter_m_) ||
                        (v_hand_eff.dot(e_hand_world) > 0.04 * std::max(e_hand_norm, 1.0e-3));
                    if (hc_active_opposite && e_hand_norm > 1.0e-5) {
                      cont_hand_xy_approach_dir_ = e_hand_world / e_hand_norm;
                    }
                    const bool hc_crossed_zero_overshoot =
                        (cont_hand_xy_approach_dir_.squaredNorm() > 0.5) &&
                        (e_hand_world.dot(cont_hand_xy_approach_dir_) <= 0.0) &&
                        !hc_active_opposite;
                    const Eigen::Vector2d e_hc_pred =
                        e_hand_world + xy_coast_lead_s * (v_hand_eff - measured_dq.head<2>());
                    const bool hc_coast_reaches = (e_hc_pred.dot(e_hand_world) <= 0.0);
                    const double e_hc_pred_norm = hc_coast_reaches ? 0.0 : e_hc_pred.norm();
                    const double u_hc = smoothStep01(
                        (e_hand_norm - cont_hand_comfort_enter_m_) / std::max(cont_xy_ramp_width_m_, 0.03));
                    cont_hand_xy_blend_ = std::min(1.0, std::max(cont_hand_xy_blend_ + dt_ / 0.10, u_hc));
                    const double r_hc_eff =
                        (1.0 - cont_hand_xy_blend_) * cont_hand_comfort_enter_m_ +
                        cont_hand_xy_blend_ * cont_hand_comfort_release_m_;
                    const double e_hc_eff = std::max(0.0, e_hc_pred_norm - r_hc_eff);
                    Eigen::Vector2d v_hand_xy_w = Eigen::Vector2d::Zero();
                    if (e_hc_pred_norm > 1.0e-5) {
                      const Eigen::Vector2d d_hat = e_hc_pred / e_hc_pred_norm;
                      const double dx_hat_b = cb * d_hat.x() + sb * d_hat.y();
                      const double dy_hat_b = -sb * d_hat.x() + cb * d_hat.y();
                      const double dir_vmax = 1.0 / std::hypot(
                          dx_hat_b / std::max(reachability_planner_cfg_.base_speed_cap.x(), 1.0e-3),
                          dy_hat_b / std::max(reachability_planner_cfg_.base_speed_cap.y(), 1.0e-3));
                      const double dir_amax = 1.0 / std::hypot(
                          dx_hat_b / std::max(reachability_planner_cfg_.base_brake_accel.x(), 1.0e-3),
                          dy_hat_b / std::max(reachability_planner_cfg_.base_brake_accel.y(), 1.0e-3));
                      const double v_fb = (!hc_coast_reaches && e_hc_eff > 1.0e-4)
                          ? std::min(cont_hand_comfort_kp_ * e_hc_eff,
                                     std::sqrt(2.0 * 0.65 * dir_amax * e_hc_eff))
                          : 0.0;
                      Eigen::Vector2d v_ff = Eigen::Vector2d::Zero();
                      if (v_hand_eff.norm() > 0.04 && e_hand_norm > 1.0e-5) {
                        const Eigen::Vector2d e_raw_hat = e_hand_world / e_hand_norm;
                        const double v_out = v_hand_eff.dot(e_raw_hat);
                        if (v_out > 0.0) {
                          const double ff_a = smoothStep01(e_hand_norm / 0.08);
                          v_ff = (cont_hand_comfort_ff_gain_ * ff_a * v_out) * e_raw_hat;
                        }
                      }
                      v_hand_xy_w = v_fb * d_hat + v_ff;
                      const double v_n = v_hand_xy_w.norm();
                      if (v_n > dir_vmax) v_hand_xy_w *= (dir_vmax / v_n);
                    }
                    if (close_low_hand_in_front || cont_low_retreat_active_) {
                      const double vx_b = cb * v_hand_xy_w.x() + sb * v_hand_xy_w.y();
                      const double vy_b = -sb * v_hand_xy_w.x() + cb * v_hand_xy_w.y();
                      if (vx_b > 0.0) {
                        v_hand_xy_w.x() = -sb * vy_b;
                        v_hand_xy_w.y() = cb * vy_b;
                      }
                    }
                    if (hc_crossed_zero_overshoot) {
                      cont_hand_xy_engaged_ = false;
                      cont_hand_xy_blend_ = 0.0;
                      cont_hand_xy_idle_ticks_ = 0;
                      cont_hand_xy_approach_dir_.setZero();
                      v_hand_xy_w.setZero();
                    } else if (e_hc_eff <= 0.010 && e_hand_norm <= cont_hand_comfort_release_m_ + 0.012 &&
                        v_hand_eff.norm() < 0.04) {
                      v_hand_xy_w.setZero();
                      ++cont_hand_xy_idle_ticks_;
                      if (cont_hand_xy_idle_ticks_ * dt_ >= 0.04) {
                        cont_hand_xy_engaged_ = false;
                        cont_hand_xy_blend_ = 0.0;
                        cont_hand_xy_idle_ticks_ = 0;
                        cont_hand_xy_approach_dir_.setZero();
                      }
                    } else {
                      cont_hand_xy_idle_ticks_ = 0;
                    }
                    if (v_hand_xy_w.norm() > 1.0e-4) {
                      const Eigen::Vector2d v_ch = v_cont_world.head<2>();
                      if (v_ch.norm() <= 1.0e-4 || v_ch.dot(v_hand_xy_w) <= 0.0) {
                        v_cont_world.head<2>() = v_hand_xy_w;
                        hand_comfort_dominated_xy = true;
                      } else {
                        const double v_hn = v_hand_xy_w.norm();
                        const Eigen::Vector2d u_h = v_hand_xy_w / v_hn;
                        const double v_ch_par = v_ch.dot(u_h);
                        const Eigen::Vector2d v_perp = v_ch - v_ch_par * u_h;
                        Eigen::Vector2d v_comb = std::max(v_ch_par, v_hn) * u_h + v_perp;
                        const double dx_b_c = cb * v_comb.x() + sb * v_comb.y();
                        const double dy_b_c = -sb * v_comb.x() + cb * v_comb.y();
                        const double ratio = std::hypot(
                            dx_b_c / std::max(reachability_planner_cfg_.base_speed_cap.x(), 1.0e-3),
                            dy_b_c / std::max(reachability_planner_cfg_.base_speed_cap.y(), 1.0e-3));
                        if (ratio > 1.0) v_comb /= ratio;
                        v_cont_world.head<2>() = v_comb;
                        hand_comfort_dominated_xy = (v_hn > v_ch_par + 0.01);
                      }
                    }
                  }
                }
              } else {
                cont_hand_xy_engaged_ = false;
                cont_hand_xy_blend_ = 0.0;
                cont_hand_xy_idle_ticks_ = 0;
                cont_hand_xy_approach_dir_.setZero();
              }

              // Combine continuous XY follow with continuous low-pick standoff band (retreat or far-approach)
              if (cont_low_retreat_active_) {
                double vx_b = cb * v_cont_world.x() + sb * v_cont_world.y();
                const double vy_b = -sb * v_cont_world.x() + cb * v_cont_world.y();
                if (v_retreat_bx < -1.0e-4) {
                  vx_b = std::min(vx_b, v_retreat_bx);
                } else if (v_low_approach_bx > 1.0e-4) {
                  vx_b = std::max(vx_b, v_low_approach_bx);
                }
                v_cont_world.x() = cb * vx_b - sb * vy_b;
                v_cont_world.y() = sb * vx_b + cb * vy_b;
              }

              // Channel B: Continuous torso-lead yaw cascade + chest yaw-rate feedforward
              // (+ base-yaw-invariant world hand-bearing comfort assist in synergy mode)
              const bool torso_yaw_live = allow_join_torso && active_target.body_intent.torso_valid;
              const double desired_chest_world_yaw = torso_yaw_live
                  ? active_target.body_intent.desired_torso_feature(3)
                  : target.hmd_yaw_world;
              double target_hand_yaw_bias = 0.0;
              if (cont_hand_yaw_comfort_enabled_ && !bend_work_anchor &&
                  num_ctrl_arms > 0 && acquisition_.blend() >= 0.95) {
                constexpr double kShoulderY[kArmCount] = {0.23, -0.23};
                double sum_y_sh = 0.0;
                int n_sh = 0;
                for (int arm = 0; arm < kArmCount; ++arm) {
                  if (armIsControlled(arm) && target.arm_pose_valid[arm] &&
                      !target.arm_occluded_hold[arm] && !target.arm_hold) {
                    sum_y_sh += kShoulderY[arm];
                    ++n_sh;
                  }
                }
                if (n_sh > 0) {
                  const double avg_y_sh = sum_y_sh / static_cast<double>(n_sh);
                  const double cc = std::cos(desired_chest_world_yaw);
                  const double sc = std::sin(desired_chest_world_yaw);
                  const Eigen::Vector2d hand_dir_w =
                      (avg_ctrl_hand_xy - measured_base.head<2>()) -
                      Eigen::Vector2d(-sc * avg_y_sh, cc * avg_y_sh);
                  if (hand_dir_w.norm() > 0.25) {
                    const double theta_hand_w = std::atan2(hand_dir_w.y(), hand_dir_w.x());
                    const double delta_hc = shortestAngularDelta(desired_chest_world_yaw, theta_hand_w);
                    if (std::abs(delta_hc) > cont_hand_yaw_bearing_deadzone_rad_) {
                      target_hand_yaw_bias = std::clamp(
                          std::copysign((std::abs(delta_hc) - cont_hand_yaw_bearing_deadzone_rad_) *
                                            cont_hand_yaw_bearing_gain_,
                                        delta_hc),
                          -cont_hand_yaw_bearing_max_rad_, cont_hand_yaw_bearing_max_rad_);
                    }
                  }
                }
              }
              cont_hand_yaw_bias_filt_ +=
                  (-std::expm1(-dt_ / 0.06)) * (target_hand_yaw_bias - cont_hand_yaw_bias_filt_);
              if (std::abs(cont_hand_yaw_bias_filt_) < 1.0e-4) cont_hand_yaw_bias_filt_ = 0.0;
              const double desired_world_yaw = desired_chest_world_yaw + cont_hand_yaw_bias_filt_;
              const double w_chest_yaw = (torso_yaw_live && target.torso_twist_valid)
                  ? active_target.body_intent.desired_torso_velocity(3)
                  : hmd_yaw_vel_filt_;
              const double yaw_err = shortestAngularDelta(byaw, desired_world_yaw);
              const double abs_yaw_err = std::abs(yaw_err);
              const bool walk_yaw_align_ok = (cont_xy_engaged_ || cont_hand_xy_engaged_) && torso_yaw_live;
              const bool hand_yaw_intent_ok =
                  cont_hand_yaw_comfort_enabled_ && (std::abs(cont_hand_yaw_bias_filt_) > 0.03);
              const double eff_yaw_deadzone_rad = (target.hmd_intent_valid && bend_pick_ok)
                  ? std::max(cont_yaw_deadzone_rad_, 0.52)
                  : cont_yaw_deadzone_rad_;
              if (!cont_yaw_engaged_) {
                if ((hmd_yaw_ever_turned_ && abs_yaw_err > eff_yaw_deadzone_rad) ||
                    (hand_yaw_intent_ok && abs_yaw_err > eff_yaw_deadzone_rad) ||
                    (walk_yaw_align_ok && abs_yaw_err > cont_walk_yaw_align_deadzone_rad_)) {
                  cont_yaw_engaged_ = true;
                  cont_yaw_blend_ = 0.0;
                  cont_yaw_idle_ticks_ = 0;
                  cont_yaw_approach_sign_ = (yaw_err >= 0.0) ? 1.0 : -1.0;
                }
              }
              if (cont_yaw_engaged_) {
                // Monotonic Smith yaw predictor (matched to real 140-240ms WZ lag + 0.52 rad/s cap):
                // if coasting already reaches/crosses desired_world_yaw (yaw_err_pred * yaw_err <= 0),
                // command pure 0.0 so a lagging chassis NEVER self-excites limit-cycle oscillation!
                const double yaw_coast_lead_s = std::clamp(cont_yaw_coast_lead_s_, 0.0, 0.40);
                const double w_chest_eff =
                    (hmd_yaw_ever_turned_ && std::abs(w_chest_yaw) > cont_hmd_yaw_vel_deadband_rps_)
                        ? w_chest_yaw
                        : 0.0;
                const double yaw_err_pred = shortestAngularDelta(
                    byaw + yaw_coast_lead_s * measured_dq(baseDecisionIndex(2)),
                    desired_world_yaw + yaw_coast_lead_s * w_chest_eff);
                const bool yaw_coast_reaches = (yaw_err_pred * yaw_err <= 0.0);
                const double abs_yaw_pred = yaw_coast_reaches ? 0.0 : std::abs(yaw_err_pred);
                const double enter_rad = (hmd_yaw_ever_turned_ || hand_yaw_intent_ok)
                    ? eff_yaw_deadzone_rad : cont_walk_yaw_align_deadzone_rad_;
                const bool yaw_active_opposite =
                    (abs_yaw_err >= enter_rad) || (w_chest_eff * yaw_err > 0.04 * std::max(abs_yaw_err, 0.05));
                if (yaw_active_opposite && abs_yaw_err > 1.0e-4) {
                  cont_yaw_approach_sign_ = (yaw_err >= 0.0) ? 1.0 : -1.0;
                }
                const bool yaw_crossed_zero_overshoot =
                    (cont_yaw_approach_sign_ != 0.0) &&
                    (yaw_err * cont_yaw_approach_sign_ <= 0.0) &&
                    !yaw_active_opposite;
                const double u_yaw = smoothStep01(
                    (abs_yaw_err - enter_rad) / std::max(cont_yaw_ramp_width_rad_, 0.05));
                cont_yaw_blend_ = std::min(1.0, std::max(cont_yaw_blend_ + dt_ / 0.12, u_yaw));
                const double r_yaw_eff =
                    (1.0 - cont_yaw_blend_) * enter_rad + cont_yaw_blend_ * cont_yaw_release_rad_;
                const double e_yaw = std::max(0.0, abs_yaw_pred - r_yaw_eff);
                const double sign_y = (yaw_err_pred >= 0.0) ? 1.0 : -1.0;
                const double a_yaw = std::max(reachability_planner_cfg_.base_brake_accel.z(), 0.30);
                const double w_fb = (!yaw_coast_reaches && e_yaw > 1.0e-3)
                    ? sign_y * std::min(cont_yaw_kp_ * e_yaw, std::sqrt(2.0 * 0.65 * a_yaw * e_yaw))
                    : 0.0;
                double w_ff = 0.0;
                if (hmd_yaw_ever_turned_ && (w_chest_yaw * yaw_err > 0.0) &&
                    std::abs(w_chest_yaw) > cont_hmd_yaw_vel_deadband_rps_) {
                  const double ff_alpha_y = smoothStep01((abs_yaw_err - 0.24) / 0.22);
                  w_ff = cont_yaw_ff_gain_ * ff_alpha_y * w_chest_yaw;
                }
                double w_des = std::clamp(
                    w_fb + w_ff,
                    -reachability_planner_cfg_.base_speed_cap.z(),
                    reachability_planner_cfg_.base_speed_cap.z());
                if (yaw_crossed_zero_overshoot) {
                  cont_yaw_engaged_ = false;
                  cont_yaw_blend_ = 0.0;
                  cont_yaw_idle_ticks_ = 0;
                  cont_yaw_approach_sign_ = 0.0;
                  w_des = 0.0;
                } else if (e_yaw <= 0.045 && abs_yaw_err <= cont_yaw_release_rad_ + 0.045 &&
                    std::abs(w_ff) < 1.0e-4 && std::abs(w_chest_eff) < 1.0e-4) {
                  w_des = 0.0;
                  ++cont_yaw_idle_ticks_;
                  if (cont_yaw_idle_ticks_ * dt_ >= 0.04) {
                    cont_yaw_engaged_ = false;
                    cont_yaw_blend_ = 0.0;
                    cont_yaw_idle_ticks_ = 0;
                    cont_yaw_approach_sign_ = 0.0;
                    w_des = 0.0;
                  }
                } else {
                  cont_yaw_idle_ticks_ = 0;
                }
                v_cont_world.z() = w_des;
              }

              // Soft boundary guard against session bounds & local assist radius
              auto clampAxisToBounds = [](double pos, double lo, double hi, double v, double a_max) {
                if (pos <= lo + 0.01 && v < 0.0) return 0.0;
                if (pos >= hi - 0.01 && v > 0.0) return 0.0;
                if (v > 0.0) {
                  const double rem = std::max(0.0, hi - pos);
                  v = std::min(v, std::sqrt(2.0 * a_max * rem));
                } else if (v < 0.0) {
                  const double rem = std::max(0.0, pos - lo);
                  v = std::max(v, -std::sqrt(2.0 * a_max * rem));
                }
                return v;
              };
              std::array<double, 3> eff_lo = {-1e6, -1e6, -1e6};
              std::array<double, 3> eff_hi = {1e6, 1e6, 1e6};
              if (request.base_session_bounds_valid) {
                eff_lo = request.base_position_lower;
                eff_hi = request.base_position_upper;
              }
              if (reachability_hmd_gate_enabled_) {
                eff_lo[0] = std::max(eff_lo[0], auto_assist_origin_base_.x() - max_auto_assist_radius_xy_m_);
                eff_hi[0] = std::min(eff_hi[0], auto_assist_origin_base_.x() + max_auto_assist_radius_xy_m_);
                eff_lo[1] = std::max(eff_lo[1], auto_assist_origin_base_.y() - max_auto_assist_radius_xy_m_);
                eff_hi[1] = std::min(eff_hi[1], auto_assist_origin_base_.y() + max_auto_assist_radius_xy_m_);
                eff_lo[2] = std::max(eff_lo[2], auto_assist_origin_base_.z() - max_auto_assist_yaw_rad_);
                eff_hi[2] = std::min(eff_hi[2], auto_assist_origin_base_.z() + max_auto_assist_yaw_rad_);
              }
              v_cont_world.x() = clampAxisToBounds(
                  measured_base.x(), eff_lo[0], eff_hi[0], v_cont_world.x(),
                  reachability_planner_cfg_.base_brake_accel.x());
              v_cont_world.y() = clampAxisToBounds(
                  measured_base.y(), eff_lo[1], eff_hi[1], v_cont_world.y(),
                  reachability_planner_cfg_.base_brake_accel.y());
              v_cont_world.z() = clampAxisToBounds(
                  measured_base.z(), eff_lo[2], eff_hi[2], v_cont_world.z(),
                  reachability_planner_cfg_.base_brake_accel.z());
            } else {
              cont_xy_engaged_ = false;
              cont_xy_blend_ = 0.0;
              cont_hand_xy_engaged_ = false;
              cont_hand_xy_blend_ = 0.0;
              cont_hand_xy_idle_ticks_ = 0;
              cont_hand_yaw_bias_filt_ = 0.0;
              cont_yaw_engaged_ = false;
              cont_yaw_blend_ = 0.0;
            }

            // Combine continuous URR footprint with planner safety/reachability backstop
            const bool cont_wants_move = (v_cont_world.norm() > 1.0e-4);
            Eigen::Vector3d v_raw_world = Eigen::Vector3d::Zero();
            bool planner_dominated_xy = false;
            if (planner_active && cont_wants_move) {
              if (clearance_escape_ok) {
                // Safety clearance escape: take planner XY, or stronger retreat if continuous retreat agrees
                v_raw_world.head<2>() = v_plan_world.head<2>();
                if (cont_low_retreat_active_ && v_cont_world.head<2>().norm() > v_plan_world.head<2>().norm()) {
                  v_raw_world.head<2>() = v_cont_world.head<2>();
                }
                planner_dominated_xy = true;
              } else {
                const bool planner_hard_override =
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kClearanceBlocked) ||
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kWorkspaceOutOfReach) ||
                    (active_plan.fixed_verdict == velocity_ik::FixedBaseVerdict::kComUnsupported);
                const bool opposite_xy_fight =
                    (v_plan_world.head<2>().dot(v_cont_world.head<2>()) < -0.005);
                if (!opposite_xy_fight &&
                    v_plan_world.head<2>().norm() > v_cont_world.head<2>().norm() + 0.02) {
                  v_raw_world.head<2>() = v_plan_world.head<2>();
                  planner_dominated_xy = true;
                } else if (opposite_xy_fight && planner_hard_override) {
                  v_raw_world.head<2>() = v_plan_world.head<2>();
                  planner_dominated_xy = true;
                } else {
                  v_raw_world.head<2>() = v_cont_world.head<2>();
                  planner_dominated_xy = cont_low_retreat_active_;
                }
              }
              if (std::abs(v_cont_world.z()) >= std::abs(v_plan_world.z())) {
                v_raw_world.z() = v_cont_world.z();
              } else {
                v_raw_world.z() = v_plan_world.z();
              }
            } else if (planner_active) {
              v_raw_world = v_plan_world;
              planner_dominated_xy = true;
            } else if (cont_wants_move) {
              v_raw_world = v_cont_world;
              planner_dominated_xy = cont_low_retreat_active_;
            }
            last_tick_planner_dominated_xy_ = planner_dominated_xy;
            const bool hand_coast_absorb =
                cont_hand_comfort_enabled_ && !cont_xy_engaged_ &&
                measured_dq.head<2>().norm() > 0.015 &&
                hmd_vel_xy_filt_.norm() < cont_hmd_vel_deadband_mps_;
            last_tick_hand_comfort_dominated_xy_ =
                (!planner_dominated_xy &&
                 ((cont_wants_move && hand_comfort_dominated_xy) ||
                  cont_hand_xy_engaged_ || hand_coast_absorb));
            cont_base_active_ = cont_wants_move;

            if (planner_active || cont_wants_move) {
              // Overdamped zero-overshoot body-frame velocity shaper (Dyna Fig. 3.4)
              const double byaw = measured_base.z();
              const double cb = std::cos(byaw), sb = std::sin(byaw);
              Eigen::Vector3d v_raw_body(
                  cb * v_raw_world.x() + sb * v_raw_world.y(),
                  -sb * v_raw_world.x() + cb * v_raw_world.y(),
                  v_raw_world.z());
              for (int d = 0; d < 3; ++d) {
                const double cap = reachability_planner_cfg_.base_speed_cap(d);
                v_raw_body(d) = std::clamp(v_raw_body(d), -cap, cap);
                const bool decelerating =
                    (std::abs(v_raw_body(d)) < std::abs(cont_vel_body_filt_(d))) ||
                    (v_raw_body(d) * cont_vel_body_filt_(d) < 0.0);
                const double tau = decelerating
                    ? std::max(cont_vel_filter_tau_fall_s_, 0.004)
                    : std::max(cont_vel_filter_tau_rise_s_, 0.004);
                const double alpha = -std::expm1(-dt_ / tau);
                cont_vel_body_filt_(d) += alpha * (v_raw_body(d) - cont_vel_body_filt_(d));
              }
              const Eigen::Vector3d v_shaped_world =
                  velocity_ik::bodyToWorldPlanarVelocity(byaw, cont_vel_body_filt_);
              request.base_recruitment = 1.0;
              request.base_velocity_task_active = true;
              request.base_relocating = true;
              request.base_desired_velocity_world = v_shaped_world;
              request.base_velocity_weight = reachability_base_weight_relocation_;
              if (planner_active && active_plan.q_guide.size() == plant_->num_positions() &&
                  reachability_guide_nullspace_weight_ > 0.0) {
                request.q_guide.resize(decisionDofCount());
                for (int i = 0; i < decisionDofCount(); ++i) {
                  request.q_guide(i) = active_plan.q_guide(decision_position_index_.at(i));
                }
                request.has_q_guide = true;
                request.q_guide_weight = reachability_guide_nullspace_weight_;
              }
            } else {
              // Strictly inside deadzone & planner idle -> zero base recruitment (IEEE 0.0 stillness!)
              cont_vel_body_filt_.setZero();
              // Optional ultra-gentle guide when fixed-base IK needs crouch assistance.
              if (active_plan.action == velocity_ik::BasePlanAction::kKeepBaseFixed &&
                  active_plan.q_guide.size() == plant_->num_positions() &&
                  reachability_guide_nullspace_weight_ > 0.0 &&
                  (max_ctrl_arm_pos_err > 0.035 || request.low_pick_waist_assist)) {
                request.q_guide.resize(decisionDofCount());
                for (int i = 0; i < decisionDofCount(); ++i) {
                  request.q_guide(i) = active_plan.q_guide(decision_position_index_.at(i));
                }
                request.has_q_guide = true;
                request.q_guide_weight = 0.5 * reachability_guide_nullspace_weight_;
              }
            }
          } else {
            reachability_relocating_ = false;
            cont_base_active_ = false;
            cont_vel_body_filt_.setZero();
            last_hmd_gate_ok_ = !reachability_hmd_gate_enabled_ || !target.hmd_intent_valid ||
                                bend_pick_ok || codir_reach_ok || yaw_cascade_ok;
            last_bend_pick_ok_ = bend_pick_ok;
            last_codir_reach_ok_ = codir_reach_ok;
            last_yaw_cascade_ok_ = yaw_cascade_ok;
            last_live_limit_saturated_ = live_limit_saturated;
          }
        } else {
          // BASE_MODE_LOCKED or arm_entry: base strictly held/braked at zero.
          reachability_relocating_ = false;
          reachability_has_prev_goal_ = false;
          clearReachabilityState();
          resetContinuousFootprintState();
        }
      }
      if (torso_zero_folded_leg_ && request.target.worldAligned() &&
          request.target.body_intent.torso_valid) {
        const double q_kn = request.reference_q(lowerBodyDecisionIndex(0));
        const double q_lg = request.reference_q(lowerBodyDecisionIndex(1));
        const double des_z = request.target.body_intent.desired_torso_feature(1);
        const double des_p = request.target.body_intent.desired_torso_feature(2);
        if (q_lg < -0.040 || des_z > torso_bow_zero_z_ + 0.025) {
          bow_manifold_armed_ = false;
        } else if (q_lg > -0.022 && q_kn < 0.045 &&
                   des_z <= torso_bow_zero_z_ + 0.018 && des_p < 0.12) {
          bow_manifold_armed_ = true;
        }
        const double gate_tgt = bow_manifold_armed_ ? 1.0 : 0.0;
        const double tau_gate = (gate_tgt < bow_manifold_gate_) ? 0.08 : 0.15;
        const double a_gate = 1.0 - std::exp(-std::max(request.cycle_dt, 1.0e-4) / tau_gate);
        bow_manifold_gate_ = std::clamp(
            bow_manifold_gate_ + a_gate * (gate_tgt - bow_manifold_gate_), 0.0, 1.0);
        if (bow_manifold_gate_ < 1.0e-4 && gate_tgt == 0.0) bow_manifold_gate_ = 0.0;
        if (bow_manifold_gate_ > 1.0 - 1.0e-4 && gate_tgt == 1.0) bow_manifold_gate_ = 1.0;
      }
      request.bow_manifold_gate = bow_manifold_gate_;
      request.tracking = true;

      velocity_ik::runtime_probe::point(40);
      candidate = solveRequest(request);
      velocity_ik::runtime_probe::point(49);
      last_base_vel_for_hands_ = (candidate.return_code == 0)
          ? candidate.base_vel_for_hands
          : Eigen::Vector3d::Zero();
#ifndef VELOCITY_IK_OFFLINE_TEST
      if (target.worldAligned() && candidate.return_code == 0 && !arm_entry && haptic_pub_.getNumSubscribers() > 0) {
        const double now_haptic_ns = monotonicNs();
        constexpr double kLimitRateLimitSec = 0.65;
        auto emitLimit = [&](uint8_t hand_mask, int slot, const char* reason) {
          if ((now_haptic_ns - last_limit_haptic_ns_[slot]) * 1.e-9 < kLimitRateLimitSec) return;
          last_limit_haptic_ns_[slot] = now_haptic_ns;
          wheel_arm_abs_vel::VrHapticEvent ev;
          ev.header.stamp = ros::Time::now();
          ev.event_seq = ++ik_haptic_seq_;
          ev.generated_monotonic_ns = static_cast<int64_t>(now_haptic_ns);
          ev.hand_mask = hand_mask;
          ev.pattern = wheel_arm_abs_vel::VrHapticEvent::PATTERN_STRONG_SHORT_2;
          ev.amplitude = 0.78f;
          ev.pulse_ms = 65;
          ev.gap_ms = 60;
          ev.pulse_count = 2;
          ev.priority = wheel_arm_abs_vel::VrHapticEvent::PRIORITY_WARN;
          ev.reason = reason;
          const auto pub = haptic_pub_;
          diagnostics_.submit([pub, ev] { pub.publish(ev); });
        };
        for (int a = 0; a < kArmCount; ++a) {
          if (!armIsControlled(a) || world_target.arm_occluded_hold[a] || world_target.arm_release_hold[a] ||
              rigid_joint_entry_active[a]) continue;
          const bool pos_unreachable = candidate.task_error.at(a * 3) > 0.08;
          const bool ori_unreachable = candidate.task_error.at(a * 3 + 1) > 0.45;
          if (pos_unreachable || ori_unreachable) {
            emitLimit(a == 0 ? wheel_arm_abs_vel::VrHapticEvent::HAND_LEFT
                             : wheel_arm_abs_vel::VrHapticEvent::HAND_RIGHT,
                      a, a == 0 ? "arm_limit_left" : "arm_limit_right");
          }
        }
        if (reachability_base_enabled_ &&
            target.base_control_mode == wheel_arm_abs_vel::RigidTeleopTarget::BASE_MODE_AUTO_ASSIST) {
          velocity_ik::PlannerResult latest_plan;
          if (consumeReachabilityResult(target.session_id, target.generation, base_coordinate_epoch,
                                        now_haptic_ns, &latest_plan) &&
              latest_plan.action == velocity_ik::BasePlanAction::kUnreachableHold) {
            emitLimit(wheel_arm_abs_vel::VrHapticEvent::HAND_BOTH, 2, "base_limit");
          }
        }
      }
#endif
      candidate_age = std::max(0.0,(ros::WallTime::now()-candidate.finish_time).toSec());
      candidate_session_id = candidate.session_id;
      candidate_generation = candidate.generation;
      candidate_target_seq = candidate.target_seq;
      solver_base_seq = candidate.base_reference_seq;
      candidate_reference_lag = 0;
      candidate_target_lag = 0;
      candidate_matches = true;
      candidate_decision =
          wheel_arm_abs_vel::VelocityIkShadow::CANDIDATE_ACCEPTED;
    }
    if (candidate_matches) {
      raw_solver_valid = candidate.solver_valid;
      qp_return_code = candidate.return_code;
      solve_time_us = candidate.solve_time_us;
      solver_base_seq = candidate.base_reference_seq;
      sigma_min = candidate.sigma_min;
      last_live_sigma_min_ = candidate.sigma_min;
      translation_sigma = candidate.translation_sigma;
      singularity_escape_constraint_active =
          candidate.singularity_escape_constraint_active;
      singularity_escape_constraint_fallback =
          candidate.singularity_escape_constraint_fallback;
      primary_regularization = candidate.primary_regularization;
      orientation_task_scale = candidate.orientation_task_scale;
      position_task_weight_scale =
          candidate.position_task_weight_scale;
      arm_pressure = candidate.arm_pressure;
      recruitment_target = candidate.recruitment_target;
      lower_joint_recruitment_target =
          candidate.lower_joint_recruitment_target;
      lower_joint_directional_effectiveness =
          candidate.lower_joint_directional_effectiveness;
      geometric_reach_demand = candidate.geometric_reach_demand;
      solver_lower_body_recruitment =
          candidate.solver_lower_body_recruitment;
      solver_lower_joint_recruitment =
          candidate.solver_lower_joint_recruitment;
      solver_base_recruitment = candidate.solver_base_recruitment;
      arm_only_task_residual = candidate.arm_only_task_residual;
      arm_lower_task_residual = candidate.arm_lower_task_residual;
      lower_body_saturation = candidate.lower_body_saturation;
      primary_task_scale = candidate.primary_task_scale;
      translation_task_scale = candidate.translation_task_scale;
      nullspace_residual = candidate.nullspace_residual;
      primary_task_leakage = candidate.primary_task_leakage;
      primary_task_rank = candidate.primary_task_rank;
      nullspace_dimension = candidate.nullspace_dimension;
      secondary_return_code = candidate.secondary_return_code;
      task_error = candidate.task_error;
      task_dq = candidate.task_dq;
      primary_dq = candidate.primary_dq;
      secondary_dq = candidate.secondary_dq;
      torso_viability_relaxation =
          candidate.torso_viability_relaxation;
      torso_task_scale = candidate.torso_task_scale;
      base_intent_task_scale = candidate.base_intent_task_scale;
      torso_task_error = candidate.torso_task_error;
      base_intent_error = candidate.base_intent_error;
      root_translation_intent_active =
          candidate.root_translation_intent_active;
      emergency_acceleration_used =
          candidate.emergency_acceleration_used;
      primary_task_jacobian = candidate.primary_task_jacobian;
      primary_task_velocity = candidate.primary_task_velocity;
    }

    // Waist tasks are explicit, not recruited by TCP error or pressure.
    active_reach_assist_demand_ = 0.0;
    active_lower_body_recruitment_ = manual_moving || (tracking && torso_control_allowed) ? 1.0 : 0.0;
    active_lower_joint_recruitment_ = torsoJointPermissions(
        tracking && torso_control_allowed, target.torso_position_hold, manual_moving);
    active_base_recruitment_ = 0.0;
    // An admitted ready-pose operation owns all lower joints independently
    // of human torso-follow permission. The preparing predicate retains the
    // execution lease, freshness, mode and fault gates above.
    const double supervisor_lower_body_recruitment =
        (preparing || torso_control_allowed) ? 1.0 : 0.0;
    const double supervisor_base_recruitment = reachability_base_enabled_ ? 0.0 : 1.0;

    SolverRequest safety_request;
    if (target.worldAligned()) {
      safety_request.target = active_target;
      if (preparing) {
        safety_request.target.arm_occluded_hold = {{false, false}};
        safety_request.target.arm_release_hold = {{false, false}};
        // Admitted CONTROL_PREPARE (X+A reset) owns ALL motors including the 4 waist/lower-body joints
        // regardless of whether human torso-follow was enabled during the teleop session.
        safety_request.target.torso_control_enabled = true;
        safety_request.target.body_intent.torso_valid = true;
        safety_request.target.torso_position_hold = false;
      }
    }
    safety_request.target.arm_hold = contract_active && target.arm_hold;
    // Braking starts from exactly the same command state as the normal solve.
    safety_request.reference_q = reference_q_;
    safety_request.reference_dq = reference_dq_;
    safety_request.reference_ddq = reference_ddq_;
    safety_request.measured_q = measured_q;
    safety_request.measured_dq = measured_dq;
    safety_request.arm_tracking_error = arm_reference_tracking_error_by_arm_;
    safety_request.measured_state_valid = robot_fresh;
    safety_request.cycle_dt = cycle_dt;
    safety_request.lower_body_recruitment =
        supervisor_lower_body_recruitment;
    safety_request.lower_joint_recruitment = torsoJointPermissions(
        torso_control_allowed, target.torso_position_hold, preparing);
    safety_request.base_recruitment =
        supervisor_base_recruitment;
    populateBaseSessionBounds(&safety_request);
    if (manual_override) {
      safety_request.target.arm_hold = true;
      safety_request.lower_body_recruitment = manual_moving ? 1.0 : 0.0;
      safety_request.lower_joint_recruitment.fill(manual_moving ? 1.0 : 0.0);
    }
    DecisionVector next_dq = reference_dq_;
    bool manual_commanded = false;
    bool preparation_commanded = false;
    bool tracking_command_held = false;

    if (manual_override && !execution_waiting_ && reference_initialized_) {
      next_dq = calculateSupervisedVelocity(
          safety_request, manual_velocity, true, DecisionMatrix(), DecisionVector(),
          &jerk_slack, &boundary_brake, &operational_boundary_brake,
          &emergency_acceleration_used, &task_scale, &task_scaling_residual,
          &task_scaling_baseline, &task_scaling_unscaled,
          &task_scaling_qp_valid, &torso_viability_relaxation);
      manual_commanded = true;
      state = tracking ? ShadowState::kTracking : ShadowState::kStaleBraking;
    }
    if (preparing && !manual_override) {
      const DecisionVector& preparation_target = startup_preparing
          ? startup_preparation_position_ : preparation_position_;
      if (!preparation_active_) {
        // Input generation changes do not erase the executing trajectory.
        // Capture only on entry; repeated PREPARE packets must not restart it.
        preparation_entry_dq_ = reference_dq_;
        preparation_entry_ddq_ = reference_ddq_;
        preparation_entry_elapsed_ = 0.0;
        preparation_active_ = true;
        // Only the legacy startup/configuration path below uses this timer.
        // An explicit X+A return in the unlock-enabled Quest launch starts now.
        arm_mode_interpolation_hold_elapsed_ = 0.0;
        preparation_complete_ = false;
        preparation_settle_cycles_ = 0;
        preparation_initial_error_ = 0.0;
        for (int index :
             dof_layout_.decisionIndices(DofGroup::kLowerBody)) {
          preparation_initial_error_ = std::max(
              preparation_initial_error_,
              std::abs(preparation_target(index) - reference_q_(index)));
        }
        for (int arm = 0; arm < kArmCount; ++arm) {
          for (int joint = 0; joint < kJointsPerArm; ++joint) {
            const int index = armDecisionIndex(arm, joint);
            preparation_initial_error_ = std::max(
                preparation_initial_error_,
                std::abs(preparation_target(index) - reference_q_(index)));
          }
        }
        preparation_initial_error_ = std::max(
            preparation_initial_error_, preparation_position_tolerance_);
        ROS_INFO(
            "[VelocityIkShadow] whole-body preparation trajectory started");
      }

      DecisionVector preparation_velocity =
          DecisionVector::Zero(decisionDofCount());
      double reference_position_error = 0.0;
      double measured_position_error = 0.0;
      double lower_reference_error = 0.0;
      double lower_measured_error = 0.0;
      double selected_velocity = 0.0;
      // Measure convergence for both implementations. The direct X+A
      // return replaces the legacy fixed-step arm command below; lower-body
      // reset retains its existing proportional velocity limits.
      double arm_total_distance_sq = 0.0;
      double arm_max_abs_error = 0.0;
      for (int arm = 0; arm < kArmCount; ++arm) {
        for (int joint = 0; joint < kJointsPerArm; ++joint) {
          const int index = armDecisionIndex(arm, joint);
          const double reference_error =
              preparation_target(index) - reference_q_(index);
          arm_total_distance_sq += reference_error * reference_error;
          arm_max_abs_error = std::max(arm_max_abs_error, std::abs(reference_error));
          reference_position_error = std::max(
              reference_position_error, std::abs(reference_error));
          measured_position_error = std::max(
              measured_position_error,
              std::abs(preparation_target(index) - measured_q(index)));
          selected_velocity = std::max(
              selected_velocity, std::abs(reference_dq_(index)));
          selected_velocity = std::max(selected_velocity, std::abs(measured_dq(index)));
        }
      }
      const double arm_total_distance = std::sqrt(arm_total_distance_sq);
      if(unlock_enabled_ && contract_prepare) {
        preparation_velocity=returnPathVelocity(preparation_target,measured_q,measured_dq,cycle_dt);
      } else {
      // Entry hold before the interpolation starts.  The absolute WBC holds
      // for 0.2 s (ARM_MODE_SWITCH_HOLD_DURATION); halved here to 0.1 s to
      // shorten the operator-perceived switch latency.
      if (arm_mode_interpolation_hold_elapsed_ >= 0.0 &&
          arm_mode_interpolation_hold_elapsed_ < 0.1) {
        arm_mode_interpolation_hold_elapsed_ += cycle_dt;
        for (int arm = 0; arm < kArmCount; ++arm) {
          for (int joint = 0; joint < kJointsPerArm; ++joint) {
            const int index = armDecisionIndex(arm, joint);
            preparation_velocity(index) = 0.0;
          }
        }
      } else if (arm_total_distance < 0.05) {
        // WBC convergence threshold for mode 1 (0.05 L2): return the goal
        // directly. The existing proportional settle with its tolerances
        // performs that identical terminal snap.
        for (int arm = 0; arm < kArmCount; ++arm) {
          for (int joint = 0; joint < kJointsPerArm; ++joint) {
            const int index = armDecisionIndex(arm, joint);
            const double reference_error =
                preparation_target(index) - reference_q_(index);
            preparation_velocity(index) = std::clamp(
                preparation_gain_ * reference_error,
                -preparation_arm_velocity_limit_, preparation_arm_velocity_limit_);
          }
        }
      } else {
        // Shared ratio step/maxAbs(delta): every joint moves the same 0.002
        // rad step per control cycle along the max-abs-normalized direction,
        // i.e. 1.0 rad/s on the worst joint at 500 Hz (step/cycle_dt), all
        // others proportionally less - one straight line, one arrival time.
        // This is 2x the absolute WBC's interpolateArmTarget step (0.001
        // rad, 0.5 rad/s): the operator judged that transition too slow.
        const double arm_common_scale =
            0.002 / cycle_dt / std::max(arm_max_abs_error, 1.0e-9);
        for (int arm = 0; arm < kArmCount; ++arm) {
          for (int joint = 0; joint < kJointsPerArm; ++joint) {
            const int index = armDecisionIndex(arm, joint);
            const double reference_error =
                preparation_target(index) - reference_q_(index);
            preparation_velocity(index) = std::clamp(
                arm_common_scale * reference_error,
                -velocity_limit_(index), velocity_limit_(index));
          }
        }
      }
      }
      // Synchronized straight-line return for sagittal lower-body joints (knee, leg, waist_pitch):
      // preserves upright torso pitch linearity (q_knee + q_leg + q_pitch stays linearly coordinated)
      // so returning from a deep squat/bend stands straight up without pitching forward/backward,
      // while waist_yaw returns smoothly to its initial angle in parallel.
      double sagittal_rate = preparation_gain_;
      for (int joint = 0; joint < std::min(3, kLowerBodyDof); ++joint) {
        const int index = lowerBodyDecisionIndex(joint);
        const double limit = std::min(velocity_limit_(index), lower_joint_velocity_cap_.at(joint));
        const double abs_err = std::abs(preparation_target(index) - reference_q_(index));
        if (abs_err > 1.0e-6) {
          sagittal_rate = std::min(sagittal_rate, limit / abs_err);
        }
      }
      const auto set_preparation_joint = [&](int index, double limit, double gain) {
        if (isDecisionGroup(index, DofGroup::kLowerBody)) {
          const double reference_error =
              preparation_target(index) - reference_q_(index);
          preparation_velocity(index) = std::clamp(
              gain * reference_error, -limit, limit);
          reference_position_error = std::max(
              reference_position_error, std::abs(reference_error));
          measured_position_error = std::max(
              measured_position_error,
              std::abs(preparation_target(index) - measured_q(index)));
          lower_reference_error = std::max(lower_reference_error, std::abs(reference_error));
          lower_measured_error = std::max(lower_measured_error,
              std::abs(preparation_target(index) - measured_q(index)));
        }
        selected_velocity = std::max(
            selected_velocity, std::abs(reference_dq_(index)));
        selected_velocity = std::max(selected_velocity, std::abs(measured_dq(index)));
      };
      for (int joint = 0; joint < kLowerBodyDof; ++joint) {
        const int index = lowerBodyDecisionIndex(joint);
        const double limit = std::min(velocity_limit_(index), lower_joint_velocity_cap_.at(joint));
        const double gain = (joint < 3) ? sagittal_rate : preparation_gain_;
        set_preparation_joint(index, limit, gain);
      }
      if (contract_prepare && preparation_handoff_duration_ > 0.0 &&
          preparation_entry_elapsed_ < preparation_handoff_duration_) {
        // Join the old velocity and acceleration to the live joint target.
        // The quintic weight has zero first/second derivatives at both ends.
        // This is an entry segment, not a filter on normal tracking or output:
        // q and ddq still come solely from the common committed-v integrator.
        const double t = std::min(preparation_entry_elapsed_ + cycle_dt,
                                  preparation_handoff_duration_);
        const double x = t / preparation_handoff_duration_;
        const double blend = x*x*x*(10.0 + x*(-15.0 + 6.0*x));
        preparation_velocity =
            (1.0-blend)*(preparation_entry_dq_ + t*preparation_entry_ddq_) +
            blend*preparation_velocity;
        preparation_entry_elapsed_ = t;
      }
      // Hard position/velocity/acceleration and stop authority retain priority
      // over the preferred handoff segment, including unavoidable braking.
      next_dq = calculateSupervisedVelocity(
          safety_request, preparation_velocity, true,
          DecisionMatrix(), DecisionVector(),
          &jerk_slack, &boundary_brake,
          &operational_boundary_brake,
          &emergency_acceleration_used, &task_scale,
          &task_scaling_residual, &task_scaling_baseline,
          &task_scaling_unscaled,
          &task_scaling_qp_valid, &torso_viability_relaxation);
      preparation_commanded = true;
      preparation_progress_ = std::clamp(
          1.0 - reference_position_error /
                    std::max(preparation_initial_error_, 1.0e-6),
          0.0, 1.0);
      const bool settled =
          (!unlock_enabled_ || !contract_prepare || return_phase_==UnlockPhase::Done) &&
          lower_reference_error <= preparation_lower_position_tolerance_ &&
          lower_measured_error <= preparation_lower_measured_position_tolerance_ &&
          reference_position_error <= preparation_position_tolerance_ &&
          measured_position_error <=
              preparation_measured_position_tolerance_ &&
          selected_velocity <= preparation_velocity_tolerance_;
      preparation_settle_cycles_ = settled
          ? preparation_settle_cycles_ + 1
          : 0;
      if (preparation_settle_cycles_ >=
          preparation_settle_cycles_required_) {
        if (!preparation_complete_) {
          ROS_INFO(
              "[VelocityIkShadow] whole-body preparation trajectory complete");
        }
        preparation_complete_ = true;
        preparation_progress_ = 1.0;
        if (startup_preparing && startup_bootstrap_active_) {
          // The fixed ready posture has removed the natural-hang
          // singularity.  Re-seed the executable Cartesian target at the FK
          // of this continuous reference, then begin the ordinary absolute
          // human-target acquisition on the following cycle.
          if (captureSessionTargetAlignment(
                  target, reference_q_, base_coordinate_epoch)) {
            // The body/hand neutral sample must describe the same instant as
            // the post-bootstrap TCP alignment. Real operators keep moving
            // while the robot raises its naturally hanging arms; retaining
            // the earlier ARMED body anchor falsely classified that ordinary
            // motion as full reach assistance on the first TRACKING tick.
            if (target.body.torsoValid()) {
              captureSessionBodyAnchor(target, reference_q_, false);
              last_body_intent_ = BodyIntent{};
            } else {
              session_body_anchor_ = SessionBodyAnchor{};
            }
            active_lower_body_recruitment_ = 0.0;
            active_reach_assist_demand_ = 0.0;
            reference_history_.clear();
            active_lower_joint_recruitment_.fill(0.0);
            lower_joint_stage_active_.fill(false);
            lower_joint_admission_elapsed_.fill(0.0);
            lower_joint_release_elapsed_.fill(0.0);
            cascade_stage_ = 0;
            active_base_recruitment_ = 0.0;
            base_admission_elapsed_ = 0.0;
            base_release_elapsed_ = 0.0;
            base_admission_active_ = false;
            // ARMED was captured while the arms were hanging vertically.
            // That pose is intentionally only the zero-motion enable state;
            // it must not remain the ACTIVE nullspace posture after the
            // bootstrap.  Otherwise the secondary objective continuously
            // tries to straighten both elbows while the primary Cartesian
            // task is moving toward the human hands, which creates exactly
            // the slow, internally twisting branch observed in closed loop.
            // Rebase the arm posture at the dynamically reached ready pose.
            // The startup path preserves the measured lower-body posture as
            // its session neutral, and the base has no ACTIVE return
            // objective.
            for (int arm = 0; arm < kArmCount; ++arm) {
              for (int joint = 0; joint < kJointsPerArm; ++joint) {
                const int index = armDecisionIndex(arm, joint);
                session_posture_position_(index) = reference_q_(index);
              }
            }
            startup_bootstrap_active_ = false;
            fallback_active_ = true;
            tracking_ramp_scale_ = 0.0;
            ROS_INFO(
                "[VelocityIkShadow] natural-hang bootstrap complete; "
                "starting direct absolute TCP tracking");
          } else {
            ROS_ERROR_THROTTLE(
                1.0,
                "[VelocityIkShadow] failed to re-seed Cartesian alignment "
                "after natural-hang bootstrap");
          }
        }
      }
      state = preparation_complete_ ? ShadowState::kHold
                                    : ShadowState::kPreparing;
      fallback_active_ = true;
      consecutive_solver_failures_ = 0;
    } else if (!contract_prepare) {
      preparation_active_ = false;
      preparation_complete_ = false;
      preparation_settle_cycles_ = 0;
      preparation_initial_error_ = 0.0;
      preparation_progress_ = 0.0;
    }

    const bool unlock_commanded = false;

    const auto velocity_is_currently_feasible =
        [&](const DecisionVector& velocity) {
          const HardBounds current_bounds = calculateHardBounds(safety_request);
          const LinearConstraints preferred_current_torso =
              calculateTorsoVelocityConstraintsInContext(
                  safety_request, scratch_context_.get(),
                  &scratch_q_full_);
          double current_torso_relaxation = 0.0;
          const LinearConstraints current_torso =
              current_bounds.valid
                  ? makeConstraintsRecursivelyFeasible(
                        preferred_current_torso, current_bounds.lower,
                        current_bounds.upper, &current_torso_relaxation)
                  : preferred_current_torso;
          bool feasible = current_bounds.valid && current_torso.valid &&
              velocity.size() == decisionDofCount() &&
              velocity.array().isFinite().all() &&
              (velocity.array() >=
               current_bounds.lower.array() - 1.0e-8).all() &&
              (velocity.array() <=
               current_bounds.upper.array() + 1.0e-8).all();
          if (feasible && current_torso.matrix.rows() > 0) {
            const DecisionVector torso_rate = current_torso.matrix * velocity;
            feasible =
                (torso_rate.array() >=
                 current_torso.lower.array() - 1.0e-8).all() &&
                (torso_rate.array() <=
                 current_torso.upper.array() + 1.0e-8).all();
          }
          return feasible;
        };

    const auto velocity_matches_candidate_certificate =
        [&](const SolverCandidate& certified_candidate) {
          const DecisionVector& velocity = certified_candidate.task_dq;
          bool feasible = certified_candidate.dynamic_certificate_valid &&
              velocity.size() == decisionDofCount() &&
              certified_candidate.certified_dynamic_lower.size() ==
                  decisionDofCount() &&
              certified_candidate.certified_dynamic_upper.size() ==
                  decisionDofCount() &&
              velocity.array().isFinite().all() &&
              (velocity.array() >=
               certified_candidate.certified_dynamic_lower.array() -
                   1.0e-8).all() &&
              (velocity.array() <=
               certified_candidate.certified_dynamic_upper.array() +
                   1.0e-8).all();
          if (feasible &&
              certified_candidate.certified_constraint_matrix.rows() > 0) {
            const DecisionVector rate =
                certified_candidate.certified_constraint_matrix * velocity;
            feasible =
                rate.size() ==
                    certified_candidate.certified_constraint_lower.size() &&
                rate.size() ==
                    certified_candidate.certified_constraint_upper.size() &&
                (rate.array() >=
                 certified_candidate.certified_constraint_lower.array() -
                     1.0e-8).all() &&
                (rate.array() <=
                 certified_candidate.certified_constraint_upper.array() +
                     1.0e-8).all();
          }
          return feasible;
        };

    if (!manual_override && !preparing && !unlock_owns && tracking && candidate_matches && candidate.solver_valid) {
      const bool candidate_certified =
          velocity_matches_candidate_certificate(candidate);
      if (candidate_certified) {
        // The candidate was solved in the complete q/dq/ddq feasible set.
        // It is the final normal command: no Cartesian state, global scale,
        // critical damping, jerk follower or per-joint post-clamp follows.
        // A recovered solve is usable immediately; an artificial recovery
        // ramp would be another Cartesian governor under a different name.
        next_dq = candidate.task_dq;
        candidate_accepted = true;
        candidate_hold_cycles_ = 0;
        fallback_active_ = false;
        consecutive_solver_failures_ = 0;
        task_scale = candidate.primary_task_scale;
        task_scaling_qp_valid = true;
        state = ShadowState::kTracking;
      } else if (velocity_is_currently_feasible(reference_dq_) &&
                 candidate_hold_cycles_ < max_candidate_hold_cycles_) {
        // A numerically failed current solve may retain the already certified
        // velocity for at most a few ticks. This bounded zero-order hold is a
        // solver-failure fallback, not a reference trajectory or motion filter.
        next_dq = reference_dq_;
        tracking_command_held = true;
        ++candidate_hold_cycles_;
        fallback_active_ = false;
        task_scale = candidate.primary_task_scale;
        task_scaling_qp_valid = true;
        state = ShadowState::kTracking;
      } else {
        // If a candidate ever fails its own dynamic certificate, the safe
        // response is the current-domain braking baseline. This is a normal
        // task-progress result, so ownership remains ACTIVE; entering the
        // lifecycle SAFETY_BRAKING state here would make ReferenceManager
        // drop a healthy session and create the very stop/restart pulse we
        // are trying to avoid.
        fallback_active_ = true;
        ++consecutive_solver_failures_;
        // A failure episode spends its hold budget once. Braking cannot
        // re-arm it; only a newly certified candidate may do that.
        candidate_hold_cycles_ = max_candidate_hold_cycles_;
        state = ShadowState::kTracking;
        ROS_ERROR_THROTTLE(
            1.0,
            "[VelocityIkShadow] solver returned an invalid dynamic-domain "
            "certificate; applying one-cycle feasible braking while "
            "retaining ACTIVE ownership");
      }
    } else if (!manual_override && !preparing && !unlock_owns && tracking) {
      if (velocity_is_currently_feasible(reference_dq_) &&
          candidate_hold_cycles_ < max_candidate_hold_cycles_) {
        next_dq = reference_dq_;
        tracking_command_held = true;
        ++candidate_hold_cycles_;
        task_scale = primary_task_scale;
        task_scaling_qp_valid = true;
        state = ShadowState::kTracking;
      } else {
        fallback_active_ = true;
        ++consecutive_solver_failures_;
        // A failure episode spends its hold budget once. Braking cannot
        // re-arm it; only a newly certified candidate may do that.
        candidate_hold_cycles_ = max_candidate_hold_cycles_;
        // A solver scheduling miss is not an execution fault. The common
        // hard-domain braking solve below keeps the command safe while the
        // formal reference remains continuously ACTIVE.
        state = ShadowState::kTracking;
      }
    }

    if (!tracking && !preparing) {
      fallback_active_ = true;
      candidate_hold_cycles_ = max_candidate_hold_cycles_;
      tracking_ramp_scale_ = 0.0;
      consecutive_solver_failures_ = 0;
      if (!reference_initialized_) {
        state = target_fresh && !mode_ok ? ShadowState::kModeBlocked
                                         : ShadowState::kWaitingForInput;
      } else if (!world_target.valid) {
        state = ShadowState::kWaitingForInput;
      } else if (!mode_ok) {
        state = ShadowState::kModeBlocked;
      } else if (!base_reference_tracking_ok) {
        state = ShadowState::kSafetyBraking;
      } else {
        state = ShadowState::kStaleBraking;
      }
    }

    if (!execution_waiting_ && reference_initialized_ && !candidate_accepted &&
        !tracking_command_held &&
        !preparation_commanded && !manual_commanded && !unlock_commanded) {
      DecisionVector fallback_desired = DecisionVector::Zero(decisionDofCount());
      if (rigid_input_ && tracking && !reference_tracking_fault_latched_ && !dynamic_fault_latched_) {
        // Healthy 1-cycle transition (e.g. X+A PREPARE -> ACTIVE gen bump before first QP solve):
        // smoothly coast-brake arms at <=14/24 rad/s^2 inside hard physical bounds instead of
        // slamming full 62/120 rad/s^2 stop for one tick!
        for (int a = 0; a < kArmCount; ++a) {
          if (!armIsControlled(a)) continue;
          for (int k = 0; k < kJointsPerArm; ++k) {
            const int idx = armDecisionIndex(a, k);
            const double a_soft = (k >= 4) ? 24.0 : 14.0;
            const double v_cur = reference_dq_(idx);
            const double dv = std::min(std::abs(v_cur), a_soft * cycle_dt);
            fallback_desired(idx) = v_cur - std::copysign(dv, v_cur);
          }
        }
      }
      next_dq = calculateSupervisedVelocity(
          safety_request, fallback_desired, true,
          DecisionMatrix(), DecisionVector(),
          &jerk_slack, &boundary_brake,
          &operational_boundary_brake,
          &emergency_acceleration_used, &task_scale,
          &task_scaling_residual, &task_scaling_baseline,
          &task_scaling_unscaled,
          &task_scaling_qp_valid, &torso_viability_relaxation);
      if (tracking) {
        // This cycle applied a feasible brake, not the candidate task.  The
        // legacy supervisor helper reports scale=1 for its zero command;
        // overwrite it so bag analysis cannot mistake a braking pulse for
        // perfect Cartesian progress.
        task_scale = 0.0;
        task_scaling_qp_valid = false;
      }
      const DecisionVector next_ddq = (next_dq - reference_dq_) / cycle_dt;
      if (!tracking && maxAbs(next_dq) < hold_velocity_threshold_ &&
          maxAbs(next_ddq) < hold_acceleration_threshold_) {
        state = ShadowState::kHold;
      }
    }

    if (reference_tracking_fault_latched_ || dynamic_fault_latched_) {
      state = ShadowState::kSafetyBraking;
      candidate_accepted = false;
      fallback_active_ = true;
    }

    // Recheck immediately before committing: solver/runtime delay may exhaust
    // a previously valid grant. Expiry never grants producer ownership.
    if (enable_takeover_ && !execution_lease_.canAdvance(
            velocity_ik_execution::executionSteadyNs(), static_cast<int64_t>(cycle_dt * 1e9))) {
      execution_waiting_=true;execution_anchor_seq_=execution_lease_.anchor();
    }
    DecisionVector output_ddq = DecisionVector::Zero(decisionDofCount());
    if (execution_waiting_) {
      // WBC exclusively owns integration until it acknowledges our exact
      // stopped-state echo. Do not compute an independent stopping trajectory.
      reference_valid = execution_anchor_seq_ != 0 ||
          (execution_lease_.initialPending() && reference_initialized_ && takeover_started_);
      // Initial ownership is negotiated using the already verified standstill
      // seed. No first segment is integrated before the exact seed is echoed.
      if (reference_valid) {
        output_ddq = reference_ddq_;
        ++reference_sequence_;
      }
      state = reference_valid ? ShadowState::kHold : ShadowState::kStaleBraking;
      candidate_accepted = false;
      tracking_command_held = false;
      preparation_commanded = false;
    } else if (reference_initialized_) {
      const DecisionVector previous_command_dq = reference_dq_;
      output_ddq = (next_dq - previous_command_dq) / cycle_dt;
      reference_q_ += 0.5 * cycle_dt * (previous_command_dq + next_dq);
      reference_dq_ = next_dq;
      reference_ddq_ = output_ddq;
      // A material overrun is a fault, not a silent position-only clip that
      // would break q/dq/ddq consistency and hide a second trajectory.
      const bool integrated_position_valid =
          (reference_q_.array() >= position_lower_.array() - 1.0e-7).all() &&
          (reference_q_.array() <= position_upper_.array() + 1.0e-7).all();
      bool post_clamp_position_valid = integrated_position_valid;
      if (!integrated_position_valid) {
        if (dynamic_fault_self_heal_) {
          for (int i = 0; i < decisionDofCount(); ++i) {
            bool clamped_joint = false;
            if (reference_q_(i) < position_lower_(i)) {
              reference_q_(i) = position_lower_(i);
              if (reference_dq_(i) < 0.0) reference_dq_(i) = 0.0;
              clamped_joint = true;
            } else if (reference_q_(i) > position_upper_(i)) {
              reference_q_(i) = position_upper_(i);
              if (reference_dq_(i) > 0.0) reference_dq_(i) = 0.0;
              clamped_joint = true;
            }
            if (clamped_joint) {
              const double brake_lim =
                  (braking_limit_.size() > i && std::isfinite(braking_limit_(i)) && braking_limit_(i) > 0.0)
                      ? braking_limit_(i)
                      : acceleration_limit_(i);
              output_ddq(i) = std::clamp(
                  (reference_dq_(i) - previous_command_dq(i)) / cycle_dt,
                  -brake_lim, brake_lim);
              reference_ddq_(i) = output_ddq(i);
            }
          }
          post_clamp_position_valid = true;
          ROS_WARN_THROTTLE(1.0, "[VelocityIk] clamped transient URDF bound overrun with self-heal");
        } else {
          dynamic_fault_latched_ = true;
          dynamic_supervisor_valid_ = false;
          candidate_accepted = false;
          fallback_active_ = true;
          state = ShadowState::kSafetyBraking;
          ROS_ERROR_THROTTLE(1.0, "[VelocityIk] integrated reference exceeded URDF bounds");
        }
      }
      if (robot_fresh && !enable_takeover_) {
        // Do not publish a fictitious integrated base pose while the shadow
        // process has no actuator ownership.  dq remains the solver's proposed
        // base motion and q remains the observed world pose.
        synchronizeExogenousBasePosition(measured_q, &reference_q_);
      }
      ++reference_sequence_;
      reference_valid = post_clamp_position_valid && reference_q_.array().isFinite().all() &&
                        reference_dq_.array().isFinite().all() &&
                        reference_ddq_.array().isFinite().all();
    } else {
      reference_valid = false;
    }


    if (unlock_phase_ == UnlockPhase::Joining && tracking && candidate_accepted &&
        reference_valid && !manual_override && !preparing) {
      unlock_join_elapsed_ += cycle_dt;
      unlock_total_elapsed_ += cycle_dt;
    }

    // Only an adopted command can advance the governor's short risk memory.
    // Rejected/stale/prepare paths cannot leave a slow-motion latch behind.

    // Track initial convergence using both plant and reference FK for diagnostics.
    // The startup joint/FF ramp is independent of alignment; feedback stays bounded.
    if (tracking && candidate_accepted) {
      setPlantDecisionPositions(measured_q);
      bool aligned=true;
      const auto& torso=plant_->GetFrameByName(handReferenceFrame(world_target));
      for (int arm=0;arm<kArmCount;++arm) if (armIsControlled(arm) && !world_target.arm_occluded_hold[arm]) {
        const auto pose=plant_->GetFrameByName(hand_frame_names_[arm]).CalcPose(*plant_context_,torso);
        aligned &= (world_target.arm[arm].hand_position-pose.translation()).norm()<=acquisition_position_tolerance_ &&
            rotationLog(world_target.arm[arm].hand_orientation.toRotationMatrix()*pose.rotation().matrix().transpose()).norm()<=acquisition_rotation_tolerance_ &&
            candidate.task_error[arm*3]<=acquisition_position_tolerance_ &&
            candidate.task_error[arm*3+1]<=acquisition_rotation_tolerance_;
      }
      aligned &= arm_reference_tracking_error_<=reference_tracking_recovery_arm_limit_ &&
          lower_reference_tracking_error_<=reference_tracking_recovery_lower_limit_;
      if (world_target.body_intent.torso_valid) {
        for (const DecisionVector* posture : {&measured_q, &reference_q_}) {
          const Eigen::Vector4d error=world_target.body_intent.desired_torso_feature-
              torsoFeatureInContext(*posture,plant_context_.get(),&q_full_);
          aligned &= (!target.worldAligned() || std::abs(error(0))<=acquisition_position_tolerance_) &&
              std::abs(error(1))<=acquisition_position_tolerance_ &&
              error.tail<2>().cwiseAbs().maxCoeff()<=acquisition_rotation_tolerance_;
        }
      }
      acquisition_.update(cycle_dt,aligned,input_continuity_.phase==velocity_ik::InputPhase::Fresh);
      // Live control is acknowledged independently of arm convergence. Retain
      // the clearance check through the approach to a moving target.
      if (unlock_phase_ == UnlockPhase::Done && !acquisition_.catchup)
        ready_follow_guard_ = false;
    }
    tracking_ramp_scale_ = tracking ? acquisition_.blend() : 0.0;
#ifndef VELOCITY_IK_OFFLINE_TEST
    publishStdVector(continuity_pub_, {1.,target_read_ns*1e-9,double(reference_sequence_),
        double(input_continuity_.phase),target_age,input_continuity_.budget,
        double(input_continuity_.confirmation_required),double(input_continuity_.stable),
        double(confirm_ready_.load()),acquisition_.blend(),double(tracking),
        double(target.observation_sequence),double(candidate_accepted),
        double(reference_tracking_fault_latched_),double(dynamic_fault_latched_),candidate.continuity_relaxation,
        double(acquisition_.catchup)});
#endif

    publishFormalReference(
        world_target, base_state_age, state, reference_valid,
        emergency_acceleration_used || dynamic_fault_latched_ ||
            reference_tracking_fault_latched_,
        task_scale, output_ddq);
    const double formal_end_ns=monotonicNs();
#ifndef VELOCITY_IK_OFFLINE_TEST
    if (rigid_input_ && robot_fresh) {
      const DecisionVector anchor_q = reference_initialized_
          ? reference_q_
          : measured_q.cwiseMax(position_lower_).cwiseMin(position_upper_);
      auto anchor=rigidAnchor(anchor_q,measured_q,target);
      anchor.measured_stamp.fromSec(sensor_stamp);
      rigid_anchor_pub_.publish(anchor);
    }
    if (reachability_base_enabled_ && diagnostic_publish_due_ &&
        reachability_base_diag_pub_.getNumSubscribers() > 0) {
      const auto& pr = reachability_last_consumed_result_;
      std_msgs::Float64MultiArray msg;
      msg.data = {
          1.0,
          now.toSec(),
          static_cast<double>(target.base_control_mode),
          static_cast<double>(pr.fixed_verdict),
          static_cast<double>(pr.action),
          reachability_relocating_ ? 1.0 : 0.0,
          measured_q(baseDecisionIndex(0)),
          measured_q(baseDecisionIndex(1)),
          measured_q(baseDecisionIndex(2)),
          pr.target_base.x(),
          pr.target_base.y(),
          pr.target_base.z(),
          reference_dq_(baseDecisionIndex(0)),
          reference_dq_(baseDecisionIndex(1)),
          reference_dq_(baseDecisionIndex(2)),
          pr.fixed_min_clearance_m,
          pr.plan_min_clearance_m,
          pr.plan_com_margin_m,
          pr.solve_time_ms,
          static_cast<double>(pr.candidates_evaluated),
          candidate_matches ? candidate.rt_min_clearance_m : std::numeric_limits<double>::quiet_NaN(),
          candidate_matches && candidate.clearance_cbf_active ? 1.0 : 0.0,
          pr.fixed_pos_error_m,
          pr.fixed_ori_error_rad,
          last_hmd_gate_ok_ ? 1.0 : 0.0,
          last_bend_pick_ok_ ? 1.0 : 0.0,
          last_codir_reach_ok_ ? 1.0 : 0.0,
          last_yaw_cascade_ok_ ? 1.0 : 0.0,
          last_live_limit_saturated_ ? 1.0 : 0.0,
          cont_base_active_ ? 1.0 : 0.0,
          cont_xy_engaged_ ? 1.0 : 0.0,
          cont_yaw_engaged_ ? 1.0 : 0.0,
          cont_low_retreat_active_ ? 1.0 : 0.0};
      reachability_base_diag_pub_.publish(msg);
    }
#endif
    diagnostic_publish_due_ = velocity_ik::diagnosticPhaseDue(diagnostic_tick_, diagnostic_stride_, 4);
    publishVector(q_pub_, reference_q_);
    publishVector(dq_pub_, reference_dq_);
    publishVector(ddq_pub_, output_ddq);
    publishVector(task_dq_pub_, task_dq);
    // APPLIED_PREPARATION also identifies the verified joint-space unlock path.
    const uint8_t applied_command_mode = (preparation_commanded || unlock_commanded)
        ? wheel_arm_abs_vel::VelocityIkShadow::APPLIED_PREPARATION
        : (candidate_accepted
               ? wheel_arm_abs_vel::VelocityIkShadow::APPLIED_NEW_SOLUTION
               : (tracking_command_held
                      ? wheel_arm_abs_vel::VelocityIkShadow::
                            APPLIED_ZERO_ORDER_HOLD
                      : (reference_initialized_
                             ? wheel_arm_abs_vel::VelocityIkShadow::
                                   APPLIED_BRAKING
                             : wheel_arm_abs_vel::VelocityIkShadow::
                                   APPLIED_NONE)));

    if (wrist_trace_enabled_ && layer_trace_pub_.getNumSubscribers()) {
      std_msgs::Float64MultiArray layer;
      auto& a=layer.data;
      a.reserve(150);
      a={1., double(output_sequence_-1), double(reference_sequence_),
         target.source_stamp.toSec(), double(target.session_id), double(target.generation),
         double(state), double(candidate_accepted), double(applied_command_mode), solve_time_us,
         cycle_dt, double(arm_entry), double(unlock_commanded), double(target.source_frame_seq),
         double(reference_valid), double(raw_solver_valid), double(target.control_state),
         double(target.arm_hold), double(target.torso_control_enabled), double(target.torso_position_hold),
         double(target_age), double(qp_return_code), double(wall_cycle_dt), double(target.sequence)};
      const auto append=[&](const auto& v){a.insert(a.end(),v.data(),v.data()+v.size());};
      append(reference_q_); append(reference_dq_); append(output_ddq); append(task_dq);
      for (int arm=0; arm<kArmCount; ++arm) {
        const auto& raw=aligned_torso_target.arm[arm];
        const auto& shaped=world_target.arm[arm];
        append(raw.hand_position); append(raw.hand_orientation.coeffs());
        append(shaped.hand_position); append(shaped.hand_orientation.coeffs());
        append(shaped.hand_linear_ff); append(shaped.hand_angular_ff);
        a.push_back(shaped.elbow_valid); a.push_back(elbowPositionWeight(world_target,arm));
        a.push_back(wrist_v1_.enabled ? wrist_v1_.swivel_weight : 0.);
        for (int axis=0; axis<6; ++axis) a.push_back(
          candidate.primary_task_velocity.size()>=12 ? candidate.primary_task_velocity[6*arm+axis] : 0.);
      }
      const auto pub=layer_trace_pub_;
      diagnostics_.submit([pub,layer=std::move(layer)]{pub.publish(layer);});
    }
    // Diagnostics named raw_world_tcp_pose represent the ungoverned robot
    // target after the one-time human/robot alignment.  Publishing the
    // pre-alignment controller coordinates here added a constant body-scale
    // offset and made target-to-robot latency diagnostics meaningless.
    publishReference(active_target, aligned_world_target, target.frame_id,
                     target_age, base_state_age,
                     base_coordinate_jump, base_coordinate_epoch, measured_q,
                     cycle_dt, solve_time_us, state, reference_valid,
                     raw_solver_valid, qp_return_code,
                     emergency_acceleration_used, candidate_age, solver_base_seq,
                     candidate_decision, applied_command_mode, arm_entry,
                     candidate_session_id,
                     candidate_generation, candidate_target_seq,
                     candidate_reference_lag, candidate_target_lag,
                     reference_dq_, output_ddq, task_dq,
                     primary_dq, secondary_dq,
                     jerk_slack, boundary_brake, operational_boundary_brake,
                     primary_task_jacobian, primary_task_velocity,
                     task_scale, task_scaling_residual,
                     task_scaling_baseline,
                     task_scaling_unscaled,
                     task_scaling_qp_valid,
                     torso_viability_relaxation, torso_task_scale,
                     base_intent_task_scale, torso_task_error,
                     base_intent_error,
                     root_translation_intent_active,
                     sigma_min, translation_sigma,
                     singularity_escape_constraint_active,
                     singularity_escape_constraint_fallback,
                     primary_regularization,
                     arm_pressure, recruitment_target,
                     lower_joint_recruitment_target,
                     lower_joint_directional_effectiveness,
                     geometric_reach_demand,
                     solver_lower_body_recruitment,
                     solver_lower_joint_recruitment,
                     solver_base_recruitment,
                     arm_only_task_residual,
                     arm_lower_task_residual,
                     lower_body_saturation,
                     primary_task_scale,
                     translation_task_scale,
                     supervisor_lower_body_recruitment,
                     supervisor_base_recruitment,
                     orientation_task_scale,
                     position_task_weight_scale, task_error,
                     primary_task_rank, nullspace_dimension,
                     nullspace_residual, primary_task_leakage,
                     secondary_return_code);
    recordReferenceHistory(now);
#ifdef VELOCITY_IK_OFFLINE_TEST
    if (offline_capture_messages_) return;
#endif

    if (diagnostic_publish_due_) {
      std::vector<double> status{
          1.0,
          state == ShadowState::kTracking ? 1.0 : 0.0,
          static_cast<double>(static_cast<int>(state)),
          reference_valid ? 1.0 : 0.0,
          raw_solver_valid ? 1.0 : 0.0,
          fallback_active_ ? 1.0 : 0.0,
          std::isfinite(target_age) ? 1000.0 * target_age : -1.0,
          solve_time_us,
          candidate_age >= 0.0 ? 1000.0 * candidate_age : -1.0,
          sigma_min.at(0),
          sigma_min.at(1),
          std::max(task_error.at(0), task_error.at(3)),
          std::max(task_error.at(1), task_error.at(4)),
          std::max(task_error.at(2), task_error.at(5)),
          maxAbs(reference_dq_),
          maxAbs(output_ddq),
          robot_valid ? maxAbs(reference_q_ - measured_q) : 0.0,
          static_cast<double>(qp_return_code),
          mode_known ? static_cast<double>(current_mode) : -1.0,
          mode_transitioning ? 1.0 : 0.0,
          0.0,
          1000.0 * wall_cycle_dt,
          static_cast<double>(consecutive_solver_failures_),
          maxAbs(jerk_slack),
          boundary_brake.sum(),
          emergency_acceleration_used ? 1.0 : 0.0,
          candidate_accepted ? 1.0 : 0.0,
          tracking_ramp_scale_,
          maxAbs(task_dq - reference_dq_),
          maxAbs(secondary_dq),
          nullspace_residual,
          primary_task_leakage,
          primary_regularization.at(0),
          primary_regularization.at(1),
          operational_boundary_brake.sum(),
          orientation_task_scale.at(0),
          orientation_task_scale.at(1),
          position_task_weight_scale.at(0),
          position_task_weight_scale.at(1),
          recruitment_target.pressure,
          recruitment_target.lower_body,
          recruitment_target.base,
          active_lower_body_recruitment_,
          active_base_recruitment_,
          task_scale,
          task_scaling_residual,
          task_scaling_qp_valid ? 1.0 : 0.0,
          torso_viability_relaxation,
          arm_only_task_residual,
          arm_lower_task_residual,
          lower_body_saturation,
          primary_task_scale};
      publishStdVector(status_pub_, status);
      publishStdVector(task_error_pub_, std::vector<double>(task_error.begin(), task_error.end()));

      std::vector<double> target_ff;
      target_ff.reserve(18);
      for (int arm = 0; arm < kArmCount; ++arm) {
        for (int i = 0; i < 3; ++i) target_ff.push_back(world_target.arm.at(arm).hand_linear_ff(i));
        for (int i = 0; i < 3; ++i) target_ff.push_back(world_target.arm.at(arm).hand_angular_ff(i));
        for (int i = 0; i < 3; ++i) target_ff.push_back(world_target.arm.at(arm).elbow_linear_ff(i));
      }
      publishStdVector(target_ff_pub_, target_ff);

    }

    if(joint_jerk_enabled_ && candidate.jerk_diagnostics_due && joint_jerk_pub_.getNumSubscribers() > 0) {
      std_msgs::Float64MultiArray d;
      d.data={1.,double(output_sequence_-1),double(reference_sequence_),double(target.session_id),
          double(target.generation),double(applied_command_mode),double(candidate_accepted),
          double(candidate.joint_jerk_active),double(candidate.joint_jerk_retry),
          double(candidate.joint_jerk_first_code),cycle_dt,14.,9.};
      d.data.insert(d.data.end(),candidate.joint_jerk_diagnostics.begin(),candidate.joint_jerk_diagnostics.end());
      const auto publisher=joint_jerk_pub_;diagnostics_.submit([publisher,d]{publisher.publish(d);});
    }
    const int execution_reason = !enable_takeover_ ? 0 :
        (execution_lease_.restartRequired() ? 4 :
        (execution_lease_.initialPending() ? 1 : (execution_waiting_ ? 3 : 2)));
    if (execution_reason != execution_reason_previous_) {
      execution_reason_previous_ = execution_reason;
      diagnostics_.submit([execution_reason]{
        const char* names[]={"SHADOW","WAIT_INITIAL_GRANT","GRANTED","STOP_FIRST_WAIT","OWNER_RESTART_REQUIRED"};
        ROS_INFO("[VelocityIk] execution ownership: %s", names[execution_reason]);
      });
    }
    const auto timing_publisher=cycle_timing_pub_;
    if (timing_publisher.getNumSubscribers() > 0) {
      std_msgs::Float64MultiArray timing;
      timing.data={2.0,double(output_sequence_-1),double(reference_sequence_),double(target.session_id),double(target.generation),double(target.sequence),double(target.source_frame_seq),target.source_stamp.toSec(),target.receive_monotonic_ns,tick_start_ns,target_read_ns,formal_end_ns,monotonicNs(),wall_cycle_dt,cycle_dt,sensor_stamp,double(sensor_seq),sensor_receive_ns,double(current_mode),double(target_mode),mode_transitioning?1.0:0.0,robot_fresh?1.0:0.0,source_target_fresh?1.0:0.0,mode_ok?1.0:0.0,double(applied_command_mode),last_task_us_,last_bounds_us_,double(diagnostics_.dropped()),last_qp_finish_ns_,last_formal_publish_begin_ns_,last_formal_publish_end_ns_,double(execution_reason),double(execution_lease_.leaseUntil()),double(execution_feedback_applied_seq_),double(execution_epoch_),double(execution_anchor_seq_),execution_waiting_?1.0:0.0,execution_feedback?double(execution_feedback->generated_monotonic_ns):0.0};
      diagnostics_.submit([timing_publisher,timing=std::move(timing)]{timing_publisher.publish(timing);});
    }
    // Parallel explanations of EXISTING predicates; never admission inputs.
    // SourceUnavailable includes invalid/inactive and is not claimed to be a
    // transport timeout. Confidence is diagnostic only; its legacy bit stays clear.
    const uint32_t hold_mask = velocity_ik::holdReasons(
        true, source_target_admissible,
        reference_tracking_fault_latched_, dynamic_fault_latched_,
        preparation_complete_ && contract_prepare, execution_waiting_, mode_ok,
        robot_fresh, contract_active || contract_prepare);
    const bool same_session_owner = session_anchor_.valid &&
        session_anchor_.session_id == target.session_id &&
        session_anchor_.generation == target.generation &&
        session_anchor_.base_coordinate_epoch == base_coordinate_epoch &&
        !execution_waiting_ && mode_ok;
    const uint32_t recovery_mask = numeric_recovery_mask | velocity_ik::recoveryReasons(
        true,true,true,true,target_fresh,same_session_owner);
    if (hold_mask != hold_reason_previous_ ||
        (reference_tracking_fault_latched_ && recovery_mask != recovery_reason_previous_) ||
        static_cast<int>(state) != hold_state_previous_) {
      hold_reason_previous_=hold_mask; recovery_reason_previous_=recovery_mask;
      hold_state_previous_=static_cast<int>(state);
      const int diagnostic_state=static_cast<int>(state);
      const auto session=target.session_id, generation=target.generation;
      const double good_s=diagnostic_recovery_good_s, age=target_age;
      const double wall_s=now.toSec();
      diagnostics_.submit([hold_mask,recovery_mask,diagnostic_state,session,generation,good_s,age,wall_s]{
        ROS_INFO("[HoldReason] wall_s=%.9f state=%d session=%llu generation=%llu reasons=0x%x recovery_blocked=0x%x consecutive_good_s=%.6f source_age_s=%.6f; reasons:1=reserved_confidence,2=source_unavailable,4=tracking,8=dynamic,16=prepare_complete,32=owner_lease,64=mode,128=robot_stale,256=inactive; recovery:1=arm,2=lower,4=ref_speed,8=measured_speed,16=source,32=session_owner (last two gate resume, not fault-latch clearing)",
            wall_s,diagnostic_state,static_cast<unsigned long long>(session),static_cast<unsigned long long>(generation),hold_mask,recovery_mask,good_s,age);
      });
    }

    // No asynchronous solver request is queued here.  The current tick was
    // solved and committed above from the same state snapshot.
  }

  void publishFormalReference(
      const TargetSnapshot& target, double base_state_age, ShadowState state,
      bool reference_valid, bool emergency_dynamics_used, double task_scale,
      const DecisionVector& ddq) {
    std::lock_guard<std::mutex> terminal_lock(terminal_publication_mutex_);
    if (terminal_stop_requested_.load(std::memory_order_acquire) ||
        !enable_takeover_
#ifndef VELOCITY_IK_OFFLINE_TEST
        || !formal_reference_pub_
#endif
        ) {
      return;
    }
    auto message = formal_payload_template_;
    message.header_seq = formal_output_sequence_++;
    message.header_stamp_ns = ros::Time::now().toNSec();
    message.session_id = target.session_id;
    message.generation = target.generation;
    message.reference_seq = reference_sequence_;
    message.producer_lease_deadline_ns = execution_lease_.leaseUntil();
    if (!kuavo_reference_shm::copyString(message.execution_owner_instance, execution_lease_.owner())) return;
    message.generated_monotonic_ns = velocity_ik_execution::executionSteadyNs();
    message.execution_epoch = execution_epoch_;
    message.recovery_anchor_seq = execution_anchor_seq_;
    std::copy_n(braking_limit_.data(), 21, message.stopping_acceleration);
    std::copy_n(position_lower_.data(), 21, message.position_lower);
    std::copy_n(position_upper_.data(), 21, message.position_upper);
    message.takeover_requested = true;
    const bool base_feedback_fresh =
        !enable_base_motion_ ||
        (std::isfinite(base_state_age) &&
         base_state_age <= base_state_timeout_);
    message.valid = reference_valid && session_anchor_.valid &&
                    base_feedback_fresh;
    const bool lifecycle_armed =
        target.control_state ==
        wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ARMED;
    message.takeover_active = reference_initialized_ && takeover_started_ && !lifecycle_armed;
    if (!reference_initialized_ || lifecycle_armed) {
      message.authority_state =
          wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_ARMED;
    } else if (state == ShadowState::kTracking) {
      message.authority_state =
          wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_ACTIVE;
    } else if (state == ShadowState::kPreparing) {
      message.authority_state =
          wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_ACTIVE;
    } else if (state == ShadowState::kHold) {
      message.authority_state =
          wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_HOLD;
    } else {
      message.authority_state =
          wheel_arm_abs_vel::WholeBodyIkReference::AUTHORITY_BRAKING;
    }
    message.session_anchor_valid = session_anchor_.valid;
    message.base_feedback_valid = base_feedback_fresh;
    for (int i = 0; i < decisionDofCount(); ++i) {
      message.q[i] = reference_q_(i);
      message.dq[i] = reference_dq_(i);
      message.ddq[i] = ddq(i);
    }
    message.task_scale = task_scale;
    message.safety_braking =
        state == ShadowState::kStaleBraking ||
        state == ShadowState::kSafetyBraking ||
        state == ShadowState::kModeBlocked ||
        state == ShadowState::kQpError;
    message.emergency_dynamics_used = emergency_dynamics_used;
#ifdef VELOCITY_IK_OFFLINE_TEST
    if (offline_capture_messages_) {
      if (!kuavo_reference_shm::decode(message, offline_formal_reference_))
        throw std::runtime_error("offline formal reference decode failed");
      return;
    }
#endif
    velocity_ik::runtime_probe::point(80);
    last_formal_publish_begin_ns_=monotonicNs();
    if(reference_transport_.shm()){
      if(!reference_transport_.writeReference(message)){
        ++formal_write_failures_; // no logging/formatting in the failed RT commit
        return; // no ROS fallback; existing owner's freshness/stop contract applies
      }
      last_formal_publish_steady_ns_.store(
          velocity_ik_execution::executionSteadyNs(), std::memory_order_relaxed);
      // Recording mirror is asynchronous and is never an execution input.
      if (velocity_ik::diagnosticPhaseDue(diagnostic_tick_, formal_reference_mirror_stride_, 0) &&
          formal_reference_pub_.getNumSubscribers() > 0) {
        formal_mirror_.submit(message);
      }
    } else {
      // Explicit legacy ROS transport: dynamic encoding is confined to this
      // branch. SHM (the production default) never constructs a ROS message.
      wheel_arm_abs_vel::WholeBodyIkReference ros_message;
      if (kuavo_reference_shm::decode(message, ros_message)) formal_reference_pub_.publish(ros_message);
    }
    const bool record_arm = legacy_arm_record_pub_.subscribed();
    const bool record_lower = legacy_lower_record_pub_.subscribed();
    if ((record_arm || record_lower) && message.reference_seq % formal_reference_mirror_stride_ == 0) {
      diagnostics_.submit([this, message, record_arm, record_lower] {
        wheel_arm_abs_vel::WholeBodyIkReference ros_record;
        if (!kuavo_reference_shm::decode(message, ros_record)) return;
        sensor_msgs::JointState record;
        if (record_arm && wheel_arm_abs_vel::arm_record::convert(ros_record, record))
          legacy_arm_record_pub_.publish(record);
        if (record_lower && wheel_arm_abs_vel::arm_record::convertLowerBody(ros_record, record))
          legacy_lower_record_pub_.publish(record);
      });
    }
    last_formal_publish_end_ns_=monotonicNs();
    velocity_ik::runtime_probe::point(81);
  }

  void initializeRecording() {
    if (pnh_.param("publish_legacy_arm_traj", true))
      legacy_arm_record_pub_.advertise(nh_, "/kuavo_arm_traj");
    if (pnh_.param("publish_absolute_bag_topics", pnh_.param("publish_incremental_bag_topics", true))) {
      legacy_lower_record_pub_.advertise(nh_, "/lb_leg_traj");
      legacy_eef_record_pub_.advertise(nh_, "/drake_ik/eef_pose");
      legacy_input_record_pub_.advertise(nh_, "/drake_ik/input_pos");
    }
  }

  bool absoluteRecordHasSubscribers() const {
    return legacy_eef_record_pub_.subscribed() || legacy_input_record_pub_.subscribed();
  }

  // Diagnostic worker only: reuse its measured-state FK cache. The legacy absolute
  // TCP is end_frames_name_ik[1/2] + eef_z_offset, without velocity-only TCP overrides.
  void publishAbsoluteRecordInput(const std_msgs::Header& source_header,
      const TargetSnapshot& world_target) {
    if (!world_target.valid || !legacy_input_record_pub_.subscribed()) return;
    const auto world_from_base = plant_->GetFrameByName(base_frame_name_).CalcPoseInWorld(*diagnostic_context_);
    const auto base_from_world = world_from_base.rotation().matrix().transpose().eval();
    kuavo_msgs::Float32MultiArrayStamped input;
    input.header = source_header;
    input.header.frame_id = base_frame_name_;
    input.data.data.resize(14);
    for (int arm = 0; arm < kArmCount; ++arm) {
      const auto& offset = absolute_record_tcp_offsets_[arm];
      const auto& target = world_target.arm[arm];
      const auto rotation = target.hand_orientation.toRotationMatrix();
      const Eigen::Vector3d position = base_from_world * (target.hand_position +
          rotation * offset.translation() - world_from_base.translation());
      const Eigen::Quaterniond orientation(base_from_world * rotation * offset.linear());
      for (int j = 0; j < 3; ++j) input.data.data[arm * 7 + j] = position(j);
      for (int j = 0; j < 4; ++j) input.data.data[arm * 7 + 3 + j] = orientation.coeffs()(j);
    }
    legacy_input_record_pub_.publish(input);
  }

  // Called after existing reference diagnostics set the reference-state context.
  void publishAbsoluteRecordEef(const std_msgs::Header& header, const DecisionVector& reference_q) {
    if (!legacy_eef_record_pub_.subscribed()) return;
    kuavo_msgs::twoArmHandPose eef;
    eef.header = header;
    eef.header.frame_id = base_frame_name_;
    const auto& base = plant_->GetFrameByName(base_frame_name_);
    for (int arm = 0; arm < kArmCount; ++arm) {
      const auto pose = plant_->GetFrameByName(absolute_record_frame_names_[arm]).CalcPose(*diagnostic_context_, base);
      auto& hand = arm == 0 ? eef.left_pose : eef.right_pose;
      const Eigen::Quaterniond orientation(pose.rotation().matrix());
      for (int j = 0; j < 3; ++j) hand.pos_xyz[j] = pose.translation()(j);
      for (int j = 0; j < 4; ++j) hand.quat_xyzw[j] = orientation.coeffs()(j);
      for (int j = 0; j < kJointsPerArm; ++j) hand.joint_angles[j] = reference_q(armDecisionIndex(arm, j));
    }
    legacy_eef_record_pub_.publish(eef);
  }

  void publishVector(const ros::Publisher& publisher, const DecisionVector& value) const {
    if (!diagnostic_publish_due_ || publisher.getNumSubscribers() == 0) return;
    std_msgs::Float64MultiArray message;
    message.data.resize(value.size());
    for (Eigen::Index i = 0; i < value.size(); ++i) {
      message.data.at(i) = value(i);
    }
    diagnostics_.submit([publisher,message]{publisher.publish(message);});
  }

  void ensureDiagnosticContext() {
    if (!diagnostic_context_) {
      diagnostic_context_ = plant_->CreateDefaultContext();
      diagnostic_q_full_ = plant_->GetPositions(*diagnostic_context_);
    }
  }

  void publishReference(const TargetSnapshot& target,
                        const TargetSnapshot& raw_world_target,
                        const std::string& source_target_frame,
                        double target_age, double base_state_age,
                        bool base_coordinate_jump,
                        uint64_t base_coordinate_epoch,
                        const DecisionVector& measured_q,
                        double cycle_dt,
                        double solve_time_us, ShadowState state, bool reference_valid,
                        bool solver_valid, int qp_return_code,
                        bool emergency_acceleration_used,
                        double candidate_age, uint64_t solver_base_seq,
                        uint8_t candidate_decision,
                        uint8_t applied_command_mode, bool arm_entry,
                        uint64_t candidate_session_id,
                        uint64_t candidate_generation,
                        uint64_t candidate_target_seq,
                        uint32_t candidate_reference_lag,
                        uint64_t candidate_target_lag,
                        const DecisionVector& dq, const DecisionVector& ddq,
                        const DecisionVector& task_dq,
                        const DecisionVector& primary_dq,
                        const DecisionVector& secondary_dq,
                        const DecisionVector& jerk_slack,
                        const DecisionVector& boundary_brake,
                        const DecisionVector& operational_boundary_brake,
                        const DecisionMatrix& primary_task_jacobian,
                        const DecisionVector& primary_task_velocity,
                        double task_scale,
                        double task_scaling_residual,
                        const DecisionVector& task_scaling_baseline,
                        const DecisionVector& task_scaling_unscaled,
                        bool task_scaling_qp_valid,
                        double torso_viability_relaxation,
                        double torso_task_scale,
                        double base_intent_task_scale,
                        double torso_task_error,
                        double base_intent_error,
                        bool root_translation_intent_active,
                        const std::array<double, kArmCount>& sigma_min,
                        const std::array<double, kArmCount>& translation_sigma,
                        const std::array<bool, kArmCount>&
                            singularity_escape_constraint_active,
                        bool singularity_escape_constraint_fallback,
                        const std::array<double, kArmCount>& primary_regularization,
                        const std::array<ArmPressure, kArmCount>& arm_pressure,
                        const Recruitment& recruitment_target,
                        const std::array<double, kLowerBodyDof>&
                            lower_joint_recruitment_target,
                        const std::array<double, kLowerBodyDof>&
                            lower_joint_directional_effectiveness,
                        double geometric_reach_demand,
                        double solver_lower_body_recruitment,
                        const std::array<double, kLowerBodyDof>&
                            solver_lower_joint_recruitment,
                        double solver_base_recruitment,
                        double arm_only_task_residual,
                        double arm_lower_task_residual,
                        double lower_body_saturation,
                        double primary_task_scale,
                        const std::array<double, kArmCount>&
                            translation_task_scale,
                        double supervisor_lower_body_recruitment,
                        double supervisor_base_recruitment,
                        const std::array<double, kArmCount>& orientation_task_scale,
                        const std::array<double, kArmCount>& position_task_weight_scale,
                        const std::array<double, 6>& task_error,
                        int primary_task_rank,
                        int nullspace_dimension,
                        double nullspace_residual,
                        double primary_task_leakage,
                        int secondary_return_code) {
#ifdef VELOCITY_IK_OFFLINE_TEST
    if (!offline_capture_messages_)
#endif
    if (!diagnostic_publish_due_ ||
        (reference_pub_.getNumSubscribers() == 0 &&
         !absoluteRecordHasSubscribers())) return;
    wheel_arm_abs_vel::VelocityIkShadow message;
    populateDecisionLayout(&message);
    resizeReferenceDecisionFields(&message);
    message.header.seq = output_sequence_++;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = world_frame_name_;
    message.source_stamp = target.source_stamp;
    message.target_seq = target.sequence;
    message.session_id = target.session_id;
    message.generation = target.generation;
    message.control_state = target.control_state;
    message.target_age = std::isfinite(target_age) ? target_age : -1.0;
    message.cycle_dt = cycle_dt;
    message.solve_time_us = solve_time_us;
    message.state = static_cast<uint8_t>(state);
    message.valid = reference_valid;
    message.solver_valid = solver_valid;
    message.primary_qp_return_code = qp_return_code;
    message.fallback_active = fallback_active_;
    message.emergency_acceleration_used = emergency_acceleration_used;
    message.takeover_active = enable_takeover_ && reference_initialized_;
    message.consecutive_solver_failures = consecutive_solver_failures_;
    message.solver_base_seq = solver_base_seq;
    message.candidate_age = candidate_age;
    message.candidate_decision = candidate_decision;
    message.applied_command_mode = applied_command_mode;
    message.candidate_session_id = candidate_session_id;
    message.candidate_generation = candidate_generation;
    message.candidate_target_seq = candidate_target_seq;
    message.candidate_reference_lag = candidate_reference_lag;
    message.candidate_target_lag = candidate_target_lag;
    message.world_frame = world_frame_name_;
    message.source_target_frame = source_target_frame;
    message.session_frame = session_frame_name_;
    message.session_anchor_valid = session_anchor_.valid && session_target_alignment_.valid &&
        session_anchor_.session_id == target.session_id && session_anchor_.generation == target.generation;
    message.anchor_session_id = session_anchor_.session_id;
    message.anchor_generation = session_anchor_.generation;
    message.anchor_base_coordinate_epoch =
        session_anchor_.base_coordinate_epoch;
    message.base_feedback_valid =
        !enable_base_motion_ ||
        (std::isfinite(base_state_age) &&
         base_state_age <= base_state_timeout_);
    message.base_state_age =
        std::isfinite(base_state_age) ? base_state_age : -1.0;
    message.base_coordinate_jump_detected = base_coordinate_jump;
    message.base_coordinate_epoch = base_coordinate_epoch;
    message.base_recruitment_locked =
        !enable_base_motion_ || !enable_continuous_recruitment_;
    message.base_reference_position_from_feedback = !enable_takeover_;
    message.measured_base_pose = planarBasePose(measured_q);
    message.reference_base_pose = planarBasePose(reference_q_);
    message.session_anchor_pose = sessionAnchorPose();
    message.body_intent_valid = target.body_intent.torso_valid;
    message.body_tracking_frame = target.body.frame_id;
    message.body_coordinate_epoch = target.body.coordinate_epoch;
    message.raw_root_pose = toPose(
        target.body.root_position, target.body.root_orientation);
    message.raw_chest_pose = toPose(
        target.body.chest_position, target.body.chest_orientation);
    message.root_translation_intent.at(0) =
        target.body_intent.root_translation.x();
    message.root_translation_intent.at(1) =
        target.body_intent.root_translation.y();
    message.root_translation_confidence =
        target.body_intent.root_translation_confidence;
    message.root_translation_intent_active =
        root_translation_intent_active;
    message.relative_hand_motion =
        target.body_intent.relative_hand_motion;
    message.reach_assist_demand =
        target.body_intent.reach_assist_demand;
    for (int index = 0; index < kTorsoConstraintCount; ++index) {
      message.desired_torso_feature.at(index) =
          target.body_intent.desired_torso_feature(index);
    }
    message.torso_task_error = torso_task_error;
    message.torso_task_scale = torso_task_scale;
    message.base_intent_error = base_intent_error;
    message.base_intent_task_scale = base_intent_task_scale;
    const bool reach_assist = enable_base_motion_ &&
        (geometric_reach_demand > 1.0e-3 ||
         arm_lower_task_residual > cascade_base_residual_start_);
    message.base_recruitment_reason =
        root_translation_intent_active && reach_assist
            ? wheel_arm_abs_vel::VelocityIkShadow::BASE_REASON_BOTH
            : (root_translation_intent_active
                   ? wheel_arm_abs_vel::VelocityIkShadow::
                         BASE_REASON_ROOT_INTENT
                   : (reach_assist
                          ? wheel_arm_abs_vel::VelocityIkShadow::
                                BASE_REASON_REACH_ASSIST
                          : wheel_arm_abs_vel::VelocityIkShadow::
                                BASE_REASON_NONE));
    message.task_contract_version = 2;
    message.active_dof_count = 18;
    message.reach_assist_blend = 0.0;
    message.qp_reference_q.resize(decisionDofCount());
    for (int k = 0; k < decisionDofCount(); ++k) {
      message.qp_reference_q.at(k) = reference_q_(k) -
          cycle_dt * reference_dq_(k) + 0.5 * cycle_dt * cycle_dt * reference_ddq_(k);
    }
    message.cartesian_governor_initialized =
        false;
    const Eigen::Vector2d measured_base(
        measured_q(baseDecisionIndex(0)),
        measured_q(baseDecisionIndex(1)));
    const Eigen::Vector2d reference_base(
        reference_q_(baseDecisionIndex(0)),
        reference_q_(baseDecisionIndex(1)));
    message.base_translation_tracking_error =
        (reference_base - measured_base).norm();
    message.base_yaw_tracking_error = std::abs(shortestAngularDelta(
        measured_q(baseDecisionIndex(2)),
        reference_q_(baseDecisionIndex(2))));
    const std::array<double, kBaseDof> half_range{
        base_session_x_half_range_, base_session_y_half_range_,
        base_session_yaw_half_range_};
    const std::array<double, kBaseDof> anchor_value{
        session_anchor_.translation.x(), session_anchor_.translation.y(),
        session_anchor_.yaw};
    for (int dof = 0; dof < kBaseDof; ++dof) {
      const double value = reference_q_(baseDecisionIndex(dof));
      message.base_session_lower_margin.at(dof) =
          value - (anchor_value.at(dof) - half_range.at(dof));
      message.base_session_upper_margin.at(dof) =
          anchor_value.at(dof) + half_range.at(dof) - value;
    }
    message.primary_task_rank =
        static_cast<uint32_t>(std::max(0, primary_task_rank));
    message.nullspace_dimension =
        static_cast<uint32_t>(std::max(0, nullspace_dimension));
    message.nullspace_residual = nullspace_residual;
    message.primary_task_leakage = primary_task_leakage;
    message.secondary_qp_return_code = secondary_return_code;
    const auto group_velocity_norm = groupVelocityNorm(dq);
    for (std::size_t group = 0; group < group_velocity_norm.size(); ++group) {
      message.group_velocity_norm.at(group) =
          group_velocity_norm.at(group);
    }
    message.continuous_recruitment_enabled =
        enable_continuous_recruitment_;
    message.workspace_projection_applied_to_primary = false;
    message.whole_body_pressure = recruitment_target.pressure;
    message.lower_body_recruitment_target =
        recruitment_target.lower_body;
    message.base_recruitment_target = recruitment_target.base;
    message.lower_body_recruitment =
        active_lower_body_recruitment_;
    message.base_recruitment = active_base_recruitment_;
    message.solver_lower_body_recruitment =
        solver_lower_body_recruitment;
    message.solver_base_recruitment = solver_base_recruitment;
    message.arm_only_task_residual = arm_only_task_residual;
    message.arm_lower_task_residual = arm_lower_task_residual;
    message.lower_body_saturation = lower_body_saturation;
    message.primary_task_scale = primary_task_scale;
    for (int arm = 0; arm < kArmCount; ++arm) {
      message.translation_task_scale.at(arm) =
          translation_task_scale.at(arm);
    }
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      message.lower_joint_recruitment_target.at(joint) =
          lower_joint_recruitment_target.at(joint);
      message.lower_joint_recruitment.at(joint) =
          active_lower_joint_recruitment_.at(joint);
      message.solver_lower_joint_recruitment.at(joint) =
          solver_lower_joint_recruitment.at(joint);
      message.lower_joint_directional_effectiveness.at(joint) =
          lower_joint_directional_effectiveness.at(joint);
    }
    message.geometric_reach_demand = geometric_reach_demand;
    message.base_admission_dwell = base_admission_elapsed_;
    message.base_admission_active = base_admission_active_;
    message.cascade_stage = static_cast<uint8_t>(std::clamp(
        cascade_stage_, 0, kLowerBodyDof + 1));
    for (int joint = 0; joint < kLowerBodyDof; ++joint) {
      message.lower_joint_stage_active.at(joint) =
          lower_joint_stage_active_.at(joint);
    }
    message.preparation_active = preparation_active_;
    message.preparation_complete = preparation_complete_;
    message.preparation_progress = preparation_progress_;
    message.startup_bootstrap_active = startup_bootstrap_active_;
    // Snapshot the existing lifecycle before asynchronous publication. A
    // retained Done from another transaction, an owner grant, or a braking
    // reference must not consume the mapper's first-trigger retry entry.
    const bool unlock_complete = !unlock_enabled_ ||
        (unlock_key_valid_ && unlock_phase_ == UnlockPhase::Done &&
         unlock_session_ == target.session_id &&
         unlock_generation_ == target.generation &&
         unlock_epoch_ == target.body.coordinate_epoch &&
         unlock_base_epoch_ == base_coordinate_epoch &&
         unlock_arm_operation_seq_ == target.arm_operation_seq);
    message.unlock_transition_complete = unlock_complete &&
        message.valid && message.takeover_active && message.session_anchor_valid &&
        target.control_state == wheel_arm_abs_vel::rigid_teleop::ControlStateContract::CONTROL_ACTIVE &&
        !target.arm_hold && state == ShadowState::kTracking &&
        applied_command_mode == wheel_arm_abs_vel::VelocityIkShadow::APPLIED_NEW_SOLUTION;
    message.input_confirmation_required = input_continuity_.confirmation_required;
    message.supervisor_lower_body_recruitment =
        supervisor_lower_body_recruitment;
    message.supervisor_base_recruitment =
        supervisor_base_recruitment;
    message.dynamic_supervisor_valid = dynamic_supervisor_valid_;
    message.dynamic_fault_latched = dynamic_fault_latched_;
    message.arm_reference_tracking_error =
        arm_reference_tracking_error_;
    for (int arm = 0; arm < kArmCount; ++arm) {
      message.arm_reference_tracking_error_by_arm.at(arm) =
          arm_reference_tracking_error_by_arm_.at(arm);
    }
    message.lower_reference_tracking_error =
        lower_reference_tracking_error_;
    message.reference_tracking_scale = reference_tracking_scale_;
    message.reference_tracking_soft_limited =
        reference_tracking_soft_limited_;
    message.reference_tracking_fault_latched =
        reference_tracking_fault_latched_;
    message.reference_tracking_recovery_elapsed =
        reference_tracking_recovery_elapsed_;
    message.singularity_escape_constraint_fallback =
        singularity_escape_constraint_fallback;
    message.task_scale = task_scale;
    message.task_scaling_active = primary_task_velocity.size() > 0 &&
                                  task_scale < 1.0 - 1.0e-6;
    message.task_scaling_qp_valid = task_scaling_qp_valid;
    message.torso_viability_relaxed = torso_viability_relaxation > 1.0e-10;
    message.torso_viability_relaxation = torso_viability_relaxation;
    message.task_scaling_residual = task_scaling_residual;
    const DecisionVector achieved_task_velocity =
        primary_task_jacobian.cols() == dq.size()
            ? primary_task_jacobian * dq
            : DecisionVector();
    const std::size_t task_count = static_cast<std::size_t>(
        primary_task_velocity.size());
    message.unscaled_task_twist.resize(task_count);
    message.requested_task_twist.resize(task_count);
    message.task_scaling_baseline_twist.resize(task_count);
    message.scaled_task_twist.resize(task_count);
    message.achieved_task_twist.resize(task_count);
    for (std::size_t i = 0; i < task_count; ++i) {
      const double unscaled =
          task_scaling_unscaled.size() == primary_task_velocity.size()
              ? task_scaling_unscaled(i)
              : primary_task_velocity(i);
      message.unscaled_task_twist.at(i) = unscaled;
      message.requested_task_twist.at(i) = primary_task_velocity(i);
      const double baseline =
          task_scaling_baseline.size() == primary_task_velocity.size()
              ? task_scaling_baseline(i)
              : 0.0;
      message.task_scaling_baseline_twist.at(i) = baseline;
      message.scaled_task_twist.at(i) = baseline + task_scale *
          (unscaled - baseline);
      message.achieved_task_twist.at(i) =
          achieved_task_velocity.size() == primary_task_velocity.size()
              ? achieved_task_velocity(i)
              : 0.0;
    }
    for (int i = 0; i < decisionDofCount(); ++i) {
      message.q.at(i) = reference_q_(i);
      message.measured_q.at(i) = measured_q(i);
      message.dq.at(i) = dq(i);
      message.ddq.at(i) = ddq(i);
      message.task_dq.at(i) = task_dq(i);
      message.primary_dq.at(i) = primary_dq(i);
      message.secondary_dq.at(i) = secondary_dq(i);
      message.jerk_slack.at(i) = jerk_slack(i);
      message.boundary_brake.at(i) = boundary_brake(i);
      message.operational_boundary_brake.at(i) =
          operational_boundary_brake(i);
    }
    for (int arm = 0; arm < kArmCount; ++arm) {
      message.reach_pressure.at(arm) = arm_pressure.at(arm).reach;
      message.singularity_pressure.at(arm) =
          arm_pressure.at(arm).singularity;
      message.joint_pressure.at(arm) = arm_pressure.at(arm).joint;
      message.arm_pressure.at(arm) = arm_pressure.at(arm).total;
      message.sigma_min.at(arm) = sigma_min.at(arm);
      message.translation_sigma.at(arm) = translation_sigma.at(arm);
      message.singularity_escape_constraint_active.at(arm) =
          singularity_escape_constraint_active.at(arm);
      message.primary_regularization.at(arm) =
          primary_regularization.at(arm);
      message.orientation_task_scale.at(arm) =
          orientation_task_scale.at(arm);
      message.position_task_weight_scale.at(arm) =
          position_task_weight_scale.at(arm);
      message.hand_task_active.at(arm) = armIsControlled(arm) && target.valid && !target.arm_occluded_hold[arm];
      const double pose_weight = arm_entry ? hand_orientation_weight_ : trackingHandOrientationWeight();
      message.hand_orientation_weight.at(arm) = message.hand_task_active.at(arm) ? pose_weight : 0.;
    }
    for (int i = 0; i < 6; ++i) {
      message.task_error.at(i) = task_error.at(i);
    }
    const DecisionVector snapshot_q=reference_q_;
#ifdef VELOCITY_IK_OFFLINE_TEST
#endif
    auto finish=[this,message=std::move(message),target,raw_world_target,measured_q,snapshot_q]() mutable {
    ensureDiagnosticContext();
    const Eigen::Vector4d measured_torso = torsoFeatureInContext(
        measured_q, diagnostic_context_.get(), &diagnostic_q_full_);
    if (message.valid) publishAbsoluteRecordInput(message.header, raw_world_target);
    for (int arm = 0; arm < kArmCount; ++arm) {
      const auto& goal=target.arm[arm];
      if (target.worldAligned()) {
        const auto torso=plant_->GetFrameByName(torso_frame_name_).CalcPoseInWorld(*diagnostic_context_);
        const Eigen::Quaterniond inv(torso.R.matrix().transpose());
        message.torso_relative_tcp_pose[arm]=toPose(inv*(goal.hand_position-torso.p),inv*goal.hand_orientation);
      } else message.torso_relative_tcp_pose[arm]=toPose(goal.hand_position,goal.hand_orientation);
      message.raw_world_tcp_pose.at(arm) = toPose(
          raw_world_target.arm.at(arm).hand_position,
          raw_world_target.arm.at(arm).hand_orientation);
      message.current_torso_world_tcp_pose.at(arm) = message.raw_world_tcp_pose.at(arm);
      message.resolved_world_tcp_pose.at(arm) = message.raw_world_tcp_pose.at(arm);
      message.reach_assist_world_tcp_pose.at(arm) = message.raw_world_tcp_pose.at(arm);
      const auto measured_pose = plant_->GetFrameByName(hand_frame_names_.at(arm))
          .CalcPose(*diagnostic_context_, plant_->GetFrameByName(torso_frame_name_));
      message.measured_torso_relative_tcp_pose.at(arm) = toPose(
          measured_pose.translation(), Eigen::Quaterniond(measured_pose.rotation().matrix()));
      const auto measured_task_pose=target.worldAligned()
          ? plant_->GetFrameByName(hand_frame_names_[arm]).CalcPoseInWorld(*diagnostic_context_) : measured_pose;
      message.measured_task_error.at(3 * arm) =
          (target.arm.at(arm).hand_position - measured_task_pose.translation()).norm();
      message.measured_task_error.at(3 * arm + 1) = rotationLog(
          target.arm.at(arm).hand_orientation.toRotationMatrix() *
          measured_task_pose.rotation().matrix().transpose()).norm();
      const auto measured_elbow=plant_->GetFrameByName(elbow_frame_names_.at(arm))
          .CalcPose(*diagnostic_context_,plant_->GetFrameByName(torso_frame_name_));
      message.measured_task_error.at(3*arm+2)=target.valid&&target.arm.at(arm).elbow_valid
          ?(target.arm.at(arm).elbow_position-measured_elbow.translation()).norm()
          :std::numeric_limits<double>::quiet_NaN();
      message.cartesian_governor_linear_speed.at(arm) =
          target.arm.at(arm).hand_linear_ff.norm();
      message.cartesian_governor_angular_speed.at(arm) =
          target.arm.at(arm).hand_angular_ff.norm();
    }
    const Eigen::Vector4d reference_torso = torsoFeatureInContext(
        snapshot_q, diagnostic_context_.get(), &diagnostic_q_full_);
    for (int arm = 0; arm < kArmCount; ++arm) {
      const auto pose = plant_->GetFrameByName(hand_frame_names_.at(arm))
          .CalcPose(*diagnostic_context_, plant_->GetFrameByName(torso_frame_name_));
      message.reference_torso_relative_tcp_pose.at(arm) = toPose(
          pose.translation(), Eigen::Quaterniond(pose.rotation().matrix()));
    }
    if (message.valid) publishAbsoluteRecordEef(message.header, snapshot_q);
    for (int k = 0; k < kTorsoConstraintCount; ++k) {
      message.measured_torso_feature.at(k) = measured_torso(k);
      message.reference_torso_feature.at(k) = reference_torso(k);
    }
      reference_pub_.publish(message);
    };
    if(diagnostics_async_)diagnostics_.submit(std::move(finish));else finish();
  }

  void publishStdVector(const ros::Publisher& publisher, const std::vector<double>& value) const {
#ifdef VELOCITY_IK_OFFLINE_TEST
    if (offline_capture_messages_) return;
#endif
    std_msgs::Float64MultiArray message;
    message.data = value;
    diagnostics_.submit([publisher,message]{publisher.publish(message);});
  }

  static double monotonicNs(){return std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  velocity_ik::LazyAsyncDiagnostics<64> diagnostics_;
  bool diagnostics_async_=true;
  uint32_t hold_reason_previous_=~uint32_t(0), recovery_reason_previous_=~uint32_t(0);
  int hold_state_previous_=-1;
  double last_formal_publish_begin_ns_=0.0,last_formal_publish_end_ns_=0.0;
  velocity_ik::runtime_probe::Collector runtime_probe_;
  ros::Publisher cycle_timing_pub_;
  ros::Publisher continuity_pub_;
  std::atomic<bool> confirm_requested_{false}, confirm_ready_{false}, force_confirmation_{false};
  uint64_t continuity_active_session_{0};
  bool session_confirmation_pending_{false};
  std::array<uint64_t,5> session_confirmation_key_{};
  velocity_ik::InputContinuity input_continuity_;
  velocity_ik::Acquisition acquisition_;
  std::array<uint64_t,5> entry_key_{};
  bool entry_key_valid_{false}, entry_active_{false};
  DecisionVector entry_start_q_, entry_goal_q_;
  double entry_progress_{1.}, entry_tail_time_{0.}, entry_duration_{.55}, entry_speed_{1.};
  double acquisition_joint_speed_=.80, acquisition_linear_speed_=.40;
  double acquisition_angular_speed_=1.20, acquisition_acceleration_=3.00;
  bool post_acquisition_feedback_clamp_{true};
  double acquisition_position_tolerance_=.03, acquisition_rotation_tolerance_=.15;
  ros::Time sensor_source_stamp_;
  velocity_ik::MeasurementFreshness robot_measurement_freshness_;
  velocity_ik::MeasurementFreshness base_measurement_freshness_;
  bool base_state_allow_clock_offset_{false};
  uint32_t sensor_source_seq_=0;
  double sensor_receive_ns_=0,last_task_us_=0,last_bounds_us_=0;
  mutable double last_qp_finish_ns_=0;
  std::unique_ptr<velocity_ik::ModelContext> diagnostic_context_;
  Eigen::VectorXd diagnostic_q_full_;
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber target_sub_;
  ros::Subscriber robot_state_sub_;
  ros::Subscriber controller_startup_arm_pose_sub_;
  std::mutex controller_startup_arm_pose_mutex_;
  sensor_msgs::JointState::ConstPtr controller_startup_arm_pose_;
  bool use_controller_startup_arm_pose_{false};
  bool controller_startup_arm_pose_applied_{false};
  ros::Subscriber base_state_sub_;
  ros::Subscriber mode_sub_;
  ros::Publisher q_pub_;
  ros::Publisher dq_pub_;
  ros::Publisher ddq_pub_;
  ros::Publisher task_dq_pub_;
  ros::Publisher status_pub_;
  ros::Publisher task_error_pub_;
  mutable uint64_t qp_stats_sample_count_{0};
  ros::Publisher target_ff_pub_,channel_observation_pub_;
  ros::Publisher startup_readiness_pub_;
  velocity_ik::StartupReadiness startup_readiness_;
  ros::Publisher reference_pub_;
  ros::Publisher formal_reference_pub_;
  ros::Publisher haptic_pub_;
  uint64_t ik_haptic_seq_{0};
  std::array<double, 3> last_limit_haptic_ns_{{0., 0., 0.}};
  RecordingPublisher<sensor_msgs::JointState> legacy_arm_record_pub_;
  RecordingPublisher<sensor_msgs::JointState> legacy_lower_record_pub_;
  RecordingPublisher<kuavo_msgs::twoArmHandPose> legacy_eef_record_pub_;
  RecordingPublisher<kuavo_msgs::Float32MultiArrayStamped> legacy_input_record_pub_;
  std::array<std::string, kArmCount> absolute_record_frame_names_;
  std::array<Eigen::Isometry3d, kArmCount> absolute_record_tcp_offsets_;

  DofLayout dof_layout_{DofLayout::WholeBodyStage()};
  ros::Publisher qp_stats_pub_;
  ros::Publisher layer_trace_pub_;
  bool wrist_trace_enabled_{false};
  ros::Publisher joint_jerk_pub_;
  bool operating_envelope_enabled_{false}, temporal_cost_enabled_{false};
  int envelope_diagnostics_stride_{1};
  DecisionVector operating_extra_position_, operating_extra_time_;
  std::vector<velocity_ik::TemporalCost> temporal_cost_;
  bool joint_jerk_enabled_=false;
  DecisionVector joint_jerk_limits_;
#ifdef VELOCITY_IK_OFFLINE_TEST
  bool offline_clock_valid_=false;
  double offline_receive_ros_=0.,offline_receive_ns_=0.;
  bool offline_reject_jerk_solve_=false;
  mutable nlohmann::json offline_first_qp_failure_;
  bool offline_capture_messages_=false;
  wheel_arm_abs_vel::WholeBodyIkReference offline_formal_reference_;
#endif
  mutable velocity_ik::WeightedQp weighted_qp_;
  std::unique_ptr<velocity_ik::ModelPinocchio> plant_;
  std::unique_ptr<velocity_ik::ModelContext> plant_context_;
  std::unique_ptr<velocity_ik::ModelContext> scratch_context_;
  Eigen::VectorXd q_full_;
  Eigen::VectorXd scratch_q_full_;
  std::vector<int> decision_position_index_;
  std::vector<int> decision_velocity_index_;
  std::vector<int> decision_sensor_index_;
  std::array<int, kBaseDof> base_decision_indices_{};
  std::array<int, kLowerBodyDof> lower_body_decision_indices_{};
  wrist::V1Config wrist_v1_;
  bool elbow_extension_limit_enabled_{false};
  velocity_ik::NaturalElbowSwivelSettings natural_elbow_swivel_settings_;
  bool rigid_posture_target_enabled_{false};
  std::vector<double> rigid_posture_arm_target_requested_;
  DecisionVector rigid_posture_target_;
  velocity_ik::ForearmRollSettings roll_settings_;
  velocity_ik::WristMarginAllocationSettings wrist_margin_settings_;
  std::array<double, kArmCount> elbow_extension_limit_{};
  double elbow_flex_margin_{}, scaled_tcp_pitch_{};
  const std::array<std::string,2> sew_wrist_frames_{"zarm_l6_link","zarm_r6_link"};
  std::array<wrist::TranslationPoint, kArmCount> wrist_points_;
  Eigen::Matrix3d wrist_neutral_;
  const std::array<std::string, kArmCount> wrist_frame_names_{{"zarm_l7_link", "zarm_r7_link"}};
  std::array<wrist::Pose, kArmCount> wrist_tools_;
  std::array<std::string, kArmCount> hand_frame_names_;
  std::array<std::string, kArmCount> elbow_frame_names_;
  std::array<std::string, kArmCount> shoulder_frame_names_;
  std::string base_frame_name_;
  std::string torso_frame_name_{"waist_yaw_link"};
  double torso_x_center_{0.0};
  double torso_z_center_{0.0};
  bool torso_zero_folded_leg_{false};
  bool bow_manifold_armed_{true};
  double bow_manifold_gate_{1.0};
  double torso_bow_zero_x_{0.0};
  double torso_bow_zero_z_{0.0};
  double torso_bow_base_x_{0.0};
  double torso_bow_base_z_{0.0};
  double torso_bow_kl_x_{0.0};
  double torso_bow_kl_z_{0.0};
  double torso_bow_waist_x_{0.0};
  double torso_bow_waist_z_{0.0};
  double torso_pitch_center_{0.0};
  double torso_yaw_center_{0.0};
  double torso_x_half_range_{0.18};
  double torso_z_half_range_{0.12};
  double torso_pitch_half_range_{20.0 * M_PI / 180.0};
  double torso_yaw_half_range_{45.0 * M_PI / 180.0};

  std::mutex data_mutex_;
  TargetSnapshot target_;
  velocity_ik::FixedPrepareTransaction fixed_prepare_transaction_;
  uint64_t target_sequence_counter_{0};
  uint64_t unique_sequence_counter_{0};
  ros::WallTime last_input_receive_time_;
  ros::Time last_input_source_stamp_;
  bool target_source_active_{false};
  bool source_interrupted_{false};
  uint64_t received_input_count_{0};
  uint64_t accepted_input_count_{0};
  uint64_t unique_input_count_{0};
  uint64_t duplicate_input_count_{0};
  uint64_t rejected_source_count_{0};
  uint64_t rejected_invalid_count_{0};
  uint32_t input_debug_sequence_{0};
  DecisionVector measured_q_;
  DecisionVector measured_dq_;
  // Sole temporal state of the dynamic QP. It advances only from committed
  // qdot commands and is separate from the measured-anchored q reference sent
  // to WBC during velocity tracking.
  ros::WallTime robot_state_receive_time_;
  bool robot_state_valid_{false};
  ros::WallTime base_state_receive_time_;
  bool base_state_valid_{false};
  bool odom_absent_fallback_latched_{false};
  uint64_t odom_fallback_session_id_{0};
  bool base_yaw_initialized_{false};
  double last_base_wrapped_yaw_{0.0};
  double continuous_base_yaw_{0.0};
  Eigen::Vector2d last_base_position_{Eigen::Vector2d::Zero()};
  uint64_t base_coordinate_epoch_{0};
  bool base_coordinate_jump_detected_{false};
  bool arm_mode_known_{false};
  int current_arm_mode_{0};
  int target_arm_mode_{0};
  bool arm_mode_transitioning_{false};

  SessionAnchor session_anchor_;
  SessionBodyAnchor session_body_anchor_;
  BodyIntent last_body_intent_;
  // Frozen once per (session_id, generation).  The input is absolute in this
  // frame; the one-time alignment makes trigger enable bumpless without
  // introducing any continuously integrated Cartesian reference.
  SessionTargetAlignment session_target_alignment_;

  DecisionVector reference_q_;
  DecisionVector reference_dq_;
  DecisionVector reference_ddq_;
  DecisionVector position_lower_;
  DecisionVector position_upper_;
  DecisionVector joint_safe_range_ratio_;
  DecisionVector joint_safe_center_requested_;
  DecisionVector joint_safe_center_;
  DecisionVector joint_safe_lower_;
  DecisionVector joint_safe_upper_;
  DecisionVector posture_position_;
  // Per-session nullspace return pose.  This is deliberately separate from
  // posture_position_, which remains the fixed safety/escape center.
  DecisionVector session_posture_position_;
  DecisionVector preparation_position_;
  // Session-specific startup target: fixed ready arms plus the nearest safe
  // lower-body posture, avoiding an unrelated move to every safe centre.
  DecisionVector startup_preparation_position_;
  std::vector<double> preparation_arm_position_requested_{
      0.2617993878, 0.0, 0.0, -1.20, 0.0, 0.0, 0.0,
      0.2617993878, 0.0, 0.0, -1.20, 0.0, 0.0, 0.0};
  DecisionVector velocity_limit_;
  DecisionVector acceleration_limit_;
  DecisionVector braking_limit_, outward_acceleration_limit_;
  bool separate_stopping_contract_{false};

  bool reference_initialized_{false};
  bool fallback_active_{true};
  uint32_t consecutive_solver_failures_{0};
  int candidate_hold_cycles_{0};
  ros::Subscriber terminal_stop_sub_;
  std::atomic<bool> terminal_stop_requested_{false};
  std::mutex terminal_publication_mutex_;
  kuavo_reference_shm::RosTransport reference_transport_;
  ros::Subscriber execution_owner_sub_;
  wheel_arm_abs_vel::WholeBodyIkReference::ConstPtr execution_feedback_;
  double execution_feedback_receive_ns_{0};
  std::atomic<int64_t> last_formal_publish_steady_ns_{0};
  std::atomic<int64_t> last_owner_feedback_steady_ns_{0};
  velocity_ik::ShmPhaseLock shm_phase_lock_;
  const std::string execution_clock_domain_{velocity_ik_execution::executionClockDomain()};
  const std::string execution_instance_{velocity_ik_execution::executionInstance()};
  velocity_ik_execution::ClockedReferenceFreshness execution_feedback_freshness_{execution_clock_domain_};
  velocity_ik_execution::ExecutionProducerLease execution_lease_{execution_instance_};
  uint64_t execution_feedback_applied_seq_{0};
  int execution_reason_previous_{-1};
  uint64_t execution_epoch_{0}, execution_anchor_seq_{0};
  bool execution_waiting_{false}, takeover_started_{false};
  double tracking_ramp_scale_{0.0};
  double active_lower_body_recruitment_{0.0};
  // One-cycle delayed geometric admission signal.  It is produced by the
  // arm-only capability probe and joint/singularity pressure, never by human
  // hand displacement or target speed.
  double active_reach_assist_demand_{0.0};
  std::array<double, kLowerBodyDof> active_lower_joint_recruitment_{
      0.0, 0.0, 0.0, 0.0};
  std::array<bool, kLowerBodyDof> lower_joint_stage_active_{
      false, false, false, false};
  std::array<double, kLowerBodyDof> lower_joint_admission_elapsed_{
      0.0, 0.0, 0.0, 0.0};
  std::array<double, kLowerBodyDof> lower_joint_release_elapsed_{
      0.0, 0.0, 0.0, 0.0};
  int cascade_stage_{0};
  double active_base_recruitment_{0.0};
  double base_admission_elapsed_{0.0};
  double base_release_elapsed_{0.0};
  bool base_admission_active_{false};
  bool enable_natural_hang_bootstrap_{true};
  bool startup_bootstrap_active_{false};
  double natural_hang_arm_threshold_{0.08};
  bool preparation_active_{false};
  enum class UnlockPhase { Idle, Braking, Retrying, Planning, Executing, Joining, Done, Blocked, Suspended };
  bool unlock_enabled_{false}, unlock_key_valid_{false};
  std::array<uint64_t,3> prepared_stream_key_{};
  bool prepared_stream_valid_{false};
  double entry_rate_scale_{1.}, ready_entry_rate_scale_{1.};
  bool ready_follow_pending_{false}, ready_follow_guard_{false}, arm_only_join_{false};
  UnlockPhase unlock_phase_{UnlockPhase::Idle};
  uint64_t unlock_session_{0}, unlock_generation_{0}, unlock_epoch_{0}, unlock_base_epoch_{0};
  uint64_t unlock_arm_operation_seq_{0};
  uint64_t unlock_token_{0};
  double unlock_elapsed_{0.}, unlock_total_elapsed_{0.}, unlock_settled_{0.};
  double unlock_join_elapsed_{0.}, unlock_join_duration_{.18};
  double unlock_active_join_duration_{.18};
  double unlock_clock_rate_{1.}, unlock_clock_acceleration_{0.};
  double unlock_speed_{4.}, unlock_acceleration_{12.}, unlock_jerk_{150.};
  bool unlock_resume_path_{false}; // only unfinished acquisition needs a new path after interruption

  UnlockPhase return_phase_{UnlockPhase::Idle};
  double return_total_{0.}, ready_return_gain_{2.0}, ready_return_speed_{0.60};
  DecisionVector return_goal_;
  // Legacy startup/configurations without direct return interpolation.
  double arm_mode_interpolation_hold_elapsed_{-1.0};
  DecisionVector preparation_entry_dq_, preparation_entry_ddq_;
  double preparation_entry_elapsed_{0.0};
  double preparation_handoff_duration_{0.02};
  bool preparation_complete_{false};
  double preparation_initial_error_{0.0};
  double preparation_progress_{0.0};
  bool dynamic_supervisor_valid_{true};
  bool dynamic_fault_latched_{false};
  bool dynamic_fault_self_heal_{false};
  bool lower_tracking_fault_hold_enabled_{true};
  double lower_reference_elastic_leash_rad_{0.0};
  double arm_occlusion_grace_seconds_{0.0};
  double occlusion_entry_duration_{0.55};
  bool reference_tracking_soft_limited_{false};
  bool reference_tracking_fault_latched_{false};
  double reference_tracking_fault_elapsed_{0.0};
  double reference_tracking_recovery_elapsed_{0.0};
  double arm_reference_tracking_error_{0.0};
  double lower_reference_tracking_error_{0.0};
  std::array<double, kArmCount> arm_reference_tracking_error_by_arm_{
      0.0, 0.0};
  double reference_tracking_scale_{1.0};
  std::deque<ReferenceHistorySample> reference_history_;
  uint64_t reference_sequence_{0};
  ros::WallTime last_cycle_time_;
  uint32_t output_sequence_{0};
  uint32_t formal_output_sequence_{0};

  int robot_version_{63};
  int control_arm_index_{2};
  double solver_rate_hz_{500.0};
  double dt_{0.002};
  velocity_ik::RigidHandBandwidth rigid_bandwidth_;
  std::array<velocity_ik::CoherentHandFilterState, kArmCount> rigid_coherent_state_{};
  bool rigid_input_=false;
  std::string rigid_teleop_mode_{"absolute"};
  double rigid_joint_entry_speed_{1.8};
  double rigid_joint_entry_min_duration_{0.45};
  double rigid_joint_entry_max_duration_{1.65};
  double rigid_joint_entry_gain_{10.0};
  struct RigidArmJointEntryState {
    bool active{false};
    double elapsed{0.0};
    double tail_elapsed{0.0};
    double duration{0.60};
    Vector7d q_start{Vector7d::Zero()};
    Vector7d dq_start{Vector7d::Zero()};
    Vector7d q_goal{Vector7d::Zero()};
    Vector7d dq_goal_filt{Vector7d::Zero()};
  };
  struct RigidIncrementalArmClutch {
    bool anchored{false};
    bool ipc_offset_valid{false};
    double swivel_offset{0.0};
    double cumulative_travel{0.0};
    double motion_gate{0.0};
    double hold_elapsed_s{0.0};
    Eigen::Vector3d ipc_ctrl_offset{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond ipc_rot_offset{Eigen::Quaterniond::Identity()};
    Vector7d posture_anchor{Vector7d::Zero()};
  };
  std::array<RigidArmJointEntryState, kArmCount> rigid_arm_entry_{};
  std::array<bool, kArmCount> rigid_arm_handoff_active_{{false, false}};
  std::array<double, kArmCount> rigid_arm_handoff_elapsed_{{0.0, 0.0}};
  std::array<RigidIncrementalArmClutch, kArmCount> rigid_inc_clutch_{};
  std::array<bool, kArmCount> rigid_arm_was_held_{{true, true}};
  ros::Publisher rigid_anchor_pub_, rigid_limits_pub_, reachability_base_diag_pub_;
  Eigen::Vector4d rigid_torso_position_, rigid_torso_velocity_;
  Eigen::Vector4d rigid_torso_accel_ = Eigen::Vector4d::Zero();
  Eigen::Vector4d rigid_torso_ff_smooth_ = Eigen::Vector4d::Zero();
  double rigid_torso_sag_vel_slow_{0.0};
  double rigid_torso_sag_brake_scale_{1.0};
  std::array<double, 4> rigid_torso_notch_p_{{0.0, 0.0, 0.0, 0.0}};
  std::array<double, 4> rigid_torso_notch_v_{{0.0, 0.0, 0.0, 0.0}};
  bool rigid_torso_notch_valid_{false};
  double rigid_torso_yaw_activity_{0.0};
  double rigid_torso_yaw_vel_slow_{0.0};
  double rigid_torso_yaw_vel_coh_{0.0};
  double rigid_torso_yaw_brake_scale_{1.0};
  double rigid_torso_activity_ = 0.0;
  double waist_lag_corot_yaw_ = 0.0;
  double hand_corot_shaper_yaw_ = 0.0;
  bool hand_corot_shaper_yaw_valid_ = false;
  std::array<double, 2> hand_corot_blend_{{0.0, 0.0}};
  bool rigid_torso_shaper_valid_=false;
  std::array<bool,2> rigid_shaper_held_{{true, true}};

  // Demand-driven 21-DOF reachability base assist state
  bool reachability_base_enabled_{false};
  std::string reachability_ee_type_{"qiangnao"};
  Eigen::Vector3d reachability_base_qp_vel_limit_{0.30, 0.25, 0.45};
  Eigen::Vector3d reachability_base_qp_accel_limit_{0.45, 0.40, 0.70};
  double reachability_base_weight_relocation_{160.0};
  double reachability_base_weight_manual_{200.0};
  double reachability_torso_x_weight_scale_relocating_{0.15};
  double reachability_guide_nullspace_weight_{0.04};
  double reachability_replan_period_s_{0.020};
  double reachability_odom_blend_alpha_{0.18};
  bool reachability_hmd_gate_enabled_{true};
  double hmd_bend_pitch_trigger_rad_{0.175};
  double hmd_bend_pitch_release_rad_{0.105};
  double hmd_crouch_z_trigger_m_{-0.070};
  double hmd_crouch_z_release_m_{-0.040};
  double hmd_low_pick_hand_z_m_{0.48};
  double hmd_low_pick_pitch_trigger_rad_{0.095};
  double hmd_low_pick_crouch_z_m_{-0.035};
  double hmd_codir_xy_trigger_m_{0.090};
  double hmd_codir_xy_release_m_{0.050};
  double hmd_yaw_cascade_trigger_rad_{0.49};
  double hmd_yaw_cascade_release_rad_{0.31};
  double max_auto_assist_radius_xy_m_{0.50};
  double max_auto_assist_yaw_rad_{0.65};
  double live_saturation_pos_err_m_{0.030};
  Eigen::Vector3d auto_assist_origin_base_{Eigen::Vector3d::Zero()};
  bool auto_assist_origin_initialized_{false};
  double hmd_yaw_origin_{0.0};
  bool hmd_yaw_origin_initialized_{false};
  bool hmd_yaw_ever_turned_{false};
  Eigen::Vector2d hmd_rest_xy_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d foot_origin_base_xy_{Eigen::Vector2d::Zero()};
  bool hmd_rest_xy_initialized_{false};
  Eigen::Vector2d hmd_still_ref_xy_{Eigen::Vector2d::Zero()};
  int hmd_still_ticks_{0};
  int hmd_post_reloc_stop_ticks_{0};
  bool hmd_post_reloc_pending_{false};
  // Continuous 500 Hz URR footprint parameters & runtime state
  bool cont_footprint_enabled_{true};
  double cont_xy_deadzone_m_{0.11};
  double cont_xy_walk_deadzone_m_{0.20};
  double cont_xy_release_m_{0.020};
  double cont_xy_ramp_width_m_{0.10};
  double cont_xy_kp_{3.5};
  double cont_xy_ff_gain_{0.96};
  double cont_xy_coast_lead_s_{0.085};
  double cont_yaw_deadzone_rad_{0.58};
  double cont_yaw_release_rad_{0.15};
  double cont_yaw_ramp_width_rad_{0.24};
  double cont_yaw_turn_intent_rad_{0.24};
  double cont_yaw_kp_{2.00};
  double cont_yaw_ff_gain_{0.72};
  double cont_yaw_coast_lead_s_{0.195};
  double cont_walk_yaw_align_deadzone_rad_{0.28};
  double cont_low_squat_start_hand_z_m_{0.68};
  double cont_low_retreat_hand_z_m_{0.54};
  double cont_low_retreat_standoff_near_m_{0.42};
  double cont_low_retreat_standoff_low_m_{0.49};
  double cont_low_retreat_goal_margin_m_{0.10};
  double cont_low_approach_enter_m_{0.82};
  double cont_low_approach_goal_m_{0.74};
  double cont_low_retreat_deadband_m_{0.015};
  double cont_low_retreat_kp_{2.3};
  double cont_standup_reanchor_guard_s_{0.75};
  double cont_vel_filter_tau_rise_s_{0.024};
  double cont_vel_filter_tau_fall_s_{0.018};
  double cont_hmd_vel_tau_s_{0.028};
  double cont_hmd_vel_stop_timeout_s_{0.045};
  double cont_hmd_vel_deadband_mps_{0.035};
  double cont_hmd_yaw_vel_deadband_rps_{0.090};
  std::string reachability_whole_body_mode_{"default"};
  bool cont_hand_comfort_enabled_{false};
  double cont_hand_comfort_x_min_m_{0.35};
  double cont_hand_comfort_x_max_m_{0.55};
  double cont_hand_comfort_y_half_m_{0.16};
  double cont_hand_comfort_enter_m_{0.035};
  double cont_hand_comfort_release_m_{0.010};
  double cont_hand_comfort_elbow_j4_rad_{-0.58};
  double cont_hand_comfort_ff_gain_{0.55};
  double cont_hand_comfort_kp_{3.1};
  bool cont_hand_yaw_comfort_enabled_{false};
  double cont_hand_yaw_bearing_deadzone_rad_{0.22};
  double cont_hand_yaw_bearing_gain_{0.70};
  double cont_hand_yaw_bearing_max_rad_{0.35};
  bool cont_hand_squat_synergy_enabled_{false};
  double cont_hand_squat_min_dx_b_m_{0.30};
  double cont_hand_lean_assist_max_dx_m_{0.045};
  double cont_hand_lean_assist_max_pitch_rad_{0.14};
  bool cont_base_active_{false};
  bool cont_xy_engaged_{false};
  double cont_xy_enter_latched_m_{0.11};
  double cont_xy_blend_{0.0};
  int cont_xy_idle_ticks_{0};
  Eigen::Vector2d cont_xy_approach_dir_{Eigen::Vector2d::Zero()};
  bool cont_yaw_engaged_{false};
  double cont_yaw_blend_{0.0};
  int cont_yaw_idle_ticks_{0};
  double cont_yaw_approach_sign_{0.0};
  bool cont_low_retreat_active_{false};
  bool cont_low_retreat_latched_{false};
  bool cont_low_approach_latched_{false};
  bool hmd_was_bent_over_{false};
  double hmd_standup_guard_s_{0.0};
  bool cont_hand_xy_engaged_{false};
  double cont_hand_xy_blend_{0.0};
  int cont_hand_xy_idle_ticks_{0};
  Eigen::Vector2d cont_hand_xy_approach_dir_{Eigen::Vector2d::Zero()};
  double cont_hand_yaw_bias_filt_{0.0};
  double cont_hand_squat_blend_filt_{0.0};
  double cont_hand_lean_dx_filt_{0.0};
  double cont_hand_lean_pitch_filt_{0.0};
  double low_pick_floor_u_filt_{0.0};
  double low_pick_floor_u_vel_{0.0};
  bool last_tick_hand_comfort_dominated_xy_{false};
  Eigen::Vector3d cont_vel_body_filt_{Eigen::Vector3d::Zero()};
  bool hmd_vel_initialized_{false};
  Eigen::Vector2d hmd_vel_prev_xy_{Eigen::Vector2d::Zero()};
  double hmd_vel_prev_yaw_{0.0};
  Eigen::Vector2d hmd_vel_xy_filt_{Eigen::Vector2d::Zero()};
  double hmd_yaw_vel_filt_{0.0};
  double hmd_vel_elapsed_s_{0.0};
  double hmd_yaw_vel_elapsed_s_{0.0};
  bool last_tick_planner_dominated_xy_{false};
  Eigen::Vector2d prev_measured_base_xy_{Eigen::Vector2d::Zero()};
  bool prev_measured_base_xy_initialized_{false};
  std::array<double, kArmCount> last_live_sigma_min_{{0.0, 0.0}};
  bool last_hmd_gate_ok_{true};
  bool last_bend_pick_ok_{false};
  bool last_codir_reach_ok_{false};
  bool last_yaw_cascade_ok_{false};
  int live_saturation_stall_cycles_{0};
  bool last_live_limit_saturated_{false};
  bool clearance_barrier_enabled_{true};
  double clearance_barrier_activation_m_{0.045};
  double clearance_barrier_safe_m_{0.015};
  double clearance_barrier_alpha_{6.0};
  double clearance_barrier_slack_weight_{20000.0};
  double clearance_payload_mass_kg_{0.0};

  velocity_ik::PlannerConfig reachability_planner_cfg_;
  velocity_ik::BaseReachabilityPlanner reachability_planner_;
  velocity_ik::LinkClearanceModel rt_clearance_model_;

  std::array<double, kArmCount> last_rt_arm_clearance_m_{
      {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()}};

  mutable std::mutex reachability_mutex_;
  std::condition_variable reachability_cv_;
  std::thread reachability_worker_;
  bool reachability_worker_running_{false};
  bool reachability_has_pending_query_{false};
  velocity_ik::PlannerQuery reachability_pending_query_;
  velocity_ik::PlannerResult reachability_latest_result_;
  double reachability_latest_result_ns_{0.0};
  velocity_ik::PlannerResult reachability_last_consumed_result_;
  uint64_t reachability_query_seq_{0};
  uint64_t reachability_last_realign_seq_{0};
  uint64_t reachability_offline_plan_tick_{0};
  uint64_t reachability_last_counted_query_seq_{0};
  int reachability_relocate_confirm_count_{0};
  double reachability_last_plan_submit_ns_{0.0};
  bool reachability_relocating_{false};
  bool reachability_has_prev_goal_{false};
  Eigen::Vector3d reachability_prev_goal_base_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d active_base_pose_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d last_base_vel_for_hands_{Eigen::Vector3d::Zero()};
  bool active_base_pose_initialized_{false};
  int base_standstill_cycles_{0};
  bool base_needs_standstill_sync_{false};
  std::string target_topic_;
  std::string robot_state_topic_;
  std::string base_state_topic_{"/odom"};
  std::string world_frame_name_{"odom"};
  std::string session_frame_name_{"ik_session_base"};
  bool strict_base_state_frame_{true};
  bool allow_legacy_base_link_session_frame_{true};
  int sensor_arm_start_index_{-1};
  std::string mode_topic_;
  std::string output_prefix_;
  std::string formal_reference_topic_{"/whole_body_velocity_ik/reference"};
  bool enable_takeover_{false};
  bool require_external_arm_mode_{false};
  int required_arm_mode_{2};
  bool strict_target_frame_{true};
  TrackingSourceMode tracking_source_mode_{TrackingSourceMode::kController};
  std::string tracking_source_mode_name_{"controller"};
  bool publish_input_debug_{false};
  FeasibilityMode feasibility_mode_{FeasibilityMode::kActive};
  std::string feasibility_mode_name_{"active"};
  double nominal_arm_reach_{0.70937088};
  double selected_reach_reserve_{0.03};
  double workspace_projection_smoothing_{0.005};
  std::array<double, 3> feasibility_reach_reserve_candidates_{
      0.03, 0.04, 0.05};
  double feasibility_characteristic_length_{0.30};
  double feasibility_singularity_approach_threshold_{0.035};
  double feasibility_singularity_escape_threshold_{0.015};
  bool enable_singularity_escape_constraints_{true};
  double translation_singularity_activation_sigma_{0.060};
  double translation_singularity_safe_sigma_{0.035};
  double translation_singularity_escape_sigma_{0.015};
  double translation_singularity_gain_{3.0};
  double singularity_gradient_step_{0.002};
  double singularity_gradient_min_norm_{0.001};
  double natural_escape_speed_{0.40};
  double feasibility_joint_limit_approach_ratio_{0.15};
  double feasibility_joint_limit_escape_ratio_{0.05};
  double feasibility_escape_lookahead_{0.02};
  double feasibility_escape_joint_margin_weight_{0.05};
  double joint_limit_barrier_weight_{0.40};
  double joint_limit_barrier_gain_{0.80};
  double joint_safe_range_ratio_default_{0.80};
  double lower_body_safe_range_ratio_default_{0.60};
  bool use_legacy_shoulder_pitch_cap_{false};
  double legacy_shoulder_pitch_upper_{0.3};
  double duplicate_position_epsilon_{1.0e-10};
  double duplicate_orientation_epsilon_{1.0e-10};
  std::string left_controlled_frame_{"left_teleop_tcp"};
  std::string right_controlled_frame_{"right_teleop_tcp"};
  std::string body_tracking_frame_name_{"quest_tracking_robot_axes"};
  Eigen::Vector3d left_tcp_translation_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d right_tcp_translation_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d left_tcp_rpy_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d right_tcp_rpy_{Eigen::Vector3d::Zero()};
  double target_timeout_{0.12};
  double robot_state_timeout_{0.10};
  double base_state_timeout_{0.10};
  double base_position_jump_threshold_{0.20};
  double base_yaw_jump_threshold_{0.35};
  double base_session_x_half_range_{0.30};
  double base_session_y_half_range_{0.30};
  double base_session_yaw_half_range_{0.35};
  double base_tracking_translation_limit_{0.15};
  double base_tracking_yaw_limit_{0.20};
  double ff_filter_time_constant_{0.030};
  double ff_decay_time_constant_{0.050};
  double ff_hold_time_{0.025};
  bool enable_body_mirroring_{true};
  bool torso_control_requested_{false};
  bool torso_position_hold_requested_{false};
  bool enable_base_motion_{false};
  bool enable_root_translation_intent_{true};
  bool enable_root_yaw_intent_{false};
  double root_translation_deadband_{0.035};
  double root_translation_full_distance_{0.10};
  double root_translation_coherence_start_{0.03};
  double root_translation_coherence_full_{0.12};
  double root_translation_active_confidence_{0.20};
  double root_translation_release_error_{0.01};
  double root_translation_gain_{1.0};
  double torso_forward_gain_{0.50};
  double torso_height_gain_{0.50};
  double torso_pitch_gain_{0.75};
  double torso_yaw_gain_{0.7};
  Eigen::Vector3d torso_tracking_gain_{4.0, 5.0, 8.0};
  double torso_intent_weight_{5.0};
  double base_intent_gain_{2.0};
  double base_intent_weight_{5.0};
  double body_torso_deadband_{0.015};
  double body_torso_full_error_{0.15};
  double hand_position_gain_{4.0};
  double hand_orientation_gain_{6.0};
  double elbow_position_gain_{5.0};
  double hand_position_weight_{12.0};
  double hand_orientation_weight_{6.0};
  double elbow_position_weight_{0.15};
  bool optical_left_elbow_enabled_{false};
  double optical_left_elbow_weight_{.15};
  bool optical_right_elbow_enabled_{false};
  double optical_right_elbow_weight_{.15};
  double posture_weight_{0.010};
  double posture_gain_{0.20};
  double lower_body_posture_weight_{0.25};
  double lower_body_recruited_posture_weight_{0.05};
  double lower_body_posture_gain_{0.20};
  double primary_regularization_weight_{0.010};
  double primary_regularization_max_weight_{0.10};
  double lower_body_primary_regularization_weight_{1.0};
  double lower_body_recruited_regularization_weight_{0.010};
  double base_primary_regularization_weight_{1.0};
  double base_recruited_regularization_weight_{0.10};
  double nullspace_residual_tolerance_{1.0e-8};
  double global_nullspace_relative_tolerance_{1.0e-6};
  double secondary_correction_regularization_{1.0e-6};
  double base_damping_{1.0e-4};
  double singularity_damping_{0.12};
  double singularity_soft_threshold_{0.10};
  double singularity_hard_threshold_{0.025};
  bool enable_continuous_recruitment_{true};
  double geometric_probe_speed_{0.10};
  double recruitment_reach_start_distance_{0.60937088};
  double recruitment_reach_full_distance_{0.67937088};
  double recruitment_singularity_start_{0.035};
  double recruitment_singularity_full_{0.015};
  double recruitment_joint_margin_start_{0.25};
  double recruitment_joint_margin_full_{0.05};
  double lower_body_recruitment_rise_rate_{2.0};
  double lower_body_recruitment_fall_rate_{0.50};
  double base_recruitment_rise_rate_{1.0};
  double base_recruitment_fall_rate_{1.0};
  double base_admission_dwell_time_{0.40};
  double base_admission_on_threshold_{0.10};
  double base_admission_off_threshold_{0.03};
  std::array<double, kLowerBodyDof> lower_joint_stage_start_{
      0.90, 0.72, 0.48, 0.25};
  std::array<double, kLowerBodyDof> lower_joint_stage_full_{
      1.00, 0.94, 0.78, 0.55};
  std::array<double, kLowerBodyDof> lower_joint_effort_multiplier_{
      6.0, 3.0, 2.0, 1.0};
  bool has_rigid_torso_velocity_penalty_flexible_{false};
  bool has_rigid_torso_velocity_penalty_stable_{false};
  bool decouple_waist_from_hands_{false};
  std::array<double, kLowerBodyDof> rigid_torso_velocity_penalty_flexible_{
      6.0, 4.0, 2.5, 1.5};
  std::array<double, kLowerBodyDof> rigid_torso_velocity_penalty_stable_{
      30.0, 20.0, 14.0, 10.0};
  std::array<double, kLowerBodyDof> lower_joint_cost_velocity_scale_{1.0, 1.0, 1.0, 1.0};
  std::array<double, kLowerBodyDof> preparation_lower_position_requested_{0.0, 0.0, 0.0, 0.0};
  // Relative to FK of the configured low ready pose, never the calibration
  // center or a moving measured pose. These are simulation workspace bounds.
  std::array<double, 4> torso_workspace_lower_offset_{-0.18, -0.22, -M_PI/6.0, -M_PI/2.0};
  std::array<double, 4> torso_workspace_upper_offset_{0.40, 0.34, 5.0*M_PI/18.0, M_PI/2.0};
  std::array<double, 4> torso_workspace_lower_{};
  std::array<double, 4> torso_workspace_upper_{};
  std::string waist_limit_profile_{"standard"};
  double bow_manifold_max_knee_rad_{0.60};
  double bow_manifold_knee_pitch_ratio_{0.58};
  bool has_lower_joint_position_lower_override_{false};
  bool has_lower_joint_position_upper_override_{false};
  std::array<double, kLowerBodyDof> lower_joint_position_lower_override_{0.0, 0.0, 0.0, 0.0};
  std::array<double, kLowerBodyDof> lower_joint_position_upper_override_{0.0, 0.0, 0.0, 0.0};
  std::array<double, kLowerBodyDof> lower_joint_velocity_cap_{
      0.30, 0.45, 0.80, 2.00};
  std::array<double, kLowerBodyDof> lower_joint_acceleration_cap_{
      1.00, 1.50, 3.00, 8.00};
  double lower_directional_effectiveness_start_{0.02};
  double lower_directional_effectiveness_full_{0.15};
  double preparation_gain_{2.0};
  double preparation_arm_velocity_limit_{0.60};
  double preparation_position_tolerance_{0.025};
  double preparation_measured_position_tolerance_{0.060};
  double preparation_lower_position_tolerance_{0.008};
  double preparation_lower_measured_position_tolerance_{0.015};
  double preparation_velocity_tolerance_{0.030};
  int preparation_settle_cycles_required_{25};
  int preparation_settle_cycles_{0};
  double cascade_lower_residual_start_{0.015};
  double cascade_lower_residual_full_{0.060};
  double cascade_base_residual_start_{0.020};
  double cascade_base_residual_full_{0.080};
  double cascade_base_tracking_error_start_{0.040};
  double cascade_base_tracking_error_full_{0.100};
  double hand_position_cutoff_hz_{4.},hand_orientation_cutoff_hz_{3.};
  int hand_position_filter_order_{3};
  int hand_orientation_filter_order_{3};
  double optical_hand_position_cutoff_hz_{3.},optical_hand_orientation_cutoff_hz_{2.};
  bool optical_hand_bounded_reference_enabled_{false};
  bool optical_adaptive_enabled_{false},last_optical_shaper_source_{false};
  double optical_adaptive_position_max_hz_{3.5},optical_adaptive_orientation_max_hz_{2.5};
  double optical_linear_speed_limit_{.6}, optical_linear_acceleration_limit_{3.};
  double optical_angular_speed_limit_{2.}, optical_angular_acceleration_limit_{8.};
  double torso_reference_frequency_{1.2};
  std::array<velocity_ik::ContinuousVector,kArmCount> hand_reference_, elbow_reference_;
  std::array<velocity_ik::ContinuousRotation,kArmCount> hand_rotation_reference_;
  velocity_ik::ContinuousVector torso_reference_;
  double lower_body_return_start_{0.015};
  double lower_body_return_full_{0.10};
  double minimum_translation_progress_ratio_{0.02};
  double cascade_stage_dwell_time_{0.35};
  double cascade_stage_admission_threshold_{0.15};
  double cascade_stage_release_dwell_time_{0.50};
  double cascade_stage_release_threshold_{0.05};
  double cascade_minimum_active_recruitment_{0.20};
  double cascade_directional_skip_threshold_{0.01};
  double arm_reference_tracking_hard_limit_{0.30};
  double lower_reference_tracking_hard_limit_{0.20};
  double reference_tracking_fault_dwell_{0.10};
  double reference_tracking_delay_compensation_{0.025};
  double reference_tracking_delay_window_{0.035};
  double arm_reference_tracking_qp_limit_{0.12};
  double lower_reference_tracking_qp_limit_{0.08};
  double reference_tracking_recovery_arm_limit_{0.08};
  double reference_tracking_recovery_lower_limit_{0.05};
  double reference_tracking_recovery_dwell_{0.40};
  double orientation_tracking_full_error_{0.06};
  double orientation_tracking_zero_error_{0.16};
  double orientation_joint_margin_zero_{0.02};
  double orientation_joint_margin_full_{0.15};
  double position_limit_margin_{0.01};
  double boundary_brake_guard_{0.02};
  double armBoundaryExecutionDelay(int arm_joint) const {
    if (arm_joint < 0) return 0.0;
    if (arm_joint < 4) return arm_boundary_execution_delay_proximal_;
    if (arm_joint == 4) return arm_boundary_execution_delay_wrist_;
    return arm_boundary_execution_delay_wrist_j67_;
  }
  double arm_boundary_execution_delay_proximal_{0.020};
  double arm_boundary_execution_delay_wrist_{0.045};
  double arm_boundary_execution_delay_wrist_j67_{0.045};
  double emergency_acceleration_scale_{2.0};
  double candidate_timeout_{0.0045};
  int max_candidate_reference_lag_cycles_{2};
  bool automatic_hold_enabled_{true};
  bool arm_closed_loop_leash_enabled_{true};
  int max_candidate_hold_cycles_{3};
  double hold_velocity_threshold_{1.0e-3};
  double hold_acceleration_threshold_{2.0e-2};

  int qp_max_working_set_recalculations_{80};
  double formal_reference_mirror_rate_hz_{100.0};
  int formal_reference_mirror_stride_{5};
  bool diagnostic_publish_due_{false};
  double diagnostic_rate_hz_{100.0};
  int diagnostic_stride_{5};
  ros::Subscriber controller_target_qpos_sub_;
  mutable std::mutex controller_hold_q_mutex_;
  Eigen::Matrix<double, (kLowerBodyDof + kDualArmDof), 1> controller_hold_q_{Eigen::Matrix<double, (kLowerBodyDof + kDualArmDof), 1>::Zero()};
  int64_t controller_hold_q_ns_{0};
  bool controller_hold_q_valid_{false};
  uint64_t formal_write_failures_{0};
  std::atomic<uint64_t> diagnostic_tick_{0};
  kuavo_reference_shm::Payload formal_payload_template_{};
  velocity_ik::LazyAsyncPodDiagnostics<kuavo_reference_shm::Payload, 16> formal_mirror_;
};

#ifndef VELOCITY_IK_OFFLINE_TEST
int main(int argc, char** argv) {
  ros::init(argc, argv, "absolute_velocity_ik_shadow");
  try {
    PinocchioVelocityIk node;
    node.run();
  } catch (const std::exception& error) {
    ROS_FATAL("[VelocityIkShadow] startup failed: %s", error.what());
    // A constructor failure can happen before rosout establishes its
    // connection.  Keep the same reason visible in roslaunch's screen output.
    std::cerr << "[VelocityIkShadow] startup failed: " << error.what()
              << std::endl;
    return 1;
  }
  return 0;
}
#endif
