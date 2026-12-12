/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ******************************************************************************/

#include <pinocchio/fwd.hpp>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <ros/package.h>
#include <tf/tf.h>
#include <urdf/model.h>
#include <kdl_parser/kdl_parser.hpp>

#include <geometry_msgs/PoseArray.h>
#include <visualization_msgs/MarkerArray.h>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/LoadStdVectorOfPair.h>
#include <ocs2_ros_interfaces/common/RosMsgHelpers.h>

#include <humanoid_wheel_interface/AccessHelperFunctions.h>
#include <humanoid_wheel_interface/FactoryFunctions.h>
#include <humanoid_wheel_interface/ManipulatorModelInfo.h>
#include <humanoid_wheel_interface/HumanoidWheelInterface.h>
#include <humanoid_wheel_interface_ros/MobileManipulatorDummyVisualization.h>

#include <algorithm>
#include <array>

namespace ocs2 {
namespace mobile_manipulator {
static const double baseHeightOffset = 0.0;

// 与 200062 MuJoCo XML 的闭环夹爪平衡姿态保持一致。
static std::array<double, 5> getClawLinkageAngles(double commandAngle) {
  static const double kJointAngles[5][5] = {
      { 0.000000,  0.000000,  0.000000, 0.000000,  0.000000},
      {-0.109209, -0.101740, -0.092681, 0.121829, -0.413562},
      {-0.145684, -0.128299, -0.112237, 0.170645, -0.521204},
      {-0.174150, -0.146919, -0.125623, 0.209873, -0.599041},
      {-0.198813, -0.161801, -0.136211, 0.244441, -0.663050},
  };
  constexpr double kNominalOpenAngle = -0.6981317008;
  const double openness = std::max(0.0, std::min(1.0, commandAngle / kNominalOpenAngle));
  const double tablePosition = openness * 4.0;
  const size_t lower = std::min(static_cast<size_t>(tablePosition), static_cast<size_t>(3));
  const double alpha = tablePosition - static_cast<double>(lower);

  std::array<double, 5> result{};
  for (size_t i = 0; i < result.size(); ++i) {
    result[i] = kJointAngles[lower][i] + alpha * (kJointAngles[lower + 1][i] - kJointAngles[lower][i]);
  }
  return result;
}

static const std::array<const char*, 5> kLeftFrontClawJoints200062 = {
    "l_f_bar_1_joint", "l_f_bar_2_joint", "l_f_bar_3_joint", "l_f_finger_joint", "l_f_bar_4_joint"};
static const std::array<const char*, 5> kLeftBackClawJoints200062 = {
    "l_b_bar_1_joint", "l_b_bar_2_joint", "l_b_bar_3_joint", "l_b_finger_joint", "l_b_bar_4_joint"};
static const std::array<const char*, 5> kRightFrontClawJoints200062 = {
    "r_f_bar_1_joint", "r_f_bar_2_joint", "r_f_bar_3_joint", "r_f_finger_joint", "r_f_bar_4_joint"};
static const std::array<const char*, 5> kRightBackClawJoints200062 = {
    "r_b_bar_1_joint", "r_b_bar_2_joint", "r_b_bar_3_joint", "r_b_finger_joint", "r_b_bar_4_joint"};
/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
template <typename It>
void assignHeader(It firstIt, It lastIt, const std_msgs::Header& header) {
  for (; firstIt != lastIt; ++firstIt) {
    firstIt->header = header;
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
template <typename It>
void assignIncreasingId(It firstIt, It lastIt, int startId = 0) {
  for (; firstIt != lastIt; ++firstIt) {
    firstIt->id = startId++;
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
bool MobileManipulatorDummyVisualization::loadUrdfModelFromXmlOrFile(
    const std::string& preferredUrdfFile,
    const std::function<bool(const std::string&, std::string&)>& getStringParam,
    const std::vector<std::string>& requiredJoints,
    urdf::Model& model,
    std::string& resolvedUrdfFile,
    std::string& loadedSource) {
  auto findMissingJoints = [](const urdf::Model& urdfModel, const std::vector<std::string>& joints) {
    std::vector<std::string> missing;
    for (const auto& jointName : joints) {
      if (!urdfModel.getJoint(jointName)) {
        missing.push_back(jointName);
      }
    }
    return missing;
  };

  auto formatMissingJoints = [](const std::vector<std::string>& missing) {
    std::string joined;
    constexpr size_t kMaxListed = 5;
    const size_t count = std::min(missing.size(), kMaxListed);
    for (size_t i = 0; i < count; ++i) {
      if (i > 0) {
        joined += ", ";
      }
      joined += missing[i];
    }
    if (missing.size() > kMaxListed) {
      joined += ", ...";
    }
    return joined;
  };

  resolvedUrdfFile = preferredUrdfFile;
  if (resolvedUrdfFile.empty() && getStringParam) {
    if (!getStringParam("/urdfFile", resolvedUrdfFile)) {
      getStringParam("urdfFile", resolvedUrdfFile);
    }
  }

  urdf::Model fallbackModel;
  std::string fallbackSource;
  std::vector<std::string> fallbackMissing;
  bool hasFallback = false;

  auto tryAcceptCandidate = [&](const urdf::Model& candidate, const std::string& source) {
    const auto missing = findMissingJoints(candidate, requiredJoints);
    if (missing.empty()) {
      model = candidate;
      loadedSource = source;
      ROS_INFO("[MobileManipulatorVisualization] Loaded URDF for TF publisher from %s (model: %s)",
               loadedSource.c_str(), model.getName().c_str());
      return true;
    }
    ROS_WARN("[MobileManipulatorVisualization] URDF from %s is missing %zu required model joint(s) (%s)",
             source.c_str(), missing.size(), formatMissingJoints(missing).c_str());
    if (!hasFallback) {
      fallbackModel = candidate;
      fallbackSource = source;
      fallbackMissing = missing;
      hasFallback = true;
    }
    return false;
  };

  if (!resolvedUrdfFile.empty()) {
    urdf::Model fileModel;
    if (fileModel.initFile(resolvedUrdfFile)) {
      if (tryAcceptCandidate(fileModel, "file:" + resolvedUrdfFile)) {
        return true;
      }
    } else {
      ROS_WARN("[MobileManipulatorVisualization] Failed to load URDF from file '%s', falling back to ROS param.",
               resolvedUrdfFile.c_str());
    }
  }

  if (getStringParam) {
    for (const char* paramName : {"humanoid_description", "robot_description"}) {
      std::string urdfXml;
      if (getStringParam(paramName, urdfXml) && !urdfXml.empty()) {
        urdf::Model paramModel;
        if (paramModel.initString(urdfXml)) {
          if (tryAcceptCandidate(paramModel, std::string("param:") + paramName)) {
            return true;
          }
        }
      }
    }
  }

  if (hasFallback) {
    model = fallbackModel;
    loadedSource = fallbackSource;
    ROS_ERROR("[MobileManipulatorVisualization] Using incomplete URDF from %s (missing %zu required joint(s): %s); TF chain may be broken.",
              loadedSource.c_str(), fallbackMissing.size(), formatMissingJoints(fallbackMissing).c_str());
    return true;
  }

  loadedSource.clear();
  ROS_ERROR("[MobileManipulatorVisualization] URDF model load was NOT successful (tried file '%s', humanoid_description, robot_description)",
            resolvedUrdfFile.c_str());
  return false;
}

bool MobileManipulatorDummyVisualization::loadUrdfModel(const ros::NodeHandle& nodeHandle,
                                                        const std::string& preferredUrdfFile,
                                                        const std::vector<std::string>& requiredJoints,
                                                        urdf::Model& model,
                                                        std::string& resolvedUrdfFile,
                                                        std::string& loadedSource) {
  auto rosParamGetter = [&nodeHandle](const std::string& name, std::string& out) -> bool {
    if (!name.empty() && name[0] == '/') {
      return nodeHandle.getParam(name, out);
    }
    std::string fullParam;
    if (nodeHandle.searchParam(name, fullParam)) {
      return nodeHandle.getParam(fullParam, out);
    }
    return nodeHandle.getParam(name, out);
  };
  return loadUrdfModelFromXmlOrFile(preferredUrdfFile, rosParamGetter, requiredJoints, model, resolvedUrdfFile, loadedSource);
}

void MobileManipulatorDummyVisualization::launchVisualizerNode(ros::NodeHandle& nodeHandle) {
  // load a kdl-tree from the authoritative local urdf file (falling back to ROS params only if needed)
  // and initialize the robot state publisher
  urdf::Model model;
  std::string urdfFile;
  std::string loadedUrdfSource;
  if (!loadUrdfModel(nodeHandle, urdfFile_, modelInfo_.dofNames, model, urdfFile, loadedUrdfSource)) {
    ROS_ERROR("URDF model load was NOT successful");
  }
  const auto leftBar4Joint = model.getJoint("l_f_bar_4_joint");
  useArticulatedClawKinematics_ = leftBar4Joint && leftBar4Joint->type == urdf::Joint::REVOLUTE;
  // 缓存 URDF 模型,后续在向 robot_state_publisher 写入夹爪/灵巧手关节前用作存在性守卫,
  // 避免在 URDF 不含相应关节的机型(如 62/200062)上刷出 "not found in URDF" 警告。
  urdfModel_ = model;
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    ROS_ERROR("Failed to extract kdl tree from xml robot description");
  }

  robotStatePublisherPtr_.reset(new robot_state_publisher::RobotStatePublisher(tree));
  robotStatePublisherPtr_->publishFixedTransforms(true);

  // 初始化头部关节
  head_joint_names_ = {"zhead_1_joint", "zhead_2_joint"};
  head_joint_positions_ = {0.0, 0.0};

  // 夹爪订阅和发布
  clawCmdSubscriber_ = nodeHandle.subscribe<kuavo_msgs::lejuClawCommand>(
      "/leju_claw_command", 1, &MobileManipulatorDummyVisualization::lejuClawCmdCallback, this);

  // 真机不补发假 /leju_claw_state：真机由 hardware_node 发布真实反馈（标定行程百分比 +
  // 真实状态机），此处补发会把指令弧度当成 kReached 混进同一话题，造成 bag 里两套口径
  // 并存并让上层提前误判到位。与双足侧 HumanoidVisualizer 的 isReal 守卫保持一致：
  // 优先读 /is_real（humanoidController 设置），回退 /real（轮臂 launch 设置）。
  bool is_real_env = false;
  if (!ros::param::getCached("/is_real", is_real_env)) {
    if (!ros::param::getCached("/real", is_real_env)) {
      ROS_WARN_ONCE("[leju_claw_state] 未找到 /is_real 或 /real，按仿真处理（会补发 state）");
      is_real_env = false;
    }
  }
  if (!is_real_env) {
    // 仅仿真/回放路径 advertise 并补发，供 rosbag 录制
    lejuClawStatePub_ = nodeHandle.advertise<kuavo_msgs::lejuClawState>("/leju_claw_state", 10);
  }

  // 灵巧手订阅
  dexhand_joint_names_ = {"l_thumbCMC", "l_thumbMCP", "l_indexMCP", "l_indexPIP", "l_middleMCP",
                           "l_middlePIP", "l_ringMCP", "l_ringPIP", "l_littleMCP", "l_littlePIP",
                           "r_thumbCMC", "r_thumbMCP", "r_indexMCP", "r_indexPIP", "r_middleMCP",
                           "r_middlePIP", "r_ringMCP", "r_ringPIP", "r_littleMCP", "r_littlePIP"};
  dexhand_joint_positions_ = std::vector<double>(dexhand_joint_names_.size(), 0.0);
  dexhandStateSubscriber_ = nodeHandle.subscribe<sensor_msgs::JointState>(
      "/dexhand/state", 10, &MobileManipulatorDummyVisualization::dexhandStateCallback, this);

  // heiman (黑漫 SG100) 五指灵巧手：关节名顺序与 SG100HandCommand msg 的 11 维一致
  heiman_joint_names_ = {"l_thumb_j1", "l_thumb_j2", "l_thumb_j3",
                         "l_index_j1", "l_index_j2", "l_index_j3",
                         "l_middle_j1", "l_middle_j2",
                         "l_little_j1", "l_little_j2", "l_little_j3",
                         "r_thumb_j1", "r_thumb_j2", "r_thumb_j3",
                         "r_index_j1", "r_index_j2", "r_index_j3",
                         "r_middle_j1", "r_middle_j2",
                         "r_little_j1", "r_little_j2", "r_little_j3"};
  heiman_joint_positions_ = std::vector<double>(heiman_joint_names_.size(), 0.0);
  heimanStateSubscriber_ = nodeHandle.subscribe<kuavo_msgs::SG100HandState>(
      "/sg100_hand_state", 10, &MobileManipulatorDummyVisualization::heimanStateCallback, this);

  stateOptimizedPublisher_ = nodeHandle.advertise<visualization_msgs::MarkerArray>("/mobile_manipulator/optimizedStateTrajectory", 1);
  stateOptimizedPosePublisher_ = nodeHandle.advertise<geometry_msgs::PoseArray>("/mobile_manipulator/optimizedPoseTrajectory", 1);

  // 末端完整位姿轨迹发布器（PoseArray，仅用作 rosbag 记录）
  // optimizedEePosePublishers_.resize(modelInfo_.eeFrames.size());
  // for (size_t i = 0; i < modelInfo_.eeFrames.size(); ++i) {
  //   optimizedEePosePublishers_[i] = nodeHandle.advertise<geometry_msgs::PoseArray>(
  //       "/mobile_manipulator/optimized_ee_pose_trajectory/" + modelInfo_.eeFrames[i], 1);
  // }

  // // 末端预测轨迹最终点 TF frame 名称（保持与 URDF eeFrames 名一一对应，保证唯一）
  // eePredictedFrameNames_.resize(modelInfo_.eeFrames.size());
  // for (size_t i = 0; i < modelInfo_.eeFrames.size(); ++i) {
  //   eePredictedFrameNames_[i] = "ee_predicted_" + modelInfo_.eeFrames[i];
  // }
  // Get ROS parameter
  std::string taskFile;
  if (urdfFile.empty()) {
    nodeHandle.getParam("/urdfFile", urdfFile);
  }
  nodeHandle.getParam("/taskFile", taskFile);
  // read manipulator type
  ManipulatorModelType modelType = mobile_manipulator::loadManipulatorType(taskFile, "model_information.manipulatorModelType");
  // read the joints to make fixed
  loadData::loadStdVector<std::string>(taskFile, "model_information.removeJoints", removeJointNames_, false);
  // read if self-collision checking active
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  bool activateSelfCollision = true;
  loadData::loadPtreeValue(pt, activateSelfCollision, "selfCollision.activate", true);
  // 订阅 /external_odom/active：当有外部 odom->base_link 发布时，该话题为 true，则不发布内部的 odom->base_link
  // 也可通过 /use_external_odom_tf 参数强制使用外部 odom
  nodeHandle.param("/use_external_odom_tf", use_external_odom_tf_, false);
  // 可视化发布节流频率（Hz）：/tf、目标轨迹、优化轨迹、自碰撞距离都跟随控制环发布，
  // 跨机会被多节点复制订阅(尤其 /tf)打满百兆链路。
  // 从 task.info 的 visualization.publishRate 读取；缺省 30Hz；<=0 表示不节流(跟随控制环)。
  double publishRate = 30.0;
  loadData::loadPtreeValue(pt, publishRate, "visualization.publishRate", true);
  if (publishRate > 0.0) {
    minPublishTimeDifference_ = 1.0 / publishRate;
  } else {
    minPublishTimeDifference_ = 0.0;  // <=0 表示不节流，置 0 使门控判断恒不生效
  }
  ROS_INFO("[MobileManipulatorVisualization] visualization publish rate: %.1f Hz (min interval %.4f s)", publishRate, minPublishTimeDifference_);
  external_odom_active_sub_ = nodeHandle.subscribe(
      "/external_odom/active", 1, &MobileManipulatorDummyVisualization::externalOdomActiveCallback, this);
  // create pinocchio interface
  PinocchioInterface pinocchioInterface(mobile_manipulator::createPinocchioInterface(urdfFile, modelType, removeJointNames_));
  // activate markers for self-collision visualization
  if (activateSelfCollision) {
    std::vector<std::pair<size_t, size_t>> collisionObjectPairs;
    loadData::loadStdVectorOfPair(taskFile, "selfCollision.collisionObjectPairs", collisionObjectPairs, true);
    PinocchioGeometryInterface geomInterface(pinocchioInterface, collisionObjectPairs);
    // set geometry visualization markers
    geometryVisualization_.reset(new GeometryInterfaceVisualization(std::move(pinocchioInterface), geomInterface, nodeHandle));
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::update(const SystemObservation& observation, const PrimalSolution& policy,
                                                 const CommandData& command) {
  // 可视化统一节流：/tf、目标轨迹、优化轨迹、自碰撞距离都是可视化数据，
  // 原本跟随 500Hz 控制环发布，跨机被多节点复制订阅打满百兆链路。
  // 未到节流周期直接 return，跳过本次所有可视化发布。
  const double now = observation.time;
  if (now - lastPublishTime_ >= 0.0 && now - lastPublishTime_ < minPublishTimeDifference_) {
    return;
  }
  lastPublishTime_ = now;

  const ros::Time timeStamp = ros::Time::now();

  publishObservation(timeStamp, observation);
  publishTargetTrajectories(timeStamp, command.mpcTargetTrajectories_);
  publishOptimizedTrajectory(timeStamp, policy);
  if (geometryVisualization_ != nullptr) {
    geometryVisualization_->publishDistances(observation.state);
  }
}

void MobileManipulatorDummyVisualization::update_obs(const SystemObservation& observation)
{
  const ros::Time timeStamp = ros::Time::now();

  publishObservation(timeStamp, observation);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::externalOdomActiveCallback(const std_msgs::BoolConstPtr& msg) {
  std::lock_guard<std::mutex> lock(external_odom_mutex_);
  use_external_odom_tf_ = msg->data;  // true: 外部发布中，停止内部发布；false: 恢复内部发布
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::publishObservation(const ros::Time& timeStamp, const SystemObservation& observation) {
  ros::spinOnce();  // 处理 /external_odom/active 回调
  bool use_external = false;
  {
    std::lock_guard<std::mutex> lock(external_odom_mutex_);
    use_external = use_external_odom_tf_;  // 由 /external_odom/active 或 /use_external_odom_tf 参数设置
  }
  // publish world -> base transform (odom -> base_link)
  // 当检测到外部 odom->base_link（/external_odom/active 为 true）时，不发布，由外部系统发布
  // std::cout << "use_external: " << use_external << std::endl;
  if (!use_external) {
  const auto r_world_base = getBasePosition(observation.state, modelInfo_);
  const Eigen::Quaternion<scalar_t> q_world_base = getBaseOrientation(observation.state, modelInfo_);

  geometry_msgs::TransformStamped base_tf;
  base_tf.header.stamp = timeStamp;
  base_tf.header.frame_id = "odom";
  base_tf.child_frame_id = modelInfo_.baseFrame;
  base_tf.transform.translation = ros_msg_helpers::getVectorMsg(r_world_base);
  base_tf.transform.translation.z += baseHeightOffset;
  base_tf.transform.rotation = ros_msg_helpers::getOrientationMsg(q_world_base);
  tfBroadcaster_.sendTransform(base_tf);
  }

  // publish joints transforms
  const auto j_arm = getArmJointAngles(observation.state, modelInfo_);
  std::map<std::string, scalar_t> jointPositions;
  for (size_t i = 0; i < modelInfo_.dofNames.size(); i++) {
    jointPositions[modelInfo_.dofNames[i]] = j_arm(i);
  }
  for (const auto& name : removeJointNames_) {
    jointPositions[name] = 0.0;
  }
  
  // 添加头部关节
  if (updateHeadJointPositions_) {
    for (size_t i = 0; i < head_joint_names_.size(); i++) {
      jointPositions[head_joint_names_[i]] = head_joint_positions_[i];
    }
  }

  // 添加夹爪关节 (200053/200062)
  // 仅向 jointPositions 写入 URDF 中实际存在的关节,避免 robot_state_publisher 输出
  // "Joint state with name: ... was received but not found in URDF" 警告。
  if (updateClawJointPositions_) {
    if (useArticulatedClawKinematics_) {
      auto insertLinkage = [&jointPositions](const std::array<const char*, 5>& names,
                                             const std::array<double, 5>& angles, double direction) {
        for (size_t i = 0; i < names.size(); ++i) {
          jointPositions[names[i]] = direction * angles[i];
        }
      };
      const auto leftAngles = getClawLinkageAngles(claw_joint_positions_[0]);
      const auto rightAngles = getClawLinkageAngles(claw_joint_positions_[1]);
      insertLinkage(kLeftFrontClawJoints200062, leftAngles, +1.0);
      insertLinkage(kLeftBackClawJoints200062, leftAngles, -1.0);
      insertLinkage(kRightFrontClawJoints200062, rightAngles, +1.0);
      insertLinkage(kRightBackClawJoints200062, rightAngles, -1.0);
    } else {
      static const char* kLeftClaw[] = {"l_f_bar_1_joint", "l_b_bar_1_joint", "l_f_bar_3_joint", "l_b_bar_3_joint"};
      static const double kLeftFactor[] = {+1.0, -1.0, +1.0, -1.0};
      static const char* kRightClaw[] = {"r_f_bar_1_joint", "r_b_bar_1_joint", "r_f_bar_3_joint", "r_b_bar_3_joint"};
      static const double kRightFactor[] = {+1.0, -1.0, +1.0, -1.0};
      for (int i = 0; i < 4; i++) {
        if (urdfModel_.getJoint(kLeftClaw[i]))
        {
          jointPositions[kLeftClaw[i]] = kLeftFactor[i] * claw_joint_positions_[0];
        }
        if (urdfModel_.getJoint(kRightClaw[i]))
        {
          jointPositions[kRightClaw[i]] = kRightFactor[i] * claw_joint_positions_[1];
        }
      }
    }

    // publish /leju_claw_state：仅仿真/回放路径补发（真机不 advertise，此分支不会进入）
    if (lejuClawStatePub_) {
      kuavo_msgs::lejuClawState claw_state_msg;
      claw_state_msg.header.stamp = timeStamp;
      claw_state_msg.header.frame_id = "leju_claw";
      claw_state_msg.data.name = {"left_claw", "right_claw"};
      // The public message uses opening percentage, while visualization stores radians.
      auto toPercent = [](double angle) {
        return std::max(0.0, std::min(100.0, (angle + 0.6981317008) / 0.6981317008 * 100.0));
      };
      claw_state_msg.data.position = {toPercent(claw_joint_positions_[0]), toPercent(claw_joint_positions_[1])};
      claw_state_msg.data.velocity.resize(2, 0.0);
      claw_state_msg.data.effort.resize(2, 0.0);
      claw_state_msg.state = {kuavo_msgs::lejuClawState::kReached, kuavo_msgs::lejuClawState::kReached};
      lejuClawStatePub_.publish(claw_state_msg);
    }
  }

  // 添加灵巧手关节 (300062)
  // 仅向 jointPositions 写入 URDF 中实际存在的关节,避免在 62/200062 等无灵巧手机型上
  // 收到 /dexhand/state 后向 robot_state_publisher 注入不存在的关节名而触发警告。
  if (updateDexhandJointPositions_) {
    for (size_t i = 0; i < dexhand_joint_names_.size(); i++) {
      const auto& name = dexhand_joint_names_[i];
      if (urdfModel_.getJoint(name)) {
        jointPositions[name] = dexhand_joint_positions_[i];
      }
    }
  }

  // heiman (黑漫 SG100) 手关节：仅写入 URDF 中实际存在的关节名
  if (updateHeimanHand_) {
    std::lock_guard<std::mutex> lk(heiman_mutex_);
    for (size_t i = 0; i < heiman_joint_names_.size(); i++) {
      const auto& name = heiman_joint_names_[i];
      if (urdfModel_.getJoint(name)) {
        jointPositions[name] = heiman_joint_positions_[i];
      }
    }
  }

  robotStatePublisherPtr_->publishTransforms(jointPositions, timeStamp);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::publishTargetTrajectories(const ros::Time& timeStamp,
                                                                    const TargetTrajectories& targetTrajectories) {
  // publish command transform
  const Eigen::Vector3d eeDesiredPosition = targetTrajectories.stateTrajectory.back().head(3);
  Eigen::Quaterniond eeDesiredOrientation;
  eeDesiredOrientation.coeffs() = targetTrajectories.stateTrajectory.back().tail(4);
  geometry_msgs::TransformStamped command_tf;
  command_tf.header.stamp = timeStamp;
  command_tf.header.frame_id = "odom";
  command_tf.child_frame_id = "command";
  command_tf.transform.translation = ros_msg_helpers::getVectorMsg(eeDesiredPosition);
  command_tf.transform.translation.z += baseHeightOffset;
  command_tf.transform.rotation = ros_msg_helpers::getOrientationMsg(eeDesiredOrientation);
  tfBroadcaster_.sendTransform(command_tf);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::publishOptimizedTrajectory(const ros::Time& timeStamp, const PrimalSolution& policy) {
  const scalar_t TRAJECTORYLINEWIDTH = 0.005;
  const std::array<scalar_t, 3> red{0.6350, 0.0780, 0.1840};
  const std::array<scalar_t, 3> blue{0, 0.4470, 0.7410};
  const auto& mpcStateTrajectory = policy.stateTrajectory_;

  visualization_msgs::MarkerArray markerArray;

  // Base trajectory
  std::vector<geometry_msgs::Point> baseTrajectory;
  baseTrajectory.reserve(mpcStateTrajectory.size());
  geometry_msgs::PoseArray poseArray;
  poseArray.poses.reserve(mpcStateTrajectory.size());

  // End effector trajectory
  const auto& model = pinocchioInterface_.getModel();
  auto& data = pinocchioInterface_.getData();

  std::vector<std::vector<geometry_msgs::Point>> endEffectorTrajectories(modelInfo_.eeFrames.size());
  // 每个末端完整位姿（用于 PoseArray 发布）
  // std::vector<std::vector<geometry_msgs::Pose>> endEffectorPoses;
  // 预留内层向量的容量
  for (auto& trajectory : endEffectorTrajectories) {
      trajectory.reserve(mpcStateTrajectory.size());
  }
  // endEffectorPoses.resize(modelInfo_.eeFrames.size());
  // for (auto& poseTraj : endEffectorPoses) {
  //     poseTraj.reserve(mpcStateTrajectory.size());
  // }
  std::for_each(mpcStateTrajectory.begin(), mpcStateTrajectory.end(), [&](const Eigen::VectorXd& state) {
    pinocchio::forwardKinematics(model, data, state);
    pinocchio::updateFramePlacements(model, data);
    // 处理多个末端执行器
    for (int eeIdx = 0; eeIdx < modelInfo_.eeFrames.size(); ++eeIdx) {
      const auto eeIndex = model.getBodyId(modelInfo_.eeFrames[eeIdx]);
      const pinocchio::SE3& eePose = data.oMf[eeIndex];
      vector_t eePosition = eePose.translation();
      eePosition[2] += baseHeightOffset;
      endEffectorTrajectories[eeIdx].push_back(ros_msg_helpers::getPointMsg(eePosition));

      // 完整位姿（位置 + 姿态）用于 PoseArray 发布
      // geometry_msgs::Pose eeMsgPose;
      // eeMsgPose.position = ros_msg_helpers::getPointMsg(eePosition);
      // eeMsgPose.orientation = ros_msg_helpers::getOrientationMsg(Eigen::Quaterniond(eePose.rotation()));
      // endEffectorPoses[eeIdx].push_back(std::move(eeMsgPose));
    }
  });

  // 处理多个末端执行器
  for (int eeIdx = 0; eeIdx < modelInfo_.eeFrames.size(); ++eeIdx) 
  {
    if (endEffectorTrajectories[eeIdx].empty()) {
        continue; // 跳过空轨迹
    }

    markerArray.markers.emplace_back(ros_msg_helpers::getLineMsg(std::move(endEffectorTrajectories[eeIdx]), blue, TRAJECTORYLINEWIDTH));
    markerArray.markers.back().ns = "EE Trajectory" + std::to_string(eeIdx);
    markerArray.markers.back().id = eeIdx;
  }

  // Extract base pose from state
  std::for_each(mpcStateTrajectory.begin(), mpcStateTrajectory.end(), [&](const vector_t& state) {
    // extract from observation
    auto r_world_base = getBasePosition(state, modelInfo_);
    r_world_base[2] += baseHeightOffset;
    const Eigen::Quaternion<scalar_t> q_world_base = getBaseOrientation(state, modelInfo_);

    // convert to ros message
    geometry_msgs::Pose pose;
    pose.position = ros_msg_helpers::getPointMsg(r_world_base);
    pose.orientation = ros_msg_helpers::getOrientationMsg(q_world_base);
    baseTrajectory.push_back(pose.position);
    poseArray.poses.push_back(std::move(pose));
  });

  markerArray.markers.emplace_back(ros_msg_helpers::getLineMsg(std::move(baseTrajectory), red, TRAJECTORYLINEWIDTH));
  markerArray.markers.back().ns = "Base Trajectory";

  assignHeader(markerArray.markers.begin(), markerArray.markers.end(), ros_msg_helpers::getHeaderMsg("odom", timeStamp));
  assignIncreasingId(markerArray.markers.begin(), markerArray.markers.end());
  poseArray.header = ros_msg_helpers::getHeaderMsg("odom", timeStamp);

  stateOptimizedPublisher_.publish(markerArray);
  stateOptimizedPosePublisher_.publish(poseArray);
  // for (int eeIdx = 0; eeIdx < modelInfo_.eeFrames.size(); ++eeIdx) {
  //   geometry_msgs::PoseArray eePoseArray;
  //   eePoseArray.header = ros_msg_helpers::getHeaderMsg("odom", timeStamp);
  //   eePoseArray.poses = std::move(endEffectorPoses[eeIdx]);
  //   optimizedEePosePublishers_[eeIdx].publish(eePoseArray);

  //   // 发布预测轨迹最终点的 TF，用于 rviz 显示末端位姿
  //   if (!eePoseArray.poses.empty()) {
  //     const auto& lastPose = eePoseArray.poses.back();
  //     geometry_msgs::TransformStamped eePredictedTf;
  //     eePredictedTf.header.stamp = timeStamp;
  //     eePredictedTf.header.frame_id = "odom";
  //     eePredictedTf.child_frame_id = eePredictedFrameNames_[eeIdx];
  //     eePredictedTf.transform.translation.x = lastPose.position.x;
  //     eePredictedTf.transform.translation.y = lastPose.position.y;
  //     eePredictedTf.transform.translation.z = lastPose.position.z;
  //     eePredictedTf.transform.rotation = lastPose.orientation;
  //     tfBroadcaster_.sendTransform(eePredictedTf);
  //   }
  // }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MobileManipulatorDummyVisualization::updateHeadJointPositions(const Eigen::VectorXd& positions) {
  if (positions.size() >= head_joint_names_.size()) {
    for (size_t i = 0; i < head_joint_names_.size(); i++) {
      head_joint_positions_[i] = positions[i];
    }
    updateHeadJointPositions_ = true;
  }
}

void MobileManipulatorDummyVisualization::updateClawJointPositions(const Eigen::VectorXd& positions) {
  if (positions.size() != 2) return;
  claw_joint_positions_[0] = positions[0];
  claw_joint_positions_[1] = positions[1];
  updateClawJointPositions_ = true;
}

void MobileManipulatorDummyVisualization::lejuClawCmdCallback(const kuavo_msgs::lejuClawCommand::ConstPtr &msg) {
  if (!msg) return;
  if (msg->data.position.size() < 2) return;

  auto clamp01 = [](double v){ return std::max(0.0, std::min(100.0, v)); };
  const double l_pct = clamp01(msg->data.position[0]);
  const double r_pct = clamp01(msg->data.position[1]);

  static const double MIN_OPEN = -0.6981317008; // -40°
  static const double MAX_CLOSED = 0.0;         // 0°

  auto pct_to_angle = [&](double pct){
    const double s = pct / 100.0;
    return MIN_OPEN + (MAX_CLOSED - MIN_OPEN) * s;
  };

  Eigen::VectorXd v(2);
  v[0] = pct_to_angle(l_pct);
  v[1] = pct_to_angle(r_pct);
  updateClawJointPositions(v);
}

void MobileManipulatorDummyVisualization::dexhandStateCallback(const sensor_msgs::JointState::ConstPtr &msg) {
  if (!msg || msg->position.size() != 12) return;
  Eigen::VectorXd positions(12);
  for (int i = 0; i < 12; i++) {
    positions(i) = msg->position[i];
  }
  updateHandJointPositions(positions);
}

void MobileManipulatorDummyVisualization::heimanStateCallback(const kuavo_msgs::SG100HandState::ConstPtr &msg) {
  std::lock_guard<std::mutex> lk(heiman_mutex_);
  // 左右手各 11 维，顺序与 heiman_joint_names_ 一致；收到 state 才覆盖，否则保持默认 0
  if (static_cast<int>(msg->left_hand_positions.size()) >= 11) {
    for (int i = 0; i < 11; i++) {
      heiman_joint_positions_[i] = msg->left_hand_positions[i];
    }
  }
  if (static_cast<int>(msg->right_hand_positions.size()) >= 11) {
    for (int i = 0; i < 11; i++) {
      heiman_joint_positions_[11 + i] = msg->right_hand_positions[i];
    }
  }
  updateHeimanHand_ = true;
}

void MobileManipulatorDummyVisualization::updateHandJointPositions(const Eigen::VectorXd& positions) {
  if (positions.size() != 12) return;

  auto Curl2Joints = [](double curl, double lower, double upper) {
    curl = std::max(0.0, std::min(100.0, curl));
    double norm = curl / 100.0;
    return lower + norm * (upper - lower);
  };

  // left thumb
  dexhand_joint_positions_[0] = Curl2Joints(positions[1], 0.23, 1.36);  // l_thumbCMC from l_thumb_aux
  dexhand_joint_positions_[1] = Curl2Joints(positions[0], 0.16, 0.75);  // l_thumbMCP from l_thumb

  // left non-thumb (index, middle, ring, pinky)
  static const int left_joints[][2] = {{2,3}, {4,5}, {6,7}, {8,9}};
  for (int i = 0; i < 4; i++) {
    int j0 = left_joints[i][0], j1 = left_joints[i][1];
    dexhand_joint_positions_[j0] = Curl2Joints(positions[i+2], -0.262, 0.698);
    dexhand_joint_positions_[j1] = Curl2Joints(positions[i+2], -0.262, 0.698);
  }

  // right thumb
  dexhand_joint_positions_[10] = Curl2Joints(positions[7], 0.23, 1.36);  // r_thumbCMC from r_thumb_aux
  dexhand_joint_positions_[11] = Curl2Joints(positions[6], 0.16, 0.75);  // r_thumbMCP from r_thumb

  // right non-thumb
  static const int right_joints[][2] = {{12,13}, {14,15}, {16,17}, {18,19}};
  for (int i = 0; i < 4; i++) {
    int j0 = right_joints[i][0], j1 = right_joints[i][1];
    dexhand_joint_positions_[j0] = Curl2Joints(positions[i+8], -0.262, 0.698);
    dexhand_joint_positions_[j1] = Curl2Joints(positions[i+8], -0.262, 0.698);
  }

  updateDexhandJointPositions_ = true;
}

}  // namespace mobile_manipulator
}  // namespace ocs2
