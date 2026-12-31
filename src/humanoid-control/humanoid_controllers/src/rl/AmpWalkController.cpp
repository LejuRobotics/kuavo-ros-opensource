// Pinocchio must be included before Boost headers
#include <pinocchio/fwd.hpp>

#include "humanoid_controllers/rl/AmpWalkController.h"
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <angles/angles.h>
#include "kuavo_common/common/common.h"
#include <ros/package.h>
#include <std_msgs/Int32.h>
#include <algorithm>
#include <cmath>
#include <thread>

// 手臂关节分类（每侧 7 个：l1..l7，按 arm_idx % 7 判断，依据 URDF 关节轴向）：
//   0=肩 pitch（绕Y）1=肩 roll 2=肩 yaw  3=肘（forearm pitch，绕Y）
//   4=腕 yaw  5=腕 pitch（绕Y）6=腕 roll
// 与 armController.cpp 里的 isWristJoint / isElbowJoint 保持同一约定。
static inline bool isArmShoulderPitchJoint(int arm_idx) { return (arm_idx % 7) == 0; }
static inline bool isArmShoulderRollJoint(int arm_idx) { return (arm_idx % 7) == 1; }
static inline bool isArmShoulderYawJoint(int arm_idx) { return (arm_idx % 7) == 2; }
static inline bool isArmElbowJoint(int arm_idx) { return (arm_idx % 7) == 3; }
static inline bool isArmWristPitchJoint(int arm_idx) { return (arm_idx % 7) == 5; }

namespace humanoid_controller
{
  using namespace ocs2;
  using namespace ocs2::humanoid;

  AmpWalkController::AmpWalkController(const std::string& name,
                                       RLControllerType type,
                                       const std::string& config_file,
                                       ros::NodeHandle& nh,
                                       TopicLogger* ros_logger)
    : RLControllerBase(name, type, config_file, nh, ros_logger)
  {
    is_amp_hand_controller_ = (name == "amp_hand_controller");
    // 构造函数里 RLControllerBase 已经调用 initializeServices() 和 initializeRLVariables()
  }

  AmpWalkController::AmpWalkController(const std::string& name,
                                       const std::string& config_file,
                                       ros::NodeHandle& nh,
                                       TopicLogger* ros_logger)
    : AmpWalkController(name, RLControllerType::AMP_CONTROLLER, config_file, nh, ros_logger)
  {
  }

  void AmpWalkController::publishPolicyObservation(const std::string& field, const Eigen::VectorXd& value) {
    if (!ros_logger_) return;
    if (observation_owner_) ros_logger_->publishVector("/rl_controller/" + name_ + "/" + field, value);
    if (!observation_owner_ || observation_owner_()) ros_logger_->publishVector("/rl_controller/" + field, value);
  }

  bool AmpWalkController::allowsWalkingDuringArmAction() const noexcept
  {
    return is_amp_hand_controller_ && gait_receiver_ &&
           gait_receiver_->allowsWalkingDuringAction();
  }

  bool AmpWalkController::initialize()
  {


    // 从 ROS 参数获取控制周期 dt_
    double wbc_frequency = 500.0;
    if (!nh_.getParam("/wbc_frequency", wbc_frequency))
    {
      ROS_WARN("[%s] /wbc_frequency not found in ROS params, using default: %.1f Hz", name_.c_str(), wbc_frequency);
    }
    if (wbc_frequency <= 0.0)
    {
      ROS_WARN("[%s] Invalid /wbc_frequency (%.3f), fallback to 500 Hz", name_.c_str(), wbc_frequency);
      wbc_frequency = 500.0;
    }
    dt_ = 1.0 / wbc_frequency;
    
    // 初始化 RL IMU 滤波（内部用 accFilterRL_ 等）
    loadRLFilterParams(config_file_);

    if (!loadConfig(config_file_))
    {
      ROS_ERROR("[%s] loadConfig failed", name_.c_str());
      return false;
    }

    // gait 指令来源：使用 RL gait receiver，等价于原来的 CommandData + joystick/cmd_vel
    initial_cmd_.cmdStance_ = 1;
    gait_receiver_ = std::make_unique<RlGaitReceiver>(nh_, &initial_cmd_, subscribeGaitNameTopic());
    gait_receiver_->setAmpHandController(name_ == "amp_hand_controller");
    if (is_amp_hand_controller_) {
      gait_receiver_->setAllowWalkingDuringAction(true);  // amp_hand 始终允许边走边做动作
    }

    // 注意：不再设置全局 /allow_walking_during_arm_action。
    // 该 param 会被 humanoidController::shouldBlockWalkingCommandForExternalArmTarget() 读取，
    // 若设为 true 会导致“VR 手臂偏离默认位时禁止切换到行走控制器”的保护被整体跳过。
    // RlGaitReceiver 通过成员 flag allow_walking_during_action_ 独立生效，不受影响。

    // 配置为纯站立控制器时：忽略所有 twist 指令（/cmd_vel）。
    // 这样 /cmd_vel 与行走步态请求都无法把 cmdStance 切到 0（walking），
    // 站立切换时源控制器腿保持静止，避免插值期间双腿迈步命令冲突（脚先乱动）。
    if (ignore_twist_cmd_)
    {
      gait_receiver_->setIgnoreTwistCmd(true);
    }

    // 加载原地踏步速度配置
    gait_receiver_->loadInPlaceStepConfig(
        config_file_, false, getType() == RLControllerType::AMP_WAQ_CONTROLLER);

    // 读取实物/机型参数（与 FallStandController / humanoidController 保持一致）
    if (!nh_.getParam("/is_real", is_real_))
    {
      ROS_WARN("[%s] /is_real not found in ROS params, using default: %d", name_.c_str(), static_cast<int>(is_real_));
    }
    if (!nh_.getParam("/is_roban", is_roban_))
    {
      ROS_WARN("[%s] /is_roban not found in ROS params, using default: %d", name_.c_str(), static_cast<int>(is_roban_));
    }
    robot_version_int_ = 45;
    nh_.param("/robot_version", robot_version_int_, 45);


    // 初始化ankleSolver（从ROS参数获取，如果不存在则使用默认值）
    std::string ankle_solver_type = "4gen_pro"; // 默认值
    if (!nh_.getParam("/ankle_solver_type", ankle_solver_type))
    {
      ROS_WARN("[%s] ankle_solver_type not found in ROS params, using default: %s", name_.c_str(), ankle_solver_type.c_str());
    }
    else
    {
      ROS_INFO("[%s] AnkleSolver type loaded from ROS params: %s", name_.c_str(), ankle_solver_type.c_str());
    }
    ankleSolver_.getconfig(ankle_solver_type);
    ROS_INFO("[%s] AnkleSolver initialized with type: %s", name_.c_str(), ankle_solver_type.c_str());

    // 初始化手臂控制（可选功能）
    // 获取URDF路径
    std::string urdf_path;
    if (nh_.getParam("/urdfFile", urdf_path))
    {
      ROS_INFO("[%s] Using URDF path from ROS param /urdfFile: %s", name_.c_str(), urdf_path.c_str());
    }
    else
    {
      // 如果ROS参数中没有，尝试从robot_version构造
      int robot_version_int = 45; // 默认版本
      nh_.param("/robot_version", robot_version_int, 45);
      int major = robot_version_int / 10;
      int minor = robot_version_int % 10;
      std::string package_path = ros::package::getPath("kuavo_assets");
      std::string version_str = "biped_s" + std::to_string(major) + std::to_string(minor);
      urdf_path = package_path + "/models/" + version_str + "/urdf/" + version_str + ".urdf";
      ROS_INFO("[%s] Constructed URDF path from robot_version: %s", name_.c_str(), urdf_path.c_str());
    }
    
    initArmControl(urdf_path);
    initWaistControl();

    // AMP 模式切换服务：每个 AMP 控制器独立命名，避免多实例抢占同一服务
    const std::string change_amp_mode_srv_name =
        "/humanoid_controller/" + name_ + "/change_amp_mode";
    const std::string amp_mode_event_topic =
        "/humanoid_controller/" + name_ + "/amp_mode";
    amp_mode_event_pub_ = nh_.advertise<std_msgs::Int32>(amp_mode_event_topic, 1, true);
    change_amp_mode_srv_ = nh_.advertiseService(change_amp_mode_srv_name,
                                                &AmpWalkController::changeAmpModeCallback,
                                                this);
    publishAmpModeEvent();

    initialized_ = true;

    ROS_INFO("[%s] AmpWalkController initialized (change_amp_mode: %s, amp_mode_event: %s)",
             name_.c_str(), change_amp_mode_srv_name.c_str(), amp_mode_event_topic.c_str());
    return true;
  }

  bool AmpWalkController::changeAmpModeCallback(kuavo_msgs::changeArmCtrlMode::Request &req,
                                                kuavo_msgs::changeArmCtrlMode::Response &res)
  {
    int requested_mode = req.control_mode;

    if (requested_mode < 0 || requested_mode > 2)
    {
      ROS_WARN("[%s] Received invalid AMP mode %d, valid range is [0, 2]. Keep current mode %d.",
               name_.c_str(), requested_mode, amp_mode_);
      res.result = false;
      res.mode = amp_mode_;
      res.message = "Invalid AMP mode, must be 0, 1 or 2";
      return true;
    }

    if (amp_mode_ == 1 && requested_mode == 0 && isSquatPostureDefenseActive())
    {
      const SensorData sensor_data = getRobotSensorData();
      const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
      const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];
      ROS_WARN_THROTTLE(0.5,
                        "[%s] Squat posture defense: reject exit from posture mode "
                        "(knee_l=%.3f, knee_r=%.3f, kneeThreshold=%.3f).",
                        name_.c_str(), knee_l, knee_r,
                        squat_posture_defense_height_threshold_);
      res.result = false;
      res.mode = amp_mode_;
      res.message = "Squat posture defense active, cannot exit posture control mode";
      return true;
    }

    amp_mode_ = requested_mode;
    if (requested_mode != 1)
    {
      squat_posture_deep_seen_ = false;
    }
    publishAmpModeEvent();

    ROS_INFO("[%s] AMP mode switched to %d (0: pure AMP walk, 1: stance/bend/squat with arms, 2: walk with arms).",
             name_.c_str(), amp_mode_);

    res.result = true;
    res.mode = amp_mode_;
    res.message = "AMP mode updated successfully";
    return true;
  }

  void AmpWalkController::publishAmpModeEvent()
  {
    if (!amp_mode_event_pub_)
    {
      return;
    }
    std_msgs::Int32 msg;
    msg.data = amp_mode_;
    amp_mode_event_pub_.publish(msg);
  }

  bool AmpWalkController::loadConfig(const std::string& rlParamFile)
  {
    bool verbose = false;
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(rlParamFile, pt);

    // 下面这段基本是从 humanoidController_rl.cpp::loadSettings 拷贝过来，
    // 只是变量名加了 RL 后缀，对应 RLControllerBase 中的 *_RL_ 成员。

    auto loadEigenMatrix = [&](const std::string &key, auto &matrix)
    {
      loadData::loadEigenMatrix(rlParamFile, key, matrix);
    };
    Eigen::VectorXd jointCmdFilterCutoffFreq_(jointNum_ + jointArmNum_ + waistNum_);

    loadEigenMatrix("defaultJointState", defalutJointPosRL_);

    // v55 and v57 share the angle-guided SOFT policy.
    int robot_version = 0;
    nh_.param("/robot_version", robot_version, 0);
    use_arm_angle_policy_ = (robot_version == 55 || robot_version == 57) &&
        getType() == RLControllerType::AMP_WILD_IMP_CONTROLLER &&
        jointNum_ == 12 && waistNum_ == 1 && jointArmNum_ == 14;

    standDefaultJointPosRL_.resize(defalutJointPosRL_.size());
    standDefaultJointPosRL_ = defalutJointPosRL_;
    use_stand_default_joint_state_ = false;
    has_stand_default_joint_state_ = false;
    stand_velocity_threshold_ = 0.1;
    stand_angular_velocity_threshold_ = 0.1;
    loadData::loadPtreeValue(pt, use_stand_default_joint_state_, "use_stand_default_joint_state", false);

    // 是否忽略所有 twist 指令与 scalar command（纯站立控制器模式）：
    // 加载后 initialize() 中应用到 gait_receiver_，使本控制器不响应 /cmd_vel 与行走步态请求，
    // 站立切换时源控制器腿保持静止，避免与目标起步命令冲突导致乱动。
    ignore_twist_cmd_ = false;
    loadData::loadPtreeValue(pt, ignore_twist_cmd_, "ignoreTwistCmd", false);
    ignore_twist_cmd_ = ignore_twist_cmd_ || use_arm_angle_policy_;
    if (ignore_twist_cmd_)
    {
      ROS_INFO("[%s] ignoreTwistCmd = true: controller will ignore all twist & scalar commands", name_.c_str());
    }

    if (!use_arm_angle_policy_ && use_stand_default_joint_state_ &&
        pt.get_child_optional("standdefaultJointState"))
    {
      loadEigenMatrix("standdefaultJointState", standDefaultJointPosRL_);
      if (standDefaultJointPosRL_.size() == defalutJointPosRL_.size())
      {
        has_stand_default_joint_state_ = true;
        loadData::loadPtreeValue(pt, stand_velocity_threshold_, "standVelocityThreshold", false);
        loadData::loadPtreeValue(pt, stand_angular_velocity_threshold_,
                                 "standAngularVelocityThreshold", false);
      }
      else
      {
        standDefaultJointPosRL_ = defalutJointPosRL_;
      }
    }
    loadEigenMatrix("defaultBaseState", defaultBaseStateRL_);
    loadEigenMatrix("JointControlMode", JointControlModeRL_);
    loadEigenMatrix("JointPDMode", JointPDModeRL_);
    loadEigenMatrix("jointKp", jointKpRL_);
    loadEigenMatrix("jointKd", jointKdRL_);
    loadEigenMatrix("torqueLimits", torqueLimitsRL_);
    loadEigenMatrix("actionScaleTest", actionScaleTestRL_);
    // 速度限制（8 维：正负方向独立设置）
    // 格式：[linear_x_pos, linear_x_neg, linear_y_pos, linear_y_neg, 
    //        linear_z_pos, linear_z_neg, angular_z_pos, angular_z_neg]
    loadEigenMatrix("velocityLimits", velocityLimits_);
    loadEigenMatrix("jointCmdFilterCutoffFreq", jointCmdFilterCutoffFreq_);

    jointCmdFilter_.setParams(dt_, jointCmdFilterCutoffFreq_);
    jointCmdFilterState_.resize(jointCmdFilterCutoffFreq_.size());
    jointCmdFilterState_.setZero();
    loadEigenMatrix("jointCmdFilterState", jointCmdFilterState_);

    // 设置 initialStateRL_ = [defaultBaseStateRL_(12) + defalutJointPosRL_]
    initialStateRL_.resize(12 + defalutJointPosRL_.size());
    initialStateRL_ << defaultBaseStateRL_, defalutJointPosRL_;

    loadData::loadCppDataType(rlParamFile, "actionScale", actionScale_);
    loadData::loadCppDataType(rlParamFile, "frameStack", frameStack_);
    // 可选的 frameStack 覆盖开关（如 amp_wild 六帧输入）：
    // frameStackOverrideEnabled=true 时用 frameStackOverride 覆盖 frameStack，
    // 网络输入维度变为 numSingleObs*frameStackOverride（91*6=546）。
    // 缺省（false）时保持 info 中 frameStack 原值（单帧 91 维），不影响其他 AMP 控制器。
    loadData::loadPtreeValue(pt, frameStackOverrideEnabled_, "frameStackOverrideEnabled", false);
    loadData::loadPtreeValue(pt, frameStackOverride_, "frameStackOverride", false);
    // term-major 布局开关（H6 六帧模型专用），缺省 false 保持逐帧拼接
    loadData::loadPtreeValue(pt, frameStackTermMajor_, "frameStackTermMajor", false);
    // waao：热启动清历史开关（WAQ 多帧模型），缺省 false 保持原热启动行为
    loadData::loadPtreeValue(pt, clearHistoryOnWarmResume_, "clearHistoryOnWarmResume", false);
    if (frameStackOverrideEnabled_ && frameStackOverride_ > 0)
    {
      frameStack_ = frameStackOverride_;
      ROS_INFO("[%s] frameStack override enabled: frameStack=%d", name_.c_str(), frameStack_);
    }
    if (frameStackTermMajor_)
    {
      ROS_INFO("[%s] frameStack term-major layout enabled (H6 multi-frame)", name_.c_str());
    }
    if (frameStack_ <= 0)
    {
      ROS_ERROR("[%s] frameStack must be positive", name_.c_str());
      return false;
    }
    loadData::loadCppDataType(rlParamFile, "numSingleObs", numSingleObs_);
    loadData::loadCppDataType(rlParamFile, "cycleTime", cycleTime_);
    loadData::loadCppDataType(rlParamFile, "cycleTime_short", cycleTime_short_);
    loadData::loadCppDataType(rlParamFile, "switch_ratio", switch_ratio_);
    loadData::loadCppDataType(rlParamFile, "phase", phase_);
    loadData::loadCppDataType(rlParamFile, "episodeLength", episodeLength_);
    loadData::loadCppDataType(rlParamFile, "clipActions", clipActions_);
    loadData::loadCppDataType(rlParamFile, "withArm", withArm_);
    loadData::loadCppDataType(rlParamFile, "inferenceFrequency", inference_frequency_);
    loadData::loadCppDataType(rlParamFile, "defaultBaseHeightControl", defaultBaseHeightControl_);
    // 可选: RL 站立时 base 在 x 方向相对于足端中心(0)的偏移, 若配置文件未提供则保持默认 0
    try
    {
      loadData::loadCppDataType(rlParamFile, "defaultBaseXOffsetControl", defaultBaseXOffsetControl_);
    }
    catch (const std::exception& e)
    {
      ROS_WARN("[%s] defaultBaseXOffsetControl not found in ROS params, using default: %f", name_.c_str(), defaultBaseXOffsetControl_);
    }

    // 是否使用关节指令滤波（对应 skw_rl_param.info 中 use_jointcmd_filter）
    loadData::loadPtreeValue(pt, use_jointcmd_filter_, "use_jointcmd_filter", true);


    // 是否启用手臂指令替换功能（对应 skw_rl_param.info 中 setArmCommandReplacementEnabled）
    bool arm_command_replacement_enabled = false;
    loadData::loadPtreeValue(pt, arm_command_replacement_enabled, "use_external_arm_controller", false);
    use_external_arm_controller(arm_command_replacement_enabled);
    ROS_INFO("[%s] Arm command replacement enabled: %s", name_.c_str(), arm_command_replacement_enabled ? "true" : "false");

    if (is_amp_hand_controller_)
    {
      cmdVelLineXLow_ = velocityLimits_(0);
      cmdVelLineXUp_ = velocityLimits_(0);
      loadData::loadPtreeValue(pt, cmdVelLineXLow_, "cmdVelLineXlow", false);
      loadData::loadPtreeValue(pt, cmdVelLineXUp_, "cmdVelLineXup", false);
      loadData::loadPtreeValue(pt, cmdVelLineXNeg_, "cmdVelLineXNeg", false);
      loadData::loadPtreeValue(pt, squatHeightMin_, "squatHeightMin", false);
      loadData::loadPtreeValue(pt, squatHeightMax_, "squatHeightMax", false);
      if (pt.find("squatPostureDefense") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, squat_posture_defense_enabled_,
                                 "squatPostureDefense.enabled", false);
        loadData::loadPtreeValue(pt, squat_posture_defense_height_threshold_,
                                 "squatPostureDefense.heightThreshold", false);
        ROS_INFO("[%s] SquatPostureDefense: enabled=%s, heightThreshold=%.3f",
                 name_.c_str(),
                 squat_posture_defense_enabled_ ? "true" : "false",
                 squat_posture_defense_height_threshold_);
      }
      loadData::loadPtreeValue(pt, ampVRcmdvelLinearXLimit_, "ampVRcmdvelLinearXLimit", false);
      loadData::loadPtreeValue(pt, ampVRcmdvelLinearYLimit_, "ampVRcmdvelLinearYLimit", false);
      loadData::loadPtreeValue(pt, ampVRcmdvelLinearZLimit_, "ampVRcmdvelLinearZLimit", false);
      loadData::loadPtreeValue(pt, ampVRcmdvelAngularYAWLimit_, "ampVRcmdvelAngularYAWLimit", false);
      loadData::loadPtreeValue(pt, use_virtual_arm_obs_, "use_virtual_arm_obs", false);
      loadData::loadPtreeValue(pt, lateral_elbow_fix_, "lateral_elbow_fix", false);
      loadData::loadPtreeValue(pt, enable_elbow_scale_, "enable_elbow_scale", false);
      loadData::loadPtreeValue(pt, enable_elbow_upper_, "enable_elbow_upper", false);
      loadData::loadPtreeValue(pt, enable_back_arm_enhance_, "enable_back_arm_enhance", false);
      loadData::loadPtreeValue(pt, enable_standup_enhance_, "enable_standup_enhance", false);
      loadData::loadPtreeValue(pt, enable_roll_compensation_closed_loop_,
                               "enable_roll_compensation_closed_loop", false);
      if (pt.find("rollCompensationClosedLoop") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_cmd_x_min_,
                                 "rollCompensationClosedLoop.cmdXMin", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_cmd_x_max_,
                                 "rollCompensationClosedLoop.cmdXMax", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_abs_cmd_y_max_,
                                 "rollCompensationClosedLoop.absCmdYMax", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_abs_cmd_ang_z_max_,
                                 "rollCompensationClosedLoop.absCmdAngZMax", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_filter_time_constant_sec_,
                                 "rollCompensationClosedLoop.filterTimeConstantSec", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_target_time_constant_sec_,
                                 "rollCompensationClosedLoop.targetTimeConstantSec", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_kp_,
                                 "rollCompensationClosedLoop.kp", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_ki_,
                                 "rollCompensationClosedLoop.ki", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_max_deg_,
                                 "rollCompensationClosedLoop.maxCompensationDeg", false);
        loadData::loadPtreeValue(pt, roll_compensation_closed_loop_target_learning_max_abs_roll_deg_,
                                 "rollCompensationClosedLoop.targetLearningMaxAbsRollDeg", false);
      }
      roll_compensation_closed_loop_cmd_x_min_ =
          std::max(roll_compensation_closed_loop_cmd_x_min_, 0.0);
      roll_compensation_closed_loop_cmd_x_max_ =
          std::max(roll_compensation_closed_loop_cmd_x_max_,
                   roll_compensation_closed_loop_cmd_x_min_ + 1e-3);
      roll_compensation_closed_loop_filter_time_constant_sec_ =
          std::max(roll_compensation_closed_loop_filter_time_constant_sec_, 1e-3);
      roll_compensation_closed_loop_target_time_constant_sec_ =
          std::max(roll_compensation_closed_loop_target_time_constant_sec_, 1e-3);
      roll_compensation_closed_loop_ki_ =
          std::max(roll_compensation_closed_loop_ki_, 0.0);
      roll_compensation_closed_loop_max_deg_ =
          std::max(roll_compensation_closed_loop_max_deg_, 0.0);
      roll_compensation_closed_loop_target_learning_max_abs_roll_deg_ =
          std::max(roll_compensation_closed_loop_target_learning_max_abs_roll_deg_, 0.0);
      loadData::loadPtreeValue(pt, enable_off_cmdy_by_cmdx_, "enable_off_cmdy_by_cmdx", false);
      loadData::loadPtreeValue(pt, enable_off_cmdy_by_cmdangz_, "enable_off_cmdy_by_cmdangz", false);
      try
      {
        Eigen::Matrix<double, 4, 1> tiny_cmd_clip;
        loadEigenMatrix("TinyCmdClip", tiny_cmd_clip);
        tiny_cmdx_clip_min_ = tiny_cmd_clip(0);
        tiny_cmdx_clip_max_ = tiny_cmd_clip(1);
        tiny_cmdy_clip_min_ = tiny_cmd_clip(2);
        tiny_cmdy_clip_max_ = tiny_cmd_clip(3);
        tiny_cmdx_clip_enabled_ = tiny_cmdx_clip_max_ > tiny_cmdx_clip_min_;
        tiny_cmdy_clip_enabled_ = tiny_cmdy_clip_max_ > tiny_cmdy_clip_min_;
        ROS_INFO("[%s] TinyCmdClip: cmd_x[%.3f, %.3f)->%.3f (enabled=%s), cmd_y[%.3f, %.3f)->%.3f (enabled=%s)",
                 name_.c_str(),
                 tiny_cmdx_clip_min_, tiny_cmdx_clip_max_, tiny_cmdx_clip_max_,
                 tiny_cmdx_clip_enabled_ ? "true" : "false",
                 tiny_cmdy_clip_min_, tiny_cmdy_clip_max_, tiny_cmdy_clip_max_,
                 tiny_cmdy_clip_enabled_ ? "true" : "false");
      }
      catch (const std::exception& e)
      {
        tiny_cmdy_clip_enabled_ = false;
        ROS_WARN("[%s] TinyCmdClip not loaded: %s", name_.c_str(), e.what());
      }

      if (pt.find("lowSpeedKickStart") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, low_speed_kick_enabled_, "lowSpeedKickStart.enabled", false);
        loadData::loadPtreeValue(pt, low_speed_kick_velocity_, "lowSpeedKickStart.kickVelocity", false);
        loadData::loadPtreeValue(pt, low_speed_kick_duration_steps_, "lowSpeedKickStart.durationSteps", false);
        loadData::loadPtreeValue(pt, low_speed_kick_rest_threshold_, "lowSpeedKickStart.restCmdThreshold", false);
        loadData::loadPtreeValue(pt, low_speed_kick_trigger_velocity_, "lowSpeedKickStart.triggerVelocity", false);
        loadData::loadPtreeValue(pt, low_speed_kick_trigger_tolerance_, "lowSpeedKickStart.triggerTolerance", false);
        loadData::loadPtreeValue(pt, low_speed_kick_lateral_threshold_, "lowSpeedKickStart.lateralThreshold", false);
        loadData::loadPtreeValue(pt, low_speed_kick_yaw_threshold_, "lowSpeedKickStart.yawThreshold", false);
        low_speed_kick_duration_steps_ = std::max(low_speed_kick_duration_steps_, 1);
        low_speed_kick_trigger_tolerance_ = std::max(low_speed_kick_trigger_tolerance_, 0.0);
        ROS_INFO("[%s] LowSpeedKickStart: enabled=%s, kickVel=%.2f, steps=%d, "
                 "trigger=%.2f±%.2f, restTh=%.3f",
                 name_.c_str(),
                 low_speed_kick_enabled_ ? "true" : "false",
                 low_speed_kick_velocity_,
                 low_speed_kick_duration_steps_,
                 low_speed_kick_trigger_velocity_,
                 low_speed_kick_trigger_tolerance_,
                 low_speed_kick_rest_threshold_);
      }

      if (pt.find("lowSpeedYawKickStart") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_enabled_, "lowSpeedYawKickStart.enabled", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_angular_velocity_,
                                 "lowSpeedYawKickStart.kickAngularVelocity", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_duration_steps_,
                                 "lowSpeedYawKickStart.durationSteps", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_rest_threshold_,
                                 "lowSpeedYawKickStart.restCmdThreshold", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_trigger_angular_velocity_,
                                 "lowSpeedYawKickStart.triggerAngularVelocity", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_trigger_tolerance_,
                                 "lowSpeedYawKickStart.triggerTolerance", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_forward_threshold_,
                                 "lowSpeedYawKickStart.forwardThreshold", false);
        loadData::loadPtreeValue(pt, low_speed_yaw_kick_lateral_threshold_,
                                 "lowSpeedYawKickStart.lateralThreshold", false);
        low_speed_yaw_kick_duration_steps_ = std::max(low_speed_yaw_kick_duration_steps_, 1);
        low_speed_yaw_kick_trigger_tolerance_ =
            std::max(low_speed_yaw_kick_trigger_tolerance_, 0.0);
        low_speed_yaw_kick_angular_velocity_ =
            std::max(low_speed_yaw_kick_angular_velocity_, 0.0);
        ROS_INFO("[%s] LowSpeedYawKickStart: enabled=%s, kickAngVel=%.2f, steps=%d, "
                 "trigger=|angz| %.2f±%.2f, restTh=%.3f",
                 name_.c_str(),
                 low_speed_yaw_kick_enabled_ ? "true" : "false",
                 low_speed_yaw_kick_angular_velocity_,
                 low_speed_yaw_kick_duration_steps_,
                 low_speed_yaw_kick_trigger_angular_velocity_,
                 low_speed_yaw_kick_trigger_tolerance_,
                 low_speed_yaw_kick_rest_threshold_);
      }

      if (pt.find("velocitySmoothing") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, squat_height_low_pass_enabled_,
                                 "velocitySmoothing.squatHeightLowPassEnabled", false);
        loadData::loadPtreeValue(pt, squat_height_low_pass_cutoff_freq_,
                                 "velocitySmoothing.squatHeightLowPassCutoffFreq", false);
        squat_height_low_pass_cutoff_freq_ =
            std::max(squat_height_low_pass_cutoff_freq_, 1e-3);
        ROS_INFO("[%s] Squat height low-pass: enabled=%s, cutoff=%.2f Hz",
                 name_.c_str(),
                 squat_height_low_pass_enabled_ ? "true" : "false",
                 squat_height_low_pass_cutoff_freq_);
      }
    }

    // 加载手臂控制参数（用于 ArmController）
    if (arm_command_replacement_enabled && jointArmNum_ > 0)
    {
      loadData::loadPtreeValue(pt, arm_max_tracking_velocity_, "armVelocityLimit.maxTrackingVelocity", false);
      loadData::loadPtreeValue(pt, arm_tracking_error_threshold_, "armVelocityLimit.trackingErrorThreshold", false);
      loadData::loadPtreeValue(pt, arm_mode_interpolation_velocity_, "armVelocityLimit.modeInterpolationVelocity", false);
      loadData::loadPtreeValue(pt, arm_rl_takeover_blend_enabled_, "armRlTakeoverBlend.enabled", false);
      loadData::loadPtreeValue(pt, arm_rl_takeover_blend_duration_, "armRlTakeoverBlend.duration", false);
      loadData::loadPtreeValue(pt, arm_zero_action_in_standing_, "armRlTakeoverBlend.zeroActionInStanding", false);
      arm_takeover_blender_.configure(arm_rl_takeover_blend_enabled_, arm_rl_takeover_blend_duration_);
      
      ROS_INFO("[%s] Arm control parameters loaded: max_velocity=%.3f rad/s, error_threshold=%.3f rad, mode_interpolation_velocity=%.3f rad/s",
               name_.c_str(), arm_max_tracking_velocity_, arm_tracking_error_threshold_, arm_mode_interpolation_velocity_);
      ROS_INFO("[%s] Arm RL takeover blend: enabled=%s, duration=%.3f s, zero_action_in_standing=%s",
               name_.c_str(),
               arm_rl_takeover_blend_enabled_ ? "true" : "false",
               arm_rl_takeover_blend_duration_,
               arm_zero_action_in_standing_ ? "true" : "false");

      // 加载关节空间阻抗控制参数（模式3，仅 amp_wild_imp_rl_param.info 配置了 armImpedance 段才启用）
      if (pt.find("armImpedance") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, arm_impedance_enabled_, "armImpedance.enabled", false);
        loadData::loadPtreeValue(pt, arm_impedance_target_source_, "armImpedance.targetSource", false);
        loadData::loadPtreeValue(pt, arm_impedance_max_joint_vel_, "armImpedance.maxJointVel", false);
        loadData::loadPtreeValue(pt, arm_impedance_force_limit_, "armImpedance.forceLimit", false);
        loadData::loadPtreeValue(pt, arm_impedance_use_cst_, "armImpedance.useCST", false);
        // 手臂观测输入开关（默认 true）：false=阻抗模式下将手臂观测清零隔离（模型认为手臂恒在默认位）
        loadData::loadPtreeValue(pt, arm_obs_input_enabled_, "armImpedance.obsInputEnabled", true);
        // 喂给 onnx 的手臂 pitch 关节（肩 pitch / 腕 pitch）角度限幅（度，默认 0=关闭）：
        // 人推动手臂时把 pitch 角度截断在 ±该值，避免超出训练分布；只截断角度，速度不动。
        loadData::loadPtreeValue(pt, arm_obs_pitch_clip_deg_, "armImpedance.obsPitchClipDeg", false);
        loadData::loadPtreeValue(pt, arm_obs_roll_clip_deg_, "armImpedance.obsRollClipDeg", false);
        loadData::loadPtreeValue(pt, arm_obs_yaw_clip_deg_, "armImpedance.obsYawClipDeg", false);
        // 喂给 onnx 的肘关节角度限幅（度）：单独可调（<=0 时沿用 obsPitchClipDeg）。
        loadData::loadPtreeValue(pt, arm_obs_elbow_clip_deg_, "armImpedance.obsElbowClipDeg", false);
        // 锁死手腕开关（默认 true）：true=模式3阻抗不控制手腕，手腕三关节目标固定默认位并以 CSP+高增益锁定
        loadData::loadPtreeValue(pt, arm_impedance_lock_wrist_, "armImpedance.lockWristJoints", true);
        // 退出阻抗时手臂（joint_q + kp/kd）的过渡时长；<=0 关闭。
        // 兼容旧键名 ecHandoverDuration（先读新键，读不到再读旧键）。
        loadData::loadPtreeValue(pt, arm_impedance_handover_duration_, "armImpedance.handoverDuration", false);
        if (arm_impedance_handover_duration_ <= 0.0)
        {
          loadData::loadPtreeValue(pt, arm_impedance_handover_duration_, "armImpedance.ecHandoverDuration", false);
        }
        // 阻抗模式切出的“手臂回位门禁”：关节偏差超过阈值（度）时禁止切换控制器；<=0 关闭
        loadData::loadPtreeValue(pt, arm_impedance_switch_guard_deg_, "armImpedance.switchGuardDeg", false);
        // 肘关节随肩部 pitch 负向随动（仅模式3，CSP 位置控制）：
        //   肘目标 = 肘参考位 + k·min(0, 肩pitch位移)，肩 pitch 正向偏移不动。
        loadData::loadPtreeValue(pt, arm_elbow_follow_enabled_, "armImpedance.elbowFollowEnabled", false);
        loadData::loadPtreeValue(pt, arm_hold_elbow_position_, "armImpedance.holdElbowPosition", false);
        loadData::loadPtreeValue(pt, arm_elbow_follow_ratio_, "armImpedance.elbowFollowRatio", false);
        loadData::loadPtreeValue(pt, arm_elbow_follow_max_offset_deg_, "armImpedance.elbowFollowMaxOffsetDeg", false);

        // 阻抗增益：arm-sized 向量（14 维，左臂在前右臂在后）。
        // 注意：loadEigenMatrix 依赖目标矩阵预先 resize（按 rows()/cols() 读取元素），
        // 空矩阵会直接抛异常导致整个控制器加载失败，必须先 resize 再加载。
        if (pt.get_child_optional("armImpedance.kp"))
        {
          arm_impedance_kp_.resize(jointArmNum_);
          loadEigenMatrix("armImpedance.kp", arm_impedance_kp_);
        }
        if (pt.get_child_optional("armImpedance.kd"))
        {
          arm_impedance_kd_.resize(jointArmNum_);
          loadEigenMatrix("armImpedance.kd", arm_impedance_kd_);
        }

        // 校验维度：arm-sized（14），如果缺失则置空（由 ArmController 使用默认值）
        if (arm_impedance_kp_.size() != jointArmNum_ || arm_impedance_kd_.size() != jointArmNum_)
        {
          ROS_WARN("[%s] armImpedance.kp/kd dimension mismatch (kp=%ld, kd=%ld, expected=%d), using ArmController defaults",
                   name_.c_str(), arm_impedance_kp_.size(), arm_impedance_kd_.size(), jointArmNum_);
          arm_impedance_kp_.resize(0);
          arm_impedance_kd_.resize(0);
        }

        ROS_INFO("[%s] Arm impedance (mode 3) config: enabled=%s, target_source=%d, max_vel=%.2f, force_limit=%.2f, use_cst=%s, obs_input=%s, lock_wrist=%s",
                 name_.c_str(),
                 arm_impedance_enabled_ ? "true" : "false",
                 arm_impedance_target_source_,
                 arm_impedance_max_joint_vel_,
                 arm_impedance_force_limit_,
                 arm_impedance_use_cst_ ? "true" : "false",
                 arm_obs_input_enabled_ ? "true" : "false",
                 arm_impedance_lock_wrist_ ? "true" : "false");
        if (arm_impedance_kp_.size() > 0)
        {
          ROS_INFO("[%s]   kp=[%.1f..%.1f], kd=[%.2f..%.2f]",
                   name_.c_str(),
                   arm_impedance_kp_.minCoeff(), arm_impedance_kp_.maxCoeff(),
                   arm_impedance_kd_.minCoeff(), arm_impedance_kd_.maxCoeff());
        }
      }

      // 加载笛卡尔空间阻抗控制参数（模式4，仅 amp_wild_imp_rl_param.info 配置了 armCartesianImpedance 段才启用）
      if (pt.find("armCartesianImpedance") != pt.not_found())
      {
        loadData::loadPtreeValue(pt, arm_cartesian_impedance_enabled_, "armCartesianImpedance.enabled", false);
        loadData::loadPtreeValue(pt, arm_cartesian_kx_, "armCartesianImpedance.kx", false);
        loadData::loadPtreeValue(pt, arm_cartesian_dx_, "armCartesianImpedance.dx", false);
        loadData::loadPtreeValue(pt, arm_cartesian_ee_frame_mode_, "armCartesianImpedance.eeFrame", false);
        loadData::loadPtreeValue(pt, arm_cartesian_force_est_gain_, "armCartesianImpedance.forceEstGain", false);

        ROS_INFO("[%s] Arm cartesian impedance (mode 4) config: enabled=%s, kx=%.1f N/m, dx=%.1f N·s/m, ee_frame=%d, force_est_gain=%.1f",
                 name_.c_str(),
                 arm_cartesian_impedance_enabled_ ? "true" : "false",
                 arm_cartesian_kx_,
                 arm_cartesian_dx_,
                 arm_cartesian_ee_frame_mode_,
                 arm_cartesian_force_est_gain_);
      }
    }

    // 是否启用腰部控制覆盖功能（对应 skw_rl_param.info 中 use_external_waist_controller）
    bool waist_command_replacement_enabled = false;
    loadData::loadPtreeValue(pt, waist_command_replacement_enabled, "use_external_waist_controller", false);
    use_external_waist_controller(waist_command_replacement_enabled);
    ROS_INFO("[%s] Waist command replacement enabled: %s", name_.c_str(), waist_command_replacement_enabled ? "true" : "false");
    
    // 加载腰部控制参数（用于 WaistController）
    if (waist_command_replacement_enabled && waistNum_ > 0)
    {
      loadData::loadPtreeValue(pt, waist_mode_interpolation_velocity_, "waistControllerParam.modeInterpolationVelocity", false);
      loadData::loadPtreeValue(pt, waist_mode2_cutoff_freq_, "waistControllerParam.mode2CutoffFreq", false);
      
      // 读取 kp 和 kd，如果未指定则使用默认值
      double waist_kp_default = 10.0;
      double waist_kd_default = 2.0;
      loadData::loadPtreeValue(pt, waist_kp_default, "waistControllerParam.kp", false);
      loadData::loadPtreeValue(pt, waist_kd_default, "waistControllerParam.kd", false);
      
      // 将标量值转换为向量（所有腰部关节使用相同的 kp 和 kd）
      waist_kp_from_config_ = Eigen::VectorXd::Constant(waistNum_, waist_kp_default);
      waist_kd_from_config_ = Eigen::VectorXd::Constant(waistNum_, waist_kd_default);
      
      ROS_INFO("[%s] Waist control parameters loaded: mode_interpolation_velocity=%.3f rad/s, mode2_cutoff_freq=%.1f Hz, kp=%.1f, kd=%.1f",
               name_.c_str(), waist_mode_interpolation_velocity_, waist_mode2_cutoff_freq_, waist_kp_default, waist_kd_default);
    }
    
    // 是否启用行走时腰部0位跟踪功能（忽略RL输出的腰部action，直接跟踪默认位置）
    loadData::loadPtreeValue(pt, waist_zero_tracking_enabled_, "waistZeroTrackingEnabled", false);
    ROS_INFO("[%s] Waist zero tracking in walking enabled: %s", name_.c_str(), waist_zero_tracking_enabled_ ? "true" : "false");

    // 加载站立切换到行走时的支撑腿髋关节roll偏置参数
    loadData::loadPtreeValue(pt, stanceToWalkHipRollBias_, "stanceToWalkHipRollBias", false);
    loadData::loadPtreeValue(pt, stanceToWalkBiasDuration_, "stanceToWalkBiasDuration", false);
    
    ROS_INFO("[%s] Stance-to-walk hip roll bias parameters: bias=%.4f rad, duration=%.4f s",
             name_.c_str(), stanceToWalkHipRollBias_, stanceToWalkBiasDuration_);

    // 加载YAW补偿参数
    yaw_compensation_enabled_ = false;
    if (pt.find("yawCompensation") != pt.not_found()) {
      loadData::loadPtreeValue(pt, yaw_compensation_enabled_, "yawCompensation.enabled", false);
      loadData::loadPtreeValue(pt, yaw_compensation_x_bias_, "yawCompensation.xBias", false);
      loadData::loadPtreeValue(pt, yaw_compensation_threshold_, "yawCompensation.threshold", false);
      loadData::loadPtreeValue(pt, yaw_compensation_x_velocity_threshold_, "yawCompensation.xVelocityThreshold", false);
      loadData::loadPtreeValue(pt, yaw_compensation_separate_enabled_, "yawCompensation.enableSeparateCompensation", false);
      loadData::loadPtreeValue(pt, yaw_compensation_x_bias_clockwise_, "yawCompensation.xBiasClockwise", false);
      loadData::loadPtreeValue(pt, yaw_compensation_x_bias_counterclockwise_, "yawCompensation.xBiasCounterclockwise", false);
      
      ROS_INFO("[%s] YAW compensation loaded: enabled=%s, xBias=%.4f, threshold=%.4f, xVelThreshold=%.4f, separate=%s",
               name_.c_str(), 
               yaw_compensation_enabled_ ? "true" : "false",
               yaw_compensation_x_bias_,
               yaw_compensation_threshold_,
               yaw_compensation_x_velocity_threshold_,
               yaw_compensation_separate_enabled_ ? "true" : "false");
      if (yaw_compensation_enabled_ && yaw_compensation_separate_enabled_) {
        ROS_INFO("[%s] YAW separate compensation: clockwise=%.4f, counterclockwise=%.4f",
                 name_.c_str(), yaw_compensation_x_bias_clockwise_, yaw_compensation_x_bias_counterclockwise_);
      }
    } else {
      ROS_INFO("[%s] YAW compensation not found in config, using defaults (disabled)", name_.c_str());
    }

    const auto networkModelFile = pt.get<std::string>("networkModelFile");
    if (use_arm_angle_policy_)
    {
      // Paused members can reload a config with arm replacement disabled or the section removed.
      const auto turn_setting = [&](const char* key, double fallback) {
        return arm_command_replacement_enabled ? pt.get<double>(key, fallback) : fallback;
      };
      arm_obs_turn_full_deg_ = turn_setting("armImpedance.obsTurnFullDeg", 0.0);
      arm_obs_turn_pitch_clip_deg_ = turn_setting("armImpedance.obsTurnPitchClipDeg", 0.0);
      arm_obs_turn_forward_min_scale_ = turn_setting("armImpedance.obsTurnForwardMinScale", 1.0);
      if (!(arm_obs_turn_forward_min_scale_ >= 0.0 && arm_obs_turn_forward_min_scale_ <= 1.0))
      {
        ROS_WARN("[%s] armImpedance.obsTurnForwardMinScale must be in [0, 1], using 1.0", name_.c_str());
        arm_obs_turn_forward_min_scale_ = 1.0;
      }
      actionScaleTestRL_.tail(jointArmNum_).setZero();
      ROS_INFO("[%s] Angle-guided SOFT policy: %s", name_.c_str(), networkModelFile.c_str());
    }
    // RLControllerBase 的 actions_ 是在 inferenceThreadFunc 里用的，这里只配置 compiled_model_
    nh_.getParam("/network_model_file", networkModelPath_); // 或者直接在 rlParamFile 里拼路径
    networkModelPath_ = networkModelPath_ + networkModelFile;

    // singleInputData 部分：key -> [startIdx, numIdx, obsScale]
    if (verbose)
    {
      std::cerr << "\n #### singleInputData:";
      std::cerr << "\n #### =============================================================================\n";
    }

    numSingleObs_ = 0;
    singleInputDataKeys_.clear();
    singleInputDataID_.clear();
    inputDeque_.clear();
    for (const auto &pair : pt)
    {
      if (pair.first == "singleInputData")
      {
        for (const auto &pair2 : pair.second)
        {
          singleInputDataKeys_.push_back(pair2.first);
          double startIdx = 0, numIdx = 0, obsScale = 0;
          loadData::loadPtreeValue(pt, startIdx, "singleInputData." + pair2.first + ".startIdx", verbose);
          loadData::loadPtreeValue(pt, numIdx, "singleInputData." + pair2.first + ".numIdx", verbose);
          loadData::loadPtreeValue(pt, obsScale, "singleInputData." + pair2.first + ".obsScales", verbose);
          numSingleObs_ += static_cast<int>(numIdx);
          singleInputDataID_[pair2.first] = Eigen::Vector3d(startIdx, numIdx, obsScale);
        }
      }
    }
    

    if (numSingleObs_ <= 0)
    {
      ROS_ERROR("[%s] numSingleObs_ invalid", name_.c_str());
      return false;
    }

    // 分配观测缓存
    singleInputData_.resize(numSingleObs_);
    singleInputData_.setZero();
    networkInputDataRL_.resize(numSingleObs_ * frameStack_);
    networkInputDataRL_.setZero();
    for (int i = 0; i < frameStack_; i++)
    {
      inputDeque_.push_back(singleInputData_);
    }

    // OpenVINO 模型
    compiled_model_ = core_.compile_model(networkModelPath_, "CPU");

    // 动作维度
    num_actions_ = jointNum_ + jointArmNum_ + waistNum_;
    if (use_arm_angle_policy_)
      previous_raw_policy_action_.setZero(num_actions_);
    setCurrentAction(Eigen::VectorXd::Zero(num_actions_));

    // 初始化髋关节pitch角度索引
    // 对于非roban机型：leg_l3_joint=2, leg_r3_joint=8
    // 对于roban机型：leg_l3_joint=waistNum_+2, leg_r3_joint=waistNum_+8
    leftHipPitchIdx_ = is_roban_ ? (waistNum_ + 2) : 2;
    rightHipPitchIdx_ = is_roban_ ? (waistNum_ + 8) : 8;

    const std::string prefixCommandData_ = "commandData";
    const std::vector<std::pair<std::string, double CommandDataRL::*>> cmdInitalList = {
        {"cmdVelLineX", &CommandDataRL::cmdVelLineX_},
        {"cmdVelLineY", &CommandDataRL::cmdVelLineY_},
        {"cmdVelLineZ", &CommandDataRL::cmdVelLineZ_},
        {"cmdVelAngularX", &CommandDataRL::cmdVelAngularX_},
        {"cmdVelAngularY", &CommandDataRL::cmdVelAngularY_},
        {"cmdVelAngularZ", &CommandDataRL::cmdVelAngularZ_},
        {"cmdStance", &CommandDataRL::cmdStance_},
    };
    const std::vector<std::pair<std::string, double CommandDataRL::*>> cmdScaleList = {
        {"cmdVelLineX", &CommandDataRL::cmdVelScaleLineX_},
        {"cmdVelLineY", &CommandDataRL::cmdVelScaleLineY_},
        {"cmdVelLineZ", &CommandDataRL::cmdVelScaleLineZ_},
        {"cmdVelAngularX", &CommandDataRL::cmdVelScaleAngularX_},
        {"cmdVelAngularY", &CommandDataRL::cmdVelScaleAngularY_},
        {"cmdVelAngularZ", &CommandDataRL::cmdVelScaleAngularZ_},
        {"cmdStance", &CommandDataRL::cmdScaleStance_}};
    for (const auto &[cmdName, cmdMember] : cmdInitalList)
    {
      loadData::loadPtreeValue(pt, initial_cmd_.*cmdMember, prefixCommandData_ + ".inital." + cmdName, false);
    }
    for (const auto &[cmdName, cmdMember] : cmdScaleList)
    {
      loadData::loadPtreeValue(pt, initial_cmd_.*cmdMember, prefixCommandData_ + ".scale." + cmdName, false);
    }

    // 加载 X 负向单独缩放系数（非 amp_hand_controller 使用）
    if (!is_amp_hand_controller_)
    {
      loadData::loadPtreeValue(pt, cmdVelLineXNegScale_, "commandData.scale.cmdVelLineXNegScale", false);
      loadData::loadPtreeValue(pt, cmdVelLineXNegScaleExternalArm_, "commandData.scale.cmdVelLineXNegScaleExternalArm", false);
    }

    ROS_INFO("[%s] loadConfig done. num_actions_=%d, numSingleObs_=%d, frameStack_=%d",
             name_.c_str(), num_actions_, numSingleObs_, frameStack_);
    return true;
  }

  const Eigen::VectorXd& AmpWalkController::getActiveDefaultJointPos(const CommandDataRL& cmd) const
  {
    const bool is_truly_standing =
        has_stand_default_joint_state_ &&
        cmd.cmdStance_ >= 0.5 &&
        std::abs(cmd.cmdVelLineX_) < stand_velocity_threshold_ &&
        std::abs(cmd.cmdVelAngularZ_) < stand_angular_velocity_threshold_;
    return is_truly_standing ? standDefaultJointPosRL_ : defalutJointPosRL_;
  }

  void AmpWalkController::reset()
  {
    phase_ = 0.0;
    episodeLength_ = 0;
    currentCycleTime_ = cycleTime_;
    actions_.setZero();
    if (use_arm_angle_policy_)
      clear_history_requested_.store(true, std::memory_order_release);
    has_valid_phase_ = false;
    external_phase_override_enabled_ = false;
    // networkInputDataRL_ / singleInputData_ / inputDeque_ 清零，避免 VMP->AMP 切换时带入过期历史帧
    networkInputDataRL_.setZero();
    singleInputData_.setZero();
    for (auto& frame : inputDeque_)
    {
      frame.setZero();
    }
    yaw_offset_initialized_ = false;
    
    // 重置手臂控制器状态
    if (arm_controller_)
    {
      arm_controller_->reset();
    }
    arm_takeover_blender_.reset();
    last_stance_state_for_blend_ = true;  // 初始化为站立状态
    smoothed_stance_height_cmd_ = 0.0;
    filtered_squat_height_cmd_ = 0.0;
    squat_posture_deep_seen_ = false;
    prev_stand_up_knee_rad_ = 0.0;
    stand_up_knee_prev_initialized_ = false;
    roll_compensation_closed_loop_initialized_ = false;
    roll_compensation_filtered_roll_rad_ = 0.0;
    roll_compensation_target_roll_rad_ = 0.0;
    roll_compensation_integral_rad_sec_ = 0.0;
    
    ROS_INFO("[%s] reset", name_.c_str());
    sensor_data_updated_ = false;
  }
  void AmpWalkController::pause()
  {
    RLControllerBase::pause();
    last_pause_time_ = ros::Time::now();
    if (gait_receiver_)
    {
      gait_receiver_->setEnabled(false);
    }

    // Ruiwo 手臂增益已通过 joint_cmd 实时下发，无需单独调用 ROS 服务切换
  }
  void AmpWalkController::resume()
  {
    RLControllerBase::resume();
    if (gait_receiver_)
    {
      gait_receiver_->resetVelocityState();
      gait_receiver_->setEnabled(true);
    }

    // Ruiwo 手臂增益已通过 motor_pdo_kp/kd（skw_rl_param.info）在 joint_cmd 中实时下发

    ROS_INFO("[%s] Controller resumed, reset state", name_.c_str());
    reset();
  }

  //waao：热启动策略
  void AmpWalkController::resumeWarm()
  {
    if (gait_receiver_)
    {
      gait_receiver_->setEnabled(true);
    }
    sensor_data_updated_ = false;
    // RL->RL 插值会对刚被 pause 的 source 控制器立即 resumeWarm 继续推理，此时历史仍有效不能清；
    // 只有暂停超过 kStaleHistoryPauseSec（历史已过期）时才清零
    constexpr double kStaleHistoryPauseSec = 0.1;
    const bool history_stale =
        last_pause_time_.isZero() || (ros::Time::now() - last_pause_time_).toSec() > kStaleHistoryPauseSec;
    if (clearHistoryOnWarmResume_ && history_stale)
    {
      // The inference thread owns the history buffers. Request their reset
      // before resuming so warm activation cannot race deque updates.
      clear_history_requested_.store(true, std::memory_order_release);
    }
    RLControllerBase::resume();
    ROS_INFO("[%s] Controller warm-resumed without reset", name_.c_str());
  }

  bool AmpWalkController::requestToExit() const
  {
    if (!sensor_data_updated_)
    {
      return false;
    }
    // 获取当前机器人状态（线程安全）
    Eigen::VectorXd state = getRobotState();
    
    // 检查状态是否有效（至少需要12维：位置3 + 姿态3 + 速度3 + 角速度3）
    if (state.size() < 12)
    {
      // 状态数据不足，无法判断，返回false
      return false;
    }
    
    // 从状态中提取姿态角（欧拉角）
    // state格式: [yaw(0), pitch(1), roll(2), ...]
    double roll = state(2);   // angular_x
    double pitch = state(1);  // angular_y
    
    // 转换为度数以便判断
    const double roll_deg = std::abs(roll) * 180.0 / M_PI;
    const double pitch_deg = std::abs(pitch) * 180.0 / M_PI;
    
    // 如果 roll 或 pitch 的绝对值大于60度，判断为倒地
    const double fall_threshold_deg = 60.0;
    bool is_fallen = (roll_deg > fall_threshold_deg) || (pitch_deg > fall_threshold_deg);
    
    if (is_fallen)
    {
      ROS_WARN_THROTTLE(1.0, "[%s] Detected fall: roll=%.2f deg, pitch=%.2f deg, requesting exit", 
                       name_.c_str(), roll_deg, pitch_deg);
    }
    
    return is_fallen;
  }

  bool AmpWalkController::isAllowToExit() const
  {
    if (!gait_receiver_)
    {
      // 没有 gait_receiver_，默认返回 true（stance）
      return true;
    }
    
    auto cmd = gait_receiver_->getCurrentCommand();
    // cmdStance_ == 1 表示 stance 模式，== 0 表示行走模式
    return cmd.cmdStance_ >= 0.5;  // 使用 0.5 作为阈值，兼容浮点数比较
  }

  double AmpWalkController::getWalkingPhaseRad() const
  {
    double phase_rad = std::fmod(phase_, 1.0) * 2.0 * M_PI;
    if (phase_rad < 0.0)
    {
      phase_rad += 2.0 * M_PI;
    }
    return phase_rad;
  }

  double AmpWalkController::getWalkingFrequencyHz() const
  {
    return (currentCycleTime_ > 1e-6) ? (1.0 / currentCycleTime_) : 0.0;
  }

  void AmpWalkController::setExternalPhaseOverride(bool enabled,
                                                   double sin_phase,
                                                   double cos_phase,
                                                   double gait_frequency_hz)
  {
    external_phase_override_enabled_ = enabled;
    external_phase_sin_ = sin_phase;
    external_phase_cos_ = cos_phase;
    external_phase_frequency_hz_ = gait_frequency_hz;
  }

  void AmpWalkController::resetGaitCommandState(bool stance_mode)
  {
    if (gait_receiver_)
    {
      gait_receiver_->resetCommandState(stance_mode);
    }
  }

  bool AmpWalkController::getGaitCommandState(CommandDataRL& command) const
  {
    if (!gait_receiver_)
    {
      return false;
    }
    command = gait_receiver_->getCurrentCommand();
    return true;
  }

  void AmpWalkController::setGaitCommandState(const CommandDataRL& command)
  {
    if (gait_receiver_)
    {
      gait_receiver_->overrideCommandState(command);
    }
  }

  void AmpWalkController::setSwitchVelocityScale(double scale)
  {
    if (gait_receiver_)
    {
      gait_receiver_->setSwitchVelocityScale(scale);
    }
  }

  void AmpWalkController::inheritGaitCommandState(const AmpWalkController& source)
  {
    if (gait_receiver_ && source.gait_receiver_)
      gait_receiver_->inheritCommandState(*source.gait_receiver_);
  }

  void AmpWalkController::setCommandBufferCallback(std::function<bool()> callback)
  {
    if (gait_receiver_)
    {
      gait_receiver_->setCommandBufferCallback(std::move(callback));
    }
  }

  void AmpWalkController::setGaitExecutionGate(bool blocked, bool stance)
  {
    if (gait_receiver_)
    {
      gait_receiver_->setExecutionGate(blocked, stance);
    }
  }

  void AmpWalkController::setExternalCommandBufferCallback(std::function<bool()> callback)
  {
    external_command_buffer_callback_ = std::move(callback);
    if (arm_controller_)
    {
      arm_controller_->setExternalCommandBufferCallback(external_command_buffer_callback_);
    }
    if (waist_controller_)
    {
      waist_controller_->setExternalCommandBufferCallback(external_command_buffer_callback_);
    }
  }

  bool AmpWalkController::hasNearZeroGaitCommand(double linear_thresh, double angular_thresh) const
  {
    if (!gait_receiver_)
    {
      return true;
    }
    const auto cmd = gait_receiver_->getCurrentCommand();
    const double linear_norm = std::hypot(cmd.cmdVelLineX_, cmd.cmdVelLineY_);
    return linear_norm < linear_thresh &&
           std::abs(cmd.cmdVelLineZ_) < linear_thresh &&
           std::abs(cmd.cmdVelAngularZ_) < angular_thresh;
  }

  bool AmpWalkController::isInPlaceSteppingActive() const
  {
    return gait_receiver_ && gait_receiver_->isInPlaceSteppingActive();
  }

  bool AmpWalkController::isInPlaceWalkingCommand(double linear_thresh, double angular_thresh) const
  {
    return gait_receiver_ && gait_receiver_->isInPlaceWalkingCommand(linear_thresh, angular_thresh);
  }

  //waao：计算关节参考
  Eigen::VectorXd AmpWalkController::getCurrentJointReference() const
  {
    const int total_joints = jointNum_ + jointArmNum_ + waistNum_;
    Eigen::VectorXd q_ref = defalutJointPosRL_.head(total_joints);
    const Eigen::VectorXd action = getCurrentAction();
    if (action.size() >= total_joints && actionScaleTestRL_.size() >= total_joints)
    {
      q_ref.array() += action.head(total_joints).array() * actionScale_ * actionScaleTestRL_.head(total_joints).array();
      if (enable_elbow_scale_)
      {
        q_ref[16] += action[16] * actionScaleTestRL_[16] * (0.2 - actionScale_);
        q_ref[20] += action[20] * actionScaleTestRL_[20] * (0.2 - actionScale_);
      }
    }
    return q_ref;
  }


  bool AmpWalkController::shouldRunInference() const
  {
    if (state_ != ControllerState::RUNNING)
      return false;

    if (!gait_receiver_)
      return false;
    return RLControllerBase::shouldRunInference();
  }

  double AmpWalkController::applyTinyCmdXClip(double cmdx) const
  {
    if (!tiny_cmdx_clip_enabled_)
    {
      return cmdx;
    }
    if (cmdx >= tiny_cmdx_clip_min_ && cmdx < tiny_cmdx_clip_max_)
    {
      return tiny_cmdx_clip_max_;
    }
    return cmdx;
  }

  double AmpWalkController::applyTinyCmdYClip(double cmdy) const
  {
    if (!tiny_cmdy_clip_enabled_)
    {
      return cmdy;
    }
    const double abs_cmdy = std::abs(cmdy);
    if (abs_cmdy >= tiny_cmdy_clip_min_ && abs_cmdy < tiny_cmdy_clip_max_)
    {
      return cmdy >= 0.0 ? tiny_cmdy_clip_max_ : -tiny_cmdy_clip_max_;
    }
    return cmdy;
  }

  void AmpWalkController::applyLowSpeedKickStart(CommandDataRL& cmd)
  {
    if (!low_speed_kick_enabled_ || !is_amp_hand_controller_)
    {
      return;
    }

    const auto cancel_kick = [&]() { low_speed_kick_remaining_steps_ = 0; };

    static constexpr double kKickAccelEpsilon = 1e-4;
    const double abs_cmd_x = std::abs(cmd.cmdVelLineX_);
    const double abs_prev_cmd_x = std::abs(prev_raw_cmd_vel_line_x_);
    if (abs_cmd_x + kKickAccelEpsilon < abs_prev_cmd_x)
    {
      cancel_kick();
      return;
    }

    if (cmd.cmdStance_ >= 1.0)
    {
      cancel_kick();
      return;
    }

    const bool in_kick_trigger_range =
        std::abs(cmd.cmdVelLineX_ - low_speed_kick_trigger_velocity_) <=
            low_speed_kick_trigger_tolerance_ &&
        std::abs(cmd.cmdVelLineY_) < low_speed_kick_lateral_threshold_ &&
        std::abs(cmd.cmdVelAngularZ_) < low_speed_kick_yaw_threshold_;

    if (!in_kick_trigger_range)
    {
      cancel_kick();
      return;
    }

    if (low_speed_kick_remaining_steps_ > 0)
    {
      cmd.cmdVelLineX_ = low_speed_kick_velocity_;
      --low_speed_kick_remaining_steps_;
      return;
    }

    if (abs_prev_cmd_x < low_speed_kick_rest_threshold_ &&
        abs_cmd_x > abs_prev_cmd_x + kKickAccelEpsilon)
    {
      cmd.cmdVelLineX_ = low_speed_kick_velocity_;
      low_speed_kick_remaining_steps_ = low_speed_kick_duration_steps_ - 1;
      ROS_INFO_THROTTLE(1.0, "[%s] Low-speed kick start: cmd_x %.2f for %d steps",
                        name_.c_str(), low_speed_kick_velocity_, low_speed_kick_duration_steps_);
    }
  }

  void AmpWalkController::applyLowSpeedYawKickStart(CommandDataRL& cmd)
  {
    if (!low_speed_yaw_kick_enabled_ || !is_amp_hand_controller_)
    {
      return;
    }

    const auto cancel_kick = [&]() { low_speed_yaw_kick_remaining_steps_ = 0; };

    static constexpr double kKickAccelEpsilon = 1e-4;
    const double abs_angz = std::abs(cmd.cmdVelAngularZ_);
    const double abs_prev_angz = std::abs(prev_raw_cmd_vel_angular_z_);
    if (abs_angz + kKickAccelEpsilon < abs_prev_angz)
    {
      cancel_kick();
      return;
    }

    if (cmd.cmdStance_ >= 1.0)
    {
      cancel_kick();
      return;
    }

    const bool in_kick_trigger_range =
        std::abs(abs_angz - low_speed_yaw_kick_trigger_angular_velocity_) <=
            low_speed_yaw_kick_trigger_tolerance_ &&
        std::abs(cmd.cmdVelLineX_) < low_speed_yaw_kick_forward_threshold_ &&
        std::abs(cmd.cmdVelLineY_) < low_speed_yaw_kick_lateral_threshold_;

    if (!in_kick_trigger_range)
    {
      cancel_kick();
      return;
    }

    if (low_speed_yaw_kick_remaining_steps_ > 0)
    {
      cmd.cmdVelAngularZ_ =
          low_speed_yaw_kick_sign_ * low_speed_yaw_kick_angular_velocity_;
      --low_speed_yaw_kick_remaining_steps_;
      return;
    }

    if (abs_prev_angz < low_speed_yaw_kick_rest_threshold_ &&
        abs_angz > abs_prev_angz + kKickAccelEpsilon)
    {
      low_speed_yaw_kick_sign_ = cmd.cmdVelAngularZ_ >= 0.0 ? 1.0 : -1.0;
      cmd.cmdVelAngularZ_ =
          low_speed_yaw_kick_sign_ * low_speed_yaw_kick_angular_velocity_;
      low_speed_yaw_kick_remaining_steps_ = low_speed_yaw_kick_duration_steps_ - 1;
      ROS_INFO_THROTTLE(1.0, "[%s] Low-speed yaw kick start: cmd_angz %.2f for %d steps",
                        name_.c_str(),
                        low_speed_yaw_kick_sign_ * low_speed_yaw_kick_angular_velocity_,
                        low_speed_yaw_kick_duration_steps_);
    }
  }

  void AmpWalkController::applyStanceHeightStandUpSmoothing(CommandDataRL& cmd,
                                                            const SensorData& sensor_data)
  {
    stand_up_rising_active_ = false;

    if (!is_amp_hand_controller_)
    {
      return;
    }

    if (cmd.cmdStance_ < 1.0)
    {
      smoothed_stance_height_cmd_ = 0.0;
      filtered_squat_height_cmd_ = 0.0;
      prev_stand_up_knee_rad_ = 0.0;
      stand_up_knee_prev_initialized_ = false;
      return;
    }

    const bool in_posture_stance = (amp_mode_ == 1);
    const double raw_height =
        in_posture_stance ? cmd.cmdVelAngularZ_ : 0.0;
    double target_height = raw_height;
    const bool apply_squat_low_pass =
        squat_height_low_pass_enabled_ && is_roban_ && robot_version_int_ == 17;
    if (apply_squat_low_pass)
    {
      const double filter_dt =
          inference_frequency_ > 0.0 ? 1.0 / inference_frequency_ : 0.02;
      const double alpha =
          1.0 - std::exp(-2.0 * M_PI * squat_height_low_pass_cutoff_freq_ * filter_dt);
      filtered_squat_height_cmd_ +=
          alpha * (raw_height - filtered_squat_height_cmd_);
      target_height = filtered_squat_height_cmd_;
    }
    else
    {
      filtered_squat_height_cmd_ = raw_height;
    }

    smoothed_stance_height_cmd_ = target_height;
    smoothed_stance_height_cmd_ = std::max(smoothed_stance_height_cmd_, -max_stance_squat_depth_);

    if (sensor_data.jointPos_.size() > kStandUpLegR4ActionIdx_)
    {
      const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
      const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];
      const double knee = 0.5 * (knee_l + knee_r);

      if (stand_up_knee_prev_initialized_)
      {
        const double knee_diff = prev_stand_up_knee_rad_ - knee;
        stand_up_rising_active_ =
            (in_posture_stance ||
             prev_stand_up_knee_rad_ <= kStandUpPitchFullBiasKneeEnd_) &&
            knee_diff > kStandUpKneeDecreasingEpsilon_;
      }
      prev_stand_up_knee_rad_ = knee;
      stand_up_knee_prev_initialized_ = true;
    }

    if (in_posture_stance || std::abs(smoothed_stance_height_cmd_) > 1e-6)
    {
      cmd.cmdVelAngularZ_ = smoothed_stance_height_cmd_;
      cmd.cmdVelLineZ_ = smoothed_stance_height_cmd_;
    }

  }

  void AmpWalkController::applySquatPostureDefense(CommandDataRL& cmd,
                                                   const SensorData& sensor_data)
  {
    if (!is_amp_hand_controller_ || !squat_posture_defense_enabled_ ||
        sensor_data.jointPos_.size() <= kStandUpLegR4ActionIdx_)
    {
      return;
    }

    const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
    const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];
    const bool knees_deep = knee_l > squat_posture_defense_height_threshold_ &&
                            knee_r > squat_posture_defense_height_threshold_;
    const bool knees_stood = knee_l < squat_posture_defense_height_threshold_ &&
                             knee_r < squat_posture_defense_height_threshold_;

    if (amp_mode_ == 1)
    {
      if (knees_deep)
      {
        squat_posture_deep_seen_ = true;
        // 深蹲守备：屏蔽走/转/弯腰通道，保留下蹲高度命令（cmdVelLineZ_/cmdVelAngularZ_）
        cmd.cmdVelLineX_ = 0.0;
        cmd.cmdVelLineY_ = 0.0;
      }
      else if (squat_posture_deep_seen_ && knees_stood)
      {
        // 物理起身完成：退出 posture 并广播 amp_mode，遥控器/MPC 方可切模式
        squat_posture_deep_seen_ = false;
        amp_mode_ = 0;
        smoothed_stance_height_cmd_ = 0.0;
        filtered_squat_height_cmd_ = 0.0;
        publishAmpModeEvent();
        ROS_WARN("[%s] Squat posture defense: knees stood up (l=%.3f, r=%.3f), "
                 "auto exit posture mode (amp_mode=0).",
                 name_.c_str(), knee_l, knee_r);
      }
    }
  }

  bool AmpWalkController::isSquatPostureDefenseActive() const
  {
    if (!is_amp_hand_controller_ || !squat_posture_defense_enabled_ || amp_mode_ != 1)
    {
      return false;
    }

    const SensorData sensor_data = getRobotSensorData();
    const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
    const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];

    return knee_l > squat_posture_defense_height_threshold_ &&
           knee_r > squat_posture_defense_height_threshold_;
  }

  void AmpWalkController::updatePhase(const CommandDataRL& cmd)
  {
    // 基本照 humanoidController_rl.cpp::updatePhase
    // 根据速度方向选择正负限制：速度>0 用正向限制，速度<0 用负向限制
    double velLimitX = (cmd.cmdVelLineX_ >= 0)
                           ? velocityLimits_(0)
                           : (is_amp_hand_controller_ ? cmdVelLineXNeg_ : velocityLimits_(1));
    double ratio = cmd.cmdVelLineX_ / velLimitX;
    double targetCycleTime = (ratio > switch_ratio_) ? cycleTime_short_ : cycleTime_;
    if (targetCycleTime != currentCycleTime_)
    {
      double temp_phase = episodeLength_ * dt_ / currentCycleTime_;
      episodeLength_ = int((targetCycleTime / dt_) * (temp_phase - int(temp_phase)));
    }
    double alpha = 1.0;
    currentCycleTime_ = (1.0 - alpha) * currentCycleTime_ + alpha * targetCycleTime;
    
    phase_ = cmd.cmdStance_ == 1.0 ? 0.0 : episodeLength_ * dt_ / currentCycleTime_;

    commandPhase_(0) = std::sin(2 * M_PI * phase_);
    commandPhase_(1) = std::cos(2 * M_PI * phase_);
    rl_plannedMode_ = (commandPhase_(0) > 0) ? ModeNumber::SF
                    : (commandPhase_(0) < 0) ? ModeNumber::FS
                                             : ModeNumber::SS;
    has_valid_phase_ = true;
  }

  void AmpWalkController::updateObservation(const Eigen::VectorXd& state_est,
                                            const SensorData& sensor_data)
  {
    if (clear_history_requested_.exchange(false, std::memory_order_acq_rel))
    {
      previous_raw_policy_action_.setZero();
      networkInputDataRL_.setZero();
      singleInputData_.setZero();
      for (auto& frame : inputDeque_)
      {
        frame.setZero();
      }
    }
    // === 1. 从 gait receiver 获取 CommandDataRL 并更新 phase ===
    CommandDataRL cmd = gait_receiver_->getCurrentCommand();

    applyStanceHeightStandUpSmoothing(cmd, sensor_data);
    applySquatPostureDefense(cmd, sensor_data);
    
    updatePhase(cmd);

    //waao：切换过程中使用耦合相位
    // if (external_phase_override_enabled_)
    // {
    //   commandPhase_(0) = external_phase_sin_;
    //   commandPhase_(1) = external_phase_cos_;
    //   rl_plannedMode_ = (commandPhase_(0) > 0) ? ModeNumber::SF
    //                   : (commandPhase_(0) < 0) ? ModeNumber::FS
    //                                            : ModeNumber::SS;
    // }
    // 初始化 my_yaw_offset_（VMP->AMP 冷 reset 后会重新锚定当前 yaw）
    if (!yaw_offset_initialized_)
    {
      auto mat = sensor_data.quat_.toRotationMatrix();
      double current_yaw = std::atan2(mat(1, 0), mat(0, 0));
      my_yaw_offset_ = 0.0 - current_yaw;
      // 归一化到[-π, π]范围
      while (my_yaw_offset_ > M_PI) my_yaw_offset_ -= 2 * M_PI;
      while (my_yaw_offset_ < -M_PI) my_yaw_offset_ += 2 * M_PI;
      yaw_offset_initialized_ = true;
      ROS_INFO("[%s] Initialized yaw_offset: %.6f (current_yaw: %.6f)", name_.c_str(), my_yaw_offset_, current_yaw);
    }

    Eigen::VectorXd command_state(1);
    command_state << cmd.cmdStance_;
    // 速度命令 [vx, vy, omega_z]
    cmd.scale();
    const bool external_arm_control_active = is_amp_hand_controller_ &&
                                             arm_command_replacement_enabled_ &&
                                             jointArmNum_ > 0 && arm_controller_ &&
                                             arm_controller_->getMode() != 1;

    // amp_hand: 负向 cmd_x 限速；其他控制器仍使用负向缩放系数
    if (cmd.cmdVelLineX_ < 0.0)
    {
      if (is_amp_hand_controller_)
      {
        cmd.cmdVelLineX_ = std::max(cmd.cmdVelLineX_, -cmdVelLineXNeg_);
      }
      else
      {
        const double neg_scale = (arm_command_replacement_enabled_ &&
                                  jointArmNum_ > 0 && arm_controller_ &&
                                  arm_controller_->getMode() != 1)
                                     ? cmdVelLineXNegScaleExternalArm_
                                     : cmdVelLineXNegScale_;
        cmd.cmdVelLineX_ *= neg_scale;
      }
    }

    if (is_amp_hand_controller_ && enable_off_cmdy_by_cmdx_)
    {
      if (cmd.cmdVelLineX_ > kOffCmdyByCmdXThreshold_)
      {
        cmd.cmdVelLineY_ = 0.0;
      }
      if (std::abs(cmd.cmdVelLineY_) > kOffCmdxByCmdYThreshold_)
      {
        cmd.cmdVelLineX_ = 0.0;
      }
    }

    if (is_amp_hand_controller_ && enable_off_cmdy_by_cmdangz_)
    {
      if (std::abs(cmd.cmdVelAngularZ_) > kOffCmdyByCmdAngZThreshold_)
      {
        cmd.cmdVelLineY_ = 0.0;
      }
      if (std::abs(cmd.cmdVelLineY_) > kOffCmdAngZByCmdYThreshold_)
      {
        cmd.cmdVelAngularZ_ = 0.0;
      }
    }

    if (is_amp_hand_controller_ && tiny_cmdx_clip_enabled_)
    {
      cmd.cmdVelLineX_ = applyTinyCmdXClip(cmd.cmdVelLineX_);
    }

    if (is_amp_hand_controller_ && tiny_cmdy_clip_enabled_)
    {
      cmd.cmdVelLineY_ = applyTinyCmdYClip(cmd.cmdVelLineY_);
    }

    const double raw_cmd_x_before_kick = cmd.cmdVelLineX_;
    const double raw_cmd_angz_before_kick = cmd.cmdVelAngularZ_;
    applyLowSpeedKickStart(cmd);
    applyLowSpeedYawKickStart(cmd);

    applyYawCompensation(cmd);
    Eigen::Vector3d velocity_commands(cmd.cmdVelLineX_, cmd.cmdVelLineY_, cmd.cmdVelAngularZ_);

    prev_raw_cmd_vel_line_x_ = raw_cmd_x_before_kick;
    prev_raw_cmd_vel_angular_z_ = raw_cmd_angz_before_kick;
    
    // ignore_twist_cmd_（纯站立控制器，如 amp_wild_imp_controller）：twist 全 6 维
    // （linear x/y/z + angular x/y/z，含旋转）恒为 0。接收端出口已统一清零，这里再压一次，
    // 防止 kickstart / yaw 补偿 / 限速等后处理重新写回 twist。
    if (ignore_twist_cmd_)
    {
      velocity_commands.setZero();
      cmd.cmdVelLineX_ = cmd.cmdVelLineY_ = cmd.cmdVelLineZ_ = 0.0;
      cmd.cmdVelAngularX_ = cmd.cmdVelAngularY_ = cmd.cmdVelAngularZ_ = 0.0;
      cmd.cmdStance_ = 1.0;
    }

    Eigen::VectorXd tempCommand_ = cmd.getCommandRL();
    if (ignore_twist_cmd_)
    {
      tempCommand_.segment(0, 3).setZero();  // 前 3 维（twist）强制为 0
    }
    Eigen::VectorXd tempCommand_scalar_state = tempCommand_;
    tempCommand_scalar_state[3] = 1.0 - tempCommand_scalar_state[3];  // 前3维不变，第4维做 1- 操作

    // ignore_twist_cmd_ 的控制器（纯站立模式）同样强制 scalar_command 为 0，
    // 避免把训练分布之外的输入（scalar_command=1）喂给模型。
    if (ignore_twist_cmd_)
    {
      tempCommand_scalar_state[3] = 0.0;
    }

    // === 2. 状态、IMU、关节等数据，与 humanoidController_rl.cpp 一致 ===
    const Eigen::Vector3d baseEuler(state_est(2), state_est(1), state_est(0));
    const Eigen::Vector3d baseAngVel(state_est(6 + waistNum_ + jointNum_ + jointArmNum_),
                                     state_est(6 + waistNum_ + jointNum_ + jointArmNum_ + 1),
                                     state_est(6 + waistNum_ + jointNum_ + jointArmNum_ + 2));
    const Eigen::Vector3d baseLineVel = state_est.segment(9 + waistNum_ + jointNum_ + jointArmNum_, 3);
    const Eigen::Vector3d basePos = state_est.segment(3, 3);

    const Eigen::VectorXd& active_default = getActiveDefaultJointPos(cmd);
    Eigen::VectorXd jointPos = sensor_data.jointPos_ - active_default;
    Eigen::VectorXd jointVel = sensor_data.jointVel_;

    const bool virtual_arm_obs_active = is_amp_hand_controller_ &&
                                        use_virtual_arm_obs_ &&
                                        external_arm_control_active;
    // 手臂观测输入开关（armImpedance.obsInputEnabled，默认 true）：
    //   true  = 阻抗模式下手臂真实角度/速度照常喂给 onnx 模型；
    //   false = 阻抗模式下将手臂观测隔离为默认位（偏移/速度清零），
    //           模型认为手臂恒在默认位（训练分布假设）。
    // 仅阻抗模式（3/4）且外部手臂控制器接管时生效；amp_hand 的虚拟手臂观测不受此开关影响。
    const bool arm_obs_isolation_active =
        !arm_obs_input_enabled_ &&
        arm_impedance_enabled_ &&
        arm_command_replacement_enabled_ && jointArmNum_ > 0 && arm_controller_ &&
        (arm_controller_->getMode() == 3 || arm_controller_->getMode() == 4);
    if (virtual_arm_obs_active || arm_obs_isolation_active)
    {
      const int arm_start_idx = jointNum_ + waistNum_;
      jointPos.segment(arm_start_idx, jointArmNum_).setZero();
      jointVel.segment(arm_start_idx, jointArmNum_).setZero();
    }

    // 喂给 onnx 的手臂 pitch、肩 roll/yaw 和肘关节角度限幅（度）。
    // 人 / 外部控制器可以把手臂带到训练分布之外的大角度（阻抗柔顺、VR 接管等），
    // 这里把【观测】截断在 ±clip 内；只截断角度（jointPos），jointVel 保持真实值。
    // 肘单独可调（obsElbowClipDeg<=0 时沿用 obsPitchClipDeg）；<=0 关闭，配置了的控制器全模式生效。
    const double elbow_clip_deg =
        (arm_obs_elbow_clip_deg_ > 0.0) ? arm_obs_elbow_clip_deg_ : arm_obs_pitch_clip_deg_;
    if ((arm_obs_pitch_clip_deg_ > 0.0 || arm_obs_roll_clip_deg_ > 0.0 ||
         arm_obs_yaw_clip_deg_ > 0.0 || elbow_clip_deg > 0.0) &&
        jointArmNum_ > 0)
    {
      const int arm_start_idx = jointNum_ + waistNum_;
      for (int i = 0; i < jointArmNum_; ++i)
      {
        double clip_deg = 0.0;
        if (isArmElbowJoint(i))
        {
          clip_deg = elbow_clip_deg;
        }
        else if (isArmShoulderRollJoint(i))
        {
          clip_deg = arm_obs_roll_clip_deg_;
        }
        else if (isArmShoulderYawJoint(i))
        {
          clip_deg = arm_obs_yaw_clip_deg_;
        }
        else if (isArmShoulderPitchJoint(i) || isArmWristPitchJoint(i))
        {
          clip_deg = arm_obs_pitch_clip_deg_;
        }
        if (clip_deg <= 0.0)
        {
          continue;
        }
        const int idx = arm_start_idx + i;
        const double clip_rad = clip_deg * M_PI / 180.0;
        jointPos[idx] = std::max(-clip_rad, std::min(clip_rad, jointPos[idx]));
      }
    }

    if (use_arm_angle_policy_ && (arm_obs_turn_forward_min_scale_ < 1.0 || arm_obs_turn_pitch_clip_deg_ > 0.0))
    {
      const int left_shoulder_pitch = jointNum_ + waistNum_;
      const int right_shoulder_pitch = left_shoulder_pitch + jointArmNum_ / 2;
      const auto turn_ratio = [&](int shoulder_axis, double clip_deg) {
        double angle = 0.0;
        for (int shoulder_pitch : {left_shoulder_pitch, right_shoulder_pitch})
        {
          const int index = shoulder_pitch + shoulder_axis;
          const double offset = sensor_data.jointPos_[index] - active_default[index];
          if (std::isfinite(offset))
            angle = std::max(angle, std::abs(offset));
          else
            jointPos[index] = 0.0;  // 缺失的转向观测按中立位处理，另一侧仍可触发减速。
        }
        const double full_deg = arm_obs_turn_full_deg_ > 0.0 ? arm_obs_turn_full_deg_ : clip_deg;
        if (full_deg <= 0.0)
          return 0.0;
        return std::clamp(2.0 * angle / angles::from_degrees(full_deg) - 1.0, 0.0, 1.0);
      };
      const double roll_turn = turn_ratio(1, arm_obs_roll_clip_deg_);
      const double yaw_turn = turn_ratio(2, arm_obs_yaw_clip_deg_);
      const double turn = std::max(roll_turn, yaw_turn);
      const double forward_scale = 1.0 - (1.0 - arm_obs_turn_forward_min_scale_) * yaw_turn;
      const double pitch_clip = angles::from_degrees(arm_obs_turn_pitch_clip_deg_);
      for (int index : {left_shoulder_pitch, right_shoulder_pitch})
      {
        double& pitch = jointPos[index];
        pitch *= forward_scale;
        if (pitch_clip > 0.0)
        {
          const double limited = std::clamp(pitch, -pitch_clip, pitch_clip);
          pitch = (1.0 - turn) * pitch + turn * limited;
        }
      }
    }

    Eigen::VectorXd jointTorque = sensor_data.jointCurrent_;
    Eigen::Vector3d bodyAngVel = sensor_data.angularVel_;
    const Eigen::Vector3d &bodyLineAcc = sensor_data.linearAccel_;
    const Eigen::Vector3d &bodyLineFreeAcc = sensor_data.freeLinearAccel_;

    // 手臂力矩观测：隔离开关关闭时（obsInputEnabled=false）阻抗模式下手臂力矩清零隔离，
    // 与位置/速度观测保持一致的"手臂在默认位"假设。
    if (arm_obs_isolation_active)
    {
      jointTorque.segment(jointNum_ + waistNum_, jointArmNum_).setZero();
    }

    // 归一化 torque
    for (int i = 0; i < jointNum_ + jointArmNum_ + waistNum_; ++i)
      jointTorque[i] /= torqueLimitsRL_[i];

    // yaw 对齐
    auto quat_offset = Eigen::AngleAxisd(-my_yaw_offset_, Eigen::Vector3d::UnitZ()) * sensor_data.quat_;
    const Eigen::Matrix3d R = quat_offset.matrix();
    const Eigen::Vector3d bodyLineVel = R.transpose() * baseLineVel;

    const Eigen::Vector3d gravity_world(0, 0, -1);
    Eigen::Vector3d projected_gravity = R.transpose() * gravity_world;
    if (virtual_arm_obs_active)
    {
      const double virtual_arm_obs_pitch_scale =
          cmd.cmdVelLineX_ >= -0.12 ? cmd.cmdVelLineX_ : -0.1;
      double compensation_pitch_deg =
          virtual_arm_obs_pitch_scale >= -0.005
              ? kVirtualArmObsPitchBaseDeg_ +
                    kVirtualArmObsPitchCompensationDeg_ * virtual_arm_obs_pitch_scale
              : kVirtualArmObsPitchBaseDegNeg_ +
                    kVirtualArmObsPitchCompensationDegNeg_ * virtual_arm_obs_pitch_scale;

      // 手臂后摆(zarm_l1+zarm_r1)越大，越削弱 projected_gravity 后仰补偿
      if (jointArmNum_ > 4)
      {
        const int arm_start_idx = is_roban_ ? (waistNum_ + jointNum_) : (jointNum_ + waistNum_);
        const int zarm_l1_idx = arm_start_idx;
        const int zarm_r1_idx = arm_start_idx + 4;
        const double zarm_l1_back =
            std::max(0.0, sensor_data.jointPos_[zarm_l1_idx] - active_default[zarm_l1_idx]);
        const double zarm_r1_back =
            std::max(0.0, sensor_data.jointPos_[zarm_r1_idx] - active_default[zarm_r1_idx]);
        const double arm1_back_sum = std::clamp(
            zarm_l1_back + zarm_r1_back, 0.0, kVirtualArmObsArm1BackSumMaxRad_);
        compensation_pitch_deg -=
            kVirtualArmObsArm1BackPitchReductionMaxDeg_ *
            std::min(arm1_back_sum, kVirtualArmObsArm1BackSumPitchReductionFullRad_) /
            kVirtualArmObsArm1BackSumPitchReductionFullRad_;

        const double zarm_l1_back_vel = std::max(0.0, sensor_data.jointVel_[zarm_l1_idx]);
        const double zarm_r1_back_vel = std::max(0.0, sensor_data.jointVel_[zarm_r1_idx]);
        const double arm1_back_vel_sum = zarm_l1_back_vel + zarm_r1_back_vel;
        compensation_pitch_deg -=
            kVirtualArmObsArm1BackVelPitchReductionMaxDeg_ *
            std::min(arm1_back_vel_sum, kVirtualArmObsArm1BackVelSumPitchReductionFullRadPerSec_) /
            kVirtualArmObsArm1BackVelSumPitchReductionFullRadPerSec_;
      }

      const double compensation_pitch_rad = compensation_pitch_deg * M_PI / 180.0;
      projected_gravity = Eigen::AngleAxisd(-compensation_pitch_rad, Eigen::Vector3d::UnitY()) * projected_gravity;
    }

    const bool is_walking_mode = cmd.cmdStance_ < 0.5;
    double total_roll_compensation_deg = 0.0;
    if (is_amp_hand_controller_ && enable_roll_compensation_closed_loop_)
    {
      const Eigen::Matrix3d sensor_rotation = sensor_data.quat_.toRotationMatrix();
      const double measured_roll_rad = std::atan2(sensor_rotation(2, 1), sensor_rotation(2, 2));
      const double observation_dt =
          inference_frequency_ > 0.0 ? 1.0 / inference_frequency_ : 0.02;

      if (!roll_compensation_closed_loop_initialized_)
      {
        roll_compensation_filtered_roll_rad_ = measured_roll_rad;
        const double init_max_abs_roll_rad =
            roll_compensation_closed_loop_target_learning_max_abs_roll_deg_ * M_PI / 180.0;
        if (init_max_abs_roll_rad <= 1e-9 ||
            std::abs(measured_roll_rad) <= init_max_abs_roll_rad)
        {
          roll_compensation_target_roll_rad_ = measured_roll_rad;
        }
        roll_compensation_integral_rad_sec_ = 0.0;
        roll_compensation_closed_loop_initialized_ = true;
      }

      const double filter_alpha =
          std::exp(-observation_dt / roll_compensation_closed_loop_filter_time_constant_sec_);
      roll_compensation_filtered_roll_rad_ =
          filter_alpha * roll_compensation_filtered_roll_rad_ +
          (1.0 - filter_alpha) * measured_roll_rad;

      const bool roll_target_learning_active = !is_walking_mode;
      const double target_learning_max_abs_roll_rad =
          roll_compensation_closed_loop_target_learning_max_abs_roll_deg_ * M_PI / 180.0;
      const bool roll_within_target_learning_range =
          target_learning_max_abs_roll_rad <= 1e-9 ||
          std::abs(roll_compensation_filtered_roll_rad_) <= target_learning_max_abs_roll_rad;
      if (roll_target_learning_active && roll_within_target_learning_range)
      {
        // 站立时缓慢学习中立 roll；行走模式（含 amp_hand 停走 cmdStance=0）不更新零点。
        const double target_alpha =
            std::exp(-observation_dt / roll_compensation_closed_loop_target_time_constant_sec_);
        roll_compensation_target_roll_rad_ =
            target_alpha * roll_compensation_target_roll_rad_ +
            (1.0 - target_alpha) * roll_compensation_filtered_roll_rad_;
        roll_compensation_integral_rad_sec_ = 0.0;
      }

      const bool closed_loop_active =
          is_walking_mode &&
          cmd.cmdVelLineX_ > roll_compensation_closed_loop_cmd_x_min_ &&
          cmd.cmdVelLineX_ < roll_compensation_closed_loop_cmd_x_max_ &&
          std::abs(cmd.cmdVelLineY_) < roll_compensation_closed_loop_abs_cmd_y_max_ &&
          std::abs(cmd.cmdVelAngularZ_) < roll_compensation_closed_loop_abs_cmd_ang_z_max_;
      if (closed_loop_active)
      {
        const double roll_error_rad =
            roll_compensation_target_roll_rad_ - roll_compensation_filtered_roll_rad_;
        const double max_compensation_rad =
            roll_compensation_closed_loop_max_deg_ * M_PI / 180.0;
        if (roll_compensation_closed_loop_ki_ > 1e-9)
        {
          const double integral_limit =
              max_compensation_rad / roll_compensation_closed_loop_ki_;
          roll_compensation_integral_rad_sec_ = std::clamp(
              roll_compensation_integral_rad_sec_ + roll_error_rad * observation_dt,
              -integral_limit, integral_limit);
        }
        else
        {
          roll_compensation_integral_rad_sec_ = 0.0;
        }

        const double closed_loop_compensation_rad = std::clamp(
            roll_compensation_closed_loop_kp_ * roll_error_rad +
                roll_compensation_closed_loop_ki_ * roll_compensation_integral_rad_sec_,
            -max_compensation_rad, max_compensation_rad);
        total_roll_compensation_deg += closed_loop_compensation_rad * 180.0 / M_PI;
      }
    }

    if (is_amp_hand_controller_ && is_walking_mode &&
        cmd.cmdVelLineX_ > kTurnRollCompensationCmdXMin_ &&
        std::abs(cmd.cmdVelAngularZ_) > kTurnRollCompensationAbsAngZMin_)
    {
      total_roll_compensation_deg +=
          kTurnRollCompensationDeg_ * cmd.cmdVelAngularZ_;
    }

    if (std::abs(total_roll_compensation_deg) > 1e-6)
    {
      const double compensation_roll_rad = total_roll_compensation_deg * M_PI / 180.0;
      projected_gravity =
          Eigen::AngleAxisd(compensation_roll_rad, Eigen::Vector3d::UnitX()) *
          projected_gravity;
    }

    if (enable_back_arm_enhance_ && is_walking_mode &&
        cmd.cmdVelLineX_ >= -0.3 && cmd.cmdVelLineX_ <= -0.02)
    {
      projected_gravity =
          Eigen::AngleAxisd(2.7 * M_PI / 180.0, Eigen::Vector3d::UnitY()) * projected_gravity;
    }

    if (enable_standup_enhance_ && stand_up_rising_active_ &&
        sensor_data.jointPos_.size() > kStandUpLegR4ActionIdx_)
    {
      const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
      const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];
      const double knee = 0.5 * (knee_l + knee_r);
      double pitch_weight = 0.0;
      static_assert(kStandUpPitchFadeKneeStart_ < kStandUpPitchFullBiasKneeEnd_,
                    "stand-up pitch full-bias band requires fadeStart < fullEnd");
      if (knee <= kStandUpPitchFullBiasKneeEnd_ &&
          knee >= kStandUpPitchFadeKneeStart_)
      {
        // [0.55, 1.2] 满偏置
        pitch_weight = 1.0;
      }
      else if (knee > kStandUpPitchFullBiasKneeEnd_)
      {
        // > 1.2 不偏
        pitch_weight = 0.0;
      }
      else if (knee > 0.0)
      {
        // (0, 0.55) 线性淡出
        pitch_weight = std::clamp(
            knee / kStandUpPitchFadeKneeStart_,
            0.0, 1.0);
      }
      const double pitch_deg = kStandUpGravityPitchBiasDeg_ * pitch_weight;
      if (std::abs(pitch_deg) > 1e-6)
      {
        projected_gravity =
            Eigen::AngleAxisd(pitch_deg * M_PI / 180.0, Eigen::Vector3d::UnitY()) * projected_gravity;
      }
    }

    const Eigen::VectorXd local_action = use_arm_angle_policy_
        ? previous_raw_policy_action_ : getCurrentAction();

    if(cmd.cmdStance_) commanState_ << 1.0;
    else commanState_ << 0.0;

    Eigen::VectorXd scalar_commands(1);
    scalar_commands[0] = ignore_twist_cmd_ ? 0.0 : 1.0 - static_cast<double>(cmd.cmdStance_);

    // === 3. 填充 singleInputData / networkInputDataRL_ ===
    std::map<std::string, Eigen::VectorXd> singleInputDataMap = {
        // old name:
        {"base_ang_vel", bodyAngVel},
        {"projected_gravity", projected_gravity},
        {"velocity_commands", velocity_commands},
        {"scalar_commands", scalar_commands},
        {"command_state", command_state},
        {"joint_pos", jointPos},
        {"joint_vel", jointVel},
        {"actions", local_action},

        // new name:
        {"gravity_body", projected_gravity},
        {"baseEuler", baseEuler},
        {"baseAngVel", baseAngVel},
        {"baseLineVel", baseLineVel},
        {"basePos", basePos},
        {"jointPos", jointPos},
        {"jointVel", jointVel},
        {"jointTorque", jointTorque},
        {"bodyAngVel", bodyAngVel},
        {"bodyLineAcc", bodyLineAcc},
        {"bodyLineFreeAcc", bodyLineFreeAcc},
        {"bodyLineVel", bodyLineVel},
        {"commandPhase", commandPhase_},
        {"command_state", commanState_},
        {"command", tempCommand_},
        {"command_scalar_state", tempCommand_scalar_state},
        {"action", local_action}
    };

    // Dual inference must not interleave two differently scaled model inputs on
    // one curve. Keep per-member observations and a selected-member legacy view.
    const bool publish_legacy_observation = !observation_owner_ || observation_owner_();
    const auto publish_observation = [&](const std::string& suffix, const Eigen::VectorXd& value) {
      if (!ros_logger_) return;
      if (observation_owner_)
        ros_logger_->publishVector("/rl_controller/" + name_ + suffix, value);
      if (publish_legacy_observation)
        ros_logger_->publishVector("/rl_controller" + suffix, value);
    };

    // Fill singleInputData（与humanoidController一致）
    if (!singleInputDataKeys_.empty())
    {
      // 如果配置了singleInputData，使用配置的方式填充（与humanoidController一致）
      int index = 0;
      for (const auto &key : singleInputDataKeys_)
      {
        const auto &value = singleInputDataID_[key];
        singleInputData_.segment(index, value[1]) = singleInputDataMap.at(key).segment(value[0], value[1]) * value[2];
        index += value[1];
        if (ros_logger_)
        {
          publish_observation("/InputData/" + key, singleInputDataMap.at(key).segment(value[0], value[1]) * value[2]);
        }
      }
    }
    else
    {
      ROS_ERROR("[%s] singleInputDataKeys_ is empty, cannot build observation", name_.c_str());
      singleInputData_.setZero();
    }
    
    // Clip and update inputDeque_（与humanoidController一致）
    inputDeque_.push_back(singleInputData_);
    inputDeque_.pop_front();

    // Update networkInputData_（与humanoidController一致）
    if (frameStackTermMajor_ && frameStack_ > 1)
    {
      // term-major 布局（H6 六帧模型专用）：
      // 训练端（mjlab observation_manager flatten_history_dim=True）采用 term-major ordering：
      //   [term0: f0..f5][term1: f0..f5]...[termN: f0..f5]
      // 即每个观测 term 的 frameStack_ 帧连续排列；而 singleInputData_ 是按 term 顺序排列的
      // 单帧数据（frame-major 内层），因此这里对每个 term 遍历所有历史帧，取出该 term 切片依次写入。
      // 例如 91 维单帧按 (3,3,3,1,27,27,27) 拆分为 7 个 term 后：
      //   [bav: 6*3][grav: 6*3][velcmd: 6*3][scalar: 6*1][jpos: 6*27][jvel: 6*27][act: 6*27] = 546
      int outIdx = 0;
      int termOffset = 0;  // 当前 term 在 singleInputData_ 中的起始偏移（按配置顺序累加 numIdx）
      for (const auto &key : singleInputDataKeys_)
      {
        const int termDim = static_cast<int>(singleInputDataID_[key][1]);  // numIdx
        for (int i = 0; i < frameStack_; ++i)
        {
          networkInputDataRL_.segment(outIdx, termDim) =
              inputDeque_[i].segment(termOffset, termDim);
          outIdx += termDim;
        }
        termOffset += termDim;
      }
    }
    else
    {
      // frame-major 布局（默认，与 humanoidController 一致）：[frame0: 91][frame1: 91]...
      for (int i = 0; i < frameStack_; ++i)
      {
        networkInputDataRL_.segment(i * numSingleObs_, numSingleObs_) = inputDeque_[i];
      }
    }
    
    // 发布观测数据（如果ros_logger_可用）
    if (ros_logger_)
    {
      publish_observation("/singleInputData", singleInputData_);
    }
  }

  void AmpWalkController::applyYawCompensation(CommandDataRL& command) const
  {
    if (yaw_compensation_enabled_ &&
        std::abs(command.cmdVelAngularZ_) > yaw_compensation_threshold_ &&
        std::abs(command.cmdVelLineX_) < yaw_compensation_x_velocity_threshold_)
    {
      const double directional_bias = command.cmdVelAngularZ_ > 0.0
                                          ? yaw_compensation_x_bias_counterclockwise_
                                          : yaw_compensation_x_bias_clockwise_;
      command.cmdVelLineX_ += yaw_compensation_separate_enabled_
                                  ? directional_bias : yaw_compensation_x_bias_;
    }
  }

  bool AmpWalkController::inference(const Eigen::VectorXd& observation,
                                    Eigen::VectorXd& action)
  {
    try
    {
      infer_request_ = compiled_model_.create_infer_request();
      const auto input_port = compiled_model_.input();

      const auto expected_input_shape = input_port.get_shape();
      const size_t expected_input_length = expected_input_shape[1];
      const size_t actual_input_length = networkInputDataRL_.size();

      if (actual_input_length != expected_input_length)
      {
        ROS_ERROR_THROTTLE(1.0,
                           "[%s] networkInputDataRL_ size mismatch: actual=%ld vs expected=%ld",
                           name_.c_str(), actual_input_length, expected_input_length);
        action = Eigen::VectorXd::Zero(num_actions_);
        return false;
      }

      Eigen::VectorXf float_network_input = networkInputDataRL_.cast<float>();
      ov::Tensor input_tensor(input_port.get_element_type(),
                              input_port.get_shape(),
                              float_network_input.data());
      infer_request_.set_input_tensor(input_tensor);
      infer_request_.start_async();
      infer_request_.wait();

      const auto output_tensor = infer_request_.get_output_tensor();
      const size_t output_buf_length = output_tensor.get_size();
      const auto output_buf = output_tensor.data<float>();
      const size_t expected_output_length =
          withArm_ ? jointNum_ + jointArmNum_ + waistNum_ : jointNum_ + waistNum_;

      if (output_buf_length != expected_output_length)
      {
        ROS_ERROR_THROTTLE(1.0,
                           "[%s] Output size mismatch: actual=%ld vs expected=%ld (withArm_=%d)",
                           name_.c_str(), output_buf_length, expected_output_length, withArm_);
        action = Eigen::VectorXd::Zero(num_actions_);
        return false;
      }

      action.resize(output_buf_length);
      for (int i = 0; i < static_cast<int>(output_buf_length); ++i)
        action[i] = output_buf[i];

      // The angle-guided SOFT actor reads its raw actions back in the next observation.
      if (use_arm_angle_policy_)
        previous_raw_policy_action_ = action;
      clip(action, clipActions_);

      if (is_amp_hand_controller_ && lateral_elbow_fix_ && action.size() == 21)
      {
        CommandDataRL elbowCmd = gait_receiver_->getPolicyCommand();
        elbowCmd.scale();

        const bool external_arm_control_active = arm_command_replacement_enabled_ &&
                                                 jointArmNum_ > 0 && arm_controller_ &&
                                                 arm_controller_->getMode() != 1;
        if (elbowCmd.cmdVelLineX_ < 0.0)
        {
          if (is_amp_hand_controller_)
          {
            elbowCmd.cmdVelLineX_ = std::max(elbowCmd.cmdVelLineX_, -cmdVelLineXNeg_);
          }
          else
          {
            const double neg_scale = external_arm_control_active ? cmdVelLineXNegScaleExternalArm_
                                                                 : cmdVelLineXNegScale_;
            elbowCmd.cmdVelLineX_ *= neg_scale;
          }
        }

        const bool is_lateral_move_command =
            std::abs(elbowCmd.cmdVelLineX_) < 0.2 &&
            std::abs(elbowCmd.cmdVelAngularZ_) < 0.2 &&
            std::abs(elbowCmd.cmdVelLineY_) > 0.1;
        if (is_lateral_move_command)
        {
          // kuavo_v17 action order: zarm_l4_joint=16, zarm_r4_joint=20.
          // Positive cmd_y is left lateral, negative cmd_y is right lateral.
          if (elbowCmd.cmdVelLineY_ > 0.0)
          {
            action[0] -= 0.08;
            action[1] *= 0.6;
            action[2] *= 1.5;
            action[16] *= kLateralElbowFixScale_;
          }
          else
          {
            action[0] -= 0.03;
            action[7] *= 0.7;
            action[8] *= 1.2;
            action[20] *= kLateralElbowFixScale_;
          }
        }
      }

      // ==================== 站立切换到行走时的支撑腿髋关节roll偏置 ====================
      // 计算并应用支撑腿髋关节roll偏置
      if (isStanceToWalkBiasActive_)
      {
        double elapsed = (ros::Time::now() - stanceToWalkBiasStartTime_).toSec();
        if (elapsed >= stanceToWalkBiasDuration_)
        {
          isStanceToWalkBiasActive_ = false;
        }
        else
        {
          double decay_factor = 1.0 - (elapsed / stanceToWalkBiasDuration_);
          double current_bias = stanceToWalkHipRollBias_ * decay_factor;
          
          // 左腿支撑(-1)：施加正偏置到左腿髋关节roll(索引0)
          // 右腿支撑(1)：施加负偏置到右腿髋关节roll(索引6)
          if (stanceToWalkBiasSupportLeg_ == -1)
          {
            action[0] += current_bias;
          }
          else if (stanceToWalkBiasSupportLeg_ == 1)
          {
            action[6] -= current_bias;
          }
        }
      }
      
      // 获取当前命令数据判断是否从站立切换到行走
      CommandDataRL currentCmdData = gait_receiver_->getPolicyCommand();
      bool is_standing = (currentCmdData.cmdStance_ >= 1.0);
      
      // 更新站立状态（用于下次检测切换）
      lastStanceState_ = is_standing;
      
      // 注意：不在这里修改 action，保持 action 为 RL 原始输出用于观测
      // 手臂置零和平滑处理将在 updateRLcmd 中单独进行
      
      // 当从站立切换到行走时（站立->行走），记录初始髋关节pitch角速度并开始数据收集
      if (lastStanceState_ && !is_standing)
      {
        leftHipPitchVelIntegral_ = 0.0;
        rightHipPitchVelIntegral_ = 0.0;
        stanceToWalkHipPitchCollectionStartTime_ = ros::Time::now();
        isHipPitchDataCollected_ = false;
      }
            
      // 在站立切换到行走后的累积时间窗口内收集髋关节pitch角速度数据并进行积分比较
      if (!lastStanceState_ && !is_standing && !isHipPitchDataCollected_)
      {
        SensorData current_sensor_data = getRobotSensorData();
        double elapsed = (ros::Time::now() - stanceToWalkHipPitchCollectionStartTime_).toSec();
        double currentLeftHipPitchVel = current_sensor_data.jointVel_[leftHipPitchIdx_];
        double currentRightHipPitchVel = current_sensor_data.jointVel_[rightHipPitchIdx_];
              
        if (elapsed < kHipPitchCollectionDuration_)
        {
          // 积分累加：累加pitch角速度
          leftHipPitchVelIntegral_ += currentLeftHipPitchVel;
          rightHipPitchVelIntegral_ += currentRightHipPitchVel;
        }
        else
        {
          // 累积时间结束，比较积分结果判断支撑腿
          // 计算左右髋pitch角速度积分差值：左腿-右腿
          // 差值 > 0：左腿角速度积分更正（抬得少/踩得多）→ 右腿抬起 → 右腿支撑
          // 差值 < 0：右腿角速度积分更负（抬得多/踩得少）→ 左腿抬起 → 左腿支撑
          double hipPitchVelIntegralDiff = - leftHipPitchVelIntegral_ + rightHipPitchVelIntegral_;
                
          ROS_INFO("[SupportLegBias] Hip pitch velocity integral: L=%.6f, R=%.6f, diff=%.6f",
                   leftHipPitchVelIntegral_, rightHipPitchVelIntegral_, hipPitchVelIntegralDiff);
                
          if (hipPitchVelIntegralDiff > 0)
          {
            // 左腿角速度积分 > 右腿 → 右腿抬起 → 右腿支撑
            ROS_INFO("[SupportLegBias] -> Right leg lifting, using RIGHT support");
            stanceToWalkBiasStartTime_ = ros::Time::now();
            isStanceToWalkBiasActive_ = true;
            stanceToWalkBiasSupportLeg_ = 1;
          }
          else if (hipPitchVelIntegralDiff < 0)
          {
            // 右腿角速度积分 < 左腿 → 左腿抬起 → 左腿支撑
            ROS_INFO("[SupportLegBias] -> Left leg lifting, using LEFT support");
            stanceToWalkBiasStartTime_ = ros::Time::now();
            isStanceToWalkBiasActive_ = true;
            stanceToWalkBiasSupportLeg_ = -1;
          }
          else
          {
            // 积分相等 → 默认右腿支撑
            ROS_INFO("[SupportLegBias] -> Equal integral, using default RIGHT support");
            stanceToWalkBiasStartTime_ = ros::Time::now();
            isStanceToWalkBiasActive_ = true;
            stanceToWalkBiasSupportLeg_ = 1;
          }
                
          isHipPitchDataCollected_ = true;
        }
      }

      return true;
    }
    catch (const std::exception& e)
    {
      ROS_ERROR_THROTTLE(1.0, "[%s] Inference failed: %s", name_.c_str(), e.what());
      action = Eigen::VectorXd::Zero(num_actions_);
      return false;
    }
  }

  Eigen::VectorXd AmpWalkController::updateRLcmd(const Eigen::VectorXd& measuredRbdState)
  {
    // 基本照 humanoidController_rl.cpp::updateRLcmd，把 jointPos_/Vel_ 换成 getRobotSensorData()
    SensorData sensor_data = getRobotSensorData();
    Eigen::VectorXd jointPos = sensor_data.jointPos_;
    Eigen::VectorXd jointVel = sensor_data.jointVel_;

    Eigen::VectorXd motorPos = jointPos;
    Eigen::VectorXd motorVel = jointVel;

    Eigen::VectorXd local_action = getCurrentAction();

    if (!withArm_)
    {
      local_action.tail(jointArmNum_ + waistNum_).setZero();
    }

    // 应用手臂接管平滑处理（站立时置零，行走时平滑过渡）
    CommandDataRL currentCmdData = gait_receiver_->getPolicyCommand();
    currentCmdData.scale();
    if (currentCmdData.cmdVelLineX_ < 0.0)
    {
      if (is_amp_hand_controller_)
      {
        currentCmdData.cmdVelLineX_ = std::max(currentCmdData.cmdVelLineX_, -cmdVelLineXNeg_);
      }
      else if (!arm_command_replacement_enabled_ || !jointArmNum_ || !arm_controller_ ||
               arm_controller_->getMode() == 1)
      {
        currentCmdData.cmdVelLineX_ *= cmdVelLineXNegScale_;
      }
      else
      {
        currentCmdData.cmdVelLineX_ *= cmdVelLineXNegScaleExternalArm_;
      }
    }
    const Eigen::VectorXd& active_default = getActiveDefaultJointPos(currentCmdData);
    bool is_standing = (currentCmdData.cmdStance_ >= 1.0);
    applyArmTakeoverBlend(local_action, ros::Time::now(), is_standing);

    if (enable_back_arm_enhance_)
    {
      CommandDataRL backArmCmd = currentCmdData;
      backArmCmd.scale();
      if (backArmCmd.cmdVelLineX_ < kBackArmEnhanceCmdXThreshold_)
      {
        const double arm1_scale_ratio = kBackArmEnhanceScale_ / actionScale_;
        local_action[13] = -0.75+1.0*local_action[10];
        local_action[13] *= arm1_scale_ratio;
        local_action[14] *= 0.5;
        local_action[16] += 1.5-0.8*local_action[4];
        local_action[17] = -0.75+1.0*local_action[4];
        local_action[17] *= arm1_scale_ratio;
        local_action[18] *= 0.5;
        local_action[20] += 1.5-0.8*local_action[10];
      }
    }

    if (enable_elbow_scale_)
    {
      const double elbow_scale_ratio = 0.18 / actionScale_;
      local_action[16] *= elbow_scale_ratio;
      local_action[20] *= elbow_scale_ratio;
    }

    if (enable_standup_enhance_ && stand_up_rising_active_ && is_amp_hand_controller_ &&
        currentCmdData.cmdStance_ >= 1.0 &&
        sensor_data.jointPos_.size() > kStandUpLegR4ActionIdx_)
    {
      static_assert(kStandUpKneeNoEnhanceRad_ < kStandUpKneeFullEnhanceRad_,
                    "stand-up knee enhance band requires noEnhance < fullEnhance");
      const double knee_l = sensor_data.jointPos_[kStandUpLegL4ActionIdx_];
      const double knee_r = sensor_data.jointPos_[kStandUpLegR4ActionIdx_];
      const double knee = 0.5 * (knee_l + knee_r);
      if (knee >= kStandUpKneeNoEnhanceRad_ && knee <= kStandUpKneeFullEnhanceRad_)
      {
        if (kStandUpLegL1ActionIdx_ >= 0 && kStandUpLegL1ActionIdx_ < local_action.size())
        {
          local_action[kStandUpLegL1ActionIdx_] += kStandUpLeg1ActionBias_;
        }
        if (kStandUpLegR1ActionIdx_ >= 0 && kStandUpLegR1ActionIdx_ < local_action.size())
        {
          local_action[kStandUpLegR1ActionIdx_] -= kStandUpLeg1ActionBias_;
        }
        if (kStandUpLegL4ActionIdx_ >= 0 && kStandUpLegL4ActionIdx_ < local_action.size())
        {
          local_action[kStandUpLegL4ActionIdx_] += kStandUpKneeActionBias_;
        }
        if (kStandUpLegR4ActionIdx_ >= 0 && kStandUpLegR4ActionIdx_ < local_action.size())
        {
          local_action[kStandUpLegR4ActionIdx_] += kStandUpKneeActionBias_;
        }
      }
    }

    if (enable_elbow_upper_)
    {
      // zarm_l4_joint=16, zarm_r4_joint=20: final target (action*scale+default) must stay < -0.05
      static constexpr int kElbowActionIndices[] = {16, 20};
      static constexpr double kElbowTargetUpperBound = -0.15;
      for (const int idx : kElbowActionIndices)
      {
        const double scale = actionScale_ * actionScaleTestRL_[idx];
        if (scale <= 0.0)
          continue;
        const double max_action = (kElbowTargetUpperBound - active_default[idx]) / scale;
        if (local_action[idx] > max_action)
          local_action[idx] = max_action;
      }
    }

    Eigen::VectorXd jointTor(jointNum_ + jointArmNum_ + waistNum_);

    // 使用 is_roban_ 判断机型（与 FallStandController 一致）
    if (is_roban_)
    {
      // roban 机型：腰部在前，腿部从 waistNum_ 开始
      motorPos.segment(waistNum_, jointNum_) =
          ankleSolver_.joint_to_motor_position(jointPos.segment(waistNum_, jointNum_));
      motorVel.segment(waistNum_, jointNum_) =
          ankleSolver_.joint_to_motor_velocity(jointPos.segment(waistNum_, jointNum_),
                                               motorPos.segment(waistNum_, jointNum_),
                                               jointVel.segment(waistNum_, jointNum_));
      jointTor = -(jointKdRL_.cwiseProduct(motorVel));
      jointTor.segment(waistNum_, jointNum_) =
          ankleSolver_.motor_to_joint_torque(jointPos.segment(waistNum_, jointNum_),
                                             motorPos.segment(waistNum_, jointNum_),
                                             jointTor.segment(waistNum_, jointNum_));
    }
    else
    {
      // 其他机型：腿部从 0 开始
      motorPos.head(jointNum_) =
          ankleSolver_.joint_to_motor_position(jointPos.head(jointNum_));
      motorVel.head(jointNum_) =
          ankleSolver_.joint_to_motor_velocity(jointPos.head(jointNum_),
                                               motorPos.head(jointNum_),
                                               jointVel.head(jointNum_));
      jointTor = -(jointKdRL_.cwiseProduct(motorVel));
      jointTor.head(jointNum_) =
          ankleSolver_.motor_to_joint_torque(jointPos.head(jointNum_),
                                             motorPos.head(jointNum_),
                                             jointTor.head(jointNum_));
    }

    Eigen::VectorXd cmd(jointNum_ + jointArmNum_ + waistNum_);
    Eigen::VectorXd torque(jointNum_ + jointArmNum_ + waistNum_);// 策略理论计算扭矩
    auto joint_action_scale = [this](int i) {
      return (enable_elbow_scale_ && (i == 16 || i == 20)) ? 0.18 : actionScale_;
    };
    Eigen::VectorXd joint_reference(jointNum_ + jointArmNum_ + waistNum_);
    for (int i=0;i<joint_reference.size();++i)
      joint_reference[i] = local_action[i] * joint_action_scale(i) * actionScaleTestRL_[i] + active_default[i];
    processJointReference(joint_reference);
    for (int i = 0; i < jointNum_ + jointArmNum_ + waistNum_; i++)
    {
      jointTor(i) = jointTor(i) + jointKpRL_(i) * (joint_reference[i] - jointPos[i]);
    }
    if (is_real_)
    {
      for (int i = 0; i < jointNum_ + jointArmNum_ + waistNum_; i++)
      {
        if (JointControlModeRL_(i) == 0)
        {
          if (JointPDModeRL_(i) == 0)
          {
            cmd[i] = jointKpRL_[i] * (joint_reference[i] - jointPos[i]) - jointKdRL_[i] * jointVel[i];
            cmd[i] = std::clamp(cmd[i], -torqueLimitsRL_[i], torqueLimitsRL_[i]);
            torque[i] = cmd[i];
          }
          else
          {
            cmd[i] = (joint_reference[i]);
            torque[i] = jointKpRL_[i] * (joint_reference[i] - jointPos[i]) - jointKdRL_[i] * jointVel[i];
          }
        }
        else if (JointControlModeRL_(i) == 2)
        {
          cmd[i] = jointKpRL_[i] * (joint_reference[i] - jointPos[i]);
          // cmd[i] = local_action[i] + defalutJointPosRL_[i];
          // std::cout << "cmd[" << i << "] = " << cmd[i] << "jointKpRL_:" << jointKpRL_[i] << std::endl;
          // cmd[i] = defalutJointPosRL_[i];
          torque[i] = jointTor[i];
        }
      }
      // std::cout << "local_action: " << local_action.transpose() << std::endl;
    }
    else
    {
      for (int i = 0; i < jointNum_ + jointArmNum_ + waistNum_; i++)
      {
        if (JointControlModeRL_(i) == 0)
        {
          cmd[i] = jointKpRL_[i] * (joint_reference[i] - jointPos[i]) - jointKdRL_[i] * jointVel[i];
        }
        else if (JointControlModeRL_(i) == 2)
        {
          cmd[i] = jointTor[i];
        }
        cmd[i] = std::clamp(cmd[i], -torqueLimitsRL_[i], torqueLimitsRL_[i]);
        torque[i] = jointKpRL_[i] * (joint_reference[i] - jointPos[i]) - jointKdRL_[i] * jointVel[i];
      }

    }
    ros_logger_->publishVector("/rl_controller/cmd", cmd);

    // for 4pro AMP 
    Eigen::VectorXd actuation;
    if (use_jointcmd_filter_)
    {
      Eigen::VectorXd cmd_filter = jointCmdFilter_.update(cmd);
      // 将滤波状态向量扩展到完整大小（包括腰部关节）
      Eigen::VectorXd filterState_full = Eigen::VectorXd::Zero(jointNum_ + jointArmNum_ + waistNum_);
      filterState_full.head(jointCmdFilterState_.size()) = jointCmdFilterState_;
      Eigen::VectorXd cmd_out = cmd_filter.cwiseProduct(filterState_full) +
                                cmd.cwiseProduct(Eigen::VectorXd::Ones(jointNum_ + jointArmNum_ + waistNum_) - filterState_full);
      actuation = cmd_out;
    }
    else
    {
      actuation = cmd;
    }
    
    // 与 humanoidController_rl.cpp 保持一致：更新 episodeLength_ 并发布日志
    episodeLength_++;
    if (ros_logger_)
    {
      ros_logger_->publishVector("/rl_controller/torque", torque);
      ros_logger_->publishVector("/rl_controller/actuation", actuation);
    }


    return actuation;
  }

  void AmpWalkController::applyArmTakeoverBlend(Eigen::VectorXd& action, const ros::Time& time, bool is_standing)
  {
    if (!arm_rl_takeover_blend_enabled_ || jointArmNum_ <= 0 || !arm_command_replacement_enabled_)
    {
      return;
    }

    if (action.size() < jointNum_ + waistNum_ + jointArmNum_)
    {
      return;
    }

    const int arm_start = jointNum_ + waistNum_;

    // 站立状态：根据配置置零手臂 action，并重置 blender
    if (is_standing)
    {
      if (arm_zero_action_in_standing_)
      {
        action.segment(arm_start, jointArmNum_).setZero();
      }
      arm_takeover_blender_.reset();
      last_stance_state_for_blend_ = true;
      return;
    }

    // 行走状态
    // 检测站立→行走切换，启动平滑过渡
    if (last_stance_state_for_blend_)
    {
      arm_takeover_blender_.start(time.toSec(), jointArmNum_);
    }
    last_stance_state_for_blend_ = false;

    // 应用平滑混合
    if (arm_takeover_blender_.isActive())
    {
      action.segment(arm_start, jointArmNum_) =
          arm_takeover_blender_.blendArmAction(time.toSec(), action.segment(arm_start, jointArmNum_));
    }
  }

  Eigen::VectorXd AmpWalkController::getDefaultArmJointPos() const
  {
    return defalutJointPosRL_.segment(jointNum_ + waistNum_, jointArmNum_);
  }

  Eigen::VectorXd AmpWalkController::getArmActionScaleTest() const
  {
    return actionScaleTestRL_.segment(jointNum_ + waistNum_, jointArmNum_);
  }

  Eigen::VectorXd AmpWalkController::getCurrentArmJointPos(const SensorData& sensor_data) const
  {
    if (is_roban_)
    {
      return sensor_data.jointPos_.segment(waistNum_ + jointNum_, jointArmNum_);
    }
    return sensor_data.jointPos_.segment(jointNum_ + waistNum_, jointArmNum_);
  }

  void AmpWalkController::actionToJointCmd(const Eigen::VectorXd& actuation,
                                           const Eigen::VectorXd& measuredRbdState,
                                           kuavo_msgs::jointCmd& joint_cmd)
  {
    int total_joints = jointNum_ + jointArmNum_ + waistNum_;

    joint_cmd.joint_q.clear();
    joint_cmd.joint_v.clear();
    joint_cmd.joint_kp.clear();
    joint_cmd.joint_kd.clear();
    joint_cmd.tau.clear();
    joint_cmd.tau_ratio.clear();
    joint_cmd.tau_max.clear();
    joint_cmd.control_modes.clear();

    if (!is_real_)
    {
      for (int i = 0; i < total_joints; ++i)
      {
        joint_cmd.joint_q.push_back(0.0);
        joint_cmd.joint_v.push_back(0.0);
        joint_cmd.joint_kp.push_back(jointKpRL_[i]);
        joint_cmd.joint_kd.push_back(jointKdRL_[i]);
        joint_cmd.tau.push_back(actuation(i));
        joint_cmd.tau_ratio.push_back(1.0);
        joint_cmd.tau_max.push_back(torqueLimitsRL_[i]);
        joint_cmd.control_modes.push_back(JointControlModeRL_(i));
      }
    }
    else
    {
      // 真实机器人：与 FallStandController / humanoidController 中对实物的分支一致
      int total_body_joints = jointNum_ + jointArmNum_ + waistNum_;
      Eigen::VectorXd current_jointPos, current_jointVel;
      

      {
        // 如果state结构不同，尝试从传感器数据获取
        SensorData sensor_data = getRobotSensorData();
        current_jointPos = sensor_data.jointPos_.head(total_body_joints);
        current_jointVel = sensor_data.jointVel_.head(total_body_joints);
      }
      
      for (int i1 = 0; i1 < total_body_joints; ++i1)
      {
        if (JointControlModeRL_(i1) == 0)
        {
          if (JointPDModeRL_(i1) == 0)
          {
            joint_cmd.joint_q.push_back(0.0);
            joint_cmd.joint_v.push_back(0.0);
            joint_cmd.joint_kp.push_back(0);
            joint_cmd.joint_kd.push_back(0);
            joint_cmd.tau.push_back(actuation(i1));
            joint_cmd.tau_ratio.push_back(1);
            joint_cmd.tau_max.push_back(torqueLimitsRL_[i1]);
            joint_cmd.control_modes.push_back(JointControlModeRL_(i1));
          }
          else
          {
            joint_cmd.joint_q.push_back(actuation(i1));
            joint_cmd.joint_v.push_back(0.0);
            joint_cmd.joint_kp.push_back(jointKpRL_[i1]);
            joint_cmd.joint_kd.push_back(jointKdRL_[i1]);
            joint_cmd.tau.push_back(0.0);
            joint_cmd.tau_ratio.push_back(1);
            joint_cmd.tau_max.push_back(torqueLimitsRL_[i1]);
            joint_cmd.control_modes.push_back(JointControlModeRL_(i1));
          }
        }
        else
        {
          joint_cmd.joint_q.push_back(current_jointPos(i1));
          joint_cmd.joint_v.push_back(0.0);
          joint_cmd.joint_kp.push_back(jointKpRL_[i1]);
          joint_cmd.joint_kd.push_back(jointKdRL_[i1]);
          joint_cmd.tau.push_back(actuation(i1));
          joint_cmd.tau_ratio.push_back(1);
          joint_cmd.tau_max.push_back(torqueLimitsRL_[i1]);
          joint_cmd.control_modes.push_back(JointControlModeRL_(i1));
        }
      }
    }
    
    // 设置头部关节（保持零位）
    for (int i = 0; i < headNum_; ++i)
    {
      joint_cmd.joint_q.push_back(0.0);
      joint_cmd.joint_v.push_back(0.0);
      joint_cmd.tau.push_back(0.0);
      joint_cmd.tau_ratio.push_back(1.0);
      joint_cmd.tau_max.push_back(10.0);
      joint_cmd.joint_kp.push_back(0.0);
      joint_cmd.joint_kd.push_back(0.0);
      joint_cmd.control_modes.push_back(0);
    }

    if (is_roban_)
    {
      // 将腰部关节命令从index 0移动到index 12
      joint_cmd.joint_q[0] = -joint_cmd.joint_q[0];
      joint_cmd.joint_v[0] = -joint_cmd.joint_v[0];
      joint_cmd.tau[0] = -joint_cmd.tau[0];
      moveStdVectorEntry(joint_cmd.joint_q, 0, 12);
      moveStdVectorEntry(joint_cmd.joint_v, 0, 12);
      moveStdVectorEntry(joint_cmd.joint_kp, 0, 12);
      moveStdVectorEntry(joint_cmd.joint_kd, 0, 12);
      moveStdVectorEntry(joint_cmd.tau, 0, 12);
      moveStdVectorEntry(joint_cmd.tau_ratio, 0, 12);
      moveStdVectorEntry(joint_cmd.tau_max, 0, 12);
      moveStdVectorEntry(joint_cmd.control_modes, 0, 12);
    }

  }

  bool AmpWalkController::updateImpl(const ros::Time& time,
                                     const SensorData& sensor_data,
                                     const Eigen::VectorXd& measuredRbdState,
                                     kuavo_msgs::jointCmd& joint_cmd)
  {
    if (gait_receiver_)
    {
      if (is_roban_)
      {
        // amp_mode=1 时，将站立命令切到“复用行走指令”语义（x/y/yaw 三通道）。
        // 退出 posture 后高度命令未归零时继续复用，避免摇杆回正后高度命令瞬间归零。
        const bool stand_up_height_active =
            is_amp_hand_controller_ && std::abs(smoothed_stance_height_cmd_) > 1e-6;
        gait_receiver_->setReuseWalkCommandInStance(amp_mode_ == 1 || stand_up_height_active);
      }
    }

    gait_receiver_->update(time, baseStateRL_, feetPositionsRL_);
    
    if (ros_logger_ && feetPositionsRL_.size() >= 24)
    {
      ros_logger_->publishVector("/rl_controller/feet_positions", feetPositionsRL_);

      Eigen::Vector2d foot_heights = Eigen::Vector2d::Zero();
      Eigen::Vector3d left_foot_center = Eigen::Vector3d::Zero();
      Eigen::Vector3d right_foot_center = Eigen::Vector3d::Zero();
      for (int i = 0; i < 4; ++i)
      {
        left_foot_center += feetPositionsRL_.segment<3>(3 * i);
        right_foot_center += feetPositionsRL_.segment<3>(12 + 3 * i);
        foot_heights(0) += feetPositionsRL_(3 * i + 2);
        foot_heights(1) += feetPositionsRL_(12 + 3 * i + 2);
      }
      left_foot_center /= 4.0;
      right_foot_center /= 4.0;
      foot_heights /= 4.0;
      ros_logger_->publishVector("/rl_controller/feet_heights", foot_heights);

      const Eigen::Vector3d foot_center_diff_world = left_foot_center - right_foot_center;
      ros_logger_->publishValue("/rl_controller/feet_x_diff_world", foot_center_diff_world.x());
      if (baseStateRL_.size() >= 4)
      {
        const double yaw = baseStateRL_(3);
        const double foot_x_diff_body = foot_center_diff_world.x() * std::cos(yaw) +
                                        foot_center_diff_world.y() * std::sin(yaw);
        ros_logger_->publishValue("/rl_controller/feet_x_diff_body", foot_x_diff_body);
      }

      double min_height = feetPositionsRL_(2);
      for (int i = 1; i < 8; ++i)
      {
        min_height = std::min(min_height, feetPositionsRL_(3 * i + 2));
      }
      Eigen::Vector2d foot_lift_heights;
      foot_lift_heights << foot_heights(0) - min_height,
                            foot_heights(1) - min_height;
      ros_logger_->publishVector("/rl_controller/feet_lift_heights", foot_lift_heights);
    }
    // 这里只做「用当前 actions_ 计算 actuation，再映射到 joint_cmd」
    Eigen::VectorXd actuation = updateRLcmd(measuredRbdState);
    actionToJointCmd(actuation, measuredRbdState, joint_cmd);
    joint_cmd.header.stamp = time;
    return true;
  }

  void AmpWalkController::preprocessSensorData(SensorData& sensor_data)
  {
    // 先执行基类中的通用滤波逻辑（RL IMU 滤波）
    RLControllerBase::preprocessSensorData(sensor_data);
    
    if (is_roban_)// roban模型使用旧顺序训练
    {
      // 将腰部关节数据从index 12移动到index 0
      moveVectorEntry(sensor_data.jointPos_, 12, 0);
      moveVectorEntry(sensor_data.jointVel_, 12, 0);
      moveVectorEntry(sensor_data.jointAcc_, 12, 0);
      moveVectorEntry(sensor_data.jointCurrent_, 12, 0);
      if (sensor_data.jointTorque_.size() > 12) {
        moveVectorEntry(sensor_data.jointTorque_, 12, 0);
        sensor_data.jointTorque_[0] = -sensor_data.jointTorque_[0];
      }
      sensor_data.jointPos_[0] = -sensor_data.jointPos_[0];
      sensor_data.jointVel_[0] = -sensor_data.jointVel_[0];
      sensor_data.jointAcc_[0] = -sensor_data.jointAcc_[0];
      sensor_data.jointCurrent_[0] = -sensor_data.jointCurrent_[0];
    }
  }

  void AmpWalkController::initArmControl(const std::string& urdf_path)
  {
    // 初始化手臂控制器（如果启用了手臂指令替换功能）
    if (arm_command_replacement_enabled_ && jointArmNum_ > 0)
    {
      try
      {
        // 创建 ArmController 实例（关节排序：腿 + 腰 + 手）
        // 注意：AmpWalkController 中 jointNum_ 是腿部关节数，waistNum_ 是腰部关节数，jointArmNum_ 是手臂关节数
        arm_controller_ = std::make_unique<ArmController>(
          nh_, 
          jointNum_,      // 腿部关节数量
          waistNum_,      // 腰部关节数量
          jointArmNum_,   // 手臂关节数量
          ros_logger_,    // ROS日志发布器
          ArmController::ExternalHandover::kInterpolateAbsoluteTarget
        );
        arm_controller_->setExternalCommandBufferCallback(external_command_buffer_callback_);
        
        // 初始化 ArmController
        // 提取手臂部分的 kp 和 kd 参数
        Eigen::VectorXd arm_kp, arm_kd;
        if (is_roban_)
        {
          // roban 机型：手臂在 waistNum_ + jointNum_ 开始
          arm_kp = jointKpRL_.segment(waistNum_ + jointNum_, jointArmNum_);
          arm_kd = jointKdRL_.segment(waistNum_ + jointNum_, jointArmNum_);
        }
        else
        {
          // 非 roban 机型：手臂在 jointNum_ + waistNum_ 开始
          arm_kp = jointKpRL_.segment(jointNum_ + waistNum_, jointArmNum_);
          arm_kd = jointKdRL_.segment(jointNum_ + waistNum_, jointArmNum_);
        }
        
        if (!arm_controller_->initialize(urdf_path, arm_kp, arm_kd))
        {
          ROS_ERROR("[%s] Failed to initialize arm controller", name_.c_str());
          arm_command_replacement_enabled_ = false;
          arm_controller_.reset();
          return;
        }
        
        // 获取默认手臂位置（根据机型选择正确的手臂起始索引）
        Eigen::VectorXd default_arm_pos;
        if (defalutJointPosRL_.size() >= jointNum_ + waistNum_ + jointArmNum_)
        {
          if (is_roban_)
          {
            // roban 机型：关节顺序为 腰 + 腿 + 手臂，手臂从 waistNum_ + jointNum_ 开始
            default_arm_pos = defalutJointPosRL_.segment(waistNum_ + jointNum_, jointArmNum_);
          }
          else
          {
            // 其他机型：关节顺序为 腿 + 腰 + 手臂，手臂从 jointNum_ + waistNum_ 开始
            default_arm_pos = defalutJointPosRL_.segment(jointNum_ + waistNum_, jointArmNum_);
          }
        }
        else
        {
          default_arm_pos = Eigen::VectorXd::Zero(jointArmNum_);
          ROS_WARN("[%s] Cannot get default arm position, using zero vector", name_.c_str());
        }
        
        // 加载配置参数（从成员变量中获取，这些参数在 loadConfig 中已加载）
        arm_controller_->loadSettings(arm_max_tracking_velocity_, arm_tracking_error_threshold_,
                                     arm_mode_interpolation_velocity_, default_arm_pos);

        // 传递力矩限制（用于阻抗模式力矩钳位）
        if (torqueLimitsRL_.size() >= jointNum_ + waistNum_ + jointArmNum_)
        {
          Eigen::VectorXd arm_torque_limits;
          if (is_roban_)
          {
            arm_torque_limits = torqueLimitsRL_.segment(waistNum_ + jointNum_, jointArmNum_);
          }
          else
          {
            arm_torque_limits = torqueLimitsRL_.segment(jointNum_ + waistNum_, jointArmNum_);
          }
          arm_controller_->setTorqueLimits(arm_torque_limits);
        }

        // 配置关节空间阻抗（模式3）
        if (arm_impedance_enabled_)
        {
          // 退出阻抗时的手臂过渡（joint_q 默认位置参考 + kp/kd）：
          //   先保持阻抗时的电机模式，把 joint_q 过渡到新控制器当前下发的参考，
          //   并把 kp/kd 过渡到切换后将使用的值（优先 motor_pdo_kp/kd），
          //   过渡完成后才放开模式 → 避免“参考跳变 + 增益跳变 + 换律”同时发生导致冲击/异响。
          if (arm_impedance_handover_duration_ > 0.0)
          {
            Eigen::VectorXd handover_kp, handover_kd;
            if (getMotorPdoGains(handover_kp, handover_kd))
            {
              arm_controller_->setHandoverTargetGains(handover_kp, handover_kd);
              ROS_INFO("[%s] Impedance handover target gains from motor_pdo (arm joints will use these after mode switch)",
                       name_.c_str());
            }
            else
            {
              ROS_WARN("[%s] use_default_motor_csp_kpkd=true: handover target gains fall back to "
                       "joint_cmd values (kuavo.json), alignment may be less exact", name_.c_str());
            }
            arm_controller_->configureImpedanceHandover(arm_impedance_handover_duration_);
          }

          // 阻抗模式切出前的“手臂回位门禁”：关节偏差超过阈值（默认 10°）时不允许切换控制器
          arm_controller_->configureImpedanceSwitchGuard(arm_impedance_switch_guard_deg_);

          arm_controller_->configureImpedance(
              true,
              arm_impedance_kp_.size() == jointArmNum_ ? arm_impedance_kp_ : Eigen::VectorXd(),
              arm_impedance_kd_.size() == jointArmNum_ ? arm_impedance_kd_ : Eigen::VectorXd(),
              arm_impedance_target_source_,
              arm_impedance_max_joint_vel_,
              arm_impedance_force_limit_,
              arm_impedance_use_cst_,
              arm_impedance_lock_wrist_);

          // 模式3下的肘位置保持和肩 pitch 随动。
          arm_controller_->configureElbowFollow(arm_elbow_follow_enabled_,
                                                arm_elbow_follow_ratio_,
                                                arm_elbow_follow_max_offset_deg_,
                                                arm_hold_elbow_position_);
        }
        else
        {
          arm_controller_->configureImpedance(false, Eigen::VectorXd(), Eigen::VectorXd());
        }

        // 配置笛卡尔空间阻抗（模式4）
        if (arm_cartesian_impedance_enabled_)
        {
          arm_controller_->configureCartesianImpedance(
              true,
              arm_cartesian_kx_,
              arm_cartesian_dx_,
              arm_cartesian_ee_frame_mode_,
              arm_cartesian_force_est_gain_);
        }
        else
        {
          arm_controller_->configureCartesianImpedance(false);
        }
        
        ROS_INFO("[%s] Arm controller initialized (arm_command_replacement_enabled=true, urdf_path=%s)", 
                 name_.c_str(), urdf_path.c_str());
      }
      catch (const std::exception& e)
      {
        ROS_ERROR("[%s] Failed to initialize arm controller: %s", name_.c_str(), e.what());
        arm_command_replacement_enabled_ = false;
        arm_controller_.reset();
      }
    }
    else
    {
      ROS_INFO("[%s] Arm command replacement disabled or no arm joints", name_.c_str());
    }
  }

  bool AmpWalkController::updateArmCommand(const ros::Time& time,
                                           const SensorData& sensor_data,
                                           kuavo_msgs::jointCmd& joint_cmd)
  {
    // 如果未启用手臂指令替换或没有手臂关节，直接返回false
    if (!arm_command_replacement_enabled_ || jointArmNum_ == 0 || !arm_controller_)
    {
      return false;
    }

    // 获取控制周期
    double dt = dt_;
    if (dt <= 0.0 || dt > 0.1) dt = 0.002;  // 默认2ms

    // 获取当前命令数据
    CommandDataRL cmdData;
    if (gait_receiver_)
    {
      cmdData = gait_receiver_->getPolicyCommand();
    }

    const Eigen::VectorXd& active_default = getActiveDefaultJointPos(cmdData);
    Eigen::VectorXd active_default_arm(jointArmNum_);
    if (is_roban_)
    {
      active_default_arm = active_default.segment(waistNum_ + jointNum_, jointArmNum_);
    }
    else
    {
      active_default_arm = active_default.segment(jointNum_ + waistNum_, jointArmNum_);
    }
    arm_controller_->setDefaultArmPos(active_default_arm);

    // 构建完整的关节位置和速度向量（腿 + 腰 + 手）
    // 注意：ArmController 期望的顺序是：腿 + 腰 + 手
    // 对于 roban 机型，preprocessSensorData 已将顺序调整为：腰 + 腿 + 手
    // 所以需要重新排列为：腿 + 腰 + 手
    Eigen::VectorXd full_joint_pos(jointNum_ + waistNum_ + jointArmNum_);
    Eigen::VectorXd full_joint_vel(jointNum_ + waistNum_ + jointArmNum_);

    if (is_roban_)
    {
      // roban 机型：sensor_data 顺序是 腰 + 腿 + 手，需要调整为 腿 + 腰 + 手
      // 腰：索引 0 到 waistNum_-1
      // 腿：索引 waistNum_ 到 waistNum_+jointNum_-1
      // 手：索引 waistNum_+jointNum_ 到 waistNum_+jointNum_+jointArmNum_-1
      
      // 提取各部分
      Eigen::VectorXd waist_pos = sensor_data.jointPos_.segment(0, waistNum_);
      Eigen::VectorXd leg_pos = sensor_data.jointPos_.segment(waistNum_, jointNum_);
      Eigen::VectorXd arm_pos = sensor_data.jointPos_.segment(waistNum_ + jointNum_, jointArmNum_);
      
      Eigen::VectorXd waist_vel = sensor_data.jointVel_.segment(0, waistNum_);
      Eigen::VectorXd leg_vel = sensor_data.jointVel_.segment(waistNum_, jointNum_);
      Eigen::VectorXd arm_vel = sensor_data.jointVel_.segment(waistNum_ + jointNum_, jointArmNum_);
      
      // 重新排列为：腿 + 腰 + 手
      full_joint_pos << leg_pos, waist_pos, arm_pos;
      full_joint_vel << leg_vel, waist_vel, arm_vel;
    }
    else
    {
      // 非 roban 机型：顺序已经是 腿 + 腰 + 手
      full_joint_pos = sensor_data.jointPos_.head(jointNum_ + waistNum_ + jointArmNum_);
      full_joint_vel = sensor_data.jointVel_.head(jointNum_ + waistNum_ + jointArmNum_);
    }

    // 调用 ArmController::update 进行统一的手臂控制
    // 注意：ArmController 内部会根据模式自动处理，模式1（RL控制）不会更新命令消息

    // 传递实测关节力矩（Phase 2 笛卡尔阻抗外力估计输入）
    // 力矩顺序与 full_joint_pos 一致（腿+腰+手）；非 roban 直接用原始数据，
    // roban 需要重新排列为 腿+腰+手 后传入
    if (arm_controller_ && sensor_data.jointTorque_.size() >= jointNum_ + waistNum_ + jointArmNum_)
    {
      if (is_roban_)
      {
        // roban：sensor_data 顺序 腰+腿+手 → 腿+腰+手
        Eigen::VectorXd waist_t = sensor_data.jointTorque_.segment(0, waistNum_);
        Eigen::VectorXd leg_t = sensor_data.jointTorque_.segment(waistNum_, jointNum_);
        Eigen::VectorXd arm_t = sensor_data.jointTorque_.segment(waistNum_ + jointNum_, jointArmNum_);
        Eigen::VectorXd full_torque(jointNum_ + waistNum_ + jointArmNum_);
        full_torque << leg_t, waist_t, arm_t;
        arm_controller_->setMeasuredJointTorque(full_torque);
      }
      else
      {
        arm_controller_->setMeasuredJointTorque(
            sensor_data.jointTorque_.head(jointNum_ + waistNum_ + jointArmNum_));
      }
    }

    else if (arm_controller_) {
      // Invalidate a missing sample rather than reusing the last torque forever.
      arm_controller_->setMeasuredJointTorque(Eigen::VectorXd());
    }

    arm_controller_->update(
      time,
      dt,
      full_joint_pos,
      full_joint_vel,
      static_cast<int>(cmdData.cmdStance_),  // cmd_stance: 0=行走, 1=站立
      joint_cmd
    );

    // 检查当前模式，如果模式1（RL控制）则返回false，否则返回true
    if (arm_controller_->getMode() == 1)
    {
      // 模式1：RL控制，不替换手臂指令，返回false表示未使用外部手臂指令替换
      return false;
    }

    // 模式0或2：已使用外部手臂指令替换，返回true
    return true;
  }

  void AmpWalkController::initWaistControl()
  {
    // 初始化腰部控制器（如果启用了腰部控制功能）
    if (waist_command_replacement_enabled_ && waistNum_ > 0)
    {
      try
      {
        // 创建 WaistController 实例
        waist_controller_ = std::make_unique<WaistController>(
          nh_,
          waistNum_,
          ros_logger_,
          is_real_
        );
        waist_controller_->setExternalCommandBufferCallback(external_command_buffer_callback_);
        
        // 使用从配置文件读取的 kp 和 kd 参数（如果已加载），否则使用默认值
        Eigen::VectorXd waist_kp, waist_kd;
        if (waist_kp_from_config_.size() == waistNum_ && waist_kd_from_config_.size() == waistNum_)
        {
          // 使用从配置文件读取的参数
          waist_kp = waist_kp_from_config_;
          waist_kd = waist_kd_from_config_;
        }
        else
        {
          // 如果未从配置文件加载，使用默认值
          waist_kp = Eigen::VectorXd::Constant(waistNum_, 10.0);
          waist_kd = Eigen::VectorXd::Constant(waistNum_, 2.0);
          ROS_WARN("[%s] Waist kp/kd not loaded from config, using default values (kp=10.0, kd=2.0)", name_.c_str());
        }
        
        // 获取默认腰部位置
        Eigen::VectorXd default_waist_pos;
        if (defalutJointPosRL_.size() >= jointNum_ + waistNum_)
        {
          if (is_roban_)
          {
            default_waist_pos = defalutJointPosRL_.segment(0, waistNum_);
          }
          else
          {
            default_waist_pos = defalutJointPosRL_.segment(jointNum_, waistNum_);
          }
        }
        else
        {
          default_waist_pos = Eigen::VectorXd::Zero(waistNum_);
          ROS_WARN("[%s] Cannot get default waist position, using zero vector", name_.c_str());
        }
        
        // 加载配置参数
        waist_controller_->loadSettings(
          waist_kp,
          waist_kd,
          default_waist_pos,
          waist_mode_interpolation_velocity_,
          waist_mode2_cutoff_freq_
        );
        
        // 腰部控制模式切换通过 /humanoid_controller/enable_waist_control 服务进行
        waist_controller_->enable(true);
        
        ROS_INFO("[%s] Waist controller initialized (default mode=1 RL control, waist_joints=%zu)", 
                 name_.c_str(), waistNum_);
      }
      catch (const std::exception& e)
      {
        ROS_ERROR("[%s] Failed to initialize waist controller: %s", name_.c_str(), e.what());
        waist_command_replacement_enabled_ = false;
        waist_controller_.reset();
      }
    }
    else
    {
      ROS_INFO("[%s] Waist command replacement disabled or no waist joints", name_.c_str());
    }
  }


  // 更新腰部指令（可选功能，用于替换jointCmdMsg中的腰部部分）
  bool AmpWalkController::updateWaistCommand(const ros::Time& time,
                                             const SensorData& sensor_data,
                                             kuavo_msgs::jointCmd& joint_cmd)
  {
    // 如果未启用腰部控制或没有腰部关节，直接返回false
    if (!waist_command_replacement_enabled_ || waistNum_ == 0 || !waist_controller_)
    {
      ROS_WARN_THROTTLE(1.0, "[%s] updateWaistCommand: disabled or no controller (enabled=%d, waistNum_=%zu, controller=%p)",
                          name_.c_str(), waist_command_replacement_enabled_, waistNum_, waist_controller_.get());
      return false;
    }
    
    // 获取控制周期
    double dt = dt_;
    if (dt <= 0.0 || dt > 0.1) dt = 0.002;  // 默认2ms

    // 获取当前命令数据
    CommandDataRL cmdData;
    if (gait_receiver_)
    {
      cmdData = gait_receiver_->getPolicyCommand();
    }

    // 构建完整的关节位置和速度向量（腿 + 腰 + 手）
    // 注意：WaistController 期望的顺序是：腿 + 腰 + 手
    // 对于 roban 机型，preprocessSensorData 已将顺序调整为：腰 + 腿 + 手
    // 所以需要重新排列为：腿 + 腰 + 手
    Eigen::VectorXd full_joint_pos(jointNum_ + waistNum_ + jointArmNum_);
    Eigen::VectorXd full_joint_vel(jointNum_ + waistNum_ + jointArmNum_);

    if (is_roban_)
    {
      // roban 机型：sensor_data 顺序是 腰 + 腿 + 手，需要调整为 腿 + 腰 + 手
      Eigen::VectorXd waist_pos = sensor_data.jointPos_.segment(0, waistNum_);
      Eigen::VectorXd leg_pos = sensor_data.jointPos_.segment(waistNum_, jointNum_);
      Eigen::VectorXd arm_pos = sensor_data.jointPos_.segment(waistNum_ + jointNum_, jointArmNum_);
      
      Eigen::VectorXd waist_vel = sensor_data.jointVel_.segment(0, waistNum_);
      Eigen::VectorXd leg_vel = sensor_data.jointVel_.segment(waistNum_, jointNum_);
      Eigen::VectorXd arm_vel = sensor_data.jointVel_.segment(waistNum_ + jointNum_, jointArmNum_);
      
      // 重新排列为：腿 + 腰 + 手
      full_joint_pos << leg_pos, waist_pos, arm_pos;
      full_joint_vel << leg_vel, waist_vel, arm_vel;
    }
    else
    {
      // 非 roban 机型：顺序已经是 腿 + 腰 + 手
      full_joint_pos = sensor_data.jointPos_.head(jointNum_ + waistNum_ + jointArmNum_);
      full_joint_vel = sensor_data.jointVel_.head(jointNum_ + waistNum_ + jointArmNum_);
    }

    // 调用 WaistController::update 进行腰部控制
    // 注意：WaistController 内部会根据模式自动处理，模式1（RL控制）不会更新命令消息
    waist_controller_->update(
      time,
      dt,
      full_joint_pos,
      full_joint_vel,
      static_cast<int>(cmdData.cmdStance_),  // cmd_stance: 0=行走, 1=站立
      joint_cmd,
      jointNum_  // 腰部在joint_cmd中的起始索引（即腿部关节数）
    );

    // 检查当前模式，如果模式1（RL控制）则返回false，否则返回true
    if (waist_controller_->getMode() == 1)
    {
      // 模式1：RL控制，不替换腰部指令，返回false表示未使用外部腰部指令替换
      return false;
    }

    // 模式0或2：已使用外部腰部指令替换，返回true
    return true;
  }

  void AmpWalkController::updateVelocityLimitsParam(ros::NodeHandle& nh)
  {
    // 将 4 维 velocityLimits_转换为 6 维 rosparam 格式
    // velocityLimits_格式：[linear_x, linear_y, linear_z, angular_z] （统一上限）
    // rosparam 格式：[linear_x, linear_y, linear_z, angular_x, angular_y, angular_z]
    std::vector<double> limits_vec(6);
    limits_vec[0] = velocityLimits_(0);  // linear_x (positive limit)
    limits_vec[1] = velocityLimits_(1);  // linear_y
    limits_vec[2] = velocityLimits_(2);  // linear_z
    limits_vec[3] = 0.0;                 // angular_x (通常为 0)
    limits_vec[4] = 0.0;                 // angular_y (通常为 0)
    limits_vec[5] = velocityLimits_(3);  // angular_z

    nh.setParam("/velocity_limits", limits_vec);
    if (is_amp_hand_controller_)
    {
      nh.setParam("/amp_hand_controller/cmdVelLineXlow", cmdVelLineXLow_);
      nh.setParam("/amp_hand_controller/cmdVelLineXup", cmdVelLineXUp_);
      nh.setParam("/amp_hand_controller/cmdVelLineXNeg", cmdVelLineXNeg_);
      nh.setParam("/amp_hand_controller/squatHeightMin", squatHeightMin_);
      nh.setParam("/amp_hand_controller/squatHeightMax", squatHeightMax_);
      nh.setParam("/amp_hand_controller/ampVRcmdvelLinearXLimit", ampVRcmdvelLinearXLimit_);
      nh.setParam("/amp_hand_controller/ampVRcmdvelLinearYLimit", ampVRcmdvelLinearYLimit_);
      nh.setParam("/amp_hand_controller/ampVRcmdvelLinearZLimit", ampVRcmdvelLinearZLimit_);
      nh.setParam("/amp_hand_controller/ampVRcmdvelAngularYAWLimit", ampVRcmdvelAngularYAWLimit_);
    }

    ROS_INFO("[%s] Updated /velocity_limits from controller config: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
             name_.c_str(),
             limits_vec[0], limits_vec[1], limits_vec[2],
             limits_vec[3], limits_vec[4], limits_vec[5]);
  }

} // namespace humanoid_controller
