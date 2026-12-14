#include <pinocchio/fwd.hpp> // forward declarations must be included first.
#include <kuavo_msgs/whole_body_ik_record.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include "std_srvs/SetBool.h"
#include <xmlrpcpp/XmlRpcValue.h>
#include <xmlrpcpp/XmlRpcException.h>
#include <fstream>
#include <ros/this_node.h>
#include <cstdlib>
#include <filesystem>
#include <boost/filesystem.hpp>
#include <sstream>
#include <limits>

#include "humanoid_controllers/humanoidController.h"
#include "humanoid_controllers/rl/armController.h"
#include "humanoid_controllers/rl/AmpAssembleController.h"
#if defined(USE_DDS) || defined(USE_LEJU_DDS)
#include "humanoid_controllers/CommonDDS.h"
#endif

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>

#include <ocs2_core/thread_support/ExecuteAndSleep.h>
#include <ocs2_core/thread_support/SetThreadPriority.h>
#include <humanoid_interface_ros/gait/GaitReceiver.h>
#include <ocs2_msgs/mpc_observation.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <ocs2_ros_interfaces/common/RosMsgConversions.h>
#include <ocs2_ros_interfaces/synchronized_module/RosReferenceManager.h>
#include <ocs2_sqp/SqpMpc.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <std_srvs/Trigger.h>
#include <algorithm> 
#include <chrono>
#include <angles/angles.h>
#ifdef HUMANOID_CONTROLLERS_HAS_EKF
#include <robot_localization/ToggleFilterProcessing.h>
#endif
#include <time.h>
#include <humanoid_estimation/FromTopiceEstimate.h>
#include <humanoid_estimation/LinearKalmanFilter.h>
#ifdef KUAVO_CONTROL_LIB_FOUND
#include <kuavo_estimation/base_filter/InEkfBaseFilter.h>
#endif
#include <humanoid_wbc/WeightedWbc.h>
#include <humanoid_wbc/StandUpWbc.h>
#include <humanoid_wbc/SitDownWbc.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <humanoid_wbc/HierarchicalWbc.h>
#include "kuavo_common/common/sensor_data.h"
#include "kuavo_common/common/utils.h"
#include "humanoid_interface_drake/kuavo_data_buffer.h"
// #include "humanoid_interface_drake/common/utils.h"
// #include "humanoid_interface_drake/common/sensor_data.h"
#include "humanoid_interface_drake/humanoid_interface_drake.h"

// RL相关头文件
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <memory>
#include <iomanip>
#include <cmath>

// OpenVINO推理相关头文件
#ifdef USE_OPENVINO
#include <openvino/openvino.hpp>
#endif

namespace humanoid_controller
{
  using namespace ocs2;
  using namespace humanoid;
  using Duration = std::chrono::duration<double>;
  using Clock = std::chrono::high_resolution_clock;
  std::mutex head_mtx;

  namespace
  {
    double quinticBlend(double alpha)
    {
      alpha = std::clamp(alpha, 0.0, 1.0);
      return alpha * alpha * alpha * (10.0 + alpha * (-15.0 + 6.0 * alpha));
    }

    double blendScalar(double start, double target, double alpha)
    {
      return start + (target - start) * alpha;
    }

    Eigen::VectorXd jointCmdDoublesToEigen(const std::vector<double>& field, size_t joint_count)
    {
      Eigen::VectorXd out(joint_count);
      for (size_t i = 0; i < joint_count; ++i)
      {
        out[i] = (i < field.size()) ? field[i] : 0.0;
      }
      return out;
    }

    Eigen::VectorXd jointCmdModesToEigen(const std::vector<int>& field, size_t joint_count)
    {
      Eigen::VectorXd out(joint_count);
      for (size_t i = 0; i < joint_count; ++i)
      {
        out[i] = (i < field.size()) ? static_cast<double>(field[i]) : 0.0;
      }
      return out;
    }

    bool jointCommandBodyFinite(const kuavo_msgs::jointCmd& cmd, size_t body_count)
    {
      if (body_count == 0 || cmd.joint_q.size() < body_count || cmd.joint_v.size() < body_count || cmd.tau.size() < body_count)
        return false;
      for (size_t i = 0; i < body_count; ++i)
      {
        if (!std::isfinite(cmd.joint_q[i]) || !std::isfinite(cmd.joint_v[i]) || !std::isfinite(cmd.tau[i]))
          return false;
      }
      return true;
    }

    bool jointCommandFinite(const kuavo_msgs::jointCmd& cmd)
    {
      const size_t count = cmd.joint_q.size();
      if (count == 0 || cmd.joint_v.size() < count || cmd.tau.size() < count)
        return false;
      for (size_t i = 0; i < count; ++i)
      {
        if (!std::isfinite(cmd.joint_q[i]) || !std::isfinite(cmd.joint_v[i]) || !std::isfinite(cmd.tau[i]))
          return false;
      }
      return true;
    }

    void copyBodyCommandToOutput(const kuavo_msgs::jointCmd& cmd, int joint_num_real, int waist_num, int joint_num, int arm_num,
                                 vector_t& output_pos, vector_t& output_vel, vector_t& output_tau)
    {
      const int leg_waist = joint_num_real + waist_num;
      for (int i = 0; i < leg_waist; ++i)
      {
        if (i < output_pos.size())
          output_pos(i) = cmd.joint_q[static_cast<size_t>(i)];
        if (i < output_vel.size())
          output_vel(i) = cmd.joint_v[static_cast<size_t>(i)];
        if (i < output_tau.size())
          output_tau(i) = cmd.tau[static_cast<size_t>(i)];
      }
      for (int i = 0; i < arm_num; ++i)
      {
        const int out_index = waist_num + joint_num + i;
        const size_t cmd_index = static_cast<size_t>(leg_waist + i);
        if (cmd_index >= cmd.joint_q.size())
          break;
        if (out_index >= 0 && out_index < output_pos.size())
          output_pos(out_index) = cmd.joint_q[cmd_index];
        if (out_index >= 0 && out_index < output_vel.size())
          output_vel(out_index) = cmd.joint_v[cmd_index];
        if (out_index >= 0 && out_index < output_tau.size())
          output_tau(out_index) = cmd.tau[cmd_index];
      }
    }

    template <typename T>
    void loadOptionalTaskParam(const std::string& taskFile, const std::string& key, T& value)
    {
      try
      {
        loadData::loadCppDataType(taskFile, key, value);
      }
      catch (const std::exception&)
      {
      }
    }

    void loadArmTrajInterpConfig(const std::string& taskFile, double controlCycleSec,
                                 humanoidController_wheel_wbc::ArmTrajectoryInterpolator::Config& config,
                                 bool& enableInterpolator)
    {
      config.kalmanVLimit = 30.0;
      config.targetVAlpha = 1.0;
      config.immediateUpdateOnNewTarget = true;
      config.referenceUpdatePeriodSec = 0.010;
      config.controlCycleSec = controlCycleSec;
      // Humanoid startup defaults: 9/21 loose process-noise caps. Wheeled
      // controller loads 80/400 from its own task.info instead.
      config.kalmanProcessAccCap = 400.0;
      config.kalmanProcessQCap = 1.6e4;
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_v_limit", config.kalmanVLimit);
      int boundedTracking = 1;
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.bounded_command_tracking", boundedTracking);
      config.boundedCommandTracking = (boundedTracking != 0);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.command_acceleration_limit", config.commandAccelerationLimit);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.command_tracking_frequency", config.commandTrackingFrequency);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.command_tracking_damping", config.commandTrackingDamping);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_r_q", config.kalmanMeasurementQNoise);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_r_dq", config.kalmanMeasurementDqNoise);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_p0_pos", config.kalmanInitialPosVar);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_p0_vel", config.kalmanInitialVelVar);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.fast_update_r_scale", config.fastUpdateRScale);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.target_v_alpha", config.targetVAlpha);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_process_acc_cap",
                            config.kalmanProcessAccCap);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.kalman_process_q_cap",
                            config.kalmanProcessQCap);
      int immediate = config.immediateUpdateOnNewTarget ? 1 : 0;
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.immediate_update_on_new_target", immediate);
      config.immediateUpdateOnNewTarget = (immediate != 0);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.timeout_sec", config.timeoutSec);
      loadOptionalTaskParam(taskFile, "armTrajInterpKinematicLimit.reference_update_period",
                            config.referenceUpdatePeriodSec);
      try
      {
        loadData::loadCppDataType(taskFile, "armTrajInterpKinematicLimit.enable", enableInterpolator);
      }
      catch (const std::exception&)
      {
        enableInterpolator = false;
      }
    }

    double computeRlToRlVelocityDipScale(double alpha, double min_scale, double midpoint)
    {
      alpha = std::clamp(alpha, 0.0, 1.0);
      min_scale = std::clamp(min_scale, 0.0, 1.0);
      midpoint = std::clamp(midpoint, 1e-3, 1.0 - 1e-3);

      if (alpha <= midpoint)
      {
        const double local_alpha = std::clamp(alpha / midpoint, 0.0, 1.0);
        return blendScalar(1.0, min_scale, quinticBlend(local_alpha));
      }

      const double local_alpha = std::clamp((alpha - midpoint) / (1.0 - midpoint), 0.0, 1.0);
      return blendScalar(min_scale, 1.0, quinticBlend(local_alpha));
    }
  }

  // 辅助函数：获取完整节点名
  static std::string fullyQualifiedNodeName(const std::string &name)
  {
    if (!name.empty() && name[0] == '/')
      return name;
    std::string ns = ros::this_node::getNamespace();
    if (ns.empty() || ns == "/")
      return "/" + name;
    if (ns.back() == '/')
      return ns + name;
    return ns + "/" + name;
  }

  // 关闭/启动 humanoid_joy_control_auto_gait_with_vel 节点
  static void stopJoyAutoGaitNode()
  {
    const std::string node = fullyQualifiedNodeName("humanoid_joy_control_auto_gait_with_vel");
    const std::string cmd = std::string("rosnode kill ") + node + " >/dev/null 2>&1";
    int ret = std::system(cmd.c_str());
    if (ret == 0)
      ROS_INFO("[JoyAutoGait] stop: success: %s", node.c_str());
    else
      ROS_WARN("[JoyAutoGait] stop: failed: %s", node.c_str());
  }

  static void startJoyAutoGaitNode()
  {
    // 直接通过 rosrun 启动（依赖参数已由 launch 配置到参数服务器）
    const std::string cmd = "rosrun humanoid_interface_ros humanoid_joy_control_auto_gait_with_vel >/dev/null 2>&1 &";
    int ret = std::system(cmd.c_str());
    if (ret == 0)
      ROS_INFO("[JoyAutoGait] start: success");
    else
      ROS_ERROR("[JoyAutoGait] start: failed");
  }

  static void callSimStartSrv(ros::NodeHandle &nh_)
  {
    std_srvs::SetBool srv;
    srv.request.data = true;

    // 等待服务可用
    std::cout << "Waiting for sim_start service..." << std::endl;
    bool service_available = ros::service::waitForService("sim_start", ros::Duration(100.0)); // 5秒超时

    if (service_available)
    {
      ros::ServiceClient sim_start_client = nh_.serviceClient<std_srvs::SetBool>("sim_start");
      if (sim_start_client.call(srv))
      {
        if (srv.response.success)
        {
          ROS_INFO("sim_start Service call succeeded with message: %s", srv.response.message.c_str());
          return;
        }
        else
        {
          ROS_ERROR("sim_start Service call failed");
        }
      }
      else
      {
        ROS_ERROR("Failed to call sim_start service");
      }
    }
    else
    {
      ROS_ERROR("sim_start Service not available");
    }
    exit(1);
  }
  void humanoidController::keyboard_thread_func()
  {
    usleep(100000);
    struct sched_param param;
    param.sched_priority = 0;
    auto result = pthread_setschedparam(pthread_self(), SCHED_OTHER, &param);
    if (result != 0)
    {
      std::cerr << "Failed to set keyboard_thread_func's scheduling parameters. Error: " << strerror(result) << std::endl;
    }
    stop_pub_ = controllerNh_.advertise<std_msgs::Bool>("/stop_robot", 10);

    char Walk_Command = '\0';
    while (ros::ok())
    {
      // 座椅段0 完成后等 start：允许按 'o' 置 /hardware/is_ready（对齐 HW）
      if (sitUp_ && sitUp_->isAwaitingStart()) {
        if (kbhit()) {
          Walk_Command = getchar();
          if (Walk_Command == 'o' || Walk_Command == 'O') {
            ROS_INFO("[HumanoidController] seat stand_up: keyboard 'o' -> /hardware/is_ready=1");
            ros::param::set("/hardware/is_ready", 1);
            hardware_status_ = 1;
          }
        }
        usleep(100000);
        continue;
      }
      if (hardware_status_ != 1)
      {
        usleep(100000);
        continue;
      }
      if (kbhit())
      {
        Walk_Command = getchar();
        std::cout << "[keyboard command]: " << Walk_Command << std::endl;
        if (Walk_Command == 'x')
        {
          std::cout << "x" << std::endl;
          for (int i = 0; i < 5; i++)
          {
            std::cout << "publish stop message" << std::endl;
            //waao
            ROS_ERROR_STREAM("[stop_robot_debug] keyboard_thread_func publishing /stop_robot because keyboard command x was pressed, attempt=" << (i + 1));
            std_msgs::Bool stop_msg;
            stop_msg.data = true;
            stop_pub_.publish(stop_msg);
            ros::Duration(0.1).sleep();
          }
        }
        else if (Walk_Command == 'f')
        {
          wbc_only_ = !wbc_only_;
          std::cout << "start using mpc: " << !wbc_only_ << std::endl;
        }
        else if (Walk_Command == 'r')
        {
          std::cerr << "reset MPC " << std::endl;
          reset_mpc_ = true;
        }
        else if (Walk_Command == 'l')
        {
          if (!rl_available_) {
            std::cerr << "RL controller is not available. RL parameter file not found." << std::endl;
          } else {
            std::cerr << "into  rl " << std::endl;
            is_rl_controller_buffer_.setBuffer(!is_rl_controller_buffer_.get());
            Walkenable_ = false;
          }
        }
        else if (Walk_Command == 'g')
        {
          std::cout << "reset estimator" << std::endl;
          reset_estimator_ = true;
        }
        

        Walk_Command = '\0';
      }
      usleep(50000);
    }
  }

  bool humanoidController::init(HybridJointInterface *robot_hw, ros::NodeHandle &controller_nh, bool is_nodelet_node)
  {
    RobotVersion rb_version(3, 4);
    if (controllerNh_.hasParam("/robot_version"))
    {
        int rb_version_int;
        controllerNh_.getParam("/robot_version", rb_version_int);
        rb_version = RobotVersion::create(rb_version_int);
    }
    is_nodelet_node_ = is_nodelet_node;
    drake_interface_ = HighlyDynamic::HumanoidInterfaceDrake::getInstancePtr(rb_version, true, 2e-3);
    kuavo_settings_ = drake_interface_->getKuavoSettings();
    scalar_t comHeight = drake_interface_->getIntialHeight();
    ros::param::set("/com_height", comHeight);
    
    // 初始化控制器列表
    available_controllers_.clear();
    available_controllers_.push_back("mpc");  // 默认MPC控制器
    current_controller_ = "mpc";
    current_controller_index_ = 0;
    is_rl_controller_buffer_.setBuffer(false);

    if (ros::param::has("/timeout_warning_ms"))
    {
      ros::param::get("/timeout_warning_ms", timeout_warning_ms_);
    }
    if (ros::param::has("/pull_up_force_threshold"))
    {
      ros::param::get("/pull_up_force_threshold", pull_up_force_threshold_);
      std::cout << "pull_up_force_threshold: " << pull_up_force_threshold_ << std::endl;
    }
    if (ros::param::has("/enable_pull_up_protect"))
    {
      ros::param::get("/enable_pull_up_protect", enable_pull_up_protect_);
      std::cout << "enable_pull_up_protect: " << enable_pull_up_protect_ << std::endl;
    }
    if (ros::param::has("/torso_interpolation_max_velocity"))
    {
      ros::param::get("/torso_interpolation_max_velocity", torso_interpolation_max_velocity_);
      std::cout << "torso_interpolation_max_velocity: " << torso_interpolation_max_velocity_ << " m/s" << std::endl;
    }
    if (ros::param::has("/arm_interpolation_max_velocity"))
    {
      ros::param::get("/arm_interpolation_max_velocity", arm_interpolation_max_velocity_);
      std::cout << "arm_interpolation_max_velocity: " << arm_interpolation_max_velocity_ << " rad/s" << std::endl;
    }

    auto &motor_info = kuavo_settings_.hardware_settings;
    headNum_ = motor_info.num_head_joints;
    waistNum_ = motor_info.num_waist_joints;
    armNumReal_ = motor_info.num_arm_joints;
    jointNumReal_ = motor_info.num_joints - headNum_ - armNumReal_ - waistNum_;
    is_roban_ = (motor_info.robot_module == "ROBAN2") ? true: false;

    if(is_roban_)
    {
      if (ros::param::has("/pull_up_force_threshold_roban"))
      {
        ros::param::get("/pull_up_force_threshold_roban", pull_up_force_threshold_);
        std::cout << "pull_up_force_threshold_roban: " << pull_up_force_threshold_ << std::endl;
      }
      else
      {
        ROS_WARN_STREAM("Param '/pull_up_force_threshold_roban' not found, Using default value");
      }
    }

    std::string imu_type_str = motor_info.getIMUType(rb_version);
    if (imu_type_str == "xsens")
    {
      imuType_ = 2;
    }
    else if (imu_type_str == "hipnuc") 
    {
      imuType_ = 1;
    }
    else
    {
      imuType_ = 0;
    }
    actuatedDofNumReal_ = jointNumReal_ + armNumReal_ + waistNum_ + headNum_;
    ros::param::set("/armRealDof",  static_cast<int>(armNumReal_));
    ros::param::set("/legRealDof",  static_cast<int>(jointNumReal_));
    ros::param::set("/waistRealDof",  static_cast<int>(waistNum_));
    ros::param::set("/headRealDof",  static_cast<int>(headNum_));
    auto [plant, context] = drake_interface_->getPlantAndContext();
    ros_logger_ = new TopicLogger(controller_nh);
    controllerNh_ = controller_nh;
    // Initialize OCS2
    std::string urdfFile;
    std::string taskFile;
    std::string referenceFile;
    std::string gaitCommandFile;
    std::string rlParamFile;
    controllerNh_.getParam("/network_model_file", networkModelPath_);
    std::cout << "networkModelPath_" << networkModelPath_ ;
    controllerNh_.getParam("/rl_param", rlParamFile);
    controllerNh_.getParam("/urdfFile", urdfFile);
    controllerNh_.getParam("/taskFile", taskFile);
    controllerNh_.getParam("/referenceFile", referenceFile);
    controllerNh_.getParam("/gaitCommandFile", gaitCommandFile);
    controllerNh_.getParam("/use_external_mpc", use_external_mpc_);
    double controlFrequency = 500.0; // 1000Hz
    inferenceFrequencyRL_ = 100.0;      // 默认100Hz
    controllerNh_.getParam("/wbc_frequency", controlFrequency);
    if(controllerNh_.hasParam("/visualize_humanoid"))
      controllerNh_.getParam("/visualize_humanoid", visualizeHumanoid_);
    dt_ = 1.0 / controlFrequency;
    {
      humanoidController_wheel_wbc::ArmTrajectoryInterpolator::Config interpConfig;
      loadArmTrajInterpConfig(taskFile, dt_, interpConfig, enable_arm_traj_interpolator_);
      armTrajectoryInterpolator_.configure(interpConfig);
      ROS_INFO_STREAM("[humanoidController] arm trajectory interpolator enable="
                      << (enable_arm_traj_interpolator_ ? "true" : "false")
                      << " kalman_v_limit=" << interpConfig.kalmanVLimit
                      << " target_v_alpha=" << interpConfig.targetVAlpha
                      << " r_dq=" << interpConfig.kalmanMeasurementDqNoise
                      << " process_acc_cap=" << interpConfig.kalmanProcessAccCap
                      << " process_q_cap=" << interpConfig.kalmanProcessQCap
                      << " bounded_tracking=" << interpConfig.boundedCommandTracking
                      << " command_acc_limit=" << interpConfig.commandAccelerationLimit
                      << " command_tracking_wn=" << interpConfig.commandTrackingFrequency
                      << " command_tracking_damping=" << interpConfig.commandTrackingDamping);
    }

    // 存储并初始化 WBC 控制频率
    wbc_frequency_ = controlFrequency;
    wbc_rate_ = std::make_unique<ros::Rate>(wbc_frequency_);
    ROS_INFO_STREAM("[humanoidController] WBC rate initialized at " << wbc_frequency_ << " Hz");

    // 获取传感器频率参数
    controllerNh_.param("/sensor_frequency", sensor_frequency_, 1000.0);
    sensor_dt_ = 1.0 / sensor_frequency_;
    ROS_INFO_STREAM("[humanoidController] Sensor frequency: " << sensor_frequency_ << " Hz, sensor_dt: " << sensor_dt_ << " s");
    if (controllerNh_.hasParam("/real"))
    {
      controllerNh_.getParam("/real", is_real_);
      // if(!is_real_) waistNum_ = 0; // 仿真环境下, 腰部自由度通过xml设置为fixed
      controllerNh_.getParam("/cali", is_cali_);

    }
    else
    {
      // waistNum_ = 0; // 仿真环境下, mujoco默认未设置 /real 变量
    }
    ros::param::set("/is_real", is_real_);
    ros::param::set("/is_roban", is_roban_);
    if (controllerNh_.hasParam("wbc_only"))
    {
      controllerNh_.getParam("/wbc_only", wbc_only_);
    }
    if (controllerNh_.hasParam("play_back"))
    {
      controllerNh_.getParam("/play_back", is_play_back_mode_);

    }
    
    if (controllerNh_.hasParam("joystick_sensitivity"))
    {
      controllerNh_.getParam("joystick_sensitivity", joystickSensitivity);
      ROS_INFO_STREAM("Loading joystick sensitivity: " << joystickSensitivity);
    }
    else
    {
      ROS_WARN_STREAM("No input sensitivity parameter found, using default joystick sensitivity.");
    }
    Eigen::Vector4d joystickFilterCutoffFreq_(joystickSensitivity, joystickSensitivity,
                                              joystickSensitivity, joystickSensitivity);
    joystickFilterRL_.setParams(0.01, joystickFilterCutoffFreq_);
    oldJoyMsg_.axes = std::vector<float>(8, 0.0); // 假设有 8 个轴，默认值为 0.0
    oldJoyMsg_.buttons = std::vector<int32_t>(12, 0);
    size_t buffer_size = (is_play_back_mode_) ? 20 : 5;
    if (controllerNh_.hasParam("use_joint_filter"))
    {
      controllerNh_.getParam("/use_joint_filter", use_joint_filter_);
    }

    controllerNh_.param<bool>("/use_shm_communication", use_shm_communication_, false);
    // 初始化共享内存通讯
    if (use_shm_communication_) {
        shm_manager_ = std::make_unique<gazebo_shm::ShmManager>();
        if (!shm_manager_->initializeSensorsShm() || !shm_manager_->initializeCommandShm()) {
            ROS_ERROR("Failed to initialize shared memory communication");
            return false;
        }
        ROS_INFO("Shared memory communication initialized successfully");
    }

    if (controllerNh_.hasParam("use_estimator_contact"))
    {
      controllerNh_.getParam("/use_estimator_contact", use_estimator_contact_);
    }

    if (controllerNh_.hasParam("/only_half_up_body")) {
      controllerNh_.getParam("/only_half_up_body", only_half_up_body_);
    }

    if (controllerNh_.hasParam("/stand_up_protect"))
    {
      controllerNh_.getParam("/stand_up_protect", stand_up_protect_);
      std::cout << "get stand up protect param: " << stand_up_protect_ << std::endl;
    }
    if (controllerNh_.hasParam("/init_fall_down_state"))
    {
      controllerNh_.getParam("/init_fall_down_state", init_fall_down_state_);
      if (init_fall_down_state_)
      {
        fall_down_state_ = FallStandState::FALL_DOWN;
      }
    }

    // 检测is_rl_start参数，如果为true则绕过MPC控制器，直接使用RL控制器
    controllerNh_.param<bool>("/is_rl_start", is_rl_start_, false);

    //waao：控制RL->RL策略的切换时间 只有双策略推理模式可以调较大的时间，单插值模式下只能在1.5s以内
    controllerNh_.param("/rl_to_rl_switch_duration",
                        rl_to_rl_switch_duration_,
                        static_cast<double>(RL_TO_RL_SWITCH_DURATION_DEFAULT));
    {
      double blend_duration = CONTROLLER_CMD_BLEND_DURATION_DEFAULT;
      controllerNh_.param("/controller_cmd_blend_duration", blend_duration, blend_duration);
      cmd_blend_.setDuration(blend_duration);
    }
    
    // box/tmux 启动时 param 可能稍晚于 nodelet；短等避免首次读到缺省 false 并 clear prep
    use_sit_init_ = false;
    {
      constexpr int kMaxTries = 50;  // ~5s
      for (int i = 0; i < kMaxTries; ++i) {
        if (controllerNh_.hasParam("/use_sit_init")) {
          controllerNh_.getParam("/use_sit_init", use_sit_init_);
          break;
        }
        ros::Duration(0.1).sleep();
      }
      std::cout << "get use sit init param: " << use_sit_init_
                << " (hasParam=" << controllerNh_.hasParam("/use_sit_init") << ")" << std::endl;
      if (use_sit_init_) {
        ROS_INFO("[HumanoidController] /use_sit_init=true");
      }
    }
    // trajectory_publisher_ = new TrajectoryPublisher(controller_nh, 0.001);

    wheel_arm_robot_ = drake_interface_->getKuavoSettings().running_settings.only_half_up_body;
    
    // size_t buffer_size = (is_play_back_mode_) ? 20 + waistNum_ : 5;
    sensors_data_buffer_ptr_ = new KuavoDataBuffer<SensorData>("humanoid_sensors_data_buffer", buffer_size, sensor_dt_);
    gaitManagerPtr_ = new GaitManager(20 + waistNum_);
    gaitManagerPtr_->add(0.0, "stance");
    bool verbose = false;
    loadData::loadCppDataType(taskFile, "humanoid_interface.verbose", verbose);
    loadData::loadCppDataType(taskFile, "contact_cst_st", contact_cst_st_);
    loadData::loadCppDataType(taskFile, "contact_cst_et", contact_cst_et_);

#ifdef KUAVO_CONTROL_LIB_FOUND
    joint_filter_ptr_ = new HighlyDynamic::JointFilter(&plant, &kuavo_settings_, 12, dt_, ros_logger_);
#endif
    setupHumanoidInterface(taskFile, urdfFile, referenceFile, gaitCommandFile, verbose, rb_version);
    ros::NodeHandle nh;
    setupMpc();
    setupMrt();
    // Visualization
    CentroidalModelPinocchioMapping pinocchioMapping(HumanoidInterface_->getCentroidalModelInfo());
    robotMass_ = HumanoidInterface_->getCentroidalModelInfo().robotMass;
    std::cout << "HumanoidInterface_->getCentroidalModelInfo().robotMass:" << HumanoidInterface_->getCentroidalModelInfo().robotMass << std::endl;

    eeKinematicsPtr_ = std::make_shared<PinocchioEndEffectorKinematics>(HumanoidInterface_->getPinocchioInterface(), pinocchioMapping,
                                                                        HumanoidInterface_->modelSettings().contactNames3DoF);
    eeSpatialKinematicsPtr_ = std::make_shared<PinocchioEndEffectorSpatialKinematics>(HumanoidInterface_->getPinocchioInterface(), pinocchioMapping, 
                                                                                      HumanoidInterface_->modelSettings().contactNames6DoF);
    
    robotVisualizer_ = std::make_shared<HumanoidVisualizer>(HumanoidInterface_->getPinocchioInterface(),
                                                            HumanoidInterface_->getCentroidalModelInfo(), 
                                                            *eeKinematicsPtr_, *eeSpatialKinematicsPtr_, controllerNh_, taskFile);

    pinocchioInterface_ptr_ = new PinocchioInterface(HumanoidInterface_->getPinocchioInterface());
    centroidalModelInfo_ = HumanoidInterface_->getCentroidalModelInfo();
    eeKinematicsPtr_->setPinocchioInterface(*pinocchioInterface_ptr_);

    torso_position_interpolator_ptr_ = std::make_shared<FloatInterpolation>(HumanoidInterface_->getPinocchioInterface(),
                                                            HumanoidInterface_->getCentroidalModelInfo());

    auto &info = HumanoidInterface_->getCentroidalModelInfo();
    jointNum_ = HumanoidInterface_->modelSettings().mpcLegsDof;
    armNum_ = info.actuatedDofNum - jointNum_ - waistNum_;
    if (armNumReal_ + jointNumReal_ != jointNum_ + armNum_) // mpc维度和实际维度不一致，简化的模型
    {
      is_simplified_model_ = true;
      // std::cout << "[HumanoidController]: using simplified mpc model" << std::endl;
      // std::cout << "jointNumReal_:" << jointNumReal_ << " jointNum_:" << jointNum_ << std::endl;
      // std::cout << "headNum_:" << headNum_ << std::endl;
      // std::cout << "armNumReal_:" << armNumReal_ << " armNum_:" << armNum_<< std::endl;
      armDofMPC_ = armNum_ / 2;
      armDofReal_ = armNumReal_ / 2;
      armDofDiff_ = armDofReal_ - armDofMPC_;
      simplifiedJointPos_ = vector_t::Zero(armDofDiff_*2);
    }
    defalutJointPos_.resize(info.actuatedDofNum);
    sensor_data_head_.resize_joint(headNum_);
    sensor_data_waist_.resize_joint(waistNum_);
    joint_kp_.resize(actuatedDofNumReal_);
    joint_kd_.resize(actuatedDofNumReal_);
    joint_kp_walking_.resize(actuatedDofNumReal_);
    joint_kd_walking_.resize(actuatedDofNumReal_);
    head_kp_.resize(headNum_);
    head_kd_.resize(headNum_); 
    waist_kp_.resize(waistNum_);
    waist_kd_.resize(waistNum_);

    jointArmNum_ = info.actuatedDofNum - jointNum_ - waistNum_;
    jointTorqueCmdRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    jointTorqueCmdRL_.setZero();
    initialStateRL_.resize(12 + jointNumReal_ + armNumReal_ + waistNum_);
    currentDefalutJointPosRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    defalutArmPosMPC_.resize(armNumReal_);
    JointControlModeRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    JointControlModeRL_.setZero();
    JointPDModeRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    JointPDModeRL_.setZero();
    jointKpRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    jointKdRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    torqueLimitsRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    actionScaleTestRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    jointCmdFilterStateRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    sensor_data_headRL_.resize_joint(headNum_);
    head_kpRL_.resize(headNum_);
    head_kdRL_.resize(headNum_);
    output_tauRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    output_tauRL_.setZero();
    jointPosRL_ = vector_t::Zero(jointNumReal_ + armNumReal_ + waistNum_);
    jointVelRL_ = vector_t::Zero(jointNumReal_ + armNumReal_ + waistNum_);
    jointAccRL_ = vector_t::Zero(jointNumReal_ + armNumReal_ + waistNum_);
    default_state_.resize(12+actuatedDofNumReal_);
    default_state_.setZero();
    arm_mode_sync_time_ = ros::Time::now().toSec();
    //waao：小机器人把头低下
    // if (headNum_ > 0 && !is_real_ && rb_version.to_string() == "17")
    // {
    //   desire_head_pos_.setZero();
    //   desire_head_pos_[1] = 0.785398;
    // }
    
    // 检查RL参数文件是否存在，只有文件存在时才启用RL功能
    // std::ifstream rlParamFileCheck(rlParamFile);
    // if (rlParamFileCheck.good()) {
    //   std::cout << "RL parameter file found: " << rlParamFile << ", enabling RL controller." << std::endl;
    //   rl_available_ = true;
    //   loadRLSettings(rlParamFile, verbose, dt_);
    //   // 初始化RL步态接收器
    //   rl_gait_receiver_ = std::make_unique<RlGaitReceiver>(controllerNh_, &initialCommandDataRL_);
    // } else {
    //   std::cout << "RL parameter file not found: " << rlParamFile << ", RL controller disabled." << std::endl;
    //   rl_available_ = false;
    // }
    // rlParamFileCheck.close();

    joint_control_modes_ = Eigen::VectorXd::Constant(actuatedDofNumReal_, 2);
    output_tau_ = vector_t::Zero(actuatedDofNumReal_);
    output_pos_ = vector_t::Zero(actuatedDofNumReal_);
    output_vel_ = vector_t::Zero(actuatedDofNumReal_);
    Eigen::Vector3d acc_filter_params;
    Eigen::Vector3d gyro_filter_params;
    double arm_joint_pos_filter_cutoff_freq=20,arm_joint_vel_filter_cutoff_freq=20,mrt_joint_vel_filter_cutoff_freq=200;
    auto drake_interface_ = HighlyDynamic::HumanoidInterfaceDrake::getInstancePtr(rb_version, true, 2e-3);
    defalutJointPos_.setZero();
    defalutJointPos_.head(jointNum_) = drake_interface_->getDefaultJointState();
    defalutJointPos_.tail(armNum_) = vector_t::Zero(armNum_);
    currentArmTargetTrajectories_ = {{0.0}, {vector_t::Zero(armNumReal_)}, {vector_t::Zero(info.inputDim)}};

    vector_t drake_q;
    if (use_sit_init_ && !is_real_) {
      const auto& sit = drake_interface_->getSitInitialState();
      const Eigen::Vector3d xyz(sit(6), sit(7), sit(8));
      const double yaw = sit(9), pitch = sit(10), roll = sit(11);
      const Eigen::Quaterniond quat = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())
                                    * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
                                    * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
      drake_q.resize(7 + sit.size() - 12);
      drake_q << quat.w(), quat.x(), quat.y(), quat.z(), xyz, sit.tail(sit.size() - 12);
    }
    else if (is_real_)// 实物从squat姿态开始
      drake_q = drake_interface_->getDrakeSquatState();
    else
      drake_q = drake_interface_->getDrakeState();
    vector_t mujoco_q = vector_t::Zero(drake_q.size());
    mujoco_q << drake_q.segment(4, 3), drake_q.head(4), drake_q.tail(drake_q.size() - 7);
    std::vector<double> robot_init_state_param;
    for (int i = 0; i < drake_q.size(); i++)
    {
      robot_init_state_param.push_back(mujoco_q(i));
    }
    
    auto robot_config = drake_interface_->getRobotConfig();
    const std::string ankleSolverTypeToken = robot_config->getValue<std::string>("ankle_solver_type");
    ankleSolver.getconfig(ankleSolverTypeToken);
    // 同步脚踝解算类型到 ROS 参数，供倒地起身等 RL 控制器使用
    ros::param::set("/ankle_solver_type", ankleSolverTypeToken);
    if (!init_fall_down_state_) // 初始倒地时不在这里设置初始状态
    {
      ros::param::set("robot_init_state_param", robot_init_state_param);
    }
  
    ros::param::set("/humanoid/init_q", robot_init_state_param);

    auto initial_state_ =  drake_interface_->getInitialState();// 里面不包含手臂和腰部
    auto squat_initial_state_ =  drake_interface_->getSquatInitialState();
    default_state_.head(12+12) = initial_state_.head(12+12);

    vector_t sit_initial_state_;
    auto robot_version = drake_interface_->getRobotVersion();
    if (humanoid_controller::SitControlManager::robotSupportsSeatControl(robot_version)) {
        sit_initial_state_ = drake_interface_->getSitInitialState();
    } else {
        sit_initial_state_ = vector_t::Zero(initial_state_.size());
    }

    std::cout << "controller initial_state_:" << initial_state_.transpose() << std::endl;
    std::cout << "controller squat_initial_state_:" << squat_initial_state_.transpose() << std::endl;
    std::vector<double> initial_state_vector(initial_state_.data(), initial_state_.data() + initial_state_.size());
    std::vector<double> squat_initial_state_vector(squat_initial_state_.data(), squat_initial_state_.data() + squat_initial_state_.size());
    std::vector<double> sit_initial_state_vector(sit_initial_state_.data(), sit_initial_state_.data() + sit_initial_state_.size());
    std::vector<double> default_joint_pos_vector(defalutJointPos_.data(), defalutJointPos_.data() + defalutJointPos_.size());
    controllerNh_.setParam("/initial_state", initial_state_vector);
    if (!init_fall_down_state_) // 初始倒地时不在这里设置实物初始状态
    {
      const int hw_prep_joint_count = jointNumReal_ + waistNum_ + armNumReal_ + headNum_;
      const kuavo_common::SeatConfig* seat_cfg = drake_interface_->getSeatConfig();
      use_sit_init_boot_ = humanoid_controller::SitControlManager::configureLaunchBoot(
          use_sit_init_, robot_version, sit_initial_state_, waistNum_, jointNumReal_, armNumReal_,
          hw_prep_joint_count, seat_cfg ? *seat_cfg : kuavo_common::SeatConfig{});
      if (use_sit_init_boot_ && headNum_ >= 2) {
        // 从 0 起插值低头（时长 head_raise_duration_seconds），由 fillHeadJointCmd 推进
        head_mtx.lock();
        desire_head_pos_(0) = 0.0;
        desire_head_pos_(1) = 0.0;
        head_mtx.unlock();
      }
      controllerNh_.setParam("/squat_initial_state", squat_initial_state_vector);
      controllerNh_.setParam("/sit_initial_state", sit_initial_state_vector);
    }
    controllerNh_.setParam("/default_joint_pos", default_joint_pos_vector);

    joint_state_limit_.resize(actuatedDofNumReal_, 2);
    is_swing_arm_ = robot_config->getValue<bool>("swing_arm");
    swing_arm_gain_ = robot_config->getValue<double>("swing_arm_gain");
    swing_elbow_scale_ = robot_config->getValue<double>("swing_elbow_scale");
    ruiwo_motor_velocities_factor_ = robot_config->getValue<double>("motor_velocities_factor");
    gait_map_ = HumanoidInterface_->getSwitchedModelReferenceManagerPtr()->getGaitSchedule()->getGaitMap();
    std::cout << "gait_map size: " << gait_map_.size() << std::endl;
    defalutArmPosMPC_.setZero();
    loadData::loadEigenMatrix(referenceFile, "joint_kp_", joint_kp_);
    loadData::loadEigenMatrix(referenceFile, "joint_kd_", joint_kd_);
    loadData::loadEigenMatrix(referenceFile, "joint_kp_walking_", joint_kp_walking_);
    loadData::loadEigenMatrix(referenceFile, "joint_kd_walking_", joint_kd_walking_);
    loadData::loadEigenMatrix(referenceFile, "standJointState", defalutArmPosMPC_);
    std::vector<double> stand_joint_state_vector(defalutArmPosMPC_.data(), defalutArmPosMPC_.data() + defalutArmPosMPC_.size());
    controllerNh_.setParam("/standJointState", stand_joint_state_vector);
    std::cout << "defalutArmPosMPC_: " << defalutArmPosMPC_.transpose() << std::endl;
    if (headNum_ > 0)
    {
      loadData::loadEigenMatrix(referenceFile, "head_kp_", head_kp_);
      loadData::loadEigenMatrix(referenceFile, "head_kd_", head_kd_);
      std::vector<std::string> head_joint_names_ = {"zhead_1_joint", "zhead_2_joint"};
      const auto &model = HumanoidInterface_->getPinocchioInterface().getModel();

      for (int i = 0; i < head_joint_names_.size(); i++)
      {
        std::string joint_name = head_joint_names_[i];
        std::pair<double, double> limits = {head_joint_limits_[0].first, head_joint_limits_[0].second};
        if (robotVisualizer_->getJointLimits(joint_name, limits))
        {
          limits.first *= 180.0 / M_PI;
          limits.second *= 180.0 / M_PI;
          head_joint_limits_[i] = limits;
          std::cout << "Head joint " << joint_name << " lower_limit: " << limits.first << " upper_limit: " << limits.second << std::endl;
        }
      }
    }

    loadData::loadEigenMatrix(referenceFile, "acc_filter_cutoff_freq", acc_filter_params);
    loadData::loadEigenMatrix(referenceFile, "gyro_filter_cutoff_freq", gyro_filter_params);
    loadData::loadEigenMatrix(referenceFile, "jointStateLimit", joint_state_limit_);
    loadData::loadCppDataType(referenceFile, "arm_joint_pos_filter_cutoff_freq", arm_joint_pos_filter_cutoff_freq);
    loadData::loadCppDataType(referenceFile, "arm_joint_vel_filter_cutoff_freq", arm_joint_vel_filter_cutoff_freq);
    loadData::loadCppDataType(referenceFile, "mrt_joint_vel_filter_cutoff_freq", mrt_joint_vel_filter_cutoff_freq);
    loadData::loadEigenMatrix(referenceFile, "defaultCotrolMode", joint_control_modes_);


    // Hardware interface
    // TODO: setup hardware controller interface
    
#ifdef USE_DDS
    // Initialize DDS client
    dds_client_ = std::make_unique<HumanoidDDSClientType>();
    
    auto callback = [this](const unitree_hg::msg::dds_::LowState_& data) {
        this->LowStateCallback(data);
    };
    dds_client_->state_listener_->setLowdstateCallback(callback);
    
    // Start the DDS client
    dds_client_->start();
    
    std::cout << "DDS communication initialized" << std::endl;
#elif USE_LEJU_DDS
    // Initialize Leju DDS client
    using LejuDDSClientType = HumanoidControllerDDSClient<leju::msgs::JointCmd, leju::msgs::SensorsData>;
    dds_client_ = std::make_unique<LejuDDSClientType>();

    auto leju_callback = [this](const leju::msgs::SensorsData& data) {
        this->LejuSensorsDataCallback(data);
    };
    dds_client_->state_listener_->setLowdstateCallback(leju_callback);

    // Start the DDS client
    dds_client_->start();

    std::cout << "Leju DDS communication initialized" << std::endl;
#endif

#if !defined(USE_DDS) && !defined(USE_LEJU_DDS)
    std::cout << "DDS communication disabled (compile with -DUSE_DDS or -DUSE_LEJU_DDS to enable)" << std::endl;
#endif
    
    // create a ROS subscriber to receive the joint pos and vel
    joint_pos_ = vector_t::Zero(info.actuatedDofNum);
    joint_pos_.setZero();
    joint_pos_.head(jointNum_) = drake_interface_->getDefaultJointState();

    jointPosWBC_ = vector_t::Zero(armNumReal_ + jointNumReal_ + waistNum_);
    // jointPosWBC_.setZero();
    jointPosWBC_.head(jointNum_) = drake_interface_->getDefaultJointState();

    jointVelWBC_ = vector_t::Zero(armNumReal_ + jointNumReal_ + waistNum_);
    jointAccWBC_ = vector_t::Zero(armNumReal_ + jointNumReal_ + waistNum_);
    jointCurrentWBC_ = vector_t::Zero(armNumReal_ + jointNumReal_ + waistNum_);

    joint_vel_ = vector_t::Zero(info.actuatedDofNum);
    joint_acc_ = vector_t::Zero(info.actuatedDofNum);
    joint_torque_ = vector_t::Zero(info.actuatedDofNum);
    quat_ = Eigen::Quaternion<scalar_t>(1, 0, 0, 0);
    quat_init = Eigen::Quaternion<scalar_t>(1, 0, 0, 0);
    arm_joint_pos_cmd_prev_ = vector_t::Zero(armNumReal_);
    arm_joint_pos_filter_.setParams(dt_, Eigen::VectorXd::Constant(armNumReal_, arm_joint_pos_filter_cutoff_freq));
    arm_joint_vel_filter_.setParams(dt_, Eigen::VectorXd::Constant(armNumReal_, arm_joint_vel_filter_cutoff_freq));
    mrt_joint_vel_filter_.setParams(dt_, Eigen::VectorXd::Constant(info.actuatedDofNum-armNum_, mrt_joint_vel_filter_cutoff_freq));

    // 使用传感器频率对应的 dt 初始化滤波器，确保滤波器采样周期与实际回调频率匹配
    acc_filter_.setParams(sensor_dt_, acc_filter_params);
    // free_acc_filter_.setParams(sensor_dt_, acc_filter_params);
    gyro_filter_.setParams(sensor_dt_, gyro_filter_params);
#if !defined(USE_DDS) && !defined(USE_LEJU_DDS)
    // Only subscribe to sensor data via ROS when DDS is not enabled
    sensorsDataSub_ = controllerNh_.subscribe<kuavo_msgs::sensorsData>("/sensors_data_raw", 10, &humanoidController::sensorsDataCallback, this);
#endif
    robotLocalizationSub_ = controllerNh_.subscribe<nav_msgs::Odometry>("/odometry/filtered", 1, &humanoidController::robotlocalizationCallback, this);
    mpcStartSub_ = controllerNh_.subscribe<std_msgs::Bool>("/start_mpc", 10, &humanoidController::startMpccallback, this);
    arm_joint_trajectory_.initialize(armNumReal_);
    mm_arm_joint_trajectory_.initialize(armNumReal_);
    external_arm_target_pos_ = Eigen::VectorXd::Zero(armNumReal_);
    arm_traj_receiver_.init(
        controllerNh_, armNumReal_,
        [this](const double* pos, const double* vel, const double* tau, int n,
               uint64_t stamp_nsec) {
          const int count = std::min(n, static_cast<int>(armNumReal_));
          Eigen::VectorXd target_pos = Eigen::VectorXd::Zero(armNumReal_);
          Eigen::VectorXd target_vel = Eigen::VectorXd::Zero(armNumReal_);
          for (int i = 0; i < count; ++i) {
            target_pos[i] = pos[i];
            target_vel[i] = (vel != nullptr) ? vel[i] : 0.0;
          }
          {
            std::lock_guard<std::mutex> lock(external_arm_target_mutex_);
            external_arm_target_pos_ = target_pos;
            has_external_arm_target_ = true;
            last_external_arm_target_time_ = ros::Time::now();
          }
          if (is_rl_controller_ == false)
          {
            std::lock_guard<std::mutex> lock(arm_joint_trajectory_mutex_);
            // 退出 VR 后保持站立姿态，避免节点退出前队列里的遥操帧把缓存写回去。
            if (!arm_traj_hold_stand_)
            {
              for (int i = 0; i < count; ++i) {
                arm_joint_trajectory_.pos[i] = pos[i];
                arm_joint_trajectory_.vel[i] = (vel != nullptr) ? vel[i] : 0.0;
                arm_joint_trajectory_.tau[i] = (tau != nullptr) ? tau[i] : 0.0;
              }
            }
          }
          // 轨迹数据不代表新的 mode2 意图。自动切换由显式手臂模式请求触发，
          // 避免归位后仍在发送的 VR 轨迹打断 AMP->AMP_Wild 交接并切回 AMP。
          // 记录SHM回调收到数据的时间戳
          {
            std::lock_guard<std::mutex> lk(armTrajRecvTimeMutex_);
            armTrajRecvTime_ = ros::Time::now();
            armTrajRecvTimeValid_ = true;
            armTrajInterpReceivedQ_ = target_pos;
            armTrajInterpReceivedV_ = target_vel;
            armTrajInterpReceivedAt_ = armTrajRecvTime_;
          }
          // 发布WBC从共享内存获取到的手臂轨迹原始数据（弧度转角度，与IK节点发布格式一致）
          if (armTrajReceivedPub_) {
            sensor_msgs::JointState receivedMsg;
            receivedMsg.header.stamp = ros::Time::now();
            receivedMsg.position.resize(count);
            receivedMsg.velocity.resize(count);
            receivedMsg.name.resize(count);
            for (int i = 0; i < count; ++i) {
              receivedMsg.name[i] = "arm_joint_" + std::to_string(i + 1);
              receivedMsg.position[i] = pos[i] * 180.0 / M_PI;
              receivedMsg.velocity[i] = (vel != nullptr) ? vel[i] * 180.0 / M_PI : 0.0;
            }
            armTrajReceivedPub_.publish(receivedMsg);
          }
        },
        "/humanoid_controller/set_incremental_arm_traj_link");
    mm_arm_joint_traj_sub_ = controllerNh_.subscribe<sensor_msgs::JointState>("/mm_kuavo_arm_traj", 10, [this](const sensor_msgs::JointState::ConstPtr &msg)
      {
        if(msg->name.size() != armNumReal_){
          std::cerr << "The dimensin of arm joint pos is NOT equal to the armNumReal_!!" << msg->name.size() << " vs " << armNumReal_ << "\n";
          return;
        }
        for(int i = 0; i < armNumReal_; i++)
        {
          // std::cout << "arm joint pos: " << msg->position[i] << std::endl;
          mm_arm_joint_trajectory_.pos[i] = msg->position[i] * M_PI / 180.0;
          if(msg->velocity.size() == armNumReal_)
            mm_arm_joint_trajectory_.vel[i] = msg->velocity[i] * M_PI / 180.0;
          if(msg->effort.size() == armNumReal_)
            mm_arm_joint_trajectory_.tau[i] = msg->effort[i];
        }
        // 记录ROS话题回调收到数据的时间戳（非SHM模式下的数据路径）
        {
          std::lock_guard<std::mutex> lk(armTrajRecvTimeMutex_);
          armTrajRecvTime_ = ros::Time::now();
          armTrajRecvTimeValid_ = true;
        }
      });
      // Arm TargetTrajectories
      auto armTargetTrajectoriesCallback = [this](const ocs2_msgs::mpc_target_trajectories::ConstPtr &msg)
      {
        auto targetTrajectories = ros_msg_conversions::readTargetTrajectoriesMsg(*msg);

        if (targetTrajectories.stateTrajectory[0].size() != armNumReal_)
        {
          ROS_WARN_STREAM("[humanoidController]:Using simplified model, but arm targetTrajectories size : "
                          << std::to_string(targetTrajectories.stateTrajectory[0].size()) << " != "
                          << std::to_string(armNumReal_) << ", will keep the simplified arm's joints target");
          return;
        }
        currentArmTargetTrajectories_ = targetTrajectories;
      };
      if (is_simplified_model_)// 简化模型需要直接从全部target的topic中去获取被简化关节的target
        arm_target_traj_sub_ =
            controllerNh_.subscribe<ocs2_msgs::mpc_target_trajectories>(robotName_ + "_mpc_arm_commanded", 3, armTargetTrajectoriesCallback);

      gait_scheduler_sub_ = controllerNh_.subscribe<kuavo_msgs::gaitTimeName>(robotName_ + "_mpc_gait_time_name", 10, [this](const kuavo_msgs::gaitTimeName::ConstPtr &msg)
                                                                              {
                                                                              last_gait_ = current_gait_;
            current_gait_.name = msg->gait_name;
            current_gait_.startTime = msg->start_time;
            if (gaitManagerPtr_)
              gaitManagerPtr_->add(current_gait_.startTime, current_gait_.name);
            std::cout << "[controller] receive current gait name: " << current_gait_.name << " start time: " << current_gait_.startTime << std::endl; });
      sensorsDataSub_ = controllerNh_.subscribe<kuavo_msgs::sensorsData>("/sensors_data_raw", 10, &humanoidController::sensorsDataCallback, this);
      head_sub_ = controllerNh_.subscribe("/robot_head_motion_data", 10, &humanoidController::headCmdCallback, this);
      // 头部速度 / 相对位移（开环积分在本类；绝对话题仍保留给 SDK/VR）
      // biped 无 soft-pause，无 enable guard
      head_vel_sub_ = controllerNh_.subscribe("/cmd_head_vel", 1, &humanoidController::headVelCallback, this);
      head_delta_sub_ = controllerNh_.subscribe("/cmd_head_delta", 1, &humanoidController::headDeltaCallback, this);
      joy_sub_ = controllerNh_.subscribe<sensor_msgs::Joy>("/joy", 10, &humanoidController::joyCallback, this);
      targetTorquePub_ = controllerNh_.advertise<std_msgs::Float32MultiArray>("/targetTorque", 10);
      stop_pub = controllerNh_.advertise<std_msgs::Bool>("/stop_robot", 10);
      // rl_control_service_ = controllerNh_.advertiseService("/humanoid_controller/walkenable", &humanoidController::WalkenableCallback, this);
      humanoidStatePublisher_ = controllerNh_.advertise<std_msgs::Float64MultiArray>("/humanoid/mm_state", 10);
      cmdPoseWorldPublisher_ = controllerNh_.advertise<geometry_msgs::Twist>("/cmd_pose_world", 10);
      waist_sub_ = controllerNh_.subscribe("/robot_waist_motion_data", 10, &humanoidController::waistCmdCallback, this);
      // Add new subscriber for Float64MultiArray head control
      auto headArrayCallback = [this](const std_msgs::Float64MultiArray::ConstPtr& msg) {
          if (msg->data.size() == 2) {
              if (msg->data[0] < head_joint_limits_[0].first || msg->data[0] > head_joint_limits_[0].second 
                  || msg->data[1] < head_joint_limits_[1].first || msg->data[1] > head_joint_limits_[1].second) 
              {
                  std::cout << "\033[1;31m[headArrayCallback] Invalid robot head motion data. Head joints must be in the range [" 
                      << head_joint_limits_[0].first << ", " << head_joint_limits_[0].second << "] and [" 
                      << head_joint_limits_[1].first << ", " << head_joint_limits_[1].second << "].\033[0m" << std::endl;
                  return;
              }
              head_mtx.lock();
              desire_head_pos_[0] = msg->data[0];
              desire_head_pos_[1] = msg->data[1];
              head_mtx.unlock();
          }
          else {
              ROS_WARN("Invalid robot head motion array data. Expected 2 elements, but received %lu elements.", msg->data.size());
          }
      };

      head_array_sub_ = controllerNh_.subscribe<std_msgs::Float64MultiArray>("/robot_head_motion_array", 10, headArrayCallback);
      sitControlManager_ = std::make_unique<humanoid_controller::SitControlManager>();
      sitControlManager_->syncBootFlags(use_sit_init_boot_);
      sitControlManager_->setMrtInterface(mrtRosInterface_.get());
      {
        const kuavo_common::SeatConfig* seat_cfg = drake_interface_->getSeatConfig();
        if (seat_cfg)
          sitControlManager_->setSeatConfig(*seat_cfg);
      }

      hand_wrench_sub_ = controllerNh_.subscribe<std_msgs::Float64MultiArray>("/hand_wrench_cmd", 10, [&](const std_msgs::Float64MultiArray::ConstPtr &msg)
        {
          if(msg->data.size() != 12)
            ROS_ERROR("The dimensin of hand wrench cmd is NOT equal to 12!!");
          for(int i = 0; i < 12; i++)
            hand_wrench_cmd_(i) = msg->data[i];
        }
      );
      armJointSynchronizationSrv_ = controllerNh_.advertiseService("/arm_joint_synchronization", &humanoidController::armJointSynchronizationCallback, this); 
      enableArmCtrlSrv_ = controllerNh_.advertiseService("/enable_wbc_arm_trajectory_control", &humanoidController::enableArmTrajectoryControlCallback, this);
      resetArmTrajToStandSrv_ = controllerNh_.advertiseService("/humanoid_controller/reset_arm_traj_to_stand", &humanoidController::resetArmTrajToStandCallback, this);
      enableArmTrajInterpSrv_ = controllerNh_.advertiseService("/enable_arm_traj_interpolator", &humanoidController::enableArmTrajInterpCallback, this);
      enableMmArmCtrlSrv_ = controllerNh_.advertiseService("/enable_mm_wbc_arm_trajectory_control", &humanoidController::enableMmArmTrajectoryControlCallback, this);
      getMmArmCtrlSrv_ = controllerNh_.advertiseService("/get_mm_wbc_arm_trajectory_control", &humanoidController::getMmArmCtrlCallback, this);
      jointCmdPub_ = controllerNh_.advertise<kuavo_msgs::jointCmd>("/joint_cmd", 10);
      startArmCmdStream();
      // 延迟测量: 发布SHM收到的原始手臂轨迹 + 滤波后手臂轨迹
      armTrajReceivedPub_ = controllerNh_.advertise<sensor_msgs::JointState>("/vr_incremental/kuavo_arm_traj_shm", 10);
      armTrajFilteredPub_ = controllerNh_.advertise<sensor_msgs::JointState>("/vr_incremental/kuavo_arm_traj_filtered", 10);
      imuPub_ = controllerNh_.advertise<sensor_msgs::Imu>("/imu_data", 10);
      kinematicPub_ = controllerNh_.advertise<nav_msgs::Odometry>("/kinematic_data", 10);
      mpcPolicyPublisher_ = controllerNh_.advertise<ocs2_msgs::mpc_flattened_controller>(robotName_ + "_mpc_policy", 1, true);
      feettargetTrajectoriesPublisher_ = controllerNh_.advertise<ocs2_msgs::mpc_target_trajectories>("/humanoid_controller/feet_target_policys", 10, true);

      wbcFrequencyPub_ = controllerNh_.advertise<std_msgs::Float64>("/monitor/frequency/wbc", 10);
      wbcTimeCostPub_ = controllerNh_.advertise<std_msgs::Float64>("/monitor/time_cost/wbc", 10);
      wbc_observation_publisher_ = controllerNh_.advertise<ocs2_msgs::mpc_observation>(robotName_ + "_wbc_observation", 1);
      sensor_data_raw_pub_ = controllerNh_.advertise<kuavo_msgs::sensorsData>("/share_memory/sensor_data_raw", 10);
      lHandWrenchPub_ = controllerNh_.advertise<geometry_msgs::WrenchStamped>("/hand_wrench/left_hand", 10);
      rHandWrenchPub_ = controllerNh_.advertise<geometry_msgs::WrenchStamped>("/hand_wrench/right_hand", 10);
      currentGaitNameSrv_ = controllerNh_.advertiseService(robotName_ + "_get_current_gait_name", 
        &humanoidController::getCurrentGaitNameCallback, this);
      changeRuiwoMotorParamSrv_ = controllerNh_.advertiseService("humanoid_controller/change_ruiwo_motor_param",
        &humanoidController::changeRuiwoMotorParamCallback, this);
      transport_mode_service_ = controllerNh_.advertiseService("/humanoid_controller/transport_mode_command",
        &humanoidController::transportModeCommandCallback, this);
      // 初始化 RL 控制器管理系统
      controller_manager_ = std::make_unique<RLControllerManager>();
      controller_manager_->setMpcStandArmPos(defalutArmPosMPC_);
      controller_manager_->registerWalkingCommandBlockCallback([this]() -> bool {
        return shouldBlockWalkingCommandForExternalArmTarget();
      });
      controller_manager_->registerControllerActivatedCallback(
          [this](const std::string& controller_name, RLControllerType controller_type) -> bool {
            if (controller_type != RLControllerType::MORE_CONTROLLER)
            {
              more_activation_waiting_mode1_ = false;
              return false;
            }

            // 切入 MoRE 的边沿只接受 reset 后的 mode1。切入前因外部控制
            // 缓存的 mode2 不得在新控制器上补发；新的双 Trigger/X+A 会在
            // MoRE 激活后形成新的明确 mode2 请求。
            pending_external_arm_controller_mode_ = false;
            const bool waiting_mode1 =
                arm_control_mode_desired_cache_.load(std::memory_order_acquire) !=
                static_cast<int>(ArmControlMode::AUTO_SWING);
            more_activation_waiting_mode1_.store(waiting_mode1, std::memory_order_release);
            ROS_INFO("[controller] Activated '%s': cleared stale external arm mode, reset to mode1 (waiting_global_mode1=%d)",
                     controller_name.c_str(), waiting_mode1);
            return waiting_mode1;
          });
      
      // 注册倒地状态回调函数
      controller_manager_->registerFallDownStateCallback([this](int state) {
        fall_down_state_ = static_cast<FallStandState>(state);
      });
      
      // 注册躯干稳定性状态回调函数（从状态估计器获取）
      controller_manager_->registerTorsoStabilityCallback([this]() -> bool {
        if (stateEstimate_)
        {
          return stateEstimate_->isTorsoVelocityStable();
        }
        else
        {
          // 保留其它控制器的既有切换行为；AMP 的严格静止检查使用独立快照。
          return true;
        }
      });

      controller_manager_->registerStationaryPhysicalStateCallback([this]() -> bool {
        if (!stateEstimate_ || contactForce_.size() <= 8)
        {
          return false;
        }

        const vector_t torso_state = stateEstimate_->getTorsoState();
        if (torso_state.size() < 9)
        {
          return false;
        }

        const bool torso_linear_velocity_is_near_zero =
            torso_state.segment<3>(6).norm() <=
            RL_SWITCH_STATIONARY_TORSO_LINEAR_VELOCITY_THRESHOLD_DEFAULT;
        const double minimum_foot_force =
            centroidalModelInfo_.robotMass * 9.8 *
            RL_SWITCH_STATIONARY_FOOT_FORCE_WEIGHT_RATIO_DEFAULT;
        const bool both_feet_in_contact =
            contactForce_(2) >= minimum_foot_force && contactForce_(8) >= minimum_foot_force;
        return torso_linear_velocity_is_near_zero && both_feet_in_contact;
      });

      controller_manager_->registerWalkingPhaseSyncSwitchGuardCallback(
          [this](const std::string& current_name, const std::string& target_name, std::string& message) -> bool {
            const bool guard_enabled = RL_SWITCH_WALKING_KNEE_DIFF_GUARD_ENABLED_DEFAULT != 0;
            if (!guard_enabled)
            {
              return true;
            }

            const int left_knee_index = RL_SWITCH_LEFT_KNEE_INDEX_DEFAULT;
            const int right_knee_index = RL_SWITCH_RIGHT_KNEE_INDEX_DEFAULT;
            double min_knee_diff_rad = RL_SWITCH_WALKING_KNEE_DIFF_MIN_RAD_DEFAULT;
            double max_knee_diff_rad = RL_SWITCH_WALKING_KNEE_DIFF_MAX_RAD_DEFAULT;
            const char* guard_mode = "walking";

            if (controller_manager_)
            {
              auto* current_controller = controller_manager_->getControllerByName(current_name);
              ocs2::humanoid::CommandDataRL current_command;
              if (current_controller &&
                  current_controller->getGaitCommandState(current_command) &&
                  current_command.cmdStance_ < 0.5 &&
                  current_controller->isInPlaceWalkingCommand(
                      RL_SWITCH_STATIONARY_COMMAND_LINEAR_THRESHOLD_DEFAULT,
                      RL_SWITCH_STATIONARY_COMMAND_ANGULAR_THRESHOLD_DEFAULT))
              {
                min_knee_diff_rad = RL_SWITCH_IN_PLACE_KNEE_DIFF_MIN_RAD_DEFAULT;
                max_knee_diff_rad = RL_SWITCH_IN_PLACE_KNEE_DIFF_MAX_RAD_DEFAULT;
                guard_mode = "in-place";
              }
            }

            if (left_knee_index < 0 || right_knee_index < 0)
            {
              message = "invalid knee joint index configuration";
              return false;
            }

            const int max_knee_index = std::max(left_knee_index, right_knee_index);
            if (jointPosWBC_.size() <= max_knee_index)
            {
              message = "current joint state is not ready for knee-diff switch guard";
              return false;
            }

            const double left_knee_angle = jointPosWBC_(left_knee_index);
            const double right_knee_angle = jointPosWBC_(right_knee_index);
            const double knee_diff_rad = std::abs(left_knee_angle - right_knee_angle);
            if (knee_diff_rad < min_knee_diff_rad || knee_diff_rad > max_knee_diff_rad)
            {
              std::ostringstream oss;
              oss << "blocked " << current_name << " -> " << target_name
                  << " because " << guard_mode
                  << " knee angle diff is too small or too big: |q_l - q_r|="
                  << knee_diff_rad << " rad, threshold=" << min_knee_diff_rad
                  << "," << max_knee_diff_rad << " rad";
              message = oss.str();
              return false;
            }

            return true;
          });
      
      // 初始化 ROS 服务（由 RLControllerManager 管理）
      controller_manager_->initializeRosServices(controllerNh_);
      
      
      // 只有在 RL 可用时才初始化控制器（需要配置文件）
      {
        // 显式注册表优先；旧启动文件未提供时，兼容原 /rl_param 目录推导。
        std::string controller_list_config;
        controllerNh_.getParam("/rl_controllers_config", controller_list_config);
        boost::filesystem::path version_config_dir;
        if (!controller_list_config.empty())
        {
          version_config_dir = boost::filesystem::path(controller_list_config).parent_path();
        }
        else
        {
          const boost::filesystem::path rl_param_path(rlParamFile);
          version_config_dir = rl_param_path.parent_path().parent_path();
          controller_list_config = version_config_dir.string() + "/rl_controllers.yaml";
        }
        
        // 尝试从配置文件加载控制器列表
        if (boost::filesystem::exists(controller_list_config))
        {
          ROS_INFO("[HumanoidController] Loading RL controllers from config file: %s", controller_list_config.c_str());
          if (controller_manager_->loadControllersFromConfig(controller_list_config, version_config_dir.string(), 
                                                           controllerNh_, ros_logger_))
          {
            // 从 RLControllerManager 获取 WALK_CONTROLLER 列表（包括 BASE）
            available_controllers_ = controller_manager_->getWalkControllerList();
            
            // is_rl_start模式：从所有已加载控制器中找到第一个非MPC、非FALL_STAND的控制器
            // 不限于 walk_controllers_ 列表，dance等控制器也可以作为 rl_start 目标
            if (is_rl_start_)
            {
              std::string first_rl_controller = "";
              auto all_controller_names = controller_manager_->getControllerNames();
              for (const auto& name : all_controller_names)
              {
                if (name != "mpc" && 
                    controller_manager_->getControllerTypeByName(name) != RLControllerType::FALL_STAND_CONTROLLER)
                {
                  first_rl_controller = name;
                  break;
                }
              }
              
              if (!first_rl_controller.empty())
              {
                current_controller_ = first_rl_controller;
                // 如果在 walk 列表中则设置索引，否则设为 -1
                auto it = std::find(available_controllers_.begin(), available_controllers_.end(), first_rl_controller);
                current_controller_index_ = (it != available_controllers_.end()) 
                    ? static_cast<int>(it - available_controllers_.begin()) : -1;
                
                // 获取RL控制器的默认姿态，供preUpdate起立使用
                auto* target_ptr = controller_manager_->getControllerByName(first_rl_controller);
                if (target_ptr)
                {
                  currentDefalutJointPosRL_ = target_ptr->getDefaultJointPos();
                  defaultBaseHeightControl_ = target_ptr->getDefaultBaseHeightControl();
                  desire_arm_q_ = currentDefalutJointPosRL_.segment(jointNumReal_ + waistNum_, armNumReal_);
                  desire_arm_v_ = Eigen::VectorXd::Zero(armNumReal_);
                }
                ROS_INFO("[HumanoidController] is_rl_start=true, target RL controller: %s", first_rl_controller.c_str());
              }
              else
              {
                ROS_WARN("[HumanoidController] is_rl_start=true but no suitable RL controller found, falling back to MPC");
                is_rl_start_ = false;
              }
            }
            
            // 默认使用MPC（is_rl_start失败或未设置时）
            if (!is_rl_start_)
            {
              current_controller_ = "mpc";
              current_controller_index_ = 0;
            }
            
            ROS_INFO("[HumanoidController] Successfully loaded controllers from config, total %zu controllers", 
                     available_controllers_.size());
            
            
          }
          else
          {
            ROS_WARN("[HumanoidController] Failed to load controllers from config file");
          }
          has_fall_stand_controller_ = controller_manager_->hasController(RLControllerType::FALL_STAND_CONTROLLER);
        }
        else
        {
          ROS_WARN("[HumanoidController] RL not available, RL controllers will not be initialized");
        }

        if (current_controller_ == "mpc")
        {
          // 默认启动链路进入MPC时，必须用当前/referenceFile动态重置共享限速参数。
          // roslaunch退出不会清空已有roscore的全局参数；若上一次AMP/RL写入了/velocity_limits，
          // JoyControl会读取残留限速并导致MPC cmd_vel被放大。
          Eigen::VectorXd mpc_limits = Eigen::VectorXd::Zero(6);
          auto loadVelocityLimit = [&](const std::string& key, double& value) {
            try
            {
              loadData::loadCppDataType(referenceFile, key, value);
            }
            catch (const std::exception& e)
            {
              // 部分版本的reference.info可能缺少某些cmdvel*Limit字段，缺失项保持0
            }
          };
          loadVelocityLimit("cmdvelLinearXLimit", mpc_limits(0));
          loadVelocityLimit("cmdvelLinearYLimit", mpc_limits(1));
          loadVelocityLimit("cmdvelLinearZLimit", mpc_limits(2));
          loadVelocityLimit("cmdvelAngularYAWLimit", mpc_limits(5));

          std::vector<double> limits_vec(mpc_limits.data(), mpc_limits.data() + mpc_limits.size());
          controllerNh_.setParam("/velocity_limits", limits_vec);
          ROS_INFO("[HumanoidController] Updated /velocity_limits with MPC default on startup: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
                   mpc_limits(0), mpc_limits(1), mpc_limits(2),
                   mpc_limits(3), mpc_limits(4), mpc_limits(5));
        }

          // 如果 init_fall_down_state_=true，初始切换到倒地起身控制器
        if (init_fall_down_state_)
        {
          if (has_fall_stand_controller_)
          {
            std::cout << "[humanoid Controller]init_fall_down_state_, switch to fall down controller" << std::endl;
            controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER);
          }
        }
      }
      
      arm_control_mode_sub_ = controllerNh_.subscribe<std_msgs::Float64MultiArray>("/humanoid/mpc/arm_control_mode", 10,[&](const std_msgs::Float64MultiArray::ConstPtr &msg)
      {
        if(msg->data.size() < 2)
        {
          ROS_ERROR("The dimension of arm control mode is %zu, expected at least 2", msg->data.size());
          return;
        }
        const int raw_desired_arm_mode = static_cast<int>(msg->data[1]);
        arm_control_mode_desired_cache_.store(raw_desired_arm_mode, std::memory_order_release);

        if (controller_manager_)
        {
          auto* current_controller = controller_manager_->getCurrentController();
          if (current_controller && current_controller->hasActiveArmActionSession())
          {
            // MoRE may still be waiting for the asynchronous mode1 acknowledgement
            // sent during activation.  Consume that acknowledgement here without
            // applying mode1 to the ArmController owned by the active action.
            if (more_activation_waiting_mode1_.load(std::memory_order_acquire) &&
                raw_desired_arm_mode == static_cast<int>(ArmControlMode::AUTO_SWING))
            {
              pending_external_arm_controller_mode_ = false;
              more_activation_waiting_mode1_.store(false, std::memory_order_release);
              ROS_INFO("[controller] MoRE activation received global mode1 confirmation during arm action");
            }
            // 动作 session 期间整条模式消息延后处理，避免先改写全局
            // desired 状态后又跳过本地 ArmController，造成终态后不再重试。
            ROS_WARN_THROTTLE(1.0,
                              "[controller] Ignore arm mode message while current RL controller owns an offline arm action");
            return;
          }
        }
        if (msg->data[0] != mpcArmControlMode_)
        {
          const int previous_arm_control_mode = static_cast<int>(mpcArmControlMode_);
          mpcArmControlMode_ = static_cast<ArmControlMode>(msg->data[0]);
          std::cout << "[controller] mpc arm control mode changed to: " << mpcArmControlMode_ << std::endl;
          
          // 模式切换时重置拉起保护滤波器（避免模式切换时的接触力变化导致误触发）
          if (stateEstimate_)
          {
            stateEstimate_->resetPullUpFilter();
            ROS_INFO("[HumanoidController] Reset pullup filter due to mode switch (from %d to %d)", 
                     previous_arm_control_mode,
                     static_cast<int>(mpcArmControlMode_));
          }
          
          // 检查模式是否已同步，如果同步则记录时间
          arm_mode_sync_time_ = ros::Time::now().toSec();
          
        }
        // 若切入前遗留的是 mode2，MoRE 激活后先等待全局 mode1 确认。
        // 该窗口中的 mode2 属于旧请求（或过早按键），不能覆盖刚完成的 reset。
        if (more_activation_waiting_mode1_.load(std::memory_order_acquire))
        {
          pending_external_arm_controller_mode_ = false;
          if (raw_desired_arm_mode == static_cast<int>(ArmControlMode::AUTO_SWING))
          {
            more_activation_waiting_mode1_.store(false, std::memory_order_release);
            ROS_INFO("[controller] MoRE activation received global mode1 confirmation");
          }
          else
          {
            ROS_WARN_THROTTLE(1.0,
                              "[controller] Ignore arm mode %d while MoRE activation waits for global mode1",
                              raw_desired_arm_mode);
            return;
          }
        }
        if (msg->data[1] != mpcArmControlMode_desired_)
        {
          mpcArmControlMode_desired_ = static_cast<ArmControlMode>(msg->data[1]);
          std::cout << "[controller] mpc arm control mode desired changed to: " << mpcArmControlMode_desired_ << std::endl;

          // pending 只代表尚未兑现的 mode2。全局意图一旦离开 mode2，
          // 即使当前处于 MPC 或目标控制器尚未就绪，也必须立即作废。
          if (mpcArmControlMode_desired_ != ArmControlMode::EXTERN_CONTROL)
          {
            pending_external_arm_controller_mode_ = false;
          }
          
          // 如果当前是 RL 控制器，设置 arm_controller_ 的模式
          if (controller_manager_)
          {
            auto* current_controller = controller_manager_->getCurrentController();
            if (current_controller)
            {
              auto* arm_controller = current_controller->getArmController();
              if (arm_controller)
              {
                // 获取当前关节位置和速度（用于模式切换）
                // 优先从 jointPosWBC_ 和 jointVelWBC_ 获取（这些数据在 update 中会更新）
                Eigen::VectorXd joint_pos, joint_vel;
                int total_joints = jointNumReal_ + waistNum_ + armNumReal_;
                
                // 尝试从 jointPosWBC_ 和 jointVelWBC_ 获取（如果已初始化）
                if (jointPosWBC_.size() >= total_joints && jointVelWBC_.size() >= total_joints)
                {
                  joint_pos = jointPosWBC_.head(total_joints);
                  joint_vel = jointVelWBC_.head(total_joints);
                }
                // 否则从 measuredRbdStateReal_ 获取
                else if (measuredRbdStateReal_.size() >= total_joints * 2)
                {
                  joint_pos = measuredRbdStateReal_.head(total_joints);
                  joint_vel = measuredRbdStateReal_.segment(total_joints, total_joints);
                }
                // 如果都没有，使用零向量（不推荐，但可以避免崩溃）
                else
                {
                  joint_pos = Eigen::VectorXd::Zero(total_joints);
                  joint_vel = Eigen::VectorXd::Zero(total_joints);
                  ROS_WARN("[controller] Cannot get joint pos/vel, using zero vectors for mode change");
                }
                
                // 转换 ArmControlMode 到 ArmController 模式
                // ArmControlMode: KEEP=0, AUTO_SWING=1, EXTERN_CONTROL=2
                // ArmController: 0=固定到当前动作, 1=自动摆手, 2=外部控制
                int arm_controller_mode = static_cast<int>(mpcArmControlMode_desired_);
                constexpr int kExternalArmControlMode = 2;
                if (arm_controller_mode == kExternalArmControlMode)
                {
                  if (!current_controller->supportsExternalControlRequests())
                  {
                    pending_external_arm_controller_mode_ = false;
                    ROS_WARN_THROTTLE(2.0, "[controller] Current family has no enabled manipulation member; mode 2 rejected");
                    return;
                  }
                  // Queue the explicit AMP request before waiting on its execution
                  // gate. Otherwise SOFT remains latched and the gate never opens.
                  if (auto* family = dynamic_cast<humanoid_controller::AmpAssembleController*>(current_controller))
                  {
                    if (!family->requestArmControlMode(kExternalArmControlMode))
                    {
                      pending_external_arm_controller_mode_ = false;
                      return;
                    }
                  }
                  controller_manager_->notifyExternalArmControlActivity();
                  if (!controller_manager_->isExternalControlCommandExecutionAllowed() ||
                      controller_manager_->shouldBufferExternalControlCommand())
                  {
                    pending_external_arm_controller_mode_ = true;
                    ROS_WARN_THROTTLE(2.0,
                                      "[controller] Block arm_controller mode 2 until manipulation controller is active");
                    return;
                  }
                }
                pending_external_arm_controller_mode_ = false;
                const bool accepted = current_controller->requestArmControlMode(arm_controller_mode);
                ROS_INFO("[controller] Requested arm_controller mode %d (mpc desired=%d, accepted=%d)",
                         arm_controller_mode, static_cast<int>(mpcArmControlMode_desired_), accepted);
              }
            }
          }
        }
      });
      
      armEefWbcPosePublisher_ = controllerNh_.advertise<std_msgs::Float64MultiArray>("/humanoid_controller/wbc_arm_eef_pose", 10, true);

      // 双手末端 FK 话题：/sensors_data_raw/ee_fk/<末端帧名>
      {
        const auto& modelSettings = HumanoidInterface_->modelSettings();
        handFkFrameNames_ = modelSettings.info.eeFrame;
        if (handFkFrameNames_.empty())
          handFkFrameNames_ = modelSettings.contactNames6DoF;
        if (!modelSettings.info.baseFrame.empty())
          handFkBaseFrame_ = modelSettings.info.baseFrame;
        handFkPubs_.resize(handFkFrameNames_.size());
        for (size_t i = 0; i < handFkFrameNames_.size(); ++i) {
          handFkPubs_[i] = controllerNh_.advertise<geometry_msgs::PoseStamped>(
              "/sensors_data_raw/ee_fk/" + handFkFrameNames_[i], 10);
        }
      }

      standUpCompletePub_ = controllerNh_.advertise<std_msgs::Int8>("/bot_stand_up_complete", 10);
      
      enable_mpc_sub_ = controllerNh_.subscribe("/enable_mpc_flag", 10, &humanoidController::getEnableMpcFlagCallback, this);
      enable_wbc_sub_ = controllerNh_.subscribe("/enable_wbc_flag", 10, &humanoidController::getEnableWbcFlagCallback, this);

      // State estimation
      setupStateEstimate(taskFile, verbose, referenceFile);
      if (use_shm_communication_)
      {
        while (!sensors_data_buffer_ptr_->isReady())
        {
          updateSensorDataFromShm();
          usleep(1000);
          // std::cout << "update for sensors data from shm" << std::endl;
        }
        
      }
      else
        sensors_data_buffer_ptr_->waitForReady();
      // std::cout << "waitForReady estimate ready" << std::endl;
      // Whole body control/HierarchicalWbc/WeightedWbc
      // wbc 中 eeKinematicsPtr_ 可能需要修改
      wbc_ = std::make_shared<WeightedWbc>(*pinocchioInterfaceWBCPtr_, centroidalModelInfoWBC_,
                                           *eeKinematicsWBCPtr_);
      wbc_->setArmNums(armNumReal_);
      wbc_->setWaistNums(waistNum_);
      if (motor_info.robot_module == "ROBAN2")
        wbc_->setRobanMode(true);
      wbc_->loadTasksSetting(taskFile, verbose, is_real_);
      if (only_half_up_body_) {
        wbc_->setHalfBodyMode(true);
      }

      taskFile_switchParams_ = taskFile;
      standUpWbc_ = std::make_shared<StandUpWbc>(*pinocchioInterfaceWBCPtr_, centroidalModelInfoWBC_,
                                                 *eeKinematicsWBCPtr_);
      standUpWbc_->setArmNums(armNumReal_);
      standUpWbc_->setWaistNums(waistNum_);
      standUpWbc_->loadTasksSetting(taskFile, verbose, is_real_);

      sitDownWbc_ = std::make_shared<SitDownWbc>(*pinocchioInterfaceWBCPtr_, centroidalModelInfoWBC_,
                                                  *eeKinematicsWBCPtr_);
      sitDownWbc_->setArmNums(armNumReal_);
      sitDownWbc_->setWaistNums(waistNum_);
      sitDownWbc_->loadTasksSetting(taskFile, verbose, is_real_);

      if (humanoid_controller::SitControlManager::robotSupportsSeatControl(
              drake_interface_->getRobotVersion())) {
        sitControlManager_->setupRos(controllerNh_);
      }
      // 坐起身控制器：段0 执行；ROS 入口（seat_return / real_initial_start / done）留主类
      sitUp_ = std::make_unique<humanoid_controller::SitUpController>(controllerNh_, *sitControlManager_);
      sitUp_->setMrt(mrtRosInterface_.get());
      sitUp_->setDrake(drake_interface_);
      sitUp_->setWbc(standUpWbc_);
      sitUp_->setJointSpecs(jointNumReal_, waistNum_, armNumReal_, headNum_, joint_kp_, joint_kd_,
                            kuavo_settings_.hardware_settings.max_current, is_real_);
      sitUp_->setupRos();
      seat_return_preupdate_done_pub_ =
          controllerNh_.advertise<std_msgs::Int8>("/bot_seat_return_preupdate_done", 10);
      seat_return_to_preupdate_srv_ = controllerNh_.advertiseService(
          "/humanoid_controller/seat_return_to_preupdate",
          &humanoidController::seatReturnToPreUpdateCallback, this);
      sub_seat_return_preupdate_ = controllerNh_.subscribe(
          "/bot_seat_return_preupdate", 1, &humanoidController::onSeatReturnPreUpdateTrigger, this);
      // 仿真无 hardware_node：提供与实机同名 start 入口；实机由 hardware_node 提供
      if (!is_real_) {
        real_initial_start_service_ = controllerNh_.advertiseService(
            "/humanoid_controller/real_initial_start",
            &humanoidController::seatStandUpStartCallback, this);
      }

      // preupdate
      curRobotLegState_ = vector_t::Zero(centroidalModelInfoWBC_.stateDim);

      // Safety Checker
      safetyChecker_ = std::make_shared<SafetyChecker>(HumanoidInterface_->getCentroidalModelInfo());
      keyboardThread_ = std::thread(&humanoidController::keyboard_thread_func, this);
      if (!keyboardThread_.joinable())
      {
        std::cerr << "Failed to start keyboard thread" << std::endl;
        exit(1);
      }

    singleInputDataRL_.resize(numSingleObsRL_);
    networkInputDataRL_.resize(numSingleObsRL_ * frameStackRL_);
    commandPhaseRL_.resize(2);
    actionsRL_.resize(jointNumReal_ + armNumReal_ + waistNum_);
    singleInputDataRL_.setZero();
    networkInputDataRL_.setZero();
    actionsRL_.setZero();
    humanoidState_.resize(6 + jointArmNum_); // base + arm, for kmpc
    for (int i = 0; i < frameStackRL_; i++)
    {
      input_deque.push_back(singleInputDataRL_);
    }
    if (rl_available_)
    {  
      compiled_model_ =
          core_.compile_model(networkModelPath_, "CPU"); // 创建编译模型
      std::string package_path = ros::package::getPath("kuavo_assets");
      std::string version_str = "biped_s" + rb_version.to_string();
      std::string urdf_path = package_path + "/models/" + version_str + "/urdf/" + version_str + ".urdf";
      // arm_torque_controller_.reset(new ArmTorqueController(urdf_path, jointKpRL_.segment(jointNumReal_, armNumReal_), jointKdRL_.segment(jointNumReal_, armNumReal_))); // 使用智能指针初始化，只传入手臂关节参数
    }
    
    desire_arm_q_ = currentDefalutJointPosRL_.segment(jointNumReal_ + waistNum_, armNumReal_);
    desire_arm_v_ = Eigen::VectorXd::Zero(armNumReal_);

    // 初始化原地踏步系统
    in_place_step_velocity_.linear.x = 0.0;
    in_place_step_velocity_.linear.y = 0.0;
    in_place_step_velocity_.linear.z = 0.0;
    in_place_step_velocity_.angular.x = 0.0;
    in_place_step_velocity_.angular.y = 0.0;
    in_place_step_velocity_.angular.z = 0.0;

    // 从参数服务器读取原地踏步参数
    if (controllerNh_.hasParam("in_place_step_duration"))
    {
      controllerNh_.getParam("in_place_step_duration", in_place_step_duration_);
      ROS_INFO_STREAM("[InPlaceStepping] 原地踏步持续时间: " << in_place_step_duration_ << "秒");
    }
      
    if (controllerNh_.hasParam("enable_in_place_stepping"))
    {
      controllerNh_.getParam("enable_in_place_stepping", enable_in_place_stepping_);
      ROS_INFO_STREAM("[InPlaceStepping] 原地踏步功能: " << (enable_in_place_stepping_ ? "启用" : "禁用"));
    }
      
    if (controllerNh_.hasParam("stance_transition_duration"))
    {
      controllerNh_.getParam("stance_transition_duration", stance_transition_duration_);
      ROS_INFO_STREAM("[StanceTransition] 站立过渡持续时间: " << stance_transition_duration_ << "秒");
    }


    // 初始化LB解锁保护系统
    lb_just_unlocked_ = false;
    lb_unlock_time_ = ros::Time::now();
    ROS_INFO_STREAM("[LBProtection] LB解锁保护时间: " << lb_unlock_protection_duration_ << "秒");

    auto jointStateCallback = [this](const sensor_msgs::JointState::ConstPtr& msg)
    {
      if (msg && msg->header.frame_id == kuavo_msgs::kWholeBodyIkRecordFrame) return;
      if( is_rl_controller_ == true)
      {
        // std::cout << "jointStateCallback" << std::endl;
        for (size_t i = 0; i < msg->name.size(); ++i)
        {
          // std::cout << "joint name: " << msg->name[i] << " joint position: " << msg->position[i] << std::endl;
          desire_arm_q_(i) = msg->position[i] * M_PI / 180.0;
          if(msg->velocity.size() == armNumReal_)
            desire_arm_v_(i) = 0;
            // desire_arm_v_(i) = msg->velocity[i] * M_PI / 180.0;
        }
      } 
    };
    joint_sub_ = controllerNh_.subscribe<sensor_msgs::JointState>("/kuavo_arm_traj", 10, jointStateCallback); // 初始化订阅者

    // 设置CPU内核隔离
    if (is_real_)
    {
      if (!setupCpuIsolation())
      {
        // 提示用户配置CPU内核隔离
        std::cerr << "\033[1;31m"
                  << "==============================\n"
                  << "  错误：未检测到 CPU 内核隔离！\n"
                  << "  请先配置 CPU 内核隔离且配置内核隔离参数 isolated_cpus\n"
                  << "  建议使用脚本 isolate_cores.sh 进行设置。\n"
                  << "  示例：sudo bash ./tools/check_tool/isolate_cores.sh\n"
                  << "=============================="
                  << "\033[0m" << std::endl;
        exit(1);
      }
    }
    return true;
  }


  void humanoidController::replaceDefaultEcMotorPdoGait(kuavo_msgs::jointCmd& jointCmdMsg)
  {
    // 对于 control_modes == 2 的电机：
    //   EC_MASTER 电机：使用 running_settings.joint_kp/kd（来自 kuavo.json joint_kp/kd）
    //   RUIWO 电机：使用 running_settings.ruiwo_kp/kd（来自 kuavo.json ruiwo_kp/kd）
    // 注意：ec_master_count/ruiwo_count 对应各自驱动器数组中的索引
    const auto &hardware_settings = kuavo_settings_.hardware_settings;
    const auto &running_settings = kuavo_settings_.running_settings;
    const int total_joints = jointNumReal_ + waistNum_ + armNumReal_;

    // 替换 EC_MASTER 电机 kp/kd
    if (!running_settings.joint_kp.empty() && 
        !running_settings.joint_kd.empty() &&
        running_settings.joint_kp.size() == running_settings.joint_kd.size())
    {
      const int ec_master_size = static_cast<int>(running_settings.joint_kp.size());
      int ec_master_count = 0;
      
      for (int i = 0; i < total_joints && i < static_cast<int>(jointCmdMsg.control_modes.size()); ++i)
      {
        if (i < static_cast<int>(hardware_settings.driver.size()) &&
            hardware_settings.driver[i] == EC_MASTER)
        {
          if (jointCmdMsg.control_modes[i] == 2 && ec_master_count < ec_master_size)
          {
            double boot_kp = 0.0;
            double boot_kd = 0.0;
            const bool has_boot_gain = sitControlManager_ &&
                i < jointNumReal_ && sitControlManager_->sitBootLegGain(static_cast<size_t>(i), boot_kp, boot_kd);
            // use_sit_init 起立、座椅 stand_up preUpdate、以及座椅 CSP hold 均用坐姿高刚度腿增益
            const bool use_sit_boot_leg = sitControlManager_ && has_boot_gain &&
                ((!isPreUpdateComplete &&
                  (sitControlManager_->useSitInitBoot() || (sitUp_ && sitUp_->isActive()))) ||
                 sitControlManager_->isSeatCspHold());
            if (use_sit_boot_leg) {
              jointCmdMsg.joint_kp[i] = boot_kp;
              jointCmdMsg.joint_kd[i] = boot_kd;
            } else {
              jointCmdMsg.joint_kp[i] = static_cast<double>(running_settings.joint_kp[ec_master_count]);
              jointCmdMsg.joint_kd[i] = static_cast<double>(running_settings.joint_kd[ec_master_count]);
            }
          }
          // 无论 control_modes 是 0 还是 2，都要递增 ec_master_count
          ec_master_count++;
        }
      }
    }

    // 替换 RUIWO 电机 kp/kd（手臂默认增益，来自 kuavo.json ruiwo_kp/kd）
    if (!running_settings.ruiwo_kp.empty() &&
        !running_settings.ruiwo_kd.empty() &&
        running_settings.ruiwo_kp.size() == running_settings.ruiwo_kd.size())
    {
      const int ruiwo_size = static_cast<int>(running_settings.ruiwo_kp.size());
      int ruiwo_count = 0;

      for (int i = 0; i < total_joints && i < static_cast<int>(jointCmdMsg.control_modes.size()); ++i)
      {
        if (i < static_cast<int>(hardware_settings.driver.size()) &&
            hardware_settings.driver[i] == RUIWO)
        {
          if (jointCmdMsg.control_modes[i] == 2 &&
              ruiwo_count < ruiwo_size)
          {
            jointCmdMsg.joint_kp[i] = running_settings.ruiwo_kp[ruiwo_count];
            jointCmdMsg.joint_kd[i] = running_settings.ruiwo_kd[ruiwo_count];
          }
          ruiwo_count++;
        }
      }
    }
  }

  bool humanoidController::changeRuiwoMotorParamCallback(kuavo_msgs::ExecuteArmActionRequest &req, kuavo_msgs::ExecuteArmActionResponse &res)
  {
    const std::string &param_name = req.action_name;
    auto robot_config = drake_interface_->getRobotConfig();
    if (robot_config == nullptr) {
      res.message = "Robot config is not initialized";
      res.success = false;
      ROS_ERROR("[HumanoidController] changeRuiwoMotorParamCallback: robot config is not initialized");
      return true;
    }

    auto nested_obj = (*robot_config)[param_name];
    if (!nested_obj.contains("ruiwo_kp") || !nested_obj.contains("ruiwo_kd")) {
      res.message = "Nested object '" + param_name + "' does not contain ruiwo_kp or ruiwo_kd";
      res.success = false;
      ROS_ERROR("[HumanoidController] changeRuiwoMotorParamCallback: %s", res.message.c_str());
      return true;
    }

    std::vector<double> kp_values = nested_obj["ruiwo_kp"].get<std::vector<double>>();
    std::vector<double> kd_values = nested_obj["ruiwo_kd"].get<std::vector<double>>();

    if (kp_values.empty() || kd_values.empty()) {
      res.message = "Failed to load ruiwo_kp or ruiwo_kd from '" + param_name + "'";
      res.success = false;
      ROS_ERROR("[HumanoidController] changeRuiwoMotorParamCallback: %s", res.message.c_str());
      return true;
    }

    if (kp_values.size() != kd_values.size()) {
      res.message = "ruiwo_kp and ruiwo_kd size mismatch in '" + param_name + "'";
      res.success = false;
      ROS_ERROR("[HumanoidController] changeRuiwoMotorParamCallback: %s", res.message.c_str());
      return true;
    }

    kuavo_settings_.running_settings.ruiwo_kp = kp_values;
    kuavo_settings_.running_settings.ruiwo_kd = kd_values;

    res.message = "Successfully set Ruiwo motor parameters from config: " + param_name;
    res.success = true;
    ROS_INFO("[HumanoidController] changeRuiwoMotorParamCallback: %s", res.message.c_str());
    return true;
  }

  void humanoidController::headCmdCallback(const kuavo_msgs::robotHeadMotionData::ConstPtr &msg)
  {
      if (msg->joint_data.size() ==2)
      {
          if (msg->joint_data[0] < head_joint_limits_[0].first || msg->joint_data[0] > head_joint_limits_[0].second
            || msg->joint_data[1] < head_joint_limits_[1].first || msg->joint_data[1] > head_joint_limits_[1].second)
          {
              // std::cout << "\033[1;31m[headCmdCallback] Invalid robot head motion data. Head joints must be in the range ["
              //   << head_joint_limits_[0].first << ", " << head_joint_limits_[0].second << "] and ["
              //   << head_joint_limits_[1].first << ", " << head_joint_limits_[1].second << "].\033[0m" << std::endl;
              return;
          }
          head_mtx.lock();
          desire_head_pos_[0] = msg->joint_data[0]*M_PI/180.0;
          desire_head_pos_[1] = msg->joint_data[1]*M_PI/180.0;
          head_mtx.unlock();
      }
      else
      {
          ROS_WARN("Invalid robot head motion data. Expected 2 elements, but received %lu elements.", msg->joint_data.size());
      }
  }

  void humanoidController::headVelCallback(const kuavo_msgs::robotHeadMotionData::ConstPtr &msg)
  {
      // biped 无 soft-pause。Hold mirrors torso /cmd_torso_vel: sticky + 0.3s timeout zero.
      if (msg->joint_data.size() != 2) {
          ROS_WARN_THROTTLE(1.0, "[humanoidController] Invalid /cmd_head_vel size: %lu (expected 2)",
                            msg->joint_data.size());
          return;
      }
      head_mtx.lock();
      // joint_data = [yaw, pitch] deg/s → rad/s
      cmd_head_vel_[0] = msg->joint_data[0] * M_PI / 180.0;
      cmd_head_vel_[1] = msg->joint_data[1] * M_PI / 180.0;
      is_cmd_head_vel_updated_ = true;
      is_cmd_head_vel_time_update_ = true;
      head_mtx.unlock();
  }

  void humanoidController::headDeltaCallback(const kuavo_msgs::robotHeadMotionData::ConstPtr &msg)
  {
      // biped 无 soft-pause。Oneshot relative displacement.
      if (msg->joint_data.size() != 2) {
          ROS_WARN_THROTTLE(1.0, "[humanoidController] Invalid /cmd_head_delta size: %lu (expected 2)",
                            msg->joint_data.size());
          return;
      }
      head_mtx.lock();
      // joint_data = [d_yaw, d_pitch] deg → rad
      cmd_head_delta_[0] = msg->joint_data[0] * M_PI / 180.0;
      cmd_head_delta_[1] = msg->joint_data[1] * M_PI / 180.0;
      is_cmd_head_delta_updated_ = true;
      head_mtx.unlock();
  }

  vector_t humanoidController::clampHead2D(const vector_t& pose2d,
                                           const std::vector<std::pair<double, double>>& limits_deg)
  {
      vector_t out = pose2d;
      if (out.size() < 2) {
          out = vector_t::Zero(2);
      }
      // limits_deg 是度，内部状态是 rad
      const double yaw_min = limits_deg[0].first * M_PI / 180.0;
      const double yaw_max = limits_deg[0].second * M_PI / 180.0;
      const double pitch_min = limits_deg[1].first * M_PI / 180.0;
      const double pitch_max = limits_deg[1].second * M_PI / 180.0;
      out[0] = std::clamp(out[0], yaw_min, yaw_max);
      out[1] = std::clamp(out[1], pitch_min, pitch_max);
      return out;
  }

  void humanoidController::applyHeadVelDeltaCommands()
  {
      // Velocity hold aligned with torso applyTorsoVelDeltaCommands:
      //   - is_cmd_head_vel_updated_ sticky (not cleared while non-zero)
      //   - is_cmd_head_vel_time_update_ stamps last_cmd_head_vel_time_
      //   - >0.3s without new msg → cmd_head_vel_ = 0
      //   - explicit/timeout zero → clear sticky flag (stop integrating)
      // Oneshot delta: consume once.
      // Time axis: ros::Time::now()（读 desire 前懒积分）
      // 调用方已持 head_mtx，本函数不另加锁。
      const double now = ros::Time::now().toSec();

      bool integrateVel = false;
      bool hasDelta = false;
      vector_t vel2 = vector_t::Zero(2);
      vector_t delta2 = vector_t::Zero(2);

      if (is_cmd_head_vel_time_update_) {
          last_cmd_head_vel_time_ = now;
          is_cmd_head_vel_time_update_ = false;
      }
      if ((now - last_cmd_head_vel_time_) > kHeadVelTimeout_) {
          cmd_head_vel_.setZero();
          is_cmd_head_vel_updated_ = false;
      }

      if (is_cmd_head_vel_updated_) {
          vel2 = cmd_head_vel_;
          if (vel2.squaredNorm() < 1e-18) {
              // zero (publisher zero or timeout): exit velocity hold
              is_cmd_head_vel_updated_ = false;
              cmd_head_vel_.setZero();
          } else {
              integrateVel = true;
              // sticky: keep is_cmd_head_vel_updated_
          }
      }

      if (is_cmd_head_delta_updated_) {
          delta2 = cmd_head_delta_;
          is_cmd_head_delta_updated_ = false;
          hasDelta = true;
      }

      if (!integrateVel && !hasDelta) {
          // Next non-zero burst starts a fresh Δt base (avoid huge first step after idle).
          has_head_vel_integrate_time_ = false;
          return;
      }

      // Scheme A: integrate with real control period. Nominal ~WBC 500Hz → 0.002s; clamp outliers.
      // biped dt_ 通常 ~0.002；用 dt_ 作 nominal 更贴实际。
      double dt_nom = (dt_ > 0.0 && dt_ < 0.2) ? dt_ : 0.002;
      double dt = dt_nom;
      if (has_head_vel_integrate_time_) {
          dt = now - last_head_vel_integrate_time_;
      }
      const double dt_min = 0.5 * dt_nom;
      const double dt_max = 3.0 * dt_nom;
      if (dt < dt_min) {
          dt = dt_min;
      } else if (dt > dt_max) {
          dt = dt_max;
      }
      last_head_vel_integrate_time_ = now;
      has_head_vel_integrate_time_ = true;

      // Read current open-loop absolute target (same store absolute teleop writes into)
      vector_t cmd2 = desire_head_pos_;
      if (cmd2.size() < 2) {
          cmd2 = vector_t::Zero(2);
      }

      if (integrateVel) {
          cmd2[0] += vel2[0] * dt;
          cmd2[1] += vel2[1] * dt;
      }
      if (hasDelta) {
          cmd2[0] += delta2[0];
          cmd2[1] += delta2[1];
      }

      desire_head_pos_ = clampHead2D(cmd2, head_joint_limits_);
  }

  void humanoidController::startMpccallback(const std_msgs::Bool::ConstPtr &msg)
  {
    ROS_INFO_STREAM("start_mpc: " << msg->data);
    bool start_mpc_ = msg->data;
    wbc_only_ = !start_mpc_;
  }
  void humanoidController::publishFeetTrajectory(const TargetTrajectories &targetTrajectories)
  {
    auto &stateTrajectory = targetTrajectories.stateTrajectory;
    auto &inputTrajectory = targetTrajectories.inputTrajectory;
    auto &timeTrajectory = targetTrajectories.timeTrajectory;
    TargetTrajectories pubFeetTrajectories;
    pubFeetTrajectories.timeTrajectory = timeTrajectory;
    pubFeetTrajectories.stateTrajectory.clear();
    for (size_t j = 0; j < stateTrajectory.size(); j++)
    {
      const auto state = stateTrajectory.at(j);
      // Fill feet msgs
      const auto &model = pinocchioInterface_ptr_->getModel();
      auto &data = pinocchioInterface_ptr_->getData();
      const auto &q = centroidal_model::getGeneralizedCoordinates(state, centroidalModelInfo_);

      pinocchio::forwardKinematics(model, data, q);
      pinocchio::updateFramePlacements(model, data);

      const auto feetPositions = eeKinematicsPtr_->getPosition(state);
      vector_t feetPositions_vec(3 * centroidalModelInfo_.numThreeDofContacts);
      for (size_t i = 0; i < centroidalModelInfo_.numThreeDofContacts; i++)
      {
        feetPositions_vec.segment(3 * i, 3) = feetPositions[i];
      }
      pubFeetTrajectories.stateTrajectory.push_back(feetPositions_vec);
    }

    const auto mpcTargetTrajectoriesMsg = ros_msg_conversions::createTargetTrajectoriesMsg(pubFeetTrajectories);
    feettargetTrajectoriesPublisher_.publish(mpcTargetTrajectoriesMsg);
  }
  void humanoidController::robotlocalizationCallback(const nav_msgs::Odometry::ConstPtr &msg)
  {
    localization_buffer_.push(msg);
  }

#ifdef USE_DDS
  void humanoidController::LowStateCallback(const unitree_hg::msg::dds_::LowState_& data)
  {
    SensorData sensor_data;
    sensor_msgs::Imu imu_msg;
    sensor_data.resize_joint(jointNumReal_+armNumReal_+headNum_);
    // JOINT DATA
    for (size_t i = 0; i < jointNumReal_+armNumReal_+headNum_; ++i)
    {
      sensor_data.jointPos_(i) = data.motor_state()[i].q();
      sensor_data.jointVel_(i) = data.motor_state()[i].dq();
      sensor_data.jointAcc_(i) = data.motor_state()[i].ddq();
      sensor_data.jointTorque_(i) = data.motor_state()[i].tau_est();
    }
    // Convert timestamp from reserve fields: [0]=seconds, [1]=nanoseconds
    uint32_t timestamp_sec = data.reserve()[0];
    uint32_t timestamp_nsec = data.reserve()[1];
    sensor_data.timeStamp_ = ros::Time(timestamp_sec, timestamp_nsec);
    double sensor_time_diff = 0;
    ros_logger_->publishValue("/monitor/time_cost/sensor_to_controller", sensor_time_diff);
    // IMU
    sensor_data.quat_.coeffs().w() = data.imu_state().quaternion()[0];
    sensor_data.quat_.coeffs().x() = data.imu_state().quaternion()[1];
    sensor_data.quat_.coeffs().y() = data.imu_state().quaternion()[2];
    sensor_data.quat_.coeffs().z() = data.imu_state().quaternion()[3];
    sensor_data.angularVel_ << data.imu_state().gyroscope()[0], data.imu_state().gyroscope()[1], data.imu_state().gyroscope()[2];
    sensor_data.linearAccel_ << data.imu_state().accelerometer()[0], data.imu_state().accelerometer()[1], data.imu_state().accelerometer()[2];
    sensor_data.orientationCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.angularVelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.linearAccelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    // if(imuType_ == 2)
    {
      sensor_data.linearAccel_ = acc_filter_.update(sensor_data.linearAccel_);
      sensor_data.angularVel_ = gyro_filter_.update(sensor_data.angularVel_);
      
    }
    ros_logger_->publishVector("/state_estimate/imu_data_filtered/linearAccel", sensor_data.linearAccel_);
    ros_logger_->publishVector("/state_estimate/imu_data_filtered/angularVel", sensor_data.angularVel_);
    sensors_data_buffer_ptr_->addData(sensor_data.timeStamp_.toSec(), sensor_data);

    // std::cout << "sensor_data.jointPos_.size()" << sensor_data.jointPos_.size() << std::endl;
    // std::cout << "jointNumReal_+armNumReal_ + headNum_" << jointNumReal_+armNumReal_ + headNum_ << std::endl;
    if (headNum_ > 0 && sensor_data.jointPos_.size() == jointNumReal_+armNumReal_ + waistNum_ + headNum_)
    {
      int head_start_index  =sensor_data.jointPos_.size() - headNum_;
      for (size_t i = 0; i < headNum_; ++i)
      {
        sensor_data_head_.jointPos_(i) = data.motor_state()[head_start_index + i].q();
        sensor_data_head_.jointVel_(i) = data.motor_state()[head_start_index + i].dq();
        sensor_data_head_.jointAcc_(i) = data.motor_state()[head_start_index + i].ddq();
        sensor_data_head_.jointTorque_(i) = data.motor_state()[head_start_index + i].tau_est(); 
      }
    }
    
    // Save latest DDS sensor data for comparison
    latest_dds_sensor_data_ = sensor_data;
    has_dds_data_ = true;
   
    
    if (!is_initialized_)
      is_initialized_ = true;
  }
#elif USE_LEJU_DDS
  void humanoidController::LejuSensorsDataCallback(const leju::msgs::SensorsData& data)
  {
    SensorData sensor_data;
    sensor_msgs::Imu imu_msg;
    sensor_data.resize_joint(jointNumReal_+armNumReal_ + waistNum_+headNum_);

    // JOINT DATA - extract from leju::msgs::SensorsData
    size_t joint_count = std::min(static_cast<size_t>(jointNumReal_+armNumReal_ + waistNum_+headNum_),
                                  static_cast<size_t>(data.joint_data().joint_q().size()));

    for (size_t i = 0; i < joint_count; ++i)
    {
      sensor_data.jointPos_(i) = data.joint_data().joint_q()[i];
      sensor_data.jointVel_(i) = data.joint_data().joint_v()[i];
      sensor_data.jointAcc_(i) = data.joint_data().joint_vd()[i];
      sensor_data.jointTorque_(i) = data.joint_data().joint_torque()[i];
    }

    // Convert timestamp from leju DDS message
    sensor_data.timeStamp_ = ros::Time(data.header_sec(), data.header_nanosec());
    double sensor_time_diff = 0;
    ros_logger_->publishValue("/monitor/time_cost/sensor_to_controller", sensor_time_diff);

    // IMU DATA - extract from leju::msgs::SensorsData
    sensor_data.quat_.coeffs().w() = data.imu_data().quat()[0];
    sensor_data.quat_.coeffs().x() = data.imu_data().quat()[1];
    sensor_data.quat_.coeffs().y() = data.imu_data().quat()[2];
    sensor_data.quat_.coeffs().z() = data.imu_data().quat()[3];
    sensor_data.angularVel_ << data.imu_data().gyro()[0], data.imu_data().gyro()[1], data.imu_data().gyro()[2];
    sensor_data.linearAccel_ << data.imu_data().acc()[0], data.imu_data().acc()[1], data.imu_data().acc()[2];
    sensor_data.orientationCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.angularVelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.linearAccelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();

    // Apply filtering if needed
    {
      sensor_data.linearAccel_ = acc_filter_.update(sensor_data.linearAccel_);
      sensor_data.angularVel_ = gyro_filter_.update(sensor_data.angularVel_);
    }

    ros_logger_->publishVector("/state_estimate/imu_data_filtered/linearAccel", sensor_data.linearAccel_);
    ros_logger_->publishVector("/state_estimate/imu_data_filtered/angularVel", sensor_data.angularVel_);
    sensors_data_buffer_ptr_->addData(sensor_data.timeStamp_.toSec(), sensor_data);

    // Handle head joint data if available
    if (headNum_ > 0 && sensor_data.jointPos_.size() == jointNumReal_+armNumReal_ + waistNum_ + headNum_)
    {
      int head_start_index = sensor_data.jointPos_.size() - headNum_;
      for (size_t i = 0; i < headNum_; ++i)
      {
        sensor_data_head_.jointPos_(i) = data.joint_data().joint_q()[head_start_index + i];
        sensor_data_head_.jointVel_(i) = data.joint_data().joint_v()[head_start_index + i];
        sensor_data_head_.jointAcc_(i) = data.joint_data().joint_vd()[head_start_index + i];
        sensor_data_head_.jointTorque_(i) = data.joint_data().joint_torque()[head_start_index + i];
      }
    }

    // Save latest DDS sensor data for comparison
    latest_dds_sensor_data_ = sensor_data;
    has_dds_data_ = true;

    if (!is_initialized_)
      is_initialized_ = true;
  }
#endif

void humanoidController::sensorsDataCallback(const kuavo_msgs::sensorsData::ConstPtr &msg)
  {
    auto &joint_data = msg->joint_data;
    auto &end_effector_data = msg->end_effector_data; // TODO: add end_effector_data to the observation
    SensorData sensor_data;
    SensorData sensor_data_rl;

    sensor_msgs::Imu imu_msg;
    sensor_data.resize_joint(jointNumReal_+armNumReal_ + waistNum_);
    sensor_data_rl.resize_joint(jointNumReal_+armNumReal_ + waistNum_);
    
    // JOINT DATA
   for(size_t i=0;i<jointNumReal_+waistNum_+armNumReal_;i++)
    {
      sensor_data.jointPos_(i) = joint_data.joint_q[i];
      sensor_data.jointVel_(i) = joint_data.joint_v[i];
      sensor_data.jointAcc_(i) = joint_data.joint_vd[i];
      sensor_data.jointTorque_(i) = joint_data.joint_torque[i];
      sensor_data_rl.jointPos_(i) = joint_data.joint_q[i];
      sensor_data_rl.jointVel_(i) = joint_data.joint_v[i];
      sensor_data_rl.jointAcc_(i) = joint_data.joint_vd[i];
      sensor_data_rl.jointTorque_(i) = joint_data.joint_torque[i];
    }
    // for (size_t i = 0; i < waistNum_; ++i)    //避开腰部自由度数据的输入
    // {
    //   sensor_data.jointPos_(jointNumReal_+i) = -joint_data.joint_q[i];
    //   sensor_data.jointVel_(jointNumReal_+i) = -joint_data.joint_v[i];
    //   sensor_data.jointAcc_(jointNumReal_+i) = -joint_data.joint_vd[i];
    //   sensor_data.jointTorque_(jointNumReal_+i) = -joint_data.joint_torque[i];
    // }
    // for (size_t i = 0; i < armNumReal_; ++i)    //避开腰部自由度数据的输入
    // {

    //   sensor_data.jointPos_(jointNumReal_+waistNum_+i) = joint_data.joint_q[jointNumReal_+waistNum_+i];
    //   sensor_data.jointVel_(jointNumReal_+waistNum_+i) = joint_data.joint_v[jointNumReal_+waistNum_+i];
    //   sensor_data.jointAcc_(jointNumReal_+waistNum_+i) = joint_data.joint_vd[jointNumReal_+waistNum_+i];
    //   sensor_data.jointTorque_(jointNumReal_+waistNum_+i) = joint_data.joint_torque[jointNumReal_+waistNum_+i];
    // }
    //test
    // for(size_t i=0;i<sensor_data.jointPos_.size();i++)
    // {
    //   std::cout << "sensor_data.jointPos_:" << sensor_data.jointPos_[i] << std::endl; 
    // }
    if (waistNum_ > 0)
    {
      for (size_t i = 0; i < waistNum_; ++i)
      {
        sensor_data_waist_.jointPos_(i) = joint_data.joint_q[i];
        sensor_data_waist_.jointVel_(i) = joint_data.joint_v[i];
        sensor_data_waist_.jointAcc_(i) = joint_data.joint_vd[i];
        sensor_data_waist_.jointTorque_(i) = joint_data.joint_torque[i];
      }
    }
    ros::Time ros_time = msg->header.stamp;
    sensor_data.timeStamp_ = msg->sensor_time;
    sensor_data_rl.timeStamp_ = msg->sensor_time;
    double sensor_time_diff = (ros::Time::now() - ros_time).toSec() * 1000;
    ros_logger_->publishValue("/monitor/time_cost/sensor_to_controller", sensor_time_diff);


    auto &imu_data = msg->imu_data;

    if(is_roban_)
    {
      double q_waist = sensor_data.jointPos_[jointNumReal_];
      double qd_waist = sensor_data.jointVel_[jointNumReal_];
      Eigen::Quaterniond imu_quat(imu_data.quat.w, imu_data.quat.x, imu_data.quat.y, imu_data.quat.z);
      Eigen::Quaterniond waist_base_quat(std::cos(-q_waist/2), 0, 0, std::sin(-q_waist/2));

      Eigen::Quaterniond waist_world_quat = imu_quat * waist_base_quat;
  
      // 加速度转换
      Eigen::Vector3d base_imu_acc(imu_data.acc.x, imu_data.acc.y, imu_data.acc.z);
      Eigen::Vector3d waist_base_acc = waist_base_quat.conjugate() * base_imu_acc;
      Eigen::Vector3d base_imu_free_acc(imu_data.free_acc.x, imu_data.free_acc.y, imu_data.free_acc.z);
      Eigen::Vector3d waist_base_free_acc = waist_base_quat.conjugate() * base_imu_free_acc;


      // 角速度转换
      Eigen::Vector3d waist_gyro(0, 0, qd_waist);
      Eigen::Vector3d imu_gyro(imu_data.gyro.x, imu_data.gyro.y, imu_data.gyro.z);
      Eigen::Vector3d waist_base_gyro = waist_base_quat.conjugate() * imu_gyro - waist_gyro; 

      // roban 版本需要转换 imu 数据
      sensor_data.quat_.coeffs().w() = waist_world_quat.coeffs().w();
      sensor_data.quat_.coeffs().x() = waist_world_quat.coeffs().x();
      sensor_data.quat_.coeffs().y() = waist_world_quat.coeffs().y();
      sensor_data.quat_.coeffs().z() = waist_world_quat.coeffs().z();
      sensor_data.angularVel_ << waist_base_gyro[0], waist_base_gyro[1], waist_base_gyro[2];
      sensor_data.linearAccel_ << waist_base_acc[0], waist_base_acc[1], waist_base_acc[2];
      sensor_data.freeLinearAccel_ << waist_base_free_acc[0], waist_base_free_acc[1], waist_base_free_acc[2];
      
      
    }
    else
    {
      // 如果没有腰部，直接使用原始IMU数据
      sensor_data.quat_.coeffs().w() = imu_data.quat.w;
      sensor_data.quat_.coeffs().x() = imu_data.quat.x;
      sensor_data.quat_.coeffs().y() = imu_data.quat.y;
      sensor_data.quat_.coeffs().z() = imu_data.quat.z;
      sensor_data.angularVel_ << imu_data.gyro.x, imu_data.gyro.y, imu_data.gyro.z;
      sensor_data.linearAccel_ << imu_data.acc.x, imu_data.acc.y, imu_data.acc.z;
      sensor_data.freeLinearAccel_ << imu_data.free_acc.x, imu_data.free_acc.y, imu_data.free_acc.z;
    }
    sensor_data.orientationCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.angularVelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data.linearAccelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data_rl.quat_.coeffs().w() = imu_data.quat.w;
    sensor_data_rl.quat_.coeffs().x() = imu_data.quat.x;
    sensor_data_rl.quat_.coeffs().y() = imu_data.quat.y;
    sensor_data_rl.quat_.coeffs().z() = imu_data.quat.z;
    sensor_data_rl.angularVel_ << imu_data.gyro.x, imu_data.gyro.y, imu_data.gyro.z;
    sensor_data_rl.linearAccel_ << imu_data.acc.x, imu_data.acc.y, imu_data.acc.z;
    sensor_data_rl.freeLinearAccel_ << imu_data.free_acc.x, imu_data.free_acc.y, imu_data.free_acc.z;
    sensor_data_rl.orientationCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data_rl.angularVelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
    sensor_data_rl.linearAccelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();

    // if (!rl_available_)
    {
      sensor_data.linearAccel_ = acc_filter_.update(sensor_data.linearAccel_);
      sensor_data.angularVel_ = gyro_filter_.update(sensor_data.angularVel_);
    }
    
    ros_logger_->publishVector("/state_estimate/imu_data_filtered/linearAccel", sensor_data.linearAccel_);
    ros_logger_->publishVector("/state_estimate/imu_data_filtered/angularVel", sensor_data.angularVel_);
    // free_acc_filter_.update(sensor_data.linearAccel_);
    // END_EFFECTOR DATA
    // sensor_data_mutex_.lock();
    // sensorDataQueue.push(sensor_data);
    // sensor_data_mutex_.unlock();
    sensors_data_buffer_ptr_->addData(sensor_data.timeStamp_.toSec(), sensor_data);

    if (headNum_ > 0 && joint_data.joint_q.size() == jointNumReal_ + armNumReal_ + headNum_ + waistNum_)
    {
      int head_start_index  = joint_data.joint_q.size() - headNum_;
      for (size_t i = 0; i < headNum_; ++i)
      {
        
        sensor_data_head_.jointPos_(i) = joint_data.joint_q[i + head_start_index];
        sensor_data_head_.jointVel_(i) = joint_data.joint_v[i + head_start_index];
        sensor_data_head_.jointAcc_(i) = joint_data.joint_vd[i + head_start_index];
        sensor_data_head_.jointTorque_(i) = joint_data.joint_torque[i + head_start_index];
      }
    }

    applySensorDataRL(sensor_data_rl);
    if (!is_initialized_)
      is_initialized_ = true;
  }
  void humanoidController::syncEkfFilterProcessing()
  {
#ifndef HUMANOID_CONTROLLERS_HAS_EKF
    return;
#else
    if (ekf_filter_processing_on_.load(std::memory_order_acquire) == ekf_filter_processing_desired_)
    {
      return;
    }
    if (ekf_toggle_inflight_.load(std::memory_order_acquire))
    {
      return;
    }
    const ros::Time now = ros::Time::now();
    if (!ekf_toggle_last_attempt_.isZero() && (now - ekf_toggle_last_attempt_).toSec() < 0.5)
    {
      return;
    }
    bool expected = false;
    if (!ekf_toggle_inflight_.compare_exchange_strong(expected, true))
    {
      return;
    }
    ekf_toggle_last_attempt_ = now;
    const bool enable = ekf_filter_processing_desired_;
    ros::NodeHandle nh = controllerNh_;
    std::thread([this, nh, enable]() mutable {
      ros::ServiceClient client =
          nh.serviceClient<robot_localization::ToggleFilterProcessing>("/ekf_se/toggle");
      robot_localization::ToggleFilterProcessing srv;
      srv.request.on = enable;
      if (client.call(srv))
      {
        ekf_filter_processing_on_.store(enable, std::memory_order_release);
        ROS_INFO("[HumanoidController] EKF filter processing %s", enable ? "resumed" : "paused");
      }
      else
      {
        ROS_WARN_THROTTLE(5.0, "[HumanoidController] call /ekf_se/toggle failed (enable=%s)",
                          enable ? "true" : "false");
      }
      ekf_toggle_inflight_.store(false, std::memory_order_release);
    }).detach();
#endif
  }

  void humanoidController::updatakinematics(const SensorData &sensor_data, bool is_initialized_)
  {
   
    SensorData sensor_data_new = sensor_data;
    ros::Time current_sensor_data_time = ros::Time::now();

    // Keep diagnostics observable in RL too, where localization is not consumed.
    if (current_sensor_data_time < last_localization_diagnostics_ ||
        (current_sensor_data_time - last_localization_diagnostics_).toSec() >= 0.1)
    {
      const auto stats = localization_buffer_.statistics();
      const std::string prefix = "/humanoid_controller/localization_buffer/";
      ros_logger_->publishValue(prefix + "pending", stats.pending);
      ros_logger_->publishValue(prefix + "received", stats.received);
      ros_logger_->publishValue(prefix + "replaced", stats.replaced);
      ros_logger_->publishValue(prefix + "rejected", stats.rejected);
      last_localization_diagnostics_ = current_sensor_data_time;
    }

    // 使用现有的last_is_rl_controller_变量来判断上一次是否是MPC模式
    bool last_was_mpc = !last_is_rl_controller_;
    bool current_is_mpc = !is_rl_controller_;
    
     // 在RL模式下，如果不在MPC-RL插值期间，则只更新IMU并返回
     // 如果正在插值（is_torso_interpolation_active_），MPC仍在运行，需要继续更新kinematics
     if (is_rl_controller_ && !is_torso_interpolation_active_)
     {
       double diff_time = (current_sensor_data_time - last_sensor_data_time_).toSec();
       ros::Duration period = ros::Duration(diff_time);
       
       // 使用原始传感器数据更新IMU（RL模式下不使用robot_localization融合）
       stateEstimate_->updateImu(sensor_data_new.quat_, sensor_data_new.angularVel_, sensor_data_new.linearAccel_, 
                                 sensor_data_new.orientationCovariance_, sensor_data_new.angularVelCovariance_, 
                                 sensor_data_new.linearAccelCovariance_);
       last_sensor_data_time_ = current_sensor_data_time;
       return;
     }
    double diff_time = (current_sensor_data_time - last_sensor_data_time_).toSec();
    ros::Duration period = ros::Duration(diff_time);
    nav_msgs::Odometry kinematics_odom;
    sensor_msgs::Imu imu_msg;
    // updateKinematics内部会使用自己的yaw和传入的roll/pitch融合，所以传入原始传感器值
    Eigen::Quaterniond imu_quat(sensor_data_new.quat_.coeffs().w(), 
                                sensor_data_new.quat_.coeffs().x(), 
                                sensor_data_new.quat_.coeffs().y(), 
                                sensor_data_new.quat_.coeffs().z());
    imu_msg.header.stamp = current_sensor_data_time;
    imu_msg.header.frame_id = "base_link";
    imu_msg.header.seq = seq_;
    imu_msg.orientation.w = sensor_data_new.quat_.coeffs().w();
    imu_msg.orientation.x = sensor_data_new.quat_.coeffs().x();
    imu_msg.orientation.y = sensor_data_new.quat_.coeffs().y();
    imu_msg.orientation.z = sensor_data_new.quat_.coeffs().z();
    imu_msg.angular_velocity.x = sensor_data_new.angularVel_(0);
    imu_msg.angular_velocity.y = sensor_data_new.angularVel_(1);
    imu_msg.angular_velocity.z = sensor_data_new.angularVel_(2);
    imu_msg.linear_acceleration.x = sensor_data_new.linearAccel_(0);
    imu_msg.linear_acceleration.y = sensor_data_new.linearAccel_(1);
    imu_msg.linear_acceleration.z = sensor_data_new.linearAccel_(2);
    imu_msg.orientation_covariance = {0.05, 0, 0, 0, 0.05, 0, 0, 0, 0.05};
    imu_msg.angular_velocity_covariance = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    imu_msg.linear_acceleration_covariance = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    kinematics_odom = stateEstimate_->updateKinematics(current_sensor_data_time, imu_quat, period);
    kinematics_odom.header.seq  = seq_;
    seq_++;
    imuPub_.publish(imu_msg);
    kinematicPub_.publish(kinematics_odom);
    {
      const auto localization = localization_buffer_.take();
      // 重置后先用 IMU yaw。定位 yaw 与 IMU 差得大时丢掉该样本并继续等待，
      // 避免 AMP 期间空转积出的 yaw 在切回 MPC 的第一拍被腿部 IK 锁死。
      if (align_fused_yaw_to_imu_)
      {
        constexpr double kLocalizationYawAgreeMax = 0.1;  // rad
        Eigen::Quaterniond sensor_quat(sensor_data_new.quat_.coeffs().w(),
                                       sensor_data_new.quat_.coeffs().x(),
                                       sensor_data_new.quat_.coeffs().y(),
                                       sensor_data_new.quat_.coeffs().z());
        const Eigen::Vector3d sensor_euler = quatToZyx(sensor_quat);
        bool accepted = false;
        if (localization)
        {
          const Eigen::Quaterniond localization_quat(localization->pose.pose.orientation.w,
                                                     localization->pose.pose.orientation.x,
                                                     localization->pose.pose.orientation.y,
                                                     localization->pose.pose.orientation.z);
          const Eigen::Vector3d localization_euler = quatToZyx(localization_quat);
          const double yaw_diff = std::abs(angles::shortest_angular_distance(
              localization_euler(0), sensor_euler(0)));
          if (yaw_diff > kLocalizationYawAgreeMax)
          {
            ROS_WARN_THROTTLE(1.0,
                              "[ResetKinematics] drop localization yaw %.3f rad, IMU yaw %.3f rad, diff %.3f rad",
                              localization_euler(0), sensor_euler(0), yaw_diff);
          }
          else
          {
            Eigen::Vector3d fused_euler;
            fused_euler << localization_euler(0), sensor_euler(1), sensor_euler(2);
            robot_quat_state_update_ = Eigen::AngleAxisd(fused_euler[0], Eigen::Vector3d::UnitZ()) *
                                       Eigen::AngleAxisd(fused_euler[1], Eigen::Vector3d::UnitY()) *
                                       Eigen::AngleAxisd(fused_euler[2], Eigen::Vector3d::UnitX());
            accepted = true;
            ROS_INFO("[ResetKinematics] localization yaw aligned with IMU (diff %.4f rad), resume fusion",
                     yaw_diff);
          }
        }
        if (!accepted)
        {
          robot_quat_state_update_ = sensor_data_new.quat_;
        }
        else
        {
          align_fused_yaw_to_imu_ = false;
        }
      }
      else if (localization)
      {
        const nav_msgs::Odometry& robot_localization_ = *localization;
        Eigen::Quaterniond robot_quat(robot_localization_.pose.pose.orientation.w, 
                                      robot_localization_.pose.pose.orientation.x, 
                                      robot_localization_.pose.pose.orientation.y, 
                                      robot_localization_.pose.pose.orientation.z);
        Eigen::Quaterniond sensor_quat(sensor_data_new.quat_.coeffs().w(), 
                                      sensor_data_new.quat_.coeffs().x(), 
                                      sensor_data_new.quat_.coeffs().y(), 
                                      sensor_data_new.quat_.coeffs().z());
        Eigen::Vector3d robot_eulerAngles = quatToZyx(robot_quat);
        Eigen::Vector3d sensor_eulerAngles = quatToZyx(sensor_quat);
        Eigen::Vector3d updata_eulerAngles;
        updata_eulerAngles << robot_eulerAngles(0), sensor_eulerAngles(1), sensor_eulerAngles(2);
        robot_quat_state_update_ = Eigen::AngleAxisd(updata_eulerAngles[0], Eigen::Vector3d::UnitZ())*
                                   Eigen::AngleAxisd(updata_eulerAngles[1], Eigen::Vector3d::UnitY())*
                                   Eigen::AngleAxisd(updata_eulerAngles[2], Eigen::Vector3d::UnitX());
      }
      else
      {
        // 如果队列为空，根据上一次和当前的控制器模式决定策略
        // 插值期间：即使current_is_mpc=false，也要保持yaw连续性，避免姿态跳变导致估计器不稳定
        if ((last_was_mpc && current_is_mpc) || is_torso_interpolation_active_)
        {
          // 上一次是MPC，当前也是MPC：保持上一次融合的yaw值，避免yaw跳变
          // 插值期间：同样保持yaw连续性，确保状态估计器稳定
          // 只更新roll和pitch，保持yaw连续性
          Eigen::Vector3d sensor_euler = quatToZyx(sensor_data_new.quat_);
          Eigen::Vector3d last_robot_euler = quatToZyx(robot_quat_state_update_);
          Eigen::Vector3d keep_yaw_euler;
          keep_yaw_euler << last_robot_euler(0), sensor_euler(1), sensor_euler(2);
          robot_quat_state_update_ = Eigen::AngleAxisd(keep_yaw_euler[0], Eigen::Vector3d::UnitZ())*
                                     Eigen::AngleAxisd(keep_yaw_euler[1], Eigen::Vector3d::UnitY())*
                                     Eigen::AngleAxisd(keep_yaw_euler[2], Eigen::Vector3d::UnitX());
        }
        else
        {
          // 从RL切换到MPC或其他情况：使用传感器原始值，保证过渡的稳定性
          robot_quat_state_update_ = sensor_data_new.quat_;
        }
      }
    }
    sensor_data_new.quat_.w() = robot_quat_state_update_.w();
    sensor_data_new.quat_.x() = robot_quat_state_update_.x();
    sensor_data_new.quat_.y() = robot_quat_state_update_.y();
    sensor_data_new.quat_.z() = robot_quat_state_update_.z();
    last_sensor_data_time_ = current_sensor_data_time;
    ros_logger_->publishVector("/sensor_data_new/rpy/zyx", quatToZyx(sensor_data_new.quat_).transpose());
    ros_logger_->publishVector("/sensor_data_new/quat/wxyz", quatToZyx(sensor_data_new.quat_).transpose());
    
    // updateImu使用融合后的值（robot_localization的yaw + 传感器的roll/pitch）
    stateEstimate_->updateImu(sensor_data_new.quat_, sensor_data_new.angularVel_, sensor_data_new.linearAccel_, 
                              sensor_data_new.orientationCovariance_, sensor_data_new.angularVelCovariance_, 
                              sensor_data_new.linearAccelCovariance_);
  }

  void humanoidController::resetKinematicsEstimation()
  {
    const auto reset_start = std::chrono::steady_clock::now();
    // 获取当前传感器数据
    SensorData sensors_data = sensors_data_buffer_ptr_->getLastData();
    
    // Discard at most one sample and reject pre-reset samples still in flight.
    const auto localization_clear_start = std::chrono::steady_clock::now();
    const size_t localization_discarded = localization_buffer_.reset();
    const auto localization_cleared = std::chrono::steady_clock::now();
    // 之后持续用 IMU yaw，直到定位 yaw 与 IMU 接近再恢复融合
    align_fused_yaw_to_imu_ = true;
    
    // 重置状态估计器
    stateEstimate_->reset();
    
    // updatakinematics() computes its period with ROS time. Hardware sensor time
    // can have a different epoch and must not become the period's starting point.
    last_sensor_data_time_ = ros::Time::now() - ros::Duration(0.002);
    
    // 更新关节状态
    stateEstimate_->updateJointStates(joint_pos_, joint_vel_);
    
    // 使用当前IMU值更新初始欧拉角
    quat_init = stateEstimate_->updateIntialEulerAngles(sensors_data.quat_);
    
    // 更新IMU数据
    stateEstimate_->updateImu(sensors_data.quat_, sensors_data.angularVel_, 
                            sensors_data.linearAccel_, 
                            sensors_data.orientationCovariance_, 
                            sensors_data.angularVelCovariance_, 
                            sensors_data.linearAccelCovariance_);
    
    // 获取更新后的RBD状态并构建初始centroidal状态
    measuredRbdState_ = stateEstimate_->getRbdState();
    vector_t initial_centroidal_state = rbdConversions_->computeCentroidalStateFromRbdModel(measuredRbdState_);

    
    // 保持yaw的连续性，避免切换时跳变
    // 从传感器数据获取当前yaw值
    Eigen::Vector3d sensor_euler = quatToZyx(sensors_data.quat_);
    scalar_t sensor_yaw = sensor_euler(0);
    
    // 确定使用哪个yaw值作为参考
    scalar_t yawLast = sensor_yaw;  // 默认使用传感器yaw
    bool use_sensor_yaw = true;
    
    if (currentObservation_.state.size() > 9 && std::abs(currentObservation_.state(9)) > 1e-6)
    {
      scalar_t current_yaw = currentObservation_.state(9);
      scalar_t yaw_diff = std::abs(angles::shortest_angular_distance(current_yaw, sensor_yaw));
      
      ROS_INFO("[ResetKinematics] yaw diff: |current_yaw - sensor_yaw| = %.6f", yaw_diff);
      
      // 如果currentObservation_中的yaw与传感器yaw差异小于0.5弧度，使用currentObservation_的yaw
      // 否则说明currentObservation_中的yaw可能已过时，使用传感器yaw
      if (yaw_diff < 0.5)
      {
        yawLast = current_yaw;
        use_sensor_yaw = false;
        ROS_INFO("[ResetKinematics] Using currentObservation_.state(9) as yaw reference: %.6f (diff from sensor: %.6f < 0.5)", 
                 yawLast, yaw_diff);
      }
      else
      {
        ROS_WARN("[ResetKinematics] currentObservation_.state(9)=%.6f differs too much from sensor yaw=%.6f (%.6f >= 0.5), using sensor yaw", 
                 current_yaw, sensor_yaw, yaw_diff);
      }
    }
    else
    {
      ROS_INFO("[ResetKinematics] currentObservation_.state(9) invalid (size=%zu or value=%.6f), using sensor yaw: %.6f", 
               currentObservation_.state.size(), 
               (currentObservation_.state.size() > 9) ? currentObservation_.state(9) : 0.0,
               sensor_yaw);
    }
    
    // 计算yaw连续性保持
    scalar_t newYaw = initial_centroidal_state(9);
    scalar_t yawDiff = angles::shortest_angular_distance(yawLast, newYaw);
    scalar_t yaw_before = initial_centroidal_state(9);
    initial_centroidal_state(9) = yawLast + yawDiff;
    
    // 设置状态估计器的初始状态
    ROS_INFO("[ResetKinematics] initial_centroidal_state(9) before set: %.6f", initial_centroidal_state(9));
    stateEstimate_->set_intial_state(initial_centroidal_state);
    
    // 重要：更新currentObservation_.state为新的初始状态，确保resetMpcNode使用正确的yaw值
    // 这样MPC的参考轨迹会基于正确的yaw值进行校准
    scalar_t currentObs_yaw_before = (currentObservation_.state.size() > 9) ? currentObservation_.state(9) : 0.0;
    currentObservation_.state = initial_centroidal_state;
    
    // 更新stanceState_mrt_为重置后的状态，确保后续使用正确的yaw值
    stanceState_mrt_ = initial_centroidal_state;
    ROS_INFO("[ResetKinematics] stanceState_mrt_.yaw=%.6f", stanceState_mrt_(9));
    const double clear_ms = std::chrono::duration<double, std::milli>(localization_cleared - localization_clear_start).count();
    const double total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - reset_start).count();
    ros_logger_->publishValue("/humanoid_controller/reset_kinematics/localization_discarded", localization_discarded);
    ros_logger_->publishValue("/humanoid_controller/reset_kinematics/localization_clear_ms", clear_ms);
    ros_logger_->publishValue("/humanoid_controller/reset_kinematics/total_ms", total_ms);
    ROS_INFO("[ResetKinematics] discarded %zu localization sample(s), clear %.3f ms, total %.3f ms",
             localization_discarded, clear_ms, total_ms);
  }
  
  bool humanoidController::tryApplyPendingExternalArmControllerMode()
  {
    constexpr int kExternalArmControlMode = 2;
    if (more_activation_waiting_mode1_.load(std::memory_order_acquire))
    {
      pending_external_arm_controller_mode_ = false;
      return false;
    }
    if (!pending_external_arm_controller_mode_ || !controller_manager_)
    {
      return false;
    }

    // pending mode2 只能在全局意图仍为 mode2 时兑现。进入 MoRE 时发送的
    // mode1 会使旧 pending 失效，避免 reset 后又被历史请求切回自由手臂。
    if (mpcArmControlMode_desired_ != ArmControlMode::EXTERN_CONTROL)
    {
      pending_external_arm_controller_mode_ = false;
      return false;
    }

    auto* current_controller = controller_manager_->getCurrentController();
    if (current_controller && !current_controller->supportsExternalControlRequests())
    {
      pending_external_arm_controller_mode_ = false;
      return false;
    }
    controller_manager_->notifyExternalArmControlActivity();
    if (!controller_manager_->isExternalControlCommandExecutionAllowed() ||
        controller_manager_->shouldBufferExternalControlCommand())
    {
      ROS_DEBUG_THROTTLE(2.0,
                         "[controller] Waiting to apply arm_controller mode 2 until manipulation controller is active");
      return false;
    }

    if (current_controller == nullptr)
    {
      return false;
    }

    auto* arm_controller = current_controller->getArmController();
    if (arm_controller == nullptr)
    {
      return false;
    }

    current_controller->requestArmControlMode(kExternalArmControlMode);
    pending_external_arm_controller_mode_ = false;
    ROS_INFO("[controller] Applied pending arm_controller mode 2 after auto controller switch");
    return true;
  }

  bool humanoidController::shouldBlockWalkingCommandForExternalArmTarget() const
  {
    if (controller_manager_)
    {
      auto* current = controller_manager_->getCurrentController();
      if (current && !current->supportsExternalControlRequests())
      {
        // Ignore targets that this family cannot execute, but preserve protection
        // for a real arm action, external mode, or unfinished return/handover.
        const auto* arm = current->getArmController();
        return current->hasActiveArmActionSession() ||
               (arm && (arm->getMode() != 1 || arm->isHomingToDefault() || arm->isImpedanceHandoverActive()));
      }
    }
    if (controller_manager_ && controller_manager_->currentControllerAllowsWalkingDuringArmAction())
    {
      return false;
    }

    if (drake_interface_ && drake_interface_->getRobotVersion().version_number() == 17)
      return false;

    if (armNumReal_ <= 0)
    {
      return false;
    }

    Eigen::VectorXd external_arm_target_pos;
    bool recent_external_arm_target = false;
    {
      std::lock_guard<std::mutex> lock(external_arm_target_mutex_);
      if (external_arm_target_pos_.size() != armNumReal_)
      {
        return false;
      }
      external_arm_target_pos = external_arm_target_pos_;
      recent_external_arm_target =
          has_external_arm_target_ &&
          last_external_arm_target_time_.isValid() &&
          (ros::Time::now() - last_external_arm_target_time_).toSec() <= external_arm_target_hold_time_;
    }

    const bool external_arm_requested =
        mpcArmControlMode_desired_ == ArmControlMode::EXTERN_CONTROL ||
        pending_external_arm_controller_mode_ ||
        (use_ros_arm_joint_trajectory_ && recent_external_arm_target);
    if (!external_arm_requested)
    {
      return false;
    }

    Eigen::VectorXd default_joint_pos;
    if (controller_manager_)
    {
      auto* current_controller = controller_manager_->getCurrentController();
      if (current_controller != nullptr)
      {
        default_joint_pos = current_controller->getDefaultJointPos();
      }
    }
    if (default_joint_pos.size() != static_cast<int>(jointNumReal_ + waistNum_ + armNumReal_) &&
        currentDefalutJointPosRL_.size() == static_cast<int>(jointNumReal_ + waistNum_ + armNumReal_))
    {
      default_joint_pos = currentDefalutJointPosRL_;
    }

    if (default_joint_pos.size() != static_cast<int>(jointNumReal_ + waistNum_ + armNumReal_))
    {
      return false;
    }

    const Eigen::VectorXd default_arm_pos =
        default_joint_pos.segment(jointNumReal_ + waistNum_, armNumReal_);
    const double max_error =
        (external_arm_target_pos - default_arm_pos).lpNorm<Eigen::Infinity>();
    if (max_error <= external_arm_default_position_tolerance_)
    {
      return false;
    }

    ROS_WARN_THROTTLE(2.0,
                      "[ArmControl] Block walking cmd while external arm target is away from default pose: max_error=%.3f/%.3f, desired_mode=%d, ros_arm=%d, recent_target=%d",
                      max_error,
                      external_arm_default_position_tolerance_,
                      static_cast<int>(mpcArmControlMode_desired_),
                      static_cast<int>(use_ros_arm_joint_trajectory_),
                      static_cast<int>(recent_external_arm_target));
    return true;
  }

  bool humanoidController::resetArmTrajToStandCallback(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res)
  {
      (void)req;
      std::lock_guard<std::mutex> lock(arm_joint_trajectory_mutex_);
      if (defalutArmPosMPC_.size() != static_cast<int>(armNumReal_) ||
          arm_joint_trajectory_.pos.size() != defalutArmPosMPC_.size())
      {
        res.success = false;
        res.message = "stand pose size does not match arm_joint_trajectory_";
        ROS_WARN("[ArmControl] reset_arm_traj_to_stand failed: stand=%ld traj=%ld arm=%zu",
                 static_cast<long>(defalutArmPosMPC_.size()),
                 static_cast<long>(arm_joint_trajectory_.pos.size()),
                 armNumReal_);
        return true;
      }

      arm_traj_hold_stand_ = true;
      arm_joint_trajectory_.pos = defalutArmPosMPC_;
      arm_joint_trajectory_.vel.setZero();
      arm_joint_trajectory_.tau.setZero();
      res.success = true;
      res.message = "arm_joint_trajectory_.pos replaced with stand pose";
      ROS_INFO("[ArmControl] Replaced arm_joint_trajectory_.pos with stand pose");
      return true;
  }

  bool humanoidController::enableArmTrajectoryControlCallback(kuavo_msgs::changeArmCtrlMode::Request &req, kuavo_msgs::changeArmCtrlMode::Response &res)
  {
      // 再次打开轨迹控制时恢复接收。退出 VR 到下一次打开之间，缓存保持站立姿态。
      if (req.control_mode != 0)
      {
        std::lock_guard<std::mutex> lock(arm_joint_trajectory_mutex_);
        arm_traj_hold_stand_ = false;
      }

      constexpr int kExternalArmControlMode = 2;
      if (controller_manager_ &&
          req.control_mode == kExternalArmControlMode)
      {
        controller_manager_->notifyExternalArmControlActivity();
        if (!controller_manager_->isExternalControlCommandExecutionAllowed() ||
            controller_manager_->shouldBufferExternalControlCommand())
        {
          res.result = false;
          res.mode = use_ros_arm_joint_trajectory_;
          res.message = "External arm control is blocked until manipulation controller is active";
          ROS_WARN_THROTTLE(2.0, "[ArmControl] Block external arm control until manipulation controller is active");
          return true;
        }
      }

      const bool want_ultra_fast =
          (req.control_mode == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode);
      const bool already_ultra_fast =
          static_cast<bool>(use_ros_arm_joint_trajectory_) &&
          (ultra_fast_mode_ == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode);
      if (want_ultra_fast && already_ultra_fast)
      {
        res.result = true;
        return true;
      }

      // 退出 ultra_fast 时把 10Hz 滤波接到当前插补指令。真正避免跳变的交接
      // 在 WBC 插补路径下降沿完成（MPC desired 往往比这个服务更早离开 EXTERN）。
      if (!want_ultra_fast && last_ultra_fast_mode_)
      {
        disarmArmCmdStream();
        seedArmCommandFiltersFromCurrentCmd();
      }

      bool old_mode = use_ros_arm_joint_trajectory_;
      use_ros_arm_joint_trajectory_ = req.control_mode;

      ultra_fast_mode_ = req.control_mode;
      if(want_ultra_fast)
      {
        {
          std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
          arm_cmd_stream_halted_ = false;
          joint_cmd_hold_last_ = false;
        }
        last_ultra_fast_mode_ = true;
        last_wbc_arm_cmd_q_.resize(0);
        last_wbc_arm_cmd_v_.resize(0);
        ultra_fast_mode_ = kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode;
        ROS_INFO_STREAM("[humanoidController] ultra fast mode");
        if (!enable_arm_traj_interpolator_)
        {
          std_srvs::SetBool::Request interpReq;
          std_srvs::SetBool::Response interpRes;
          interpReq.data = true;
          enableArmTrajInterpCallback(interpReq, interpRes);
        }
      }
      else
      {
        last_ultra_fast_mode_ = false;
        ROS_INFO_STREAM("[humanoidController] normal arm control mode");
      }

      if (ultra_fast_mode_ != kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode) {
        resetArmTrajInterpolator();
      }
      
      // 记录模式切换
      if (old_mode != use_ros_arm_joint_trajectory_) 
      {
          ROS_INFO_STREAM("[ArmControl] ROS arm trajectory control mode changed: " << (use_ros_arm_joint_trajectory_ ? "ENABLED" : "DISABLED"));
      }
      
      res.result = true;
      return true;
  }

  bool humanoidController::enableMmArmTrajectoryControlCallback(kuavo_msgs::changeArmCtrlMode::Request &req, kuavo_msgs::changeArmCtrlMode::Response &res)
  {
      bool old_mode = use_mm_arm_joint_trajectory_;
      use_mm_arm_joint_trajectory_ = req.control_mode;
      
      {
        mm_arm_joint_trajectory_.pos = currentObservationWBC_.state.segment(12 + jointNumReal_+ waistNum_, armNumReal_);
        mm_arm_joint_trajectory_.vel = vector_t::Zero(armNumReal_);
      }

      // 记录模式切换
      if (old_mode != use_mm_arm_joint_trajectory_) 
      {
          ROS_INFO_STREAM("[ArmControl] MM arm trajectory control mode changed: " << (use_mm_arm_joint_trajectory_ ? "ENABLED" : "DISABLED"));
      }
      // arm_joint_trajectory_.pos = currentObservationWBC_.state.segment(12 + jointNumReal_, armNumReal_);
      res.result = true;
      return true;
  }

  bool humanoidController::armJointSynchronizationCallback(kuavo_msgs::changeArmCtrlMode::Request &req, kuavo_msgs::changeArmCtrlMode::Response &res)
  {
    if (req.control_mode)
    {
      // arm_joint_trajectory_.pos = currentObservationWBC_.state.segment(12 + jointNumReal_, armNumReal_);
      mm_arm_joint_trajectory_.pos = currentObservationWBC_.state.segment(12 + jointNumReal_+ waistNum_, armNumReal_);
      res.result = true;
      res.message = "Successfully synchronize arm joint trajectory";
    }
    else
    {
      res.result = true;
      res.message = "disable arm joint synchronization";
    }
    return true;
  }

  bool humanoidController::getMmArmCtrlCallback(kuavo_msgs::changeArmCtrlMode::Request &req, kuavo_msgs::changeArmCtrlMode::Response &res)
  {
    res.result = true;
    res.mode = static_cast<int>(use_mm_arm_joint_trajectory_);
    res.message = "Successfully get mm arm ctrl mode to " + std::to_string(static_cast<int>(use_mm_arm_joint_trajectory_));
    return true;
  }
  void humanoidController::starting(const ros::Time &time)
  {
    {
      std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
      arm_cmd_stream_halted_ = false;
      joint_cmd_hold_last_ = false;
    }
    // Initial state
    // set the initial state = {0, 0, 0, 0, 0, 0, 0, 0, 0.976, 0, 0, 0, 0, 0, 0.35, -0.90, -0.55, 0, 0, 0, 0.35, -0.90, -0.55, 0}
    // currentObservation_.state = vector_t::Zero(HumanoidInterface_->getCentroidalModelInfo().stateDim);
    // currentObservation_.state(8) = 0.78626;
    // currentObservation_.state.segment(6 + 6, jointNum_) = defalutJointPos_;
    initial_status_ = HumanoidInterface_->getInitialState();

    // 修改为所有版本都能实现的方式：直接在initial_status_中设置手臂关节的初始位置
    int arm_start = 12 + jointNumReal_ + waistNum_;
    if (static_cast<int>(initial_status_.size()) >= arm_start + static_cast<int>(armNumReal_)) {
      initial_status_.segment(arm_start, armNumReal_) = defalutArmPosMPC_;
      arm_joint_pos_filter_.reset(defalutArmPosMPC_);
    } else {
      ROS_WARN_STREAM("[starting] initial_status_.size()=" << initial_status_.size()
                      << " too small to set arm segment at " << arm_start
                      << " (need " << armNumReal_ << ")");
    }
    if (humanoid_controller::SitControlManager::robotSupportsSeatControl(drake_interface_->getRobotVersion())) {
      std::vector<double> mpc_initial_state(initial_status_.data(),
                                            initial_status_.data() + initial_status_.size());
      controllerNh_.setParam("/mpc_initial_state", mpc_initial_state);
    }

    initial_statusRL_ = initialStateRL_;
    pull_up_status_ = initial_status_;
    cur_status_ = initial_status_;
    currentObservation_.state = initial_status_;
    std::cout << "intial state:" << currentObservation_.state.transpose() << std::endl;
    std::cout << "waitign for the first sensor data" << std::endl;
    while (!is_initialized_)
    {
      if (!is_nodelet_node_)
        ros::spinOnce();
      usleep(1000);
    }
    std::cout << "sensor data received" << std::endl;
    if (is_real_)
    {
      std::cout << "wait for real robot controller starting\n";
      real_init_wait();
      std::cout << "real_init_wait done\n";
    }
    else
    {
      hardware_status_ = 1;
    }
    // applySensorsData(sensors_data_buffer_ptr_->getLastData());
    currentObservationWBC_.state.setZero(centroidalModelInfoWBC_.stateDim);
    currentObservationWBC_.input.setZero(centroidalModelInfoWBC_.inputDim);
    measuredRbdStateReal_.setZero(centroidalModelInfoWBC_.generalizedCoordinatesNum*2);
    currentObservation_.input.setZero(HumanoidInterface_->getCentroidalModelInfo().inputDim);

    last_time_ = current_time_;
    updateStateEstimation(time, true);
    currentObservation_.input.setZero(HumanoidInterface_->getCentroidalModelInfo().inputDim);
    optimizedState2WBC_mrt_ = vector_t::Zero(centroidalModelInfoWBC_.stateDim);
    optimizedState2WBC_mrt_.head(centroidalModelInfo_.stateDim) = currentObservation_.state;
    std::cout << "initial state(after updateStateEstimation): " << currentObservation_.state.transpose() << std::endl;
    optimizedInput2WBC_mrt_ = vector_t::Zero(centroidalModelInfoWBC_.inputDim);
    optimizedInput2WBC_mrt_.head(centroidalModelInfo_.inputDim) = currentObservation_.input;

    currentObservation_.mode = ModeNumber::SS;
    

    intail_input_ = vector_t::Zero(centroidalModelInfoWBC_.inputDim);
    cur_input_ = vector_t::Zero(centroidalModelInfoWBC_.inputDim);
    for (int i = 0; i < 8; i++)
      intail_input_(3 * i + 2) = centroidalModelInfoWBC_.robotMass * 9.81 / 8; // 48.7*g/8
    optimizedInput2WBC_mrt_ = intail_input_;
    pull_up_input_ = intail_input_;
    if (is_simplified_model_)
    {
      optimizedState2WBC_mrt_.head(centroidalModelInfo_.stateDim) = currentObservation_.state;
      optimizedState2WBC_mrt_.tail(armNumReal_).setZero();

      for (int i = 0; i < 2; i++)
      {
        optimizedState2WBC_mrt_.segment(12 + jointNum_ + waistNum_ + i * armDofReal_, armDofMPC_) = optimizedState2WBC_mrt_.segment(12 + jointNum_ + waistNum_ + i * armDofMPC_, armDofMPC_);
      }
    }
    currentObservationWBC_ = currentObservation_;
    currentObservationWBC_.state = optimizedState2WBC_mrt_;
    initialState2WBC_mrt_ = optimizedState2WBC_mrt_;
    currentObservationWBC_.input = optimizedInput2WBC_mrt_;
    initialInput2WBC_mrt_ = optimizedInput2WBC_mrt_;
    stanceState_mrt_ = optimizedState2WBC_mrt_;
    stanceInput_mrt_ = optimizedInput2WBC_mrt_;
    // else
    // {
    //   mpcMrtInterface_->setCurrentObservation(currentObservation_);
    //   mpcMrtInterface_->getReferenceManager().setTargetTrajectories(target_trajectories);
    //   while (!mpcMrtInterface_->initialPolicyReceived() && ros::ok())
    //   {
    //     mpcMrtInterface_->advanceMpc();
    //     ros::WallRate(HumanoidInterface_->mpcSettings().mrtDesiredFrequency_).sleep();
    //   }
    // }
    ROS_INFO_STREAM("Initial policy has been received.");
    // usleep(1000); // wait for 1s to ensure that the initial policy is received by the MPC node
    if (!is_real_ && !is_play_back_mode_)
      callSimStartSrv(controllerNh_);
    // if (is_real_)
    // {
    //   std::cout << "real robot controller starting\n";
    //   real_init_wait();
    //   std::cout << "real_init_wait done\n";
    // }
    // current_time_ = ros::Time::now();
    last_time_ = current_time_;
    if (!is_play_back_mode_)
      sensors_data_buffer_ptr_->sync();

    std::cout << "starting the controller" << std::endl;
    mpcRunning_ = true;
   
  }
  
  void humanoidController::real_init_wait()
  {
    while (ros::ok())
    {
      if (ros::param::get("/hardware/is_ready", hardware_status_))
      {
        if (hardware_status_ == 1)
        {
          std::cerr << "real robot is ready\n";
          break;
        }
      }
      usleep(1000);
    }
    
  }

  bool humanoidController::preUpdate(const ros::Time &time)
  {
    // 半身模式下跳过起立过程，直接进入MPC初始化
    if (!only_half_up_body_)
    {
      /*******************输入蹲姿和站姿**********************/
      auto &infoWBC = centroidalModelInfoWBC_;
      vector_t squatState;
      const bool sit_up_active = sitUp_ && sitUp_->isActive();
      const bool sit_up_reverse_done = sitUp_ && sitUp_->isReverseDone();
      if (sit_up_active) {
        // 反向 seat_offset 阶段：起点用当前实测 CSP 态；sit→stand 阶段：起点用纯 sit
        squatState = sit_up_reverse_done
                         ? drake_interface_->getSitInitialState()
                         : currentObservationWBC_.state;
      } else if (sitControlManager_)
        squatState = sitControlManager_->makeBootStartState(
            drake_interface_->getSitInitialState(), drake_interface_->getSquatInitialState(), infoWBC.stateDim,
            12 + jointNum_);
      else
        squatState = drake_interface_->getSquatInitialState();
      vector_t standState = vector_t::Zero(infoWBC.stateDim);
      standState.head(12 + jointNum_) = drake_interface_->getInitialState();
      standState.tail(armNumReal_) = defalutArmPosMPC_;
      // is_rl_start 模式下，直接起立到 RL 的默认姿态和高度，确保衔接平滑
      if (is_rl_start_ && currentDefalutJointPosRL_.size() == (jointNumReal_ + waistNum_ + armNumReal_))
      {
        standState.segment(12, currentDefalutJointPosRL_.size()) = currentDefalutJointPosRL_;
        standState(8) = defaultBaseHeightControl_;
      }
      /*******采用 standUp_controller 从蹲姿运动到站姿*********/
      stateEstimate_->setFixFeetHeights(true);
      updateStateEstimation(time, false);
      // 座椅起身：Drake sit/stand 名义态的 xy/yaw 是开机原点；叠当前观测，
      // 避免走后 sit→stand WBC 把 COM 拉回原点。
      if (sit_up_active) {
        const double x = currentObservation_.state(6);
        const double y = currentObservation_.state(7);
        const double yaw = currentObservation_.state(9);
        squatState(6) = x;
        squatState(7) = y;
        squatState(9) = yaw;
        standState(6) = x;
        standState(7) = y;
        standState(9) = yaw;
      }
      // vector_t measuredRbdStateRL_;
      // measuredRbdStateRL_ = getRobotState();
      double startTime;
      double endTime;
      double motionVel;
      if(is_roban_)
        motionVel = 0.03;  //鲁班站立速度
      else if (sitControlManager_ &&
               ((use_sit_init_ && sitControlManager_->useSitInitBoot()) || sit_up_active))
        motionVel = sitControlManager_->sitToStandComVelocityMps();
      else
        motionVel = 0.11;   //其他机器人站立速度
      
      if (!isInitStandUpStartTime_)
      {
        resetKinematicsEstimation();
        // 座椅/开机起身：yaw 跟实测；座椅重入时 xy 也在下方 resetMpc 再对齐一次
        initial_status_(9) = currentObservation_.state(9);
        if (sit_up_active) {
          initial_status_(6) = currentObservation_.state(6);
          initial_status_(7) = currentObservation_.state(7);
        }

        if (sit_up_active && !sit_up_reverse_done) {
          // 段0 起点时间由 SitUpController 内部管理；这里只标记已初始化
          isInitStandUpStartTime_ = true;
        } else {
          isInitStandUpStartTime_ = true;
          robotStartStandTime_ = time.toSec();
          startTime = robotStartStandTime_;
          endTime = startTime + (standState[8] - squatState[8]) / motionVel;
          robotStandUpCompleteTime_ = endTime;
          if (sitUp_)  // 同步给 SitUp，供 headDownPitchRadAt 过终点线性抬头
            sitUp_->setRobotStandUpCompleteTime(robotStandUpCompleteTime_);
          ROS_INFO_STREAM("Set standUp start time: " << startTime << " end time: " << robotStandUpCompleteTime_
                                                    << " duration: " << (endTime - startTime) << "s");
        }
      }

      vector_t curState = vector_t::Zero(infoWBC.stateDim);
      vector_t desiredState = vector_t::Zero(infoWBC.stateDim);
      bool use_reverse_seat_offset_csp = false;
      bool holding_at_sit_pose_before_stand_up = false;
      if (is_abnor_StandUp_)
      {
        // 机器人站立异常，恢复到蹲起姿态
        curState = curRobotLegState_;
        desiredState = squatState;
        startTime = robotStartSquatTime_;
        endTime = startTime + (curRobotLegState_[8] - squatState[8]) / motionVel; // 以 motionVel 速度挂起
      }
      else if (sit_up_active && !sit_up_reverse_done)
      {
        // 段0 reverse（实机 HW / 仿真 CSP 复刻）+ await-start：委托 SitUpController
        // （CSP hold 延后 release 也在 runPhase0 内）
        kuavo_msgs::jointCmd seat_cmd;
        const bool still = sitUp_->runPhase0(time, jointPosWBC_, seat_cmd);
        if (sitUp_->isAborted()) {
          // 段0 HW reverse / deferred release 失败：发 stand_up failed，中止 preUpdate
          std_msgs::Int8 bot_stand_up_failed;
          bot_stand_up_failed.data = -1;
          standUpCompletePub_.publish(bot_stand_up_failed);
          return false;
        }
        if (still) {
          // 仍在段0/await：发 CSP cmd，本帧结束
          if (sitUp_->isAwaitingStart())
            hardware_status_ = 0;
          const double head_pitch = sitUp_->headDownPitchRadAt(time);
          if (headNum_ >= 2) {
            head_mtx.lock();
            desire_head_pos_(0) = 0.0;
            desire_head_pos_(1) = head_pitch;
            head_mtx.unlock();
          }
          if (!init_fall_down_state_) {
            replaceDefaultEcMotorPdoGait(seat_cmd);
            publishControlCommands(seat_cmd);
          }
          is_robot_standup_complete_ = false;
          return true;
        }
        // still=false 且未 abort：段0 完成。对齐旧 tickAwait：本帧仍发 sit hold，
        // 并复位首帧计时，下帧进段1（本帧 squatState 仍按 reverse_done=false 取的）
        if (!init_fall_down_state_) {
          replaceDefaultEcMotorPdoGait(seat_cmd);
          publishControlCommands(seat_cmd);
        }
        isInitStandUpStartTime_ = false;
        hardware_status_ = 1;
        is_robot_standup_complete_ = false;
        return true;
      }
      else
      {
        // sit→stand 或普通 boot 起立
        startTime = robotStartStandTime_;
        endTime = robotStandUpCompleteTime_;
        curState = squatState;
        curRobotLegState_ = standState;
        desiredState = standState;
      }
      const double standUpDuration = endTime - startTime;
      double standUpBlend = 1.0;
      if (standUpDuration > 1e-6) {
        const double t = std::min(std::max((time.toSec() - startTime) / standUpDuration, 0.0), 1.0);
        // 段1/boot：smoothstep（段0 的 calcCos 由 SitUpController 内部处理）
        standUpBlend = humanoid_controller::SitControlManager::smoothstep01(t);
      }

      // 段1 sit→stand（原 else 分支，standUpWbc 出力 + jointCmd 填充）
      {
        vector_t curTargetState_wbc = (1.0 - standUpBlend) * curState + standUpBlend * desiredState;
        vector_t torque = standUpWbc_->update(curTargetState_wbc, intail_input_, measuredRbdStateReal_, ModeNumber::SS, dt_, false).tail(infoWBC.actuatedDofNum);

        is_robot_standup_complete_ = fabs(standState[8] - curTargetState_wbc[8]) < 0.002;

        kuavo_msgs::jointCmd jointCmdMsg;

        for (int i1 = 0; i1 < jointNumReal_; ++i1)
        {
          jointCmdMsg.joint_q.push_back(curTargetState_wbc(12 + i1));
          jointCmdMsg.joint_v.push_back(0);
          jointCmdMsg.tau.push_back(torque(i1));
          jointCmdMsg.tau_ratio.push_back(1);

          double leg_kp = joint_kp_[i1];
          double leg_kd = joint_kd_[i1];
          if (sitControlManager_ &&
              (sitControlManager_->useSitInitBoot() || sit_up_active))
            sitControlManager_->sitBootLegGain(static_cast<size_t>(i1), leg_kp, leg_kd);
          jointCmdMsg.joint_kp.push_back(leg_kp);
          jointCmdMsg.joint_kd.push_back(leg_kd);

          jointCmdMsg.tau_max.push_back(kuavo_settings_.hardware_settings.max_current[i1]);
          jointCmdMsg.control_modes.push_back(2);
        }
        for (int i1 = 0; i1 < waistNum_; ++i1)
        {
          jointCmdMsg.joint_q.push_back(curTargetState_wbc(12 + jointNumReal_ + i1));
          jointCmdMsg.joint_v.push_back(0);
          jointCmdMsg.tau.push_back(torque(jointNumReal_+i1));
          jointCmdMsg.tau_ratio.push_back(1);
          jointCmdMsg.joint_kp.push_back(joint_kp_[jointNumReal_+i1]);
          jointCmdMsg.joint_kd.push_back(joint_kd_[jointNumReal_+i1]);
          jointCmdMsg.tau_max.push_back(kuavo_settings_.hardware_settings.max_current[jointNumReal_+i1]);
          jointCmdMsg.control_modes.push_back(2);
        }
        for (int i2 = 0; i2 < armNumReal_; ++i2)
        {
          jointCmdMsg.joint_q.push_back(curTargetState_wbc(12 + jointNumReal_ + waistNum_ + i2));
          jointCmdMsg.joint_v.push_back(0);
          jointCmdMsg.tau.push_back(torque(jointNumReal_+waistNum_+i2));
          jointCmdMsg.tau_ratio.push_back(1);
          jointCmdMsg.tau_max.push_back(kuavo_settings_.hardware_settings.max_current[jointNumReal_+waistNum_+i2]);
          jointCmdMsg.control_modes.push_back(joint_control_modes_[jointNumReal_+waistNum_+i2]);
          jointCmdMsg.joint_kp.push_back(0);
          jointCmdMsg.joint_kd.push_back(0);
        }
        const double head_pitch = sitUp_->headDownPitchRadAt(time);  // sit_up 与 use_sit_init_boot 统一低头律
        for (int i3 = 0; i3 < headNum_; ++i3)
        {
          const double head_q = (i3 == 1) ? head_pitch : 0.0;
          jointCmdMsg.joint_q.push_back(head_q);
          jointCmdMsg.joint_v.push_back(0);
          jointCmdMsg.tau.push_back(0);
          jointCmdMsg.tau_ratio.push_back(1);
          jointCmdMsg.tau_max.push_back(10);
          jointCmdMsg.control_modes.push_back(2);
          jointCmdMsg.joint_kp.push_back(10);
          jointCmdMsg.joint_kd.push_back(2);
        }
        if (headNum_ >= 2) {
          head_mtx.lock();
          desire_head_pos_(0) = 0.0;
          desire_head_pos_(1) = head_pitch;
          head_mtx.unlock();
        }
        // 发布控制命令
        if (!init_fall_down_state_)
        {
          replaceDefaultEcMotorPdoGait(jointCmdMsg);
          publishControlCommands(jointCmdMsg);
        }

        if (!wheel_arm_robot_ && stand_up_protect_ && is_real_ &&
            !use_sit_init_boot_ &&
            !sit_up_active)  // 座椅/坐姿启动起立跳过接触力保护
        {
          const double norSingleLegSupport = centroidalModelInfo_.robotMass * 9.8 / 4; // 单脚支撑力只要达到重量的1/4的力即认为已落地成功
          bool bNotLanding = is_robot_standup_complete_ && (contactForce_[2] < norSingleLegSupport || contactForce_[8] < norSingleLegSupport);
          bool bUneventForce = fabs(contactForce_[2] - contactForce_[8]) > (norSingleLegSupport * 2.0); // 左右脚支撑立差值超过重量的1/2即判断为异常/*  */
          if (bNotLanding || bUneventForce)
          {
            if (!is_abnor_StandUp_ && (bNotLanding || bUneventForce ||
                                       (time.toSec() > robotStandUpCompleteTime_ +
                                                            (sitControlManager_ ? sitControlManager_->contactProtectGraceAfterStandUpSec()
                                                                                : 0.5))))
            {
              ROS_WARN("Robot standing abnormal...!!");
              if(bNotLanding)
              {
                ROS_WARN("Single-foot contact force that does not reach one-quarter of body weight");
                ROS_INFO_STREAM("left feet force: " << contactForce_[2] << "less than " << norSingleLegSupport);
                ROS_INFO_STREAM("right feet force: " << contactForce_[8] << "less than " << norSingleLegSupport);
              }
              if(bUneventForce)
              {
                ROS_WARN("Abnormal contact force difference between left and right foot");
                ROS_INFO_STREAM("left feet force: " << contactForce_[2]);
                ROS_INFO_STREAM("right feet force: " << contactForce_[8]);
              }
              is_abnor_StandUp_ = true;
              is_robot_standup_complete_ = false;
              curRobotLegState_ = currentObservationWBC_.state;
              robotStartSquatTime_ = time.toSec();
              ROS_INFO_STREAM("Set squat start time: " << robotStartSquatTime_);
            }
          }

          // 等待机器人脚收回
          if (is_abnor_StandUp_)
          {
            bool isReSquatComplete = fabs(squatState[8] - curTargetState_wbc[8]) < 0.002;
            if (isReSquatComplete)
            {
              // 判断机器人的脚是否收回
              ROS_WARN("The robot goes into a squat state, waiting for adjustment...");

              // 将硬件准备状态位设置为0
              ROS_INFO_STREAM("Set hardware/is_ready is 0.");
              ros::param::set("/hardware/is_ready", 0);
              hardware_status_ = 0;
              isInitStandUpStartTime_ = false;
              is_abnor_StandUp_ = false;

              std_msgs::Int8 bot_stand_up_failed;
              bot_stand_up_failed.data = -1;
              standUpCompletePub_.publish(bot_stand_up_failed);
              return false;
            }
            return true;
          }
        }
      }
    } // 结束 only_half_up_body_ 判断的else块

    /*******************超过设置时间，退出******************/
    // 段0 + await 由 SitUpController 管理；段1 起立完成后进 MPC
    if (sitUp_ && sitUp_->isActive() && (!isInitStandUpStartTime_ || robotStandUpCompleteTime_ <= 1e-6))
      return true;
    // 延迟启动, 避免切换不稳定
    // 半身模式下，设置robotStandUpCompleteTime_为过去时间，立即触发MPC初始化
    if (only_half_up_body_ && !isInitStandUpStartTime_)
    {
      isInitStandUpStartTime_ = true;
      robotStandUpCompleteTime_ = time.toSec() - 1.0;
      if (sitUp_)
        sitUp_->setRobotStandUpCompleteTime(robotStandUpCompleteTime_);
    }
    if (time.toSec() > robotStandUpCompleteTime_ +
                          (sitControlManager_ ? sitControlManager_->mpcInitDelayAfterStandUpSec() : 0.8) ||
        (!(sitUp_ && sitUp_->isActive()) && !(is_real_ || use_sit_init_boot_)) || init_fall_down_state_)
    {
      SystemObservation initial_observation = currentObservation_;
      // 座椅起身重入：initial_status_ 关节/高度仍用 Drake 名义站立，但 COM xy/yaw 必须对齐
      // 当前实测；否则走几步再坐起后 MPC 参考仍锚开机原点，会逐次劣化。
      if (sitUp_ && sitUp_->isActive()) {
        initial_status_(6) = currentObservation_.state(6);
        initial_status_(7) = currentObservation_.state(7);
        initial_status_(9) = currentObservation_.state(9);
        ROS_INFO("[HumanoidController] seat re-entry resetMpc: align COM xy/yaw to measured "
                 "(%.3f, %.3f, yaw=%.3f)",
                 initial_status_(6), initial_status_(7), initial_status_(9));
      }
      initial_observation.state = initial_status_;
      TargetTrajectories target_trajectories({initial_observation.time}, {initial_observation.state}, {initial_observation.input});
      mpc_current_target_trajectories_ = target_trajectories;
      // Set the first observation and command and wait for optimization to finish
      ROS_INFO_STREAM("Waiting for the initial policy ...");
      // Reset MPC node
      mrtRosInterface_->resetMpcNode(target_trajectories);
      std::cout << "reset MPC node\n";
      vector_t current_arm_pos = jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
      vector_t current_arm_vel = jointVelWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
      arm_joint_pos_filter_.reset(current_arm_pos);
      arm_joint_vel_filter_.reset(current_arm_vel);
      //暂时跳过MPC初始化
      if (!is_rl_start_)
      {
        // seathold 释放重入时 MPC 曾被 pauseResumeMpcNode(true) 暂停，此处必须恢复，
        // 否则 initialPolicyReceived 永不满足、preUpdate 卡死。启动路径未暂停，此处为 no-op。
        if (sitUp_ && sitUp_->isActive())
          mrtRosInterface_->pauseResumeMpcNode(false);
        // Wait for the initial policy
        while (!mrtRosInterface_->initialPolicyReceived() && ros::ok() && ros::master::check())
        {
          mrtRosInterface_->spinMRT();
          mrtRosInterface_->setCurrentObservation(initial_observation);
          ros::Rate(HumanoidInterface_->mpcSettings().mrtDesiredFrequency_).sleep();
        }
        mrtRosInterface_->updatePolicy();
        vector_t optimizedState_mrt, optimizedInput_mrt;
        mrtRosInterface_->evaluatePolicy(currentObservation_.time, currentObservation_.state, optimizedState_mrt, optimizedInput_mrt, plannedMode_);
      }
      else
      {
        mrtRosInterface_->pauseResumeMpcNode(true);
        ROS_INFO("[HumanoidController] is_rl_start=true, skipping MPC initialization in preUpdate");
      }

      stateEstimate_->setFixFeetHeights(false);
      isPreUpdateComplete = true;
      if (sitUp_)
        sitUp_->resetOnComplete();
      standupTime_ = currentObservation_.time;
      // 进 MPC 站立：仅此前低头期（坐下 / use_sit_init）才插值抬头；普通蹲起保持 0，避免点头
      bool was_keeping_head_down = false;
      ros::param::get("/seat/keep_head_down", was_keeping_head_down);
      if (headNum_ >= 2) {
        if (was_keeping_head_down) {
          seat_head_raise_active_ = true;
          seat_head_raise_start_sec_ = time.toSec();
          const double pitch =
              sitControlManager_ ? sitControlManager_->headDownPitchRad() : 0.35;
          head_mtx.lock();
          desire_head_pos_(0) = 0.0;
          desire_head_pos_(1) = pitch;
          head_mtx.unlock();
        } else {
          seat_head_raise_active_ = false;
          head_mtx.lock();
          desire_head_pos_(0) = 0.0;
          desire_head_pos_(1) = 0.0;
          head_mtx.unlock();
        }
      }
      ros::param::set("/seat/keep_head_down", false);
      ros::param::del("/seat/head_pitch_cmd");

      standUpWbc_->loadSwitchParamsSetting(taskFile_switchParams_, true, is_real_);

      std_msgs::Int8 bot_stand_up_complete;
      bot_stand_up_complete.data = 1;
      standUpCompletePub_.publish(bot_stand_up_complete);
    }
    return true;
  }

  void humanoidController::clearSeatOffsetPlan() {
    seat_offset_centroidal_plan_ready_ = false;
    seat_offset_centroidal_start_wbc_.resize(0);
    seat_offset_centroidal_end_wbc_.resize(0);
  }

  void humanoidController::publishSeatReturnDone(bool ok) {
    std_msgs::Int8 done;
    done.data = ok ? 1 : 0;
    if (seat_return_preupdate_done_pub_)
      seat_return_preupdate_done_pub_.publish(done);
  }

  bool humanoidController::beginStandUpFromSeat(std::string& err) {
    if (!sitUp_ || !sitControlManager_) {
      err = "SitUpController / SitControlManager unavailable";
      publishSeatReturnDone(false);
      return false;
    }
    if (!drake_interface_) {
      err = "drake_interface unavailable";
      publishSeatReturnDone(false);
      return false;
    }

    sitUp_->setMeasuredStart(jointPosWBC_);
    if (!sitUp_->beginStandUpFromSeat(err)) {
      publishSeatReturnDone(false);
      return false;
    }

    // 只切入 preUpdate + kick；CSP hold 由 SitUpController::runPhase0 同线程延后 release。
    // 若在 ROS 回调里先 release，主循环 update 可能已越过 isPreUpdateComplete 检查，
    // 随后 seat_post.csp_hold=false 会发出一帧站立 WBC（mode 混杂、关节大幅跳变）。
    clearSeatOffsetPlan();
    isPreUpdateComplete = false;
    isInitStandUpStartTime_ = false;
    is_robot_standup_complete_ = false;
    is_abnor_StandUp_ = false;
    robotStartStandTime_ = 0.0;
    robotStandUpCompleteTime_ = 0.0;

    if (mrtRosInterface_)
      mrtRosInterface_->pauseResumeMpcNode(true);

    sitUp_->kickHwReverseIfNeeded();
    publishSeatReturnDone(true);
    ROS_INFO("[HumanoidController] stand_up_from_seat preUpdate armed "
             "(CSP hold deferred to SitUp::runPhase0; phase0=%s, then await start, phase1=sit->stand).",
             is_real_ ? "HW jointMoveToPrepGoal" : "sim CSP replica");
    err.clear();
    return true;
  }

  void humanoidController::beginSeatReturnToPreUpdate() {
    std::string err;
    if (!beginStandUpFromSeat(err))
      ROS_WARN("[HumanoidController] beginSeatReturnToPreUpdate refused: %s", err.c_str());
  }

  bool humanoidController::seatReturnToPreUpdateCallback(std_srvs::Trigger::Request& req,
                                                         std_srvs::Trigger::Response& res) {
    (void)req;
    std::string err;
    if (!beginStandUpFromSeat(err)) {
      res.success = false;
      res.message = err;
      ROS_WARN("[HumanoidController] seat_return_to_preupdate refused: %s", err.c_str());
      return true;
    }
    res.success = true;
    res.message = "stand_up_from_seat started (CSP hold release deferred to preUpdate phase0).";
    return true;
  }

  void humanoidController::onSeatReturnPreUpdateTrigger(const std_msgs::Int8::ConstPtr& msg) {
    (void)msg;
    std::string err;
    if (!beginStandUpFromSeat(err))
      ROS_WARN("[HumanoidController] /bot_seat_return_preupdate failed: %s", err.c_str());
  }

  bool humanoidController::seatStandUpStartCallback(std_srvs::Trigger::Request& req,
                                                    std_srvs::Trigger::Response& res) {
    (void)req;
    if (!sitUp_ || !sitUp_->isAwaitingStart()) {
      res.success = false;
      res.message = "not awaiting stand_up start (phase0 not complete or await disabled)";
      return true;
    }
    ros::param::set("/hardware/is_ready", 1);
    hardware_status_ = 1;
    res.success = true;
    res.message = "seat stand_up start accepted (/hardware/is_ready=1)";
    ROS_INFO("[HumanoidController] seat stand_up start via real_initial_start service.");
    return true;
  }

  void humanoidController::checkMpcPullUp(double current_time, vector_t & current_state, const TargetTrajectories& planner_target_trajectories)
  {
    if (!is_stance_mode_ || only_half_up_body_)
      return;

    // 检查高度轨迹是否为水平直线的lambda函数
    auto isHeightTrajectoryHorizontal = [](const vector_array_t& stateTrajectory) -> bool {
      if (stateTrajectory.empty()) return true;
      
      // 获取第一个点的高度作为参考值
      const double reference_height = stateTrajectory.front()[8];
      
      // 检查所有点的高度是否与参考高度相同
      return std::all_of(stateTrajectory.begin(), stateTrajectory.end(),
                        [reference_height](const vector_t& state) {
                          return std::abs(state[8] - reference_height) < 1e-3;
                        });
    };

    auto planner_state = planner_target_trajectories.getDesiredState(current_time);
    bool is_fixed_height = isHeightTrajectoryHorizontal(planner_target_trajectories.stateTrajectory);

    if (is_fixed_height && current_state[8] - planner_state[8] > 0.02)// 期望高度差很大
    {
      ROS_WARN("Mpc pull up detected, current height: %f, planner height: %f", current_state[8], planner_state[8]);
      isPullUp_ = true;
    }
  }
void humanoidController::fillHeadJointCmd(kuavo_msgs::jointCmd& msg, int head_start_index, bool push_back_mode)
  {
    if (headNum_ == 0)
      return;

    vector_t get_head_pos = vector_t::Zero(headNum_);
    head_mtx.lock();
    // vel/delta first: 读前积分到 desire_head_pos_（唯一开环终点）
    applyHeadVelDeltaCommands();
    get_head_pos = desire_head_pos_;
    // 座椅期（use_sit_init / 落座 / 起身未进 MPC）：强制低头，忽略外部头控
    bool keep_head_down = false;
    if (ros::param::get("/seat/keep_head_down", keep_head_down) && keep_head_down && headNum_ >= 2) {
      double pitch_target = 0.35;
      if (sitControlManager_)
        pitch_target = sitControlManager_->headDownPitchRad();
      else
        ros::param::get("/seat/head_down_pitch_rad", pitch_target);
      double pitch = pitch_target;
      // use_sit_init：按 head_lower_start_sec + head_raise_duration 插值 0→目标
      // MPC 坐下：SitReferenceManager 每帧写 head_pitch_cmd（此时无 head_lower_start_sec）
      double lower_start = 0.0;
      if (ros::param::get("/seat/head_lower_start_sec", lower_start) && lower_start > 1e-6) {
        double T = 1.0;
        if (sitControlManager_)
          T = sitControlManager_->headRaiseDurationSec();
        else
          ros::param::get("/seat/head_raise_duration_seconds", T);
        const double elapsed = ros::Time::now().toSec() - lower_start;
        double alpha = 1.0;
        if (T > 1e-6)
          alpha = std::min(1.0, std::max(0.0, elapsed / T));
        pitch = alpha * pitch_target;
        ros::param::set("/seat/head_pitch_cmd", pitch);
        if (alpha >= 1.0 - 1e-9)
          ros::param::del("/seat/head_lower_start_sec");
      } else {
        double cmd = pitch_target;
        if (ros::param::get("/seat/head_pitch_cmd", cmd))
          pitch = cmd;
      }
      get_head_pos.setZero();
      get_head_pos(1) = pitch;
      desire_head_pos_(0) = 0.0;
      desire_head_pos_(1) = pitch;
    } else if (seat_head_raise_active_ && headNum_ >= 2) {
      // 进 MPC 站立后抬头：head_down → 0，时长与坐下低头共用 head_raise_duration_seconds
      double pitch0 = 0.35;
      double T = 1.0;
      if (sitControlManager_) {
        pitch0 = sitControlManager_->headDownPitchRad();
        T = sitControlManager_->headRaiseDurationSec();
      } else {
        ros::param::get("/seat/head_down_pitch_rad", pitch0);
        ros::param::get("/seat/head_raise_duration_seconds", T);
      }
      const double elapsed = ros::Time::now().toSec() - seat_head_raise_start_sec_;
      double alpha = 1.0;
      if (T > 1e-6)
        alpha = std::min(1.0, std::max(0.0, elapsed / T));
      const double pitch = pitch0 * (1.0 - alpha);
      get_head_pos.setZero();
      get_head_pos(1) = pitch;
      desire_head_pos_(0) = 0.0;
      desire_head_pos_(1) = pitch;
      if (alpha >= 1.0 - 1e-9)
        seat_head_raise_active_ = false;
    }
    head_mtx.unlock();

    auto &hardware_settings = kuavo_settings_.hardware_settings;
    const auto &running_settings = kuavo_settings_.running_settings;
    vector_t head_feedback_tau = vector_t::Zero(headNum_);
    if (!is_real_)
      head_feedback_tau = head_kp_.cwiseProduct(get_head_pos - sensor_data_head_.jointPos_)
                        + head_kd_.cwiseProduct(-sensor_data_head_.jointVel_);

    for (int i = 0; i < headNum_; ++i)
    {
      double head_kp_cmd = 0.0, head_kd_cmd = 0.0;
      const int n_ruiwo = static_cast<int>(running_settings.ruiwo_kp.size());
      if (!running_settings.ruiwo_kp.empty() &&
          !running_settings.ruiwo_kd.empty() &&
          running_settings.ruiwo_kp.size() == running_settings.ruiwo_kd.size() &&
          n_ruiwo >= headNum_)
      {
        const int base = n_ruiwo - headNum_;
        head_kp_cmd = running_settings.ruiwo_kp[base + i];
        head_kd_cmd = running_settings.ruiwo_kd[base + i];
      }

      if (push_back_mode)
      {
        msg.joint_q.push_back(get_head_pos(i));
        msg.joint_v.push_back(0.0);
        msg.tau.push_back(head_feedback_tau(i));
        msg.tau_ratio.push_back(1);
        msg.tau_max.push_back(10);
        msg.control_modes.push_back(2);
        msg.joint_kp.push_back(head_kp_cmd);
        msg.joint_kd.push_back(head_kd_cmd);
      }
      else
      {
        const int idx = head_start_index + i;
        msg.joint_q[idx] = get_head_pos(i);
        msg.joint_v[idx] = 0.0;
        msg.joint_kp[idx] = head_kp_cmd;
        msg.joint_kd[idx] = head_kd_cmd;
        msg.tau[idx] = head_feedback_tau(i);
        msg.tau_ratio[idx] = 1;
        msg.tau_max[idx] = 10;
        msg.control_modes[idx] = 2;
      }
    }
  }

  bool humanoidController::enableArmTrajInterpCallback(std_srvs::SetBool::Request& req,
                                                       std_srvs::SetBool::Response& res)
  {
    if (enable_arm_traj_interpolator_ == req.data)
    {
      res.success = true;
      res.message = std::string("enable_arm_traj_interpolator already ") + (req.data ? "true" : "false");
      return true;
    }

    enable_arm_traj_interpolator_ = req.data;
    if (enable_arm_traj_interpolator_)
    {
      vector_t current_arm_q = vector_t::Zero(armNumReal_);
      if (jointPosWBC_.size() >= jointNumReal_ + waistNum_ + armNumReal_)
      {
        current_arm_q = jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
      }
      else if (arm_joint_trajectory_.pos.size() == armNumReal_)
      {
        current_arm_q = arm_joint_trajectory_.pos;
      }
      {
        std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
        armTrajectoryInterpolator_.reset(current_arm_q, ros::Time::now());
        arm_traj_interp_prev_q_ = current_arm_q;
        arm_cmd_stream_output_valid_ = false;
        arm_cmd_stream_active_ = false;
        arm_cmd_stream_base_valid_ = false;
      }
    }
    else
    {
      resetArmTrajInterpolator();
    }
    ROS_INFO("[humanoidController] enable_arm_traj_interpolator set to %s", req.data ? "true" : "false");
    res.success = true;
    res.message = std::string("enable_arm_traj_interpolator set to ") + (req.data ? "true" : "false");
    return true;
  }

  void humanoidController::resetArmTrajInterpolator()
  {
    std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
    arm_cmd_stream_active_ = false;
    arm_cmd_stream_base_valid_ = false;
    arm_cmd_stream_output_valid_ = false;
    if (arm_traj_interp_prev_q_.size() > 0)
    {
      armTrajectoryInterpolator_.reset(arm_traj_interp_prev_q_, ros::Time::now());
    }
    arm_traj_interp_prev_q_.resize(0);
  }

  void humanoidController::seedArmCommandFiltersFromCurrentCmd()
  {
    const int n = static_cast<int>(armNumReal_);
    if (n <= 0)
    {
      return;
    }

    vector_t q = vector_t::Zero(n);
    bool have_q = false;
    if (last_wbc_arm_cmd_q_.size() == n)
    {
      q = last_wbc_arm_cmd_q_;
      have_q = true;
    }
    else if (arm_traj_interp_prev_q_.size() == n)
    {
      q = arm_traj_interp_prev_q_;
      have_q = true;
    }
    else if (optimizedState2WBC_mrt_.size() >= n)
    {
      q = optimizedState2WBC_mrt_.tail(n);
      have_q = true;
    }
    else if (jointPosWBC_.size() >= static_cast<int>(jointNumReal_ + waistNum_ + n))
    {
      q = jointPosWBC_.segment(jointNumReal_ + waistNum_, n);
      have_q = true;
    }
    else if (arm_joint_trajectory_.pos.size() == n)
    {
      q = arm_joint_trajectory_.pos;
      have_q = true;
    }
    if (!have_q)
    {
      return;
    }

    vector_t v = vector_t::Zero(n);
    if (last_wbc_arm_cmd_v_.size() == n)
    {
      v = last_wbc_arm_cmd_v_;
    }
    else if (optimizedInput2WBC_mrt_.size() >= n)
    {
      v = optimizedInput2WBC_mrt_.tail(n);
    }
    else if (arm_joint_trajectory_.vel.size() == n)
    {
      v = arm_joint_trajectory_.vel;
    }

    arm_joint_pos_filter_.reset(q);
    arm_joint_vel_filter_.reset(v);
    if (arm_joint_pos_cmd_prev_.size() == n)
    {
      arm_joint_pos_cmd_prev_ = q;
    }
    ROS_INFO("[humanoidController] seeded arm command filters from current cmd (avoid 2->1 twitch)");
  }

  bool humanoidController::applyArmTrajInterpolator(const ros::Time& time, double actual_dt,
                                                    vector_t& qOut, vector_t& vOut)
  {
    (void)actual_dt;
    const int n = static_cast<int>(armNumReal_);
    qOut = vector_t::Zero(n);
    vOut = vector_t::Zero(n);
    if (n <= 0 || arm_joint_trajectory_.pos.size() != n)
    {
      return false;
    }

    vector_t targetV = vector_t::Zero(n);
    vector_t receivedQ;
    ros::Time receivedAt;
    {
      std::lock_guard<std::mutex> lock(armTrajRecvTimeMutex_);
      receivedQ = armTrajInterpReceivedQ_;
      targetV = armTrajInterpReceivedV_;
      receivedAt = armTrajInterpReceivedAt_;
    }
    if (receivedQ.size() == n && targetV.size() == n && !receivedAt.isZero()) {
      armTrajectoryInterpolator_.ingestRawTarget(receivedAt, receivedQ, targetV);
    }

    humanoidController_wheel_wbc::ArmTrajectoryInterpolator::ModeFlags modeFlags;
    modeFlags.useArmTrajectoryControl = true;
    const vector_t currentArmQ =
        (arm_traj_interp_prev_q_.size() == n) ? arm_traj_interp_prev_q_ : arm_joint_trajectory_.pos;
    const auto output = armTrajectoryInterpolator_.compute(time, modeFlags, currentArmQ);
    if (!output.valid || output.smoothQ.size() != n)
    {
      return false;
    }

    qOut = output.smoothQ;
    // 与轮臂相同：q/v 都用插补器同一对 PV，不要透传 100Hz IK v，也不要在控制器对 q 再差分。
    if (output.smoothV.size() == n)
    {
      vOut = output.smoothV;
    }
    else
    {
      vOut = targetV;
    }
    arm_traj_interp_prev_q_ = qOut;
    return true;
  }

  void humanoidController::startArmCmdStream()
  {
    if (arm_cmd_stream_thread_.joinable())
    {
      return;
    }
    arm_cmd_stream_running_.store(true);
    arm_cmd_stream_thread_ = std::thread(&humanoidController::armCmdStreamLoop, this);
  }

  void humanoidController::stopArmCmdStream()
  {
    arm_cmd_stream_running_.store(false);
    if (arm_cmd_stream_thread_.joinable())
    {
      arm_cmd_stream_thread_.join();
    }
  }

  void humanoidController::armCmdStreamSetActive(bool active)
  {
    std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
    arm_cmd_stream_active_ = active;
    if (!active)
    {
      arm_cmd_stream_base_valid_ = false;
    }
  }

  void humanoidController::revokeArmCmdStreamLocked()
  {
    arm_cmd_stream_active_ = false;
    arm_cmd_stream_base_valid_ = false;
    const int n = static_cast<int>(armNumReal_);
    if (n > 0 && arm_cmd_stream_output_valid_ &&
        arm_cmd_stream_q_.size() == n && arm_cmd_stream_v_.size() == n)
    {
      last_wbc_arm_cmd_q_ = arm_cmd_stream_q_;
      last_wbc_arm_cmd_v_ = arm_cmd_stream_v_;
    }
  }

  void humanoidController::disarmArmCmdStream()
  {
    std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
    revokeArmCmdStreamLocked();
  }

  void humanoidController::haltArmCmdStream()
  {
    std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
    revokeArmCmdStreamLocked();
    arm_cmd_stream_halted_ = true;
    joint_cmd_hold_last_ = false;
    ++arm_cmd_stream_epoch_;
  }

  bool humanoidController::loadArmCmdStreamForWbc(const ros::Time& time, vector_t& qOut, vector_t& vOut)
  {
    std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
    if (arm_cmd_stream_output_valid_ && arm_cmd_stream_q_.size() == armNumReal_ &&
        arm_cmd_stream_v_.size() == armNumReal_)
    {
      qOut = arm_cmd_stream_q_;
      vOut = arm_cmd_stream_v_;
      return true;
    }
    if (!applyArmTrajInterpolator(time, dt_, qOut, vOut))
    {
      return false;
    }
    arm_cmd_stream_q_ = qOut;
    arm_cmd_stream_v_ = vOut;
    arm_cmd_stream_output_valid_ = true;
    return true;
  }

  void humanoidController::armCmdStreamLoop()
  {
    const double period = (dt_ > 1e-4 && dt_ < 0.05) ? dt_ : 0.002;
    const long period_nsec = static_cast<long>(period * 1e9);
    struct timespec next {};
    clock_gettime(CLOCK_MONOTONIC, &next);
    while (arm_cmd_stream_running_.load())
    {
      next.tv_nsec += period_nsec;
      while (next.tv_nsec >= 1000000000L)
      {
        next.tv_sec += 1;
        next.tv_nsec -= 1000000000L;
      }
      struct timespec now {};
      clock_gettime(CLOCK_MONOTONIC, &now);
      const double lag = static_cast<double>(now.tv_sec - next.tv_sec) +
                          static_cast<double>(now.tv_nsec - next.tv_nsec) * 1e-9;
      if (lag > 2.0 * period)
      {
        next = now;
      }
      else if (lag < 0.0)
      {
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
      }

      std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
      if (!arm_cmd_stream_running_.load() || arm_cmd_stream_halted_ ||
          !arm_cmd_stream_active_ || !arm_cmd_stream_base_valid_)
      {
        continue;
      }
      if (joint_cmd_hold_last_)
      {
        // 失败期间直接重发最后一条有效全身指令，插补器停在原地。
        if (!jointCommandFinite(joint_cmd_hold_cmd_))
          continue;
        kuavo_msgs::jointCmd held = joint_cmd_hold_cmd_;
        held.header.stamp = ros::Time::now();
        publishControlCommands(held);
        last_published_joint_cmd_ = held;
        continue;
      }
      vector_t q;
      vector_t v;
      if (!applyArmTrajInterpolator(ros::Time::now(), period, q, v))
      {
        continue;
      }
      const int arm_begin = jointNumReal_ + static_cast<int>(waistNum_);
      if (armNumReal_ <= 0 || q.size() != armNumReal_ || v.size() != armNumReal_ || arm_begin < 0 ||
          arm_cmd_stream_base_.joint_q.size() < static_cast<size_t>(arm_begin + armNumReal_) ||
          arm_cmd_stream_base_.joint_v.size() < static_cast<size_t>(arm_begin + armNumReal_))
      {
        continue;
      }
      kuavo_msgs::jointCmd cmd = arm_cmd_stream_base_;
      for (int i = 0; i < armNumReal_; ++i)
      {
        cmd.joint_q[arm_begin + i] = q(i);
        cmd.joint_v[arm_begin + i] = v(i);
      }
      cmd.header.stamp = ros::Time::now();
      arm_cmd_stream_q_ = q;
      arm_cmd_stream_v_ = v;
      arm_cmd_stream_output_valid_ = true;
      publishControlCommands(cmd);
      last_published_joint_cmd_ = cmd;
    }
  }

  void humanoidController::update(const ros::Time &time, const ros::Duration &dfd)
  {
    // 正常：仅看 isPreUpdateComplete。座椅段0：SitUp 专属 ownsPreUpdate，与开机蹲起路径隔离。
    if (!isPreUpdateComplete || (sitUp_ && sitUp_->ownsPreUpdate())) {
      // SitUp 起立需要 release hold 前实测关节：每帧把 jointPosWBC_ 注入，begin 时即可取用
      if (sitUp_)
        sitUp_->setMeasuredStart(jointPosWBC_);
      preUpdate(time);
      return;
    }
    wbc_ran_this_frame_ = false;  // 本帧复位，endTimer 时置位
    bool finish_posture_interpolation_after_frame = false;
    bool hold_last_published_joint_cmd = false;
    bool publish_joint_cmd = true;
    uint64_t arm_cmd_frame_epoch = 0;
    {
      std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
      arm_cmd_frame_epoch = arm_cmd_stream_epoch_;
    }
    // 使用共享内存更新传感器数据
    if (use_shm_communication_) {
      updateSensorDataFromShm();
    }
    updateStateEstimation(time, false);
    ros_logger_->publishValue("/humanoid_controller/is_rl_controller_", is_rl_controller_);
    ros_logger_->publishValue("/humanoid_controller/resetting_mpc_state_", resetting_mpc_state_);
    ros_logger_->publishValue("/humanoid_controller/transport_mode_state_", static_cast<double>(transport_mode_state_));
    ros_logger_->publishValue("/humanoid_controller/is_stance_mode_", static_cast<double>(is_stance_mode_));
    ros_logger_->publishValue("/humanoid_controller/fall_down_state_", fall_down_state_);

    // Publish a finite, physically stopped snapshot before any AMP->MPC commit.
    // A commanded stance alone never proves the body has stopped.
    bool amp_mpc_stationary = false;
    if (stateEstimate_ && contactForce_.size() > 8)
    {
      const auto torso = stateEstimate_->getTorsoState();
      const double min_force = centroidalModelInfo_.robotMass * 9.8 *
          RL_SWITCH_STATIONARY_FOOT_FORCE_WEIGHT_RATIO_DEFAULT;
      amp_mpc_stationary = torso.size() >= 12 && torso.allFinite() &&
          torso.segment<3>(6).norm() <= 0.05 && torso.segment<3>(9).norm() <= 0.05 &&
          stateEstimate_->isTorsoVelocityStable() &&
          std::isfinite(contactForce_(2)) && std::isfinite(contactForce_(8)) &&
          contactForce_(2) >= min_force && contactForce_(8) >= min_force;
    }
    controller_manager_->updateAmpMpcSafety(amp_mpc_stationary, current_time_);

    // 检查待触发的 MPC 切换（手臂归位后自动补触发）
    controller_manager_->tryPendingMpcSwitch();
    // VMP->AMP：保持VMP运行并用PD+重力补偿将手臂归零，完成后再切换
    controller_manager_->tryPendingVmpToAmpSwitch();

    // 同步MPC stance状态到RLControllerManager
    controller_manager_->setMpcStanceState(is_stance_mode_, current_gait_.name);
    controller_manager_->updateSwitchMotionState();
    controller_manager_->processPendingWalkingSwitchRequest();
    controller_manager_->processAutoControllerSwitch(is_torso_interpolation_active_ ||
                                                     is_rl_to_rl_interpolation_active_ || cmd_blend_.active() ||
                                                     mpc_to_amp_blend_pending_);

    // is_rl_controller_buffer_.updateFromBuffer();// 使用buffer中的值更新is_rl_controller_,避免多线程更新
    is_rl_controller_ = !controller_manager_->isBaseControllerActive();  //waao：判断当前是否为rl
    current_controller_ptr_ = controller_manager_->getCurrentController();
    tryApplyPendingExternalArmControllerMode();

    RLControllerType current_controller_type = controller_manager_->getCurrentControllerType();
    bool is_fall_stand_controller_active = current_controller_type == RLControllerType::FALL_STAND_CONTROLLER;
    // Both selected and outgoing policies can supply commands during a blend.
    if ((current_controller_ptr_ && current_controller_ptr_->requiresEmergencyStop()) ||
        (rl_to_rl_live_source_controller_ptr_ && rl_to_rl_live_source_controller_ptr_->requiresEmergencyStop()))
    {
      ROS_ERROR_THROTTLE(1.0, "[HumanoidController] RL policy fault, stopping robot");
      std_msgs::Bool stop_msg; stop_msg.data = true; stop_pub_.publish(stop_msg);
      return;
    }
    if (is_rl_controller_)// 针对倒地起身控制器这种可以主动退出的控制器
    {
      if (current_controller_ptr_->requestToExit())
      {
        if(current_controller_type==RLControllerType::DANCE_CONTROLLER)
        {
          ROS_INFO("[HumanoidController] Dance controller finished, switching to AMP walk controller");
          if (controller_manager_->switchController(RLControllerType::AMP_CONTROLLER))
          {
            current_controller_ptr_ = controller_manager_->getCurrentController();
            ROS_INFO("[HumanoidController] Successfully switched to AMP walk controller");
          }
          else
          {
            ROS_ERROR("[HumanoidController] Failed to switch to AMP walk controller");
          }
        }
        else if (is_fall_stand_controller_active)  // 倒地起身完成
        {
          if (controller_manager_->hasController(RLControllerType::AMP_CONTROLLER))
          {
            if (controller_manager_->switchController(RLControllerType::AMP_CONTROLLER))
            {
              current_controller_ptr_ = controller_manager_->getCurrentController();
              ROS_INFO("[HumanoidController] FallStand finished, switched to AMP controller");
              fall_down_state_ = FallStandState::STANDING;
            }
            else
            {
              ROS_ERROR("[HumanoidController] Failed to switch to AMP controller after FallStand");
            }
          }
          else
          {
            ROS_WARN_THROTTLE(5.0, "[HumanoidController] No AMP controller available, staying in FallStand");
          }
        }
        else if (current_controller_type == RLControllerType::AMP_CONTROLLER)
        {
          fall_down_state_ = FallStandState::FALL_DOWN;
          // AMP 倒地：有 FallStand 直切（跳过 MPC 中转，避免倒地瞬间撞 isTorsoVelocityStable 阻塞）。
          if (controller_manager_->hasController(RLControllerType::FALL_STAND_CONTROLLER))
          {
            ROS_WARN("[HumanoidController] AMP detected fall, switching to FallStand directly (skip MPC)");
            if (controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER))
            {
              current_controller_ptr_ = controller_manager_->getCurrentController();
              current_controller_ptr_->reset();
              mrtRosInterface_->pauseResumeMpcNode(true);
            }
            else
            {
              ROS_ERROR("[HumanoidController] Failed to switch to FallStand after AMP fall detection");
              std_msgs::Bool stop_msg;
              stop_msg.data = true;
              stop_pub_.publish(stop_msg);
              return;
            }
          }
          else
          {
            // 普通 MPC 切换门禁可能拒绝倒地状态，不能依赖 MPC 安全检查兜底。
            ROS_ERROR("[HumanoidController] AMP detected fall without FallStand, stopping robot");
            std_msgs::Bool stop_msg;
            stop_msg.data = true;
            stop_pub_.publish(stop_msg);
            return;
          }
        }
        else  // 其余 RL 控制器请求退出 → 切回 MPC，由 MPC safety check 分流
        {
          ROS_WARN("[HumanoidController] Current controller requests exit, switching to BASE controller");
          controller_manager_->switchToBaseController();
          fall_down_state_ = FallStandState::FALL_DOWN;
        }
      }
    }
    // is_rl_start模式：MPC初始化完成后直接切换到RL控制器（不需要MPC插值）
    if (is_rl_start_ && isPreUpdateComplete && !is_rl_controller_)
    {
      // 检查是否有有效的RL控制器
      if (current_controller_ != "mpc" && controller_manager_->switchController(current_controller_))
      {
        current_controller_ptr_ = controller_manager_->getCurrentController();
        is_rl_controller_ = last_is_rl_controller_ = true;
        is_rl_start_ = false;
        ROS_INFO("[HumanoidController] is_rl_start: MPC initialized, switched to RL controller: %s", current_controller_.c_str());
      }
    }
    // 是否直接切换到RL控制器（true：直接切换；false：通过MPC插值过渡）
    // 从当前RL控制器的配置文件中读取 use_interploate_from_mpc 参数
    bool derect_switch_to_rl = true;  // 默认直接切换到RL控制器
    if (is_rl_controller_ && current_controller_ptr_ != nullptr)
    {
      // 从当前控制器获取参数：use_interpolate_from_mpc = true 表示使用插值（derect_switch_to_rl = false）
      // use_interpolate_from_mpc = false 表示直接切换（derect_switch_to_rl = true）
      bool use_interpolate = current_controller_ptr_->getUseInterpolateFromMPC();
      derect_switch_to_rl = !use_interpolate;
    }
    if (!derect_switch_to_rl && !last_is_rl_controller_ && is_rl_controller_)  
    {
      // 进入 RL 前，先用 MPC 将躯干高度插值到 RL 默认高度
      inference_running_ = true;
      std::cout << "pause MPC" << std::endl;
      Eigen::VectorXd current_arm_pos = Eigen::VectorXd::Zero(armNumReal_);
      Eigen::VectorXd current_arm_vel = Eigen::VectorXd::Zero(armNumReal_);
      current_arm_pos = jointPosWBC_.segment(jointNumReal_+ waistNum_, armNumReal_);
      current_arm_vel = jointVelWBC_.segment(jointNumReal_+ waistNum_, armNumReal_);

      currentDefalutJointPosRL_ = current_controller_ptr_->getDefaultJointPos();  //waao：读取RL的defaultpos
      if (currentDefalutJointPosRL_.size() != jointNumReal_ + waistNum_ + armNumReal_ ||
          !currentDefalutJointPosRL_.allFinite())
      {
        ROS_ERROR("[Switch/MPC->RL] invalid default joint posture");
        haltArmCmdStream();
        std_msgs::Bool stop_msg;
        stop_msg.data = true;
        stop_pub_.publish(stop_msg);
        return;
      }
      defaultBaseHeightControl_ = current_controller_ptr_->getDefaultBaseHeightControl();
      std::cout << "last_controller_ptr->getName(): " << current_controller_ptr_->getName() << std::endl;
      std::cout << "New currentDefalutJointPosRL_: " << currentDefalutJointPosRL_.transpose() << std::endl;

      Eigen::VectorXd target_arm_pos = currentDefalutJointPosRL_.segment(jointNumReal_+ waistNum_, armNumReal_);
      Eigen::VectorXd target_arm_vel = Eigen::VectorXd::Zero(armNumReal_);

      // 初始化RL模式的手臂目标位置和速度（避免保留旧的外部控制值）
      desire_arm_q_ = currentDefalutJointPosRL_.segment(jointNumReal_ + waistNum_, armNumReal_);
      desire_arm_v_ = Eigen::VectorXd::Zero(armNumReal_);

      // 清理 kuavo_arm_traj 话题缓存（MPC->RL时也清理）
      // 避免RL模式下使用MPC遗留的外部控制数据
      arm_joint_trajectory_.pos = current_arm_pos;
      arm_joint_trajectory_.vel = current_arm_vel;
      arm_joint_trajectory_.tau = Eigen::VectorXd::Zero(armNumReal_);

      // 启动躯干插值，XY 基于当前双脚中心 + RL 控制器配置的 base X 偏移，Z 对齐 RL 默认高度
      // 使用已有的躯干插值系统，并覆盖目标高度为 RL 默认高度
      vector3_t feet_center = stateEstimate_->getFeetCenterPosition();
      // RL 控制器配置的站立时 base 在 x 方向相对于足端中心(0)的偏移（机器人前向）
      double base_x_offset = 0.0;
      if (current_controller_ptr_)
      {
        base_x_offset = current_controller_ptr_->getDefaultBaseXOffsetControl();
      }
      // 将机体前向的 X 偏移旋转到世界坐标系，并叠加到双脚中心位置
      const double yaw = currentObservation_.state(9);
      feet_center(0) += std::cos(yaw) * base_x_offset;
      feet_center(1) += std::sin(yaw) * base_x_offset;
      feet_center(2) = defaultBaseHeightControl_;
      vector6_t targetPose = vector6_t::Zero();
      targetPose.segment<3>(0) = feet_center;                  // xyz
      targetPose(3) = 0.0;                                     // roll
      targetPose(4) = 0.0;                      // pitch 维持与原逻辑一致
      targetPose(5) = currentObservation_.state(9);                     // yaw 维持与原逻辑一致
      // 躯干和手臂都从当前实测姿态开始过渡。
      stanceState_mrt_ = currentObservation_.state;
      stanceInput_mrt_ = initialInput2WBC_mrt_;
      if (!startMPCRLInterpolation(currentObservation_.time, targetPose, target_arm_pos))
        return;
      resetting_mpc_state_ = ResettingMpcState::RESET_BASE;

    }
    else if (last_is_rl_controller_ && !is_rl_controller_)  //waao:上一次RL
    {
      reset_mpc_ = true;
      inference_running_ = false;
      stanceState_mrt_ = currentObservation_.state;
      stanceInput_mrt_ = initialInput2WBC_mrt_;
      // 同时用估计器的左右脚法向力更新接触力段，使插值起点更贴近“当前脚载荷”
      // 约定：WBC 的 8 个 3D 接触点按 [左脚4点, 右脚4点] 排列；仅填充 Fz，Fx/Fy 置 0
      {
        const auto& info = centroidalModelInfo_;
        const int forceDim = static_cast<int>(3 * info.numThreeDofContacts);
        if (forceDim >= 24 && stanceInput_mrt_.size() >= forceDim && contactForce_.size() >= 9)
        {
          const double fz_left = std::max(0.0, static_cast<double>(contactForce_(2)));
          const double fz_right = std::max(0.0, static_cast<double>(contactForce_(8)));

          // 清零接触力段（只影响 WBC contactForce 软目标）
          stanceInput_mrt_.head(forceDim).setZero();

          // 左脚4个接触点：0..3
          for (int i = 0; i < 4; ++i)
          {
            stanceInput_mrt_(3 * i + 2) = fz_left / 4.0;
          }
          // 右脚4个接触点：4..7
          for (int i = 4; i < 8; ++i)
          {
            stanceInput_mrt_(3 * i + 2) = fz_right / 4.0;
          }
        }
      }
      // 清理 kuavo_arm_traj 话题缓存，避免使用旧数据
      // 重置为当前实际手臂位置，确保切换平滑
      vector_t current_arm_pos = jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
      vector_t current_arm_vel = jointVelWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
      arm_joint_trajectory_.pos = current_arm_pos;
      arm_joint_trajectory_.vel = current_arm_vel;
      arm_joint_trajectory_.tau = Eigen::VectorXd::Zero(armNumReal_);
      
      // resetKinematicsEstimation 内部已刷新 stanceState_mrt_，无需重复赋值。
      resetKinematicsEstimation();

      if (has_last_rl_joint_cmd_)
        cmd_blend_.start(currentObservation_.time, last_rl_joint_cmd_,
                         static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_), "RL->MPC");
      else
        ROS_WARN("[Switch/RL->MPC] skip: no cached last_rl_joint_cmd");
    }
    // AMP/RL 不发布 /imu_data 和 /kinematic_data，EKF 会按上次角速度空转。
    ekf_filter_processing_desired_ = !is_rl_controller_;
    syncEkfFilterProcessing();
    // last_is_rl_controller_ = is_rl_controller_;

    //waao
    const std::string active_rl_controller_name = controller_manager_->getCurrentControllerName();
    const auto member_blend = is_rl_controller_ && current_controller_ptr_
        ? current_controller_ptr_->takeSwitchBlendPair() : RLControllerBase::SwitchBlendPair{};
    bool is_rl_to_rl_switch = member_blend.valid || (last_is_rl_controller_ && is_rl_controller_ &&
                                    !last_rl_controller_name_.empty() &&
                                    !active_rl_controller_name.empty() &&
                                    last_rl_controller_name_ != active_rl_controller_name);
    RLControllerBase* last_rl_controller = member_blend.valid ? member_blend.source
                                                           : controller_manager_->getLastController();
    const std::string blend_source_name = member_blend.valid ? member_blend.source_name : last_rl_controller_name_;
    const std::string blend_target_name = member_blend.valid ? member_blend.target_name : active_rl_controller_name;
    if (member_blend.valid)
    {
      rl_to_rl_blend_owner_ = current_controller_ptr_;
      rl_to_rl_skip_velocity_dip_for_pair_ = member_blend.skip_velocity_dip;
    }

    kuavo_msgs::jointCmd jointCmdMsg;
    jointCmdMsg.header.stamp = time;
    bool publish_arm_from_stream = false;
    
    mrtRosInterface_->setCurrentObservation(currentObservation_);

    // 处理搬运 LOCK 命令（主循环，避免 service 线程异步操作 MPC/WBC）
    if (transport_lock_pending_.load())
    {
      transport_lock_pending_ = false;
      mrtRosInterface_->pauseResumeMpcNode(true);
      transport_mode_state_ = TRANSPORT_ACTIVE;
      ROS_INFO("[HumanoidController] Transport mode ACTIVE (joints locked)");
    }
    // HAND_OVER 退出：先对齐当前状态再插值，避免 yaw 回弹到搬运进入时的陈旧值。
    if (transport_reset_mpc_pending_.load())
    {
      transport_reset_mpc_pending_ = false;
      resetKinematicsEstimation();
      ROS_INFO("[HumanoidController] Transport HAND_OVER: reset kinematics (aligned to current state)");
    }

    // MPC+WBC / RL / 搬运 三种控制流门控
    // transport_flow: ACTIVE(CSP锁死) 或 FALL_DOWN 标志 → 阻断 MPC/WBC/RL
    const bool transport_flow = (transport_mode_state_ == TRANSPORT_ACTIVE ||
                                 transport_handoff_to_fallstand_.load());
    bool mpc_flow = !is_rl_controller_ && !transport_flow;
    if (!derect_switch_to_rl)
    {
      mpc_flow = ((!is_rl_controller_) || is_torso_interpolation_active_) && !transport_flow;
    }
    if (mpc_flow && !is_fall_stand_controller_active)  //MPC控制器
    {
      is_mpc_controller_ = true;

      if (reset_mpc_) // 重置mpc
      {
        // Safety check, if failed, stop the controller
        if (!safetyChecker_->check(currentObservation_, vector_t::Zero(currentObservation_.state.size()), vector_t::Zero(currentObservation_.input.size())))
        {
          ROS_ERROR_STREAM("[humanoid Controller] Safety check failed!");
          haltArmCmdStream();
          fall_down_state_ = FallStandState::FALL_DOWN;
          
          // 检查控制器列表是否存在倒地起身控制器，自动切换过去
          if (controller_manager_ && has_fall_stand_controller_)
          {
            std::cout << "[humanoid Controller]fall down detected, switch to fall down controller" << std::endl;
            controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER);
            current_controller_ptr_ = controller_manager_->getCurrentController();
            current_controller_ptr_->reset();
            mrtRosInterface_->pauseResumeMpcNode(true);
            return;
          }
          ROS_ERROR_STREAM("[humanoid Controller] No Fall Stand Controller, stopping all controllers.");
          ROS_ERROR_STREAM("[stop_robot_debug] publishing /stop_robot from humanoidController::update fall-down branch (stance/posDes section)"); //waao
          std_msgs::Bool stop_msg;
          stop_msg.data = true;
          stop_pub_.publish(stop_msg);
          usleep(100000);
          return;
        }

        mrtRosInterface_->pauseResumeMpcNode(false);
        // Trigger MRT callbacks
        mrtRosInterface_->spinMRT();
        currentObservation_.input.setZero(HumanoidInterface_->getCentroidalModelInfo().inputDim);      
        auto target_trajectories = TargetTrajectories({currentObservation_.time}, {currentObservation_.state}, {currentObservation_.input});
        mrtRosInterface_->resetMpcNode(target_trajectories);
        // 修复：滤波器重置为当前实际手臂位置，避免跳变
        vector_t current_arm_pos = jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
        vector_t current_arm_vel = jointVelWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
        arm_joint_pos_filter_.reset(current_arm_pos);
        arm_joint_vel_filter_.reset(current_arm_vel);

        reset_mpc_ = false;
        standupTime_ = currentObservation_.time;

        std::cout << "resetting_mpc_ and initialPolicyReceived, switching to RESET_BASE" << std::endl;
        resetting_mpc_state_ = ResettingMpcState::RESET_BASE;
        
        // RL->MPC：插值目标对齐 MPC 站立参考（当前 xy + 默认 z/pitch），
        // 勿用双脚中心 xy，否则过渡期会前移到足端中心、进 NORMAL 后又被 MPC 拉回
        vector3_t targetTorsoPos = currentObservation_.state.segment<3>(6);
        targetTorsoPos(2) = default_state_[8];
        vector6_t targetTorsoPose = vector6_t::Zero();
        targetTorsoPose.segment<3>(0) = targetTorsoPos;
        targetTorsoPose(3) = 0.0;
        targetTorsoPose(4) = default_state_(10);
        targetTorsoPose(5) = stanceState_mrt_(9);
        
        // 手臂目标与当前选定的整机控制器一致。
        vector_t target_arm_pos = defalutArmPosMPC_;
        if (is_rl_controller_)
        {
          target_arm_pos = currentDefalutJointPosRL_.segment(jointNumReal_+ waistNum_, armNumReal_);
        }

        // Pose references start on the same tick as the full-body command
        // handover. Waiting for cmd_blend_ first made the arms start later.
        if (!startMPCRLInterpolation(currentObservation_.time, targetTorsoPose, target_arm_pos))
          return;
      }
      // kuavo_msgs::sensorsData msg = sensors_data_buffer_ptr_->getNextData();
      // // kuavo_msgs::sensorsData msg = sensors_data_buffer_ptr_->getData(ros::Time::now().toSec());
      // applySensorsData(msg);
      // State Estimate
      ros::Duration period = ros::Duration(dt_);

      auto& info = centroidalModelInfo_;
      auto& infoWBC = centroidalModelInfoWBC_;

      vector_t optimizedState_mrt, optimizedInput_mrt;
      bool is_mpc_updated = false;
      {// update mpc policy
        // Only use halfup_body doesn't work well.
        if (!only_half_up_body_) {
          // Update the current state of the system
          // mrtRosInterface_->setCurrentObservation(currentObservation_);
          
          // Trigger MRT callbacks
          mrtRosInterface_->spinMRT();
          // Update the policy if a new on was received
          {
            const bool seat_use_frozen = sitControlManager_ &&
                (sitControlManager_->isPolicyFrozen() || sitControlManager_->shouldHoldFrozenMpcReference());
            optimizedState_mrt = stanceState_mrt_;
            optimizedInput_mrt = stanceInput_mrt_;
            plannedMode_ = ModeNumber::SS;
            if (resetting_mpc_state_ == ResettingMpcState::RESET_BASE)
            {// 插值阶段
              updateMPCRLInterpolation(currentObservation_.time);
              if (!is_torso_interpolation_active_)
              {
                // 搬运插值完成 → READY（保持 RESET_BASE，继续喂搬运姿态给 MPC）
                if (transport_mode_state_ == TRANSPORT_INTERPOLATING)
                {
                  transport_mode_state_ = TRANSPORT_READY;
                  ROS_INFO("[HumanoidController] Transport mode READY (posture reached, joints unlocked)");
                }
                else if (transport_mode_state_ != TRANSPORT_READY)
                {
                  // MPC→RL 插值结束即交接。RL→MPC 先用当前测量状态重置 MPC，
                  // 新策略到达前继续留在 RESET_BASE，避免用切换起点的旧策略进常规 WBC。
                  const bool handoff_ready = is_rl_controller_ ||
                                             finishRlToMpcInterpolation(currentObservation_.time);
                  if (handoff_ready)
                  {
                    if (!is_rl_controller_)
                      standupTime_ = currentObservation_.time;
                    finish_posture_interpolation_after_frame = true;
                    // Align the filters with the endpoint while retaining
                    // RESET_BASE until this complete WBC frame is published.
                    const vector_t& handoff_arm = mpc_handoff_measured_arm_.size() == armNumReal_
                                                      ? mpc_handoff_measured_arm_
                                                      : arm_interpolation_result_;
                    arm_joint_pos_filter_.reset(handoff_arm);
                    arm_joint_vel_filter_.reset(Eigen::VectorXd::Zero(armNumReal_));
                  }
                }
              }
            }
            if (mrtRosInterface_->updatePolicy())
            {
              is_mpc_updated = true;
              sitControlManager_->notifyMpcPolicyUpdated();
              auto &policy = mrtRosInterface_->getPolicy();
              auto &state_trajectory = policy.stateTrajectory_;
              auto &command = mrtRosInterface_->getCommand();
              mpc_current_target_trajectories_ = command.mpcTargetTrajectories_;
              // checkMpcPullUp(currentObservation_.time, currentObservation_.state, command.mpcTargetTrajectories_);
              // trajectory_publisher_->publishTrajectory(state_trajectory);
              // TargetTrajectories target_trajectories(policy.timeTrajectory_, policy.stateTrajectory_, policy.inputTrajectory_);
              // publishFeetTrajectory(target_trajectories);
              double height_tol = 0.002;
              auto& check_state_traj = mpc_current_target_trajectories_.stateTrajectory;
              // 鲁班检查是否是摇杆上下拉起
              if (is_roban_ && check_state_traj.size() >= 1 && check_state_traj.front().size() > 8 && check_state_traj.back().size() > 8)
              {
                double first_height = check_state_traj.front()(8);
                double last_height = check_state_traj.back()(8);
                condition_pull_up_mpc_height_ = (std::abs(first_height - default_state_[8]) < height_tol &&
                                        std::abs(last_height - default_state_[8]) < height_tol);
              }
              else
                condition_pull_up_mpc_height_ = true; 
            }
            
            
            if (resetting_mpc_state_ != ResettingMpcState::NORMAL)
            {
              optimizedState_mrt.segment<6>(6) = torso_interpolation_result_;
              optimizedState_mrt.segment(12, jointNumReal_+ waistNum_) = leg_interpolation_result_.head(jointNumReal_+ waistNum_);
              if (synchronize_mpc_rl_posture_)
                centroidal_model::getJointVelocities(optimizedInput_mrt, info).head(jointNumReal_ + waistNum_) =
                    joint_interpolation_velocity_.head(jointNumReal_ + waistNum_);
              plannedMode_ = ModeNumber::SS;

            }else if (seat_use_frozen)
            {
              optimizedState_mrt = sitControlManager_->frozenMpcState();
              optimizedInput_mrt = sitControlManager_->frozenMpcInput();
              plannedMode_ = sitControlManager_->frozenMpcMode();
            }
            else if (mrtRosInterface_->isPolicyUpdated())
            {
              mrtRosInterface_->evaluatePolicy(currentObservation_.time, currentObservation_.state, optimizedState_mrt,
                                              optimizedInput_mrt, plannedMode_);
            }
          }
        }
      }
      // std::cout << "optimizedState_mrt:" << optimizedState_mrt.transpose() << " \noptimizedInput_mrt:" << optimizedInput_mrt.transpose() << " plannedMode_:" << plannedMode_ << std::endl;
      ros_logger_->publishVector("/humanoid_controller/optimizedState_mrt_origin", optimizedState_mrt);
      ros_logger_->publishVector("/humanoid_controller/optimizedInput_mrt_origin", optimizedInput_mrt);

      bool enable_mpc{true};
      {
        std::lock_guard<std::mutex> lk(disable_mpc_srv_mtx_);
        enable_mpc = !disable_mpc_;
      }

      wbc_->setPullUpState(isPullUp_);
      if (setPullUpState_)
      {
        pull_up_status_ = optimizedState_mrt;
        setPullUpState_ = false;
      }
      if (wbc_only_ || only_half_up_body_)
      {
        optimizedState_mrt = initial_status_;
        optimizedInput_mrt = intail_input_;
      }
      else if (isPullUp_)
      {
        optimizedState_mrt = pull_up_status_;
        optimizedInput_mrt = intail_input_;
        plannedMode_ = ModeNumber::SS;
      }
      else if (!enable_mpc)
      {
        optimizedState_mrt = cur_status_;
        optimizedInput_mrt = cur_input_;
        plannedMode_ = ModeNumber::SS;
      }
      else
      {
        cur_status_ = optimizedState_mrt;
        cur_input_ = optimizedInput_mrt;
      }

      if (sitControlManager_)
        sitControlManager_->tickFrame(currentObservation_.time, currentObservation_.state, cur_input_, plannedMode_);

      const auto seat = sitControlManager_ ? sitControlManager_->policy() : humanoid_controller::SitControlManager::SeatPolicy{};
      if (is_simplified_model_)
      {
        // 躯干和腿部target
        optimizedState2WBC_mrt_.head(info.stateDim) = optimizedState_mrt;
        optimizedInput2WBC_mrt_.head(info.inputDim) = optimizedInput_mrt;
        if (!seat.wbc_bypass)
        {
          optimizedState2WBC_mrt_.tail(armNumReal_).setZero();
          optimizedInput2WBC_mrt_.tail(armNumReal_).setZero();

          // 手臂target前半部分
          for (int i = 0; i < 2; i++)
          {
            optimizedState2WBC_mrt_.tail(armNumReal_).segment(i * armDofReal_, armDofMPC_) =
                optimizedState_mrt.tail(armNum_).segment(i * armDofMPC_, armDofMPC_);
            optimizedInput2WBC_mrt_.tail(armNumReal_).segment(i * armDofReal_, armDofMPC_) =
                optimizedInput_mrt.tail(armNum_).segment(i * armDofMPC_, armDofMPC_);
          }

          // 手臂target后半部分，从arm_joint_trajectory_获取
          auto target_arm_pos = currentArmTargetTrajectories_.getDesiredState(currentObservation_.time);
          if (target_arm_pos.size() == armNumReal_)
          {
            for (int i = 0; i < 2; i++)
            {
              if (only_half_up_body_)
              {
                optimizedState2WBC_mrt_.tail(armNumReal_).segment(i * armDofReal_, armDofReal_) =
                    target_arm_pos.segment(i * armDofReal_, armDofDiff_);
              }
              else
              {
                optimizedState2WBC_mrt_.tail(armNumReal_).segment(i * armDofReal_ + armDofMPC_, armDofDiff_) =
                    target_arm_pos.segment(i * armDofReal_ + armDofMPC_, armDofDiff_);
              }
            }
          }
        }
      }
      else
      {
        optimizedState2WBC_mrt_ = optimizedState_mrt;
        optimizedInput2WBC_mrt_ = optimizedInput_mrt;
        
      }
      currentObservation_.input = optimizedInput_mrt;// 传什么值都一样, MPC不使用obs.input
      
       
      // *************************** arm joint trajectory **********************************
      // P3 座椅偏置：臂参考由 SitControlManager 独占，禁止外部轨迹/滤波改写 WBC 状态
      if (!seat.wbc_bypass)
      {
      if(use_mm_arm_joint_trajectory_)
      {
        // TODO: feedback in planner
        // auto arm_pos = currentObservation_.state.tail(armNum_); 
        // optimizedInput2WBC_mrt_.tail(armNum_) = 0.05 * (arm_joint_trajectory_.pos - arm_pos)/dt_;
        // optimizedState2WBC_mrt_.tail(armNum_) = arm_pos + optimizedInput2WBC_mrt_.tail(armNum_) * dt_;
        if (only_half_up_body_) 
        {
            optimizedState2WBC_mrt_.segment<7>(24) = mm_arm_joint_trajectory_.pos.segment<7>(0);
            optimizedState2WBC_mrt_.segment<7>(24+7) = mm_arm_joint_trajectory_.pos.segment<7>(7);
        }
        else if (mpcArmControlMode_desired_ == ArmControlMode::EXTERN_CONTROL && mpcArmControlMode_ == ArmControlMode::EXTERN_CONTROL){// 只有外部控制模式才直接使用关节target
            // 位置、速度
            optimizedState2WBC_mrt_.tail(armNumReal_) = mm_arm_joint_trajectory_.pos;
        }
      }
      const bool interpolator_path =
          use_ros_arm_joint_trajectory_ &&
          resetting_mpc_state_ == ResettingMpcState::NORMAL &&
          mpcArmControlMode_desired_ == ArmControlMode::EXTERN_CONTROL &&
          mpcArmControlMode_ == ArmControlMode::EXTERN_CONTROL &&
          ultra_fast_mode_ == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode;
      // 只在插补路径下降沿交接：1→2 等待 EXTERN 时 interpolator_path 也是 false，
      // 若在那里 seed/hold 会把上一轮 mode2 的指令灌进 joint_cmd。
      if (!interpolator_path)
      {
        // 停掉独立指令流，并把最后实际下发的 q/v 记下来再交接，避免用 WBC 旧快照把手臂拉回去。
        disarmArmCmdStream();
      }
      const bool hold_last_interp_cmd =
          was_interpolator_path_ && !interpolator_path &&
          last_wbc_arm_cmd_q_.size() == armNumReal_;
      if (was_interpolator_path_ && !interpolator_path)
      {
        seedArmCommandFiltersFromCurrentCmd();
      }
      was_interpolator_path_ = interpolator_path;

      if (hold_last_interp_cmd)
      {
        // 退出插补的当拍继续发上一拍指令，避免 filter.update(MPC 复位姿态) 漏出一帧跳变。
        optimizedState2WBC_mrt_.tail(armNumReal_) = last_wbc_arm_cmd_q_;
        if (last_wbc_arm_cmd_v_.size() == armNumReal_)
        {
          optimizedInput2WBC_mrt_.tail(armNumReal_) = last_wbc_arm_cmd_v_;
        }
        else
        {
          optimizedInput2WBC_mrt_.tail(armNumReal_).setZero();
        }
      }
      else if (use_ros_arm_joint_trajectory_ && resetting_mpc_state_ == ResettingMpcState::NORMAL)
      {
        if (mpcArmControlMode_desired_ == ArmControlMode::EXTERN_CONTROL && mpcArmControlMode_ == ArmControlMode::EXTERN_CONTROL)
        {
          if(ultra_fast_mode_ == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode)
          {
            // 增量 ultra-fast：q/v 都走插补器。积分在 2ms 指令线程里进行，这里只取最近一次输出。
            vector_t interp_q;
            vector_t interp_v;
            if (enable_arm_traj_interpolator_ &&
                loadArmCmdStreamForWbc(time, interp_q, interp_v))
            {
              optimizedState2WBC_mrt_.tail(armNumReal_) = interp_q;
              optimizedInput2WBC_mrt_.tail(armNumReal_) = interp_v;
              publish_arm_from_stream = true;
            }
            else
            {
              optimizedState2WBC_mrt_.tail(armNumReal_) = arm_joint_trajectory_.pos;
              optimizedInput2WBC_mrt_.tail(armNumReal_) = arm_joint_trajectory_.vel;
            }
            last_wbc_arm_cmd_q_ = optimizedState2WBC_mrt_.tail(armNumReal_);
            last_wbc_arm_cmd_v_ = optimizedInput2WBC_mrt_.tail(armNumReal_);
          }
          else
          {
            resetArmTrajInterpolator();
            // 普通绝对式轨迹的位置和规划速度分别经过同参数低通。速度必须使用
            // 上游轨迹给出的参考，不能在控制线程中按实际周期对位置做差分；周期
            // 抖动会被差分放大成发送给手臂驱动的速度前馈波动。
            const vector_t filtered_pos = arm_joint_pos_filter_.update(arm_joint_trajectory_.pos);
            optimizedState2WBC_mrt_.tail(armNumReal_) = filtered_pos;

            vector_t target_vel = vector_t::Zero(armNumReal_);
            if (arm_joint_trajectory_.vel.size() == armNumReal_ &&
                arm_joint_trajectory_.vel.allFinite())
            {
              target_vel = arm_joint_trajectory_.vel;

              // 上游速度只作为前馈使用，仍需受硬件逐关节速度上限约束。配置缺失
              // 时采用手臂插值速度上限，避免异常轨迹把速度尖峰直接送到驱动。
              const auto& velocity_limits = kuavo_settings_.hardware_settings.joint_velocity_limits;
              const size_t arm_start = static_cast<size_t>(jointNumReal_ + waistNum_);
              const double fallback_limit = std::max(0.0, arm_interpolation_max_velocity_);
              for (int i = 0; i < armNumReal_; ++i)
              {
                double limit = fallback_limit;
                const size_t limit_index = arm_start + static_cast<size_t>(i);
                if (limit_index < velocity_limits.size() &&
                    std::isfinite(velocity_limits[limit_index]) &&
                    velocity_limits[limit_index] > 0.0)
                {
                  limit = velocity_limits[limit_index];
                }
                target_vel(i) = limit > 0.0
                                    ? std::clamp(target_vel(i), -limit, limit)
                                    : 0.0;
              }
            }

            optimizedInput2WBC_mrt_.tail(armNumReal_) =
                arm_joint_vel_filter_.update(target_vel);
          }
        }
        else if(only_half_up_body_ && mpcArmControlMode_desired_ == ArmControlMode::EXTERN_CONTROL)
        {
          resetArmTrajInterpolator();
          optimizedState2WBC_mrt_.segment<7>(24) = arm_joint_trajectory_.pos.segment<7>(0);
          optimizedState2WBC_mrt_.segment<7>(24+7) = arm_joint_trajectory_.pos.segment<7>(7);
          optimizedState2WBC_mrt_.tail(armNumReal_) = arm_joint_pos_filter_.update(optimizedState2WBC_mrt_.tail(armNumReal_));
          optimizedInput2WBC_mrt_.tail(armNumReal_) = arm_joint_vel_filter_.update(optimizedInput2WBC_mrt_.tail(armNumReal_));
        }
        else
        {
          resetArmTrajInterpolator();
          // use filter output
          optimizedState2WBC_mrt_.tail(armNumReal_) = arm_joint_pos_filter_.update(optimizedState2WBC_mrt_.tail(armNumReal_));
          optimizedInput2WBC_mrt_.tail(armNumReal_) = arm_joint_vel_filter_.update(optimizedInput2WBC_mrt_.tail(armNumReal_));
        }

      }
      else
      {
        resetArmTrajInterpolator();
        if (resetting_mpc_state_ != ResettingMpcState::NORMAL)
        {
          optimizedState2WBC_mrt_.tail(armNumReal_) = arm_interpolation_result_;
          if (synchronize_mpc_rl_posture_)
            optimizedInput2WBC_mrt_.tail(armNumReal_) = joint_interpolation_velocity_.tail(armNumReal_);
          else
            optimizedInput2WBC_mrt_.tail(armNumReal_).setZero();
        }
        else
        {
          optimizedState2WBC_mrt_.tail(armNumReal_) = arm_joint_pos_filter_.update(optimizedState2WBC_mrt_.tail(armNumReal_));
          optimizedInput2WBC_mrt_.tail(armNumReal_) = arm_joint_vel_filter_.update(optimizedInput2WBC_mrt_.tail(armNumReal_));
        }
      }

      }  // !seat.wbc_bypass
      else
      {
        resetArmTrajInterpolator();
      }

      // *************************** arm joint trajectory **********************************

      // optimizedInput2WBC_mrt_.segment(optimizedInput_mrt.size() - info.actuatedDofNum, jointNum_) = mrt_joint_vel_filter_.update(optimizedInput_mrt.segment(optimizedInput_mrt.size() - info.actuatedDofNum, jointNum_));
      // ros_logger_->publishVector("/humanoid_controller/optimizedInput_mrt_filtered", optimizedInput2WBC_mrt_);
      
      // // use ik output 
      // vector_t filtered_arm_pose = arm_joint_pos_filter_.update(arm_joint_trajectory_.pos);
      // optimizedState2WBC_mrt_.tail(armNum_) = filtered_arm_pose;
      // vector_t filter_input_vel = (filtered_arm_pose- arm_joint_pos_cmd_prev_)/dt_;
      // optimizedInput2WBC_mrt_.tail(armNum_) = arm_joint_vel_filter_.update(filter_input_vel);
      // arm_joint_pos_cmd_prev_ = filtered_arm_pose;
    
    
      // for(int i=0;i<info.actuatedDofNum;i++)
      // {
      //   optimizedState2WBC_mrt_(12+i) = std::max(joint_state_limit_(i, 0), std::min(optimizedState2WBC_mrt_[12+i], joint_state_limit_(i, 1)));
      // }
      
      optimized_mode_ = plannedMode_;
      // currentObservation_.input.tail(info.actuatedDofNum) = measuredRbdState_.tail(info.actuatedDofNum);

      // Whole body control
      // wbc_->setStanceMode(currentObservation_.mode == ModeNumber::SS);

      auto contactFlag_ = modeNumber2StanceLeg(currentObservation_.mode);
      bool lf_contact = std::any_of(contactFlag_.begin(), contactFlag_.begin() + 4, [](int flag)
                                    { return flag; });
      bool rf_contact = std::any_of(contactFlag_.begin() + 4, contactFlag_.end(), [](int flag)
                                    { return flag; });
      if (seat.offset_running)
      {
        sitDownWbc_->setStanceMode(true);
      }
      else if (seat.active)
      {
        wbc_->setStanceMode(true);
      }
      else if (lf_contact && rf_contact)
      {
        wbc_->setStanceMode(true);
      }
      else
      {
        wbc_->setStanceMode(false);
      }
      wbcTimer_.startTimer();
      for(int i=0;i<infoWBC.numThreeDofContacts;i++)
      {
        ros_logger_->publishVector("/humanoid_controller/optimizedInput_mrt/force_" + std::to_string(i+1), optimizedInput2WBC_mrt_.segment(3 * i, 3));
      }
      if (info.numSixDofContacts > 0)
      {
        Eigen::Matrix3d R_ws = ocs2::getRotationMatrixFromZyxEulerAngles(Eigen::Vector3d(optimizedState2WBC_mrt_(9), 0, 0));
        Eigen::VectorXd hand_wrench_cmd_tmp = hand_wrench_cmd_;
        hand_wrench_cmd_tmp.segment<3>(0) = R_ws * hand_wrench_cmd_.segment<3>(0);
        hand_wrench_cmd_tmp.segment<3>(6) = R_ws * hand_wrench_cmd_.segment<3>(6);
        optimizedInput2WBC_mrt_.segment(3 * info.numThreeDofContacts, hand_wrench_cmd_.size()) = hand_wrench_cmd_tmp;
        for(int i=0;i<info.numSixDofContacts;i++)
        {
          Eigen::VectorXd wrench = optimizedInput2WBC_mrt_.segment(3 * info.numThreeDofContacts + 6 * i, 6);
          ros_logger_->publishVector("/humanoid_controller/optimizedInput_mrt/wrench_" + std::to_string(i+1), wrench);
          visualizeWrench(wrench, i==0);
        }
      }
      
      ros_logger_->publishValue("/humanoid_controller/optimized_mode", static_cast<double>(optimized_mode_));

      ros_logger_->publishVector("/humanoid_controller/optimizedState_wbc_mrt_origin", optimizedState2WBC_mrt_);
      ros_logger_->publishVector("/humanoid_controller/optimizedInput_wbc_mrt_origin", optimizedInput2WBC_mrt_);
      // *************************** WBC **********************************

      bool enable_wbc{true};
      {
        std::lock_guard<std::mutex> lk(disable_wbc_srv_mtx_);
        enable_wbc = !disable_wbc_;
      }

      publishWbcArmEndEffectorPose();

      // std::chrono::time_point<std::chrono::high_resolution_clock> t4;
      if (enable_wbc)
      {
        bool seat_skip_wbc = false;
        bool seat_offset_running = false;
        humanoid_controller::SitControlManager::SeatJointTargets seat_cmd_targets;
        static bool seat_arm_hw_seeded = false;
        if (!seat.active) {
          seat_arm_hw_seeded = false;
          seat_offset_centroidal_plan_ready_ = false;
        }
        if (seat.active)
        {
          if (!seat_arm_hw_seeded && armNumReal_ > 0)
          {
            sitControlManager_->seedArmBaselineFromHardware(
                output_pos_.segment(jointNumReal_ + waistNum_, armNumReal_));
            seat_arm_hw_seeded = true;
          }
          if (sitControlManager_->isSeatOffsetRunning() && !seat_offset_centroidal_plan_ready_)
          {
            seat_offset_centroidal_start_wbc_ = optimizedState2WBC_mrt_.head(infoWBC.stateDim);
            const auto end_targets = sitControlManager_->offsetTargetsAt(1.0);
            seat_offset_centroidal_end_wbc_ =
                computeSeatOffsetCentroidalEnd(end_targets, seat_offset_centroidal_start_wbc_);
            seat_offset_centroidal_plan_ready_ = true;
            const double com_z0 = seat_offset_centroidal_start_wbc_.size() > 8 ? seat_offset_centroidal_start_wbc_(8) : 0.0;
            const double com_z1 = seat_offset_centroidal_end_wbc_.size() > 8 ? seat_offset_centroidal_end_wbc_(8) : 0.0;
            ROS_INFO("[humanoidController] P3 centroidal plan: com_z %.4f -> %.4f (flat feet end).", com_z0, com_z1);
          }
          auto joint_q = centroidal_model::getJointAngles(optimizedState2WBC_mrt_, infoWBC);
          auto joint_v = centroidal_model::getJointVelocities(optimizedInput2WBC_mrt_, infoWBC);
          const auto seat_step = sitControlManager_->stepSeatOffset(period.toSec(), joint_q, joint_v, output_pos_,
                                                                    output_vel_, output_tau_, jointNumReal_, waistNum_,
                                                                    armNumReal_);
          seat_skip_wbc = seat_step.skip_wbc;
          seat_offset_running = seat_step.running;
          seat_cmd_targets = seat_step.targets;
          if (seat_offset_running && seat_step.targets.valid)
            recomputeOptimizedState2WbcWithSeatTargets(seat_step.targets);
          if (seat_step.active) {
            ros_logger_->publishValue("/seat/alpha", sitControlManager_->getOffsetAlpha());
            ros_logger_->publishValue("/seat/leg_action_alpha", sitControlManager_->getLegActionAlpha());
            ros_logger_->publishValue("/seat_control_phase", static_cast<double>(sitControlManager_->getPhase()));
          }
        }

        if (seat_skip_wbc)
        {
          wbcTimer_.endTimer();
          wbc_ran_this_frame_ = true;
        }
        else
        {
          static vector_t x;
          WbcBase* solved_wbc = wbc_.get();

          if (resetting_mpc_state_ != ResettingMpcState::NORMAL || is_torso_interpolation_active_)
          {
            x = standUpWbc_->update(optimizedState2WBC_mrt_, optimizedInput2WBC_mrt_, measuredRbdStateReal_,
                                    ModeNumber::SS, period.toSec(), false);
            solved_wbc = standUpWbc_.get();
          }
          else if (seat_offset_running)
          {
            x = sitDownWbc_->update(optimizedState2WBC_mrt_, optimizedInput2WBC_mrt_, measuredRbdStateReal_,
                                     ModeNumber::SS, period.toSec(), false);
            solved_wbc = sitDownWbc_.get();
          }
          else
          {
            x = wbc_->update(optimizedState2WBC_mrt_, optimizedInput2WBC_mrt_, measuredRbdStateReal_, plannedMode_,
                              period.toSec(), is_mpc_updated);
          }

          const int actuated_dof = infoWBC.actuatedDofNum;
          const int contact_force_dim = static_cast<int>(wbc_->getContactForceSize());
          const bool wbc_shape_ok = actuated_dof > 0 && contact_force_dim > 0 &&
                                    x.size() == 6 + actuated_dof + contact_force_dim + actuated_dof;
          const bool qp_failed = solved_wbc == nullptr || !solved_wbc->lastSolveOk();
          vector_t torque;
          vector_t wbc_planned_joint_acc;
          vector_t wbc_planned_body_acc = vector_t::Zero(6);
          vector_t wbc_planned_contact_force;
          if (wbc_shape_ok)
          {
            torque = x.tail(actuated_dof);
            wbc_planned_joint_acc = x.segment(6, actuated_dof);
            wbc_planned_body_acc = x.head(6);
            wbc_planned_contact_force = x.segment(6 + actuated_dof, contact_force_dim);
          }
          if (wbc_shape_ok)
          {
            ros_logger_->publishVector("/humanoid_controller/torque", torque);
            ros_logger_->publishVector("/humanoid_controller/wbc_planned_joint_acc", wbc_planned_joint_acc);
            ros_logger_->publishVector("/humanoid_controller/wbc_planned_body_acc/linear", wbc_planned_body_acc.head<3>());
            ros_logger_->publishVector("/humanoid_controller/wbc_planned_body_acc/angular", wbc_planned_body_acc.tail<3>());
            if (contact_force_dim >= 24)
            {
              ros_logger_->publishVector("/humanoid_controller/wbc_planned_contact_force/left_foot",
                                          wbc_planned_contact_force.head<12>());
              ros_logger_->publishVector("/humanoid_controller/wbc_planned_contact_force/right_foot",
                                          wbc_planned_contact_force.tail<12>());
            }
          }

          vector_t posDes = centroidal_model::getJointAngles(optimizedState2WBC_mrt_, infoWBC);
          vector_t velDes = centroidal_model::getJointVelocities(optimizedInput2WBC_mrt_, infoWBC);

          scalar_t dt = period.toSec();
          const bool acc_unusable = !wbc_shape_ok || !wbc_planned_joint_acc.allFinite() || !torque.allFinite() ||
                                    wbc_planned_joint_acc.array().abs().maxCoeff() > 2000.0;
          // QP 失败、解非有限或加速度超限时，等关节指令组完再换成上一拍真正发出的 q/v/tau。
          // output_* 初始化是 0，RL 也不更新它，不能把它当成上一拍。
          const bool discard_wbc_solution = qp_failed || acc_unusable;
          if (discard_wbc_solution)
          {
            hold_last_published_joint_cmd = true;
            ROS_WARN_STREAM_THROTTLE(0.2, "discard WBC solution, hold last published joint command. qp_failed="
                                              << qp_failed << " shape_ok=" << wbc_shape_ok);
            if (wbc_shape_ok)
              std::cerr << "wbc_planned_joint_acc: " << wbc_planned_joint_acc.transpose() << std::endl;
          }
          else
          {
            // P3 座椅偏置：关节参考已由 SitControlManager 写入 optimizedState，勿再对 WBC 关节加速度积分叠加
            if (!seat_offset_running)
            {
              posDes = posDes + 0.5 * wbc_planned_joint_acc * dt * dt;
              velDes = velDes + wbc_planned_joint_acc * dt;
              if (ultra_fast_mode_ == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode &&
                  armNumReal_ > 0 && posDes.size() >= armNumReal_ && velDes.size() >= armNumReal_)
              {
                const vector_t armPosKeep =
                    centroidal_model::getJointAngles(optimizedState2WBC_mrt_, infoWBC).tail(armNumReal_);
                const vector_t armVelKeep =
                    centroidal_model::getJointVelocities(optimizedInput2WBC_mrt_, infoWBC).tail(armNumReal_);
                posDes.tail(armNumReal_) = armPosKeep;
                velDes.tail(armNumReal_) = armVelKeep;
              }
            }
            output_pos_ = posDes;
            output_vel_ = velDes;
            output_tau_ = torque;
          }

          if (!safetyChecker_->check(currentObservation_, optimizedState_mrt, optimizedInput_mrt))
          {
            ROS_ERROR_STREAM("[humanoid Controller] Safety check failed!");
            haltArmCmdStream();
            fall_down_state_ = FallStandState::FALL_DOWN;

            if (controller_manager_ && has_fall_stand_controller_)
            {
              std::cout << "[humanoid Controller]fall down detected, switch to fall down controller" << std::endl;
              controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER);
              current_controller_ptr_ = controller_manager_->getCurrentController();
              current_controller_ptr_->reset();
              mrtRosInterface_->pauseResumeMpcNode(true);
              return;
            }
            ROS_ERROR_STREAM("[humanoid Controller] No Fall Stand Controller, stopping all controllers.");

            std_msgs::Bool stop_msg;
            stop_msg.data = true;
            stop_pub_.publish(stop_msg);
            usleep(100000);

            return;
          }

          if (seat_offset_running)
            ros_logger_->publishValue("/seat/leg_l3_cmd_rad", output_pos_(2));
          wbcTimer_.endTimer();
          wbc_ran_this_frame_ = true;
        }
      }

      vector_t kp_ = joint_kp_, kd_ = joint_kd_;
      if (currentObservation_.mode != ModeNumber::SS)
      {
        kp_ = joint_kp_walking_;
        kd_ = joint_kd_walking_;
      }

      const auto seat_post = sitControlManager_ ? sitControlManager_->policy() : humanoid_controller::SitControlManager::SeatPolicy{};  // post-WBC: csp_hold may have updated

      for (int i1 = 0; i1 < jointNumReal_+ waistNum_; ++i1)
      {
        jointCmdMsg.joint_q.push_back(output_pos_(i1));
        jointCmdMsg.joint_v.push_back(output_vel_(i1));
        jointCmdMsg.tau.push_back(output_tau_(i1));
        jointCmdMsg.tau_ratio.push_back(1);
        jointCmdMsg.joint_kp.push_back(joint_kp_[i1]);
        jointCmdMsg.joint_kd.push_back(joint_kd_[i1]);
        jointCmdMsg.tau_max.push_back(kuavo_settings_.hardware_settings.max_current[i1]);
        if(!is_roban_ && resetting_mpc_state_ != ResettingMpcState::NORMAL && i1 < jointNumReal_||is_rl_controller_)
        {
          jointCmdMsg.control_modes.push_back(2); // 躯干插值阶段，腿部全部位置控制
          continue;
        }
        jointCmdMsg.control_modes.push_back(joint_control_modes_[i1]);
      }
      ModeSchedule current_mode_schedule;
      const bool use_mpc_mode_schedule = resetting_mpc_state_ == ResettingMpcState::NORMAL &&
                                         !seat.policy_frozen &&
                                         mrtRosInterface_->isPolicyUpdated();
      if (use_mpc_mode_schedule)
      {
        current_mode_schedule = mrtRosInterface_->getCurrentModeSchedule();
      }
      else
      {
        current_mode_schedule = ModeSchedule({0}, {ModeNumber::SS, ModeNumber::SS});
      }
      auto is_SS_mode_after = [&](const ModeSchedule &mode_schedule) { // 后续都是SS mode
        int start_index = mode_schedule.modeBeforeId(currentObservation_.time);
        for (int i1 = start_index + 1; i1 < mode_schedule.modeSequence.size(); ++i1)
        {
          if (mode_schedule.modeSequence[i1] != ModeNumber::SS)
          {
            return false;
          }
        }
        return true;
      };
      auto is_walking_gait = [&](const std::string &gait_name)
      {
        return gait_name == "walk" || gait_name == "trot";
      };

      is_stance_mode_ = is_SS_mode_after(current_mode_schedule);

      // 膝关节全程力控

      const auto &current_time = currentObservation_.time - dt_;
      size_t current_mode = currentObservation_.mode;
      size_t before_mode = current_mode_schedule.modeBefore(current_time);
      nextMode_ = current_mode_schedule.modeNext(current_time);
      double switch_time = current_mode_schedule.timeSwitch(current_time);
      double start_time = current_mode_schedule.timeBefore(current_time);
      size_t be_before_mode = current_mode_schedule.modeBefore(start_time - dt_); // 前前一个mode

      bool to_double_contact = current_mode == ModeNumber::SS && before_mode != ModeNumber::SS;
      bool lf_heel_off_contact = current_mode == ModeNumber::TS && current_time < start_time + contact_cst_et_ && be_before_mode != ModeNumber::SS;
      bool rf_heel_off_contact = current_mode == ModeNumber::ST && current_time < start_time + contact_cst_et_ && be_before_mode != ModeNumber::SS;

      if (!seat_post.csp_hold &&
          (((current_mode == ModeNumber::SF || current_mode == ModeNumber::FS) && current_time >= switch_time - contact_cst_st_) ||
           ((current_mode == ModeNumber::SF || current_mode == ModeNumber::FS) && current_time <= start_time + contact_cst_et_) ||
           current_mode == ModeNumber::SH || current_mode == ModeNumber::TS ||
           current_mode == ModeNumber::HS || current_mode == ModeNumber::ST || to_double_contact))
      {
        jointCmdMsg.joint_kp[3] = joint_kp_walking_[3];
        jointCmdMsg.joint_kp[9] = joint_kp_walking_[9];
        jointCmdMsg.joint_kd[3] = joint_kd_walking_[3];
        jointCmdMsg.joint_kd[9] = joint_kd_walking_[9];
      }

      if (!seat_post.csp_hold)
      {
        jointCmdMsg.control_modes[4] = 0;
        jointCmdMsg.control_modes[5] = 0;
        jointCmdMsg.control_modes[10] = 0;
        jointCmdMsg.control_modes[11] = 0;
      }
      if (isPullUp_)
      {
        for (int i = 0; i < jointNumReal_; i++)
        {
          // if (i == 4 || i == 5 || i == 10 || i == 11) // 踝关节
          // {
          //   jointCmdMsg.control_modes[i+waistNum_] = 0;
          //   jointCmdMsg.tau[i+waistNum_] = 0;
          //   jointCmdMsg.joint_kp[i+waistNum_] = 0;
          //   jointCmdMsg.joint_kd[i+waistNum_] = 0;
          // }
          // else
            jointCmdMsg.control_modes[i] = 2;
        }
      }
      if (!seat_post.csp_hold)
      {
        if (!is_stance_mode_)
        {
          if (std::any_of(contactFlag_.begin(), contactFlag_.begin() + 4, [](int flag)
                          { return !flag; }))
          {
            jointCmdMsg.joint_kp[4] = joint_kp_walking_[4];
            jointCmdMsg.joint_kp[5] = joint_kp_walking_[5];
            jointCmdMsg.joint_kd[4] = joint_kd_walking_[4];
            jointCmdMsg.joint_kd[5] = joint_kd_walking_[5];
          }

          if (std::any_of(contactFlag_.begin() + 4, contactFlag_.end(), [](int flag)
                          { return !flag; }))
          {
            jointCmdMsg.joint_kp[10] = joint_kp_walking_[10];
            jointCmdMsg.joint_kp[11] = joint_kp_walking_[11];
            jointCmdMsg.joint_kd[10] = joint_kd_walking_[10];
            jointCmdMsg.joint_kd[11] = joint_kd_walking_[11];
          }
        }
        else
        {
          jointCmdMsg.joint_kp[4] = 0.0;
          jointCmdMsg.joint_kp[5] = 0.0;
          jointCmdMsg.joint_kd[4] = 0.0;
          jointCmdMsg.joint_kd[5] = 0.0;
          jointCmdMsg.joint_kp[10] = 0.0;
          jointCmdMsg.joint_kp[11] = 0.0;
          jointCmdMsg.joint_kd[10] = 0.0;
          jointCmdMsg.joint_kd[11] = 0.0;
        }
      }

      // 补全手臂的Cmd维度
      for(int i2 = 0; i2 < armNumReal_; ++i2)
      {
        jointCmdMsg.joint_q.push_back(output_pos_(waistNum_+jointNum_+i2));
        jointCmdMsg.joint_v.push_back(output_vel_(waistNum_+jointNum_+i2));
        jointCmdMsg.tau.push_back(output_tau_(waistNum_+jointNum_+i2));
        jointCmdMsg.tau_ratio.push_back(1);
        jointCmdMsg.tau_max.push_back(kuavo_settings_.hardware_settings.max_current[waistNum_+jointNum_+i2]);
        jointCmdMsg.control_modes.push_back(joint_control_modes_[waistNum_+jointNum_+i2]);
        jointCmdMsg.joint_kp.push_back(0);
        jointCmdMsg.joint_kd.push_back(0);
      }

      // 补充头部维度
      fillHeadJointCmd(jointCmdMsg, 0, true);
      robotVisualizer_->updateHeadJointPositions(sensor_data_head_.jointPos_);

      if (seat_post.csp_hold && is_real_) {
        const int leg_waist_count = static_cast<int>(jointNumReal_ + waistNum_);
        sitControlManager_->applyRealHardwareCspHold(jointCmdMsg, joint_kp_, joint_kd_, leg_waist_count,
                                                     leg_waist_count, static_cast<int>(armNumReal_));

        // 踝关节堵转检测：CSP hold 期间如果脚被卡住，连续超阈值即停机
        Eigen::Vector4d ankle_torques(output_tau_(4), output_tau_(5), output_tau_(10), output_tau_(11));
        if (sitControlManager_->checkAnkleStall(ankle_torques)) {
          ROS_ERROR("[humanoidController] SEAT ANKLE STALL DETECTED (%.1f/%.1f/%.1f/%.1f N·m) — emergency stop!",
                    ankle_torques(0), ankle_torques(1), ankle_torques(2), ankle_torques(3));
          haltArmCmdStream();
          std_msgs::Bool stop_msg;
          stop_msg.data = true;
          stop_pub_.publish(stop_msg);
          // 解冻 MPC 以便后续恢复
          sitControlManager_->resumeMpc();
          usleep(100000);
          return;
        }
      } else {
        sitControlManager_->resetAnkleStallDetector();
      }

      // 对于 control_modes == 2 且 driver == EC_MASTER 的电机，使用 running_settings.joint_kp 和 joint_kd
      // running_settings.joint_kp 和 joint_kd 只包含 EC_MASTER 电机的值，需要建立映射
      replaceDefaultEcMotorPdoGait(jointCmdMsg);
    }
    else   //RL控制器
    {
      kuavo_msgs::jointCmd published_snapshot;
      {
        std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
        published_snapshot = last_published_joint_cmd_;
      }
      if (is_mpc_controller_) // 处理一次从MPC切换的逻辑
      {
        std::cout << "HumanoidController::update: pause MPC" << std::endl;
        mrtRosInterface_->pauseResumeMpcNode(true);
        // The prepared IK pose and the first live AMP policy need not agree.
        // Continue the entire last emitted WBC command, including torque;
        // AMP joint_q alone is not its desired joint posture on v55.
        mpc_to_amp_blend_pending_ = current_controller_ptr_ && !published_snapshot.control_modes.empty() &&
            (current_controller_ptr_->getType() == RLControllerType::AMP_CONTROLLER ||
             current_controller_ptr_->getType() == RLControllerType::AMP_WAQ_CONTROLLER ||
             current_controller_ptr_->getType() == RLControllerType::AMP_WILD_IMP_CONTROLLER);
      }
      is_mpc_controller_ = false;

      jointCmdMsg.header.stamp = time;

      if (!transport_flow)
      {
        if (!current_controller_ptr_) { is_rl_controller_ = last_is_rl_controller_ = false; return; }
        if (is_rl_to_rl_switch)
        {
          refreshRLToRLSwitchParams();
          if (member_blend.valid) rl_to_rl_switch_duration_ = member_blend.duration;
          if (member_blend.valid || controller_manager_->getLastSwitchMotionState() ==
                                   RLControllerManager::SwitchMotionState::WALKING)
          {
            tryActivateRLToRLWalkingPhaseSync(last_rl_controller, current_controller_ptr_, currentObservation_.time);
          }
          else
          {
            clearRLToRLWalkingPhaseSync();
          }
        }
        if (rl_to_rl_walking_phase_sync_active_)
        {
          updateRLToRLWalkingPhaseSync(currentObservation_.time);
        }
        if (!buildRLControllerJointCmd(current_controller_ptr_, time, jointCmdMsg) ||
            (mpc_to_amp_blend_pending_ && !current_controller_ptr_->isReadyForInterpolation()))
        {
          ROS_ERROR_THROTTLE(1.0, "[RL] Target joint command unavailable; keeping the last valid command");
          stopRLToRLInterpolation();
          is_rl_to_rl_switch = false;
          if (mpc_to_amp_blend_pending_ && !published_snapshot.control_modes.empty())
            jointCmdMsg = published_snapshot;
          else if (has_last_rl_joint_cmd_)
            jointCmdMsg = last_rl_joint_cmd_;
          else
            return;
          jointCmdMsg.header.stamp = time;
        }
        else if (mpc_to_amp_blend_pending_)
        {
          // Start the clock only once the complete target command is ready.
          cmd_blend_.start(currentObservation_.time, published_snapshot,
                           static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_), "MPC->AMP");
          mpc_to_amp_blend_pending_ = false;
        }
      }

      // 规范化jointCmd尺寸，确保与硬件/仿真期望一致（RL 和 搬运 都需要）
      {
        auto adjust_double = [&](std::vector<double>& v, size_t n, double fill){
          if (v.size() < n) v.resize(n, fill);
          else if (v.size() > n) v.resize(n);
        };
        auto adjust_int = [&](std::vector<int>& v, size_t n, int fill){
          if (v.size() < n) v.resize(n, fill);
          else if (v.size() > n) v.resize(n);
        };
        const size_t expected_size = static_cast<size_t>(jointNumReal_ + armNumReal_ + waistNum_ + headNum_);
        adjust_double(jointCmdMsg.joint_q, expected_size, 0.0);
        adjust_double(jointCmdMsg.joint_v, expected_size, 0.0);
        adjust_double(jointCmdMsg.tau, expected_size, 0.0);
        adjust_double(jointCmdMsg.tau_ratio, expected_size, 1.0);
        adjust_double(jointCmdMsg.tau_max, expected_size, 0.0);
        adjust_double(jointCmdMsg.joint_kp, expected_size, 0.0);
        adjust_double(jointCmdMsg.joint_kd, expected_size, 0.0);
        adjust_int(jointCmdMsg.control_modes, expected_size, 2);
      }

    }

    // 搬运 ACTIVE 期间头部独立控制(indexed 覆写预分配槽位)
    if (transport_flow)
      fillHeadJointCmd(jointCmdMsg, jointNumReal_ + waistNum_ + armNumReal_, false);

    //waao
    /********************************************************************RL->RL插值********************************************************************/
    if (is_rl_controller_ && !transport_flow)
    {
#if ENABLE_RL_TO_RL_INTERPOLATION
      if (is_rl_to_rl_switch)  //waao：如果切换rl策略
      {
        const bool is_dance_to_amp_switch =
            current_controller_ptr_ != nullptr &&
            last_rl_controller != nullptr &&
            last_rl_controller->getType() == RLControllerType::DANCE_CONTROLLER &&
            current_controller_ptr_->getType() == RLControllerType::AMP_CONTROLLER;
        const bool is_vmp_to_amp_switch =
            current_controller_ptr_ != nullptr &&
            last_rl_controller != nullptr &&
            last_rl_controller->getType() == RLControllerType::VMP_CONTROLLER &&
            current_controller_ptr_->getType() == RLControllerType::AMP_CONTROLLER;
#if RL_TO_RL_USE_CONTINUOUS_DUAL_INFERENCE
        if (current_controller_ptr_ != nullptr && last_rl_controller != nullptr)
        {
          if (is_vmp_to_amp_switch)
          {
            ROS_INFO("[RL->RL] Live dual interpolation for VMP->AMP (target warmup): %s -> %s",
                     blend_source_name.c_str(), blend_target_name.c_str());
          }
          activateRLToRLLiveSourceController(last_rl_controller,
                                             blend_source_name,
                                             blend_target_name,
                                             currentObservation_.time,
                                             jointCmdMsg,
                                             is_vmp_to_amp_switch || !current_controller_ptr_->isReadyForInterpolation());
        }
        else
        {
          ROS_WARN("[Switch/RL->RL] skip: source/target controller missing");
          stopRLToRLInterpolation();
        }
#else
        if (is_dance_to_amp_switch)
        {
          ROS_WARN("[Dance->AMP] beta-compatible hard switch: AMP takes control immediately");
          stopRLToRLInterpolation();
        }
        else if (has_last_rl_joint_reference_ && has_last_rl_joint_cmd_ && current_controller_ptr_ != nullptr &&
            last_rl_controller != nullptr)
        {
          if (is_vmp_to_amp_switch)
          {
            ROS_INFO("[RL->RL] Single-strategy joint_cmd interpolation for VMP->AMP: %s -> %s",
                     blend_source_name.c_str(), blend_target_name.c_str());
          }
          startRLToRLInterpolation(currentObservation_.time,
                                   blend_source_name,
                                   blend_target_name,
                                   last_rl_joint_reference_,
                                   current_controller_ptr_->getCurrentJointReference(),
                                   last_rl_controller->getJointKpVector(),
                                   last_rl_controller->getJointKdVector(),
                                   last_rl_controller->getJointTorqueLimits(),
                                   last_rl_controller->getJointControlModes(),
                                   last_rl_controller->getJointPdModes(),
                                   current_controller_ptr_->getJointKpVector(),
                                   current_controller_ptr_->getJointKdVector(),
                                   current_controller_ptr_->getJointTorqueLimits(),
                                   current_controller_ptr_->getJointControlModes(),
                                   current_controller_ptr_->getJointPdModes(),
                                   jointCmdMsg);
        }
        else
        {
          ROS_WARN("[Switch/RL->RL] skip: joint reference/joint_cmd cache incomplete");
          stopRLToRLInterpolation();
        }
#endif
      }

#if RL_TO_RL_USE_CONTINUOUS_DUAL_INFERENCE
      if (is_rl_to_rl_interpolation_active_)
      {
        applyRLToRLSwitchVelocityProfile(currentObservation_.time);
        if (rl_to_rl_live_source_controller_ptr_ != nullptr)
        {
          if (rl_to_rl_frozen_dance_source_active_)
          {
            // Dance 必须保持暂停：只复用切换前锁存的末帧，不调用 update()/inference。
            applyRLToRLLiveInterpolation(currentObservation_.time,
                                          rl_to_rl_frozen_dance_source_joint_cmd_,
                                          jointCmdMsg);
          }
          else
          {
            kuavo_msgs::jointCmd source_joint_cmd;
            if (buildRLControllerJointCmd(rl_to_rl_live_source_controller_ptr_, time, source_joint_cmd))
            {
              applyRLToRLLiveInterpolation(currentObservation_.time, source_joint_cmd, jointCmdMsg);
            }
            else
            {
              ROS_WARN("[Switch/RL->RL] stop: source joint_cmd unavailable");
              const bool family_blend = rl_to_rl_blend_owner_ != nullptr;
              stopRLToRLInterpolation();
              if (family_blend && has_last_rl_joint_cmd_) jointCmdMsg = last_rl_joint_cmd_;
            }
          }
        }
        else
        {
          applyRLToRLInterpolation(currentObservation_.time, jointCmdMsg);
        }
      }
#else
      applyRLToRLInterpolation(currentObservation_.time, jointCmdMsg);
#endif
#else
      if (is_rl_to_rl_switch)
      {
        ROS_INFO("[Switch/RL->RL] hard %s -> %s",
                 blend_source_name.c_str(),
                 blend_target_name.c_str());
      }
      finishRLToRLBlendOwner(true);
      stopRLToRLInterpolation();
#endif
      if (current_controller_ptr_ != nullptr)
      {
        last_rl_joint_reference_ = current_controller_ptr_->getCurrentJointReference();
        if (last_rl_joint_reference_.size() == 0 && !jointCmdMsg.joint_q.empty())
        {
          const size_t body_joint_count =
              static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
          last_rl_joint_reference_ = jointCmdDoublesToEigen(jointCmdMsg.joint_q, body_joint_count);
        }
        has_last_rl_joint_reference_ = (last_rl_joint_reference_.size() > 0);
      }
      else
      {
        last_rl_joint_reference_.resize(0);
        has_last_rl_joint_reference_ = false;
      }
      last_rl_joint_cmd_ = jointCmdMsg;
      has_last_rl_joint_cmd_ = !jointCmdMsg.control_modes.empty();
      last_rl_controller_name_ = active_rl_controller_name;
    }
    else
    {
      stopRLToRLInterpolation();
      has_last_rl_joint_reference_ = false;
      has_last_rl_joint_cmd_ = false;
      last_rl_joint_reference_.resize(0);
      last_rl_joint_cmd_ = kuavo_msgs::jointCmd();
      last_rl_controller_name_.clear();
      mpc_to_amp_blend_pending_ = false;
    }

    last_is_rl_controller_ = is_rl_controller_;
    /************************************************************************************************************************************************/

    // 搬运分支：生成 leg+waist+arm 位控锁死命令；head 单独处理（见上）
    if (transport_mode_state_ == TRANSPORT_ACTIVE)
    {
      const int n_over = jointNumReal_ + static_cast<int>(waistNum_) + armNumReal_;

      for (size_t i = 0; i < static_cast<size_t>(n_over); i++)
      {
        double q_des = transport_target_pos_(i);
        if (is_real_) {
          // RUIWO手臂不支持CST，真机必须走CSP位控；EC_MASTER腿也支持CSP
          jointCmdMsg.joint_q[i] = q_des;
          jointCmdMsg.joint_v[i] = 0.0;
          jointCmdMsg.tau[i] = 0.0;
          jointCmdMsg.tau_max[i] = kuavo_settings_.hardware_settings.max_current[i];
          jointCmdMsg.control_modes[i] = 2;
        } else {
          // 仿真：MuJoCo只消费tau，PD力矩即可
          // 全身统一用 300/3.0：头、腰、腿都需要足够刚性保持默认站姿
          constexpr double kp = 300.0;
          constexpr double kd = 3.0;
          jointCmdMsg.tau[i] = kp * (q_des - jointPosWBC_(static_cast<int>(i))) - kd * jointVelWBC_(static_cast<int>(i));
          jointCmdMsg.tau_max[i] = kuavo_settings_.hardware_settings.max_current[i];
          jointCmdMsg.control_modes[i] = 0;
        }
      }
    }

    // Transport ACTIVE 覆盖将 mode 切为 CSP(2) 后，必须补 kp/kd，否则 RUIWO 手臂位置环无效
    if (is_real_ && transport_mode_state_ == TRANSPORT_ACTIVE) {
      replaceDefaultEcMotorPdoGait(jointCmdMsg);
    }

    // Transport FALL_DOWN handoff: 标志位触发，切 FallStand + pause MPC → HANDING_OVER
    if (transport_handoff_to_fallstand_.load())
    {
      transport_handoff_to_fallstand_ = false;
      haltArmCmdStream();
      publish_arm_from_stream = false;
      bool handoff_ok = false;
      if (has_fall_stand_controller_)
      {
        ROS_INFO("[HumanoidController] Transport: handing off to FallStandController");
        bool switched = controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER);
        current_controller_ptr_ = controller_manager_->getCurrentController();
        if (switched && current_controller_ptr_)
        {
          current_controller_ptr_->reset();
          mrtRosInterface_->pauseResumeMpcNode(true);
          handoff_ok = true;
        }
      }
      if (!handoff_ok)
      {
        ROS_ERROR("[HumanoidController] Transport FALL_DOWN: handoff failed, fallback to stop_robot");
        std_msgs::Bool stop_msg;
        stop_msg.data = true;
        stop_pub_.publish(stop_msg);
      }
      transport_mode_state_ = TRANSPORT_HANDING_OVER;
    }

    // RL→MPC joint_cmd 续接（须在 publish 前）
    if (transport_flow)
      cmd_blend_.stop();
    else
      cmd_blend_.apply(currentObservation_.time, jointCmdMsg,
                       static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_), ros_logger_);

    // 续接会改写本拍指令，保持必须放在它后面，否则 0.2s 混合会把上一拍再写掉。
    // 快照和保持标志与 2ms 线程共用同一把锁，避免读到指令流启动时的旧全身力矩。
    if (hold_last_published_joint_cmd)
    {
      const size_t body_count = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
      kuavo_msgs::jointCmd snapshot;
      bool have_snapshot = false;
      {
        std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
        snapshot = last_published_joint_cmd_;
        have_snapshot = jointCommandFinite(snapshot) && jointCommandBodyFinite(snapshot, body_count);
        if (have_snapshot)
        {
          joint_cmd_hold_last_ = true;
          joint_cmd_hold_cmd_ = snapshot;
        }
      }
      bool restored = false;
      if (have_snapshot)
      {
        jointCmdMsg = snapshot;
        jointCmdMsg.header.stamp = time;
        restored = true;
      }
      else if (jointPosWBC_.size() >= static_cast<Eigen::Index>(body_count) &&
               jointPosWBC_.head(static_cast<Eigen::Index>(body_count)).allFinite() &&
               jointCmdMsg.joint_q.size() >= body_count && jointCmdMsg.joint_v.size() >= body_count &&
               jointCmdMsg.tau.size() >= body_count)
      {
        for (size_t i = 0; i < jointCmdMsg.joint_q.size(); ++i)
        {
          if (i < body_count)
            jointCmdMsg.joint_q[i] = jointPosWBC_(static_cast<Eigen::Index>(i));
          if (i < jointCmdMsg.joint_v.size())
            jointCmdMsg.joint_v[i] = 0.0;
          if (i < jointCmdMsg.tau.size())
            jointCmdMsg.tau[i] = 0.0;
        }
        restored = jointCommandFinite(jointCmdMsg);
        if (restored)
        {
          std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
          joint_cmd_hold_last_ = true;
          joint_cmd_hold_cmd_ = jointCmdMsg;
        }
      }
      if (restored)
      {
        copyBodyCommandToOutput(jointCmdMsg, jointNumReal_, waistNum_, jointNum_, armNumReal_,
                                output_pos_, output_vel_, output_tau_);
      }
      else
      {
        publish_joint_cmd = false;
        {
          std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
          joint_cmd_hold_last_ = true;
          joint_cmd_hold_cmd_ = kuavo_msgs::jointCmd();
        }
        ROS_ERROR_THROTTLE(1.0, "[humanoid Controller] discard WBC solution and no finite previous or measured command; skip joint command");
      }
    }

    // 发布控制命令
    // 延迟测量: 发布滤波后的手臂轨迹数据 + WBC处理延迟
    {
      // 发布滤波后的手臂轨迹数据（弧度转角度，与IK节点发布格式一致）
      if (publish_joint_cmd && armTrajFilteredPub_ && armNumReal_ > 0) {
        sensor_msgs::JointState filteredMsg;
        filteredMsg.header.stamp = time;
        filteredMsg.position.resize(armNumReal_);
        filteredMsg.velocity.resize(armNumReal_);
        filteredMsg.name.resize(armNumReal_);
        for (int i = 0; i < armNumReal_; ++i) {
          filteredMsg.name[i] = "arm_joint_" + std::to_string(i + 1);
          filteredMsg.position[i] = output_pos_(waistNum_ + jointNum_ + i) * 180.0 / M_PI;
          filteredMsg.velocity[i] = output_vel_(waistNum_ + jointNum_ + i) * 180.0 / M_PI;
        }
        armTrajFilteredPub_.publish(filteredMsg);
      }
      // WBC处理延迟: 从SHM/ROS回调到发布joint_cmd的时间差
      ros::Time armTrajRecvTime;
      bool armTrajRecvTimeValid;
      {
        std::lock_guard<std::mutex> lk(armTrajRecvTimeMutex_);
        armTrajRecvTime = armTrajRecvTime_;
        armTrajRecvTimeValid = armTrajRecvTimeValid_;
      }
      if (armTrajRecvTimeValid) {
        const double wbcProcessingLatencyMs = (ros::Time::now() - armTrajRecvTime).toSec() * 1000.0;
        ros_logger_->publishValue("/vr_incremental/wbc_processing_latency_ms", wbcProcessingLatencyMs);
      }
    }
    bool posture_frame_published = false;
    {
      std::lock_guard<std::mutex> lock(arm_cmd_stream_mutex_);
      const bool frame_revoked = arm_cmd_stream_epoch_ != arm_cmd_frame_epoch;
      if (frame_revoked || arm_cmd_stream_halted_)
      {
        arm_cmd_stream_active_ = false;
        arm_cmd_stream_base_valid_ = false;
      }
      if (frame_revoked)
      {
        // 安全停机已经作废这一拍。不能在这里重新打开 2ms 指令流，也不能再发这一拍。
      }
      else if (!publish_joint_cmd)
      {
        // 没有可用的上一拍或实测位置。本拍不发，2ms 线程也不再推进插补。
      }
      else if (hold_last_published_joint_cmd)
      {
        // 只按本拍是否失败保持。成员标志留给后面的正常发布分支清除，否则一次失败后再也走不出去。
        const bool stream_already = arm_cmd_stream_active_ && arm_cmd_stream_base_valid_;
        if (!stream_already)
        {
          arm_cmd_stream_active_ = false;
          arm_cmd_stream_base_valid_ = false;
          publishControlCommands(jointCmdMsg);
          last_published_joint_cmd_ = jointCmdMsg;
          posture_frame_published = true;
        }
      }
      else if (publish_arm_from_stream && !arm_cmd_stream_halted_)
      {
        joint_cmd_hold_last_ = false;
        const bool stream_already = arm_cmd_stream_active_ && arm_cmd_stream_base_valid_;
        arm_cmd_stream_base_ = jointCmdMsg;
        arm_cmd_stream_base_valid_ = !jointCmdMsg.joint_q.empty();
        const bool still_ultra_fast =
            static_cast<bool>(use_ros_arm_joint_trajectory_) &&
            ultra_fast_mode_ == kuavo_msgs::changeArmCtrlMode::Request::ik_ultra_fast_mode;
        arm_cmd_stream_active_ = arm_cmd_stream_base_valid_ && still_ultra_fast;
        // 指令流已经在发时，本拍不再发，避免和 2ms 线程各写一次 SHM。
        // 实际发出的指令由 2ms 线程写入 last_published_joint_cmd_。
        if (!stream_already && still_ultra_fast)
        {
          publishControlCommands(jointCmdMsg);
          last_published_joint_cmd_ = jointCmdMsg;
          posture_frame_published = true;
        }
      }
      else
      {
        joint_cmd_hold_last_ = false;
        arm_cmd_stream_active_ = false;
        arm_cmd_stream_base_valid_ = false;
        publishControlCommands(jointCmdMsg);
        last_published_joint_cmd_ = jointCmdMsg;
        posture_frame_published = true;
      }
    }
    // Keep RESET_BASE through the final WBC frame so neither limbs nor gains
    // briefly revert to a normal MPC command before the RL handover.
    if (finish_posture_interpolation_after_frame && posture_frame_published)
    {
      resetting_mpc_state_ = ResettingMpcState::NORMAL;
      if (is_rl_controller_ && current_controller_ptr_)
        current_controller_ptr_->onInterpolationComplete();
    }
    if (posture_frame_published && is_rl_controller_ && !transport_flow)
      last_rl_joint_cmd_ = jointCmdMsg;
    {
      robotVisualizer_->updateSimplifiedArmPositions(simplifiedJointPos_);
      if (is_rl_controller_ || resetting_mpc_state_ != ResettingMpcState::NORMAL)
      {
        // RL 模式下，直接使用 publishObservation 发布 tf 树（不需要 MPC 的 policy 和 command）
        robotVisualizer_->publishObservation(ros::Time::now(), currentObservation_);
      }
      // 仅在 MPC 正常工作且 policy 已更新时，才使用 MPC 轨迹进行可视化
      else if (mrtRosInterface_->isPolicyUpdated())
      {
        robotVisualizer_->update(currentObservation_, mrtRosInterface_->getPolicy(), mrtRosInterface_->getCommand());
      }
      robotVisualizer_->updateHeadJointPositions(sensor_data_head_.jointPos_);
    }

    // publish time cost (仅 WBC 执行过的帧发布，防 DataAnalyzer 方差退化误报)
    if (wbc_ran_this_frame_)
    {
      std_msgs::Float64 msg;
      msg.data = wbcTimer_.getFrequencyInHz();
      wbcFrequencyPub_.publish(msg);
      msg.data = wbcTimer_.getLastIntervalInMilliseconds();
      wbcTimeCostPub_.publish(msg);
    }

    static double last_ros_time = ros::Time::now().toSec();
    ros_logger_->publishValue("/monitor/time_cost/controller_loop_time", (ros::Time::now().toSec() - last_ros_time) * 1000);
    last_ros_time = ros::Time::now().toSec();
  
  }

  void humanoidController::applySensorData()
  {
    if (!sensorDataQueue.empty())
    {
      sensor_data_mutex_.lock();
      while (sensorDataQueue.size() > 10)
      {
        sensorDataQueue.pop();
        // ROS_WARN_STREAM("Sensor data queue size exceeds 10, pop one element");
      }
      SensorData data = sensorDataQueue.front();
      sensorDataQueue.pop();
      sensor_data_mutex_.unlock();

      applySensorData(data);
    }
  }
  
  void humanoidController::applySensorData(const SensorData &data)
  {
    if (is_simplified_model_)// 简化模型, 需要将实物维度转为MPC维度
    {

      joint_pos_.head(jointNum_ + waistNum_) = data.jointPos_.head(jointNum_+ waistNum_);
      joint_vel_.head(jointNum_ + waistNum_) = data.jointVel_.head(jointNum_+ waistNum_);
      joint_acc_.head(jointNum_ + waistNum_) = data.jointAcc_.head(jointNum_+ waistNum_);
      joint_torque_.head(jointNum_ + waistNum_) = data.jointTorque_.head(jointNum_+ waistNum_);

      for (int i = 0; i < 2; i++)
      {
        joint_pos_.segment(jointNum_ + waistNum_ + armDofMPC_ * i, armDofMPC_) = data.jointPos_.segment(jointNum_ + waistNum_ + armDofReal_ * i, armDofMPC_);
        joint_vel_.segment(jointNum_ + waistNum_ + armDofMPC_ * i, armDofMPC_) = data.jointVel_.segment(jointNum_ + waistNum_ + armDofReal_ * i, armDofMPC_);
        joint_acc_.segment(jointNum_ + waistNum_ + armDofMPC_ * i, armDofMPC_) = data.jointAcc_.segment(jointNum_ + waistNum_ + armDofReal_ * i, armDofMPC_);
        joint_torque_.segment(jointNum_ + waistNum_ + armDofMPC_ * i, armDofMPC_) = data.jointTorque_.segment(jointNum_ + waistNum_ + armDofReal_ * i, armDofMPC_);
        simplifiedJointPos_.segment(armDofDiff_ * i, armDofDiff_) = data.jointPos_.segment(jointNum_ + waistNum_ + armDofReal_ * i + armDofMPC_, armDofDiff_);

      }
    }
    else
    {
      joint_pos_ = data.jointPos_;
      joint_vel_ = data.jointVel_;
      joint_acc_ = data.jointAcc_;
      joint_torque_ = data.jointTorque_;
    }

    jointPosWBC_ = data.jointPos_;
    jointVelWBC_ = data.jointVel_;
    jointAccWBC_ = data.jointAcc_;
    jointCurrentWBC_ = data.jointTorque_;

    quat_ = quat_init.inverse() * data.quat_;
    angularVel_ = data.angularVel_;
    linearAccel_ = data.linearAccel_;
    orientationCovariance_ = data.orientationCovariance_;
    angularVelCovariance_ = data.angularVelCovariance_;
    linearAccelCovariance_ = data.linearAccelCovariance_;
    current_time_ = data.timeStamp_;
    // stateEstimate_->updateJointStates(joint_pos_, joint_vel_);
    stateEstimate_->updateImu(quat_, angularVel_, linearAccel_, orientationCovariance_, angularVelCovariance_, linearAccelCovariance_);
    // apply sensor data to rl
    // auto sensor_data_copy = data.copy();
    // applySensorDataRL(sensor_data_copy);
  }

  void humanoidController::applySensorDataRL(const SensorData &data)
  {
    SensorData sensor_data_copy = data;
    sensor_data_copy.jointPos_ = data.jointPos_;
    sensor_data_copy.jointVel_ = data.jointVel_;
    sensor_data_copy.jointAcc_ = data.jointAcc_;
    sensor_data_copy.jointCurrent_ = data.jointCurrent_;
    sensor_data_copy.quat_ = data.quat_;
    sensor_data_copy.angularVel_ = data.angularVel_;
    sensor_data_copy.linearAccel_ = data.linearAccel_;
    sensor_data_copy.freeLinearAccel_ = data.freeLinearAccel_;
    sensor_data_copy.quat_offset_ = data.quat_;
    setRobotSensorData(sensor_data_copy);
  }

  void humanoidController::updateStateEstimation(const ros::Time &time, bool is_init)
  {
    {
      if (reset_estimator_)
      {
        stateEstimate_->reset();
        reset_estimator_ = false;
      }

      contact_flag_t contactFlag;
      // vector_t measuredRbdStateRL_;
      // measuredRbdStateRL_ = getRobotState();
      // vector3_t angularVel, linearAccel;
      // matrix3_t orientationCovariance, angularVelCovariance, linearAccelCovariance;
      SensorData sensors_data;
      if (is_init)
        sensors_data = sensors_data_buffer_ptr_->getLastData();
      else
        sensors_data = sensors_data_buffer_ptr_->getLastData();
      // SensorData &sensors_data = sensors_data_buffer_ptr_->getData(ros::Time::now().toSec());
      applySensorData(sensors_data);

      if (is_init)
      {
        last_time_ = current_time_ - ros::Duration(0.001);
        stateEstimate_->updateJointStates(joint_pos_, joint_vel_);
        quat_init = stateEstimate_->updateIntialEulerAngles(quat_);
        applySensorData(sensors_data);
        stateEstimate_->set_intial_state(currentObservation_.state);
        measuredRbdState_ = stateEstimate_->getRbdState();
        // auto mat = getRobotSensorData().quat_.toRotationMatrix();
      
        // // 计算yaw偏移
        // double current_yaw = std::atan2(mat(1, 2), mat(0, 2)); 
        // my_yaw_offset_ = current_yaw - motionTrajectory_.reference_yaw;
        // std::cout << "sensors_data.quat_: [" << sensors_data.quat_.w() << ", " 
        //           << sensors_data.quat_.x() << ", " << sensors_data.quat_.y() << ", " << sensors_data.quat_.z() << "]" << std::endl;
        // std::cout << "Current yaw: " << current_yaw << std::endl;
        // std::cout << "Reference yaw: " << motionTrajectory_.reference_yaw << std::endl;
        // // 归一化到[-π, π]范围
        // while (my_yaw_offset_ > M_PI) my_yaw_offset_ -= 2 * M_PI;
        // while (my_yaw_offset_ < -M_PI) my_yaw_offset_ += 2 * M_PI;

      }
      double diff_time = (current_time_ - last_time_).toSec();

      last_time_ = current_time_;
      ros::Duration period = ros::Duration(diff_time);
      

      vector_t activeTorque = joint_torque_;
      vector_t activeTorqueWBC =  jointCurrentWBC_;
     
      stateEstimate_->setCmdTorque(activeTorque);
      stateEstimate_->estContactForce(period);
      auto est_contact_force = stateEstimate_->getEstContactForce();
      contactForce_ = est_contact_force;
      ros_logger_->publishVector("/state_estimate/Contact_Detection/contactForce", est_contact_force);
      if (is_rl_controller_)
      {
        plannedMode_ = rl_plannedMode_;
        ros_logger_->publishValue("/rl_controller/rl_optimized_mode_", static_cast<double>(plannedMode_));
      }

      if(!is_simplified_model_)
      {
        stateEstimate_->estArmContactForce(period);
        auto arm_force_simple = stateEstimate_->getEstArmContactForce();
        ros_logger_->publishVector("/state_estimate/arm_contact_force", arm_force_simple);
      }
      
      auto est_mode = stateEstimate_->ContactDetection(nextMode_, is_stance_mode_, plannedMode_, robotMass_, est_contact_force(2), est_contact_force(8), diff_time);
      ros_logger_->publishValue("/state_estimate/Contact_Detection/mode", static_cast<double>(est_mode));
      if (!use_estimator_contact_)
      {
        est_mode = plannedMode_;
      }
      stateEstimate_->updateMode(est_mode);
      stateEstimate_->updateGait(gaitManagerPtr_->getGaitName(currentObservation_.time));
      // rbdState_: Angular(zyx),pos(xyz),jointPos[info_.actuatedDofNum],angularVel(zyx),linervel(xyz),jointVel[info_.actuatedDofNum]
      if (diff_time > 0.00005 || is_init)
      {
        Eigen::VectorXd updated_joint_pos = joint_pos_;
        Eigen::VectorXd updated_joint_vel = joint_vel_;
        Eigen::VectorXd updated_joint_torque = joint_torque_;
  #ifdef KUAVO_CONTROL_LIB_FOUND
        if (use_joint_filter_)
        {
          joint_filter_ptr_->update(measuredRbdState_, updated_joint_pos, updated_joint_vel, updated_joint_torque, output_tau_, est_mode);
        }
  #endif
        stateEstimate_->updateJointStates(updated_joint_pos, updated_joint_vel); // 使用关节滤波之后的jointPos和jointVel更新状态估计器
        // stateEstimate_->updateKinematics(period);
        updatakinematics(sensors_data, is_initialized_);
        measuredRbdState_ = stateEstimate_->update(time, period);                // angle(zyx),pos(xyz),jointPos[info_.actuatedDofNum],angularVel(zyx),linervel(xyz),jointVel[info_.actuatedDofNum]
        
        // 更新躯干稳定性状态（用于控制器切换检测）
        stateEstimate_->updateTorsoStability(time, period);
        
        currentObservation_.time += period.toSec();
      }
      // 只有非半身轮臂模式站立状态&&站起来稳定之后进行保护, 并且手臂不是外部遥操作模式才可触发拉起保护
      // 确保当前模式已切换到期望模式后才启用拉起保护，模式同步后还需要等待1.5秒才能触发拉起保护
      double current_time = ros::Time::now().toSec();
      bool mode_sync_ready = (mpcArmControlMode_ == mpcArmControlMode_desired_) && 
                             (current_time - arm_mode_sync_time_ >= 1.5);
      bool enable_pull_up = (!sitControlManager_ || !sitControlManager_->isPolicyFrozen()) && enable_pull_up_protect_ && !is_rl_controller_ &&
        isPreUpdateComplete && is_stance_mode_ &&
        !only_half_up_body_ && currentObservation_.time - standupTime_ > 4
        && mpcArmControlMode_ != ArmControlMode::EXTERN_CONTROL && resetting_mpc_state_ == ResettingMpcState::NORMAL
        && mode_sync_ready  // 确保当前模式已切换到期望模式，且已等待1.5秒
        && (!is_roban_ || condition_pull_up_mpc_height_)  // roban 时要求 MPC 规划高度接近站立高度时才进行触发
        && transport_mode_state_ == TRANSPORT_INACTIVE;   // 搬运期间关闭拉保护

      // 发布拉起保护启用状态
      ros_logger_->publishValue("/state_estimate/enable_pull_up", enable_pull_up);

      bool pull_up_checked = false;
      bool new_pull_up_state = false;
      bool force_below_threshold = false;
      if (enable_pull_up)
      {
        new_pull_up_state = stateEstimate_->checkPullUp(pull_up_force_threshold_);
        pull_up_checked = true;
        force_below_threshold = stateEstimate_->isPullUpSampleBelowThreshold();
      }
      // 确认计时看本拍滤波力，不看 checkPullUp 的窗口锁存。
      // 窗口在真假混合时会一直返回上一轮结果，短时低力后再在阈值附近波动也会被累加到 0.30 秒。
      // 力回到阈值以上，或本拍没有做拉起检测，都重新计时。
      constexpr double kPullUpConfirmSec = 0.30;
      if (pull_up_checked && force_below_threshold)
      {
        if (!pull_up_below_threshold_)
        {
          pull_up_below_threshold_ = true;
          pull_up_below_since_ = currentObservation_.time;
        }
      }
      else
      {
        pull_up_below_threshold_ = false;
      }
      const bool pull_up_confirmed = pull_up_checked && force_below_threshold && pull_up_below_threshold_ &&
                                     (currentObservation_.time - pull_up_below_since_ >= kPullUpConfirmSec);

      ros_logger_->publishValue("/state_estimate/pull_up_state", isPullUp_);
      if (pull_up_confirmed && !isPullUp_)
      {
        ROS_WARN_STREAM("Pull up detected");
        isPullUp_ = true;
        setPullUpState_=true;
        pull_up_trigger_time_ = currentObservation_.time;  // 记录触发时间
        ROS_WARN_STREAM("now Contact Force: " << contactForce_[2]+contactForce_[8] <<
                        " desired Contact Force: " << pull_up_force_threshold_ * robotMass_ * 9.81 <<
                        ", low-force held for " << (currentObservation_.time - pull_up_below_since_) << " s");
      }
      else if (isPullUp_ && pull_up_checked && !new_pull_up_state)
      {
        // 支撑力在急停前恢复，说明是下蹲卸载而不是被拎起，解除锁存。
        ROS_WARN_STREAM("Pull up cleared: contact force recovered before protection action");
        isPullUp_ = false;
        setPullUpState_ = false;
        pull_up_below_threshold_ = false;
      }
      else if (isPullUp_ && (currentObservation_.time - pull_up_trigger_time_ > 2.0))
      {
        if (!has_fall_stand_controller_)
        {
          ROS_WARN_STREAM("Pull up protection triggered - publishing stop_robot message");
          haltArmCmdStream();
          // 发布stop_robot话题
          ROS_ERROR_STREAM("[stop_robot_debug] publishing /stop_robot from pull-up protection branch, observation_time=" << currentObservation_.time); //waao
          std_msgs::Bool stop_msg;
          stop_msg.data = true;
          stop_pub_.publish(stop_msg);
          ROS_WARN_STREAM("stop_robot message published");
        }else {
          // 检查控制器列表是否存在倒地起身控制器，自动切换过去
          haltArmCmdStream();
          ROS_WARN_STREAM("Pull up detected, switch to fall down controller");
          controller_manager_->switchController(RLControllerType::FALL_STAND_CONTROLLER);
          current_controller_ptr_ = controller_manager_->getCurrentController();
          current_controller_ptr_->reset();
          mrtRosInterface_->pauseResumeMpcNode(true);

          isPullUp_ = false;
        }
      }
      ros_logger_->publishVector("/state_estimate/measuredRbdState", measuredRbdState_);
      auto &info = HumanoidInterface_->getCentroidalModelInfo();


      scalar_t yawLast = currentObservation_.state(9);
      currentObservation_.state = rbdConversions_->computeCentroidalStateFromRbdModel(measuredRbdState_);
      currentObservation_.state(9) = yawLast + angles::shortest_angular_distance(yawLast, currentObservation_.state(9));
      std_msgs::Float32MultiArray state;
      for (int i1 = 0; i1 < currentObservation_.state.rows(); ++i1)
      {
        state.data.push_back(currentObservation_.state(i1));
      }
      // RbdStatePub_.publish(state);
      // std::cout << "currentObservation_.state:" << currentObservation_.state.transpose() << std::endl;
      // currentObservation_.mode = stateEstimate_->getMode();
      // std::cout << "currentObservation_.mode:" << currentObservation_.mode << std::endl;
      // TODO: 暂时用plannedMode_代替，需要在接触传感器可靠之后修改为stateEstimate_->getMode()
      // currentObservation_.mode = plannedMode_;
      currentObservation_.mode = plannedMode_;
      if (is_simplified_model_)
      {

        for (int i = 0; i < 2; i++)// qv
        {
          // 躯干+腿部自由度
          measuredRbdStateReal_.segment(centroidalModelInfoWBC_.generalizedCoordinatesNum * i, 6 + jointNum_ + waistNum_) =
              measuredRbdState_.segment(info.generalizedCoordinatesNum * i, 6 + jointNum_ + waistNum_);

          // 共有的手臂关节
          int arm_start_index = centroidalModelInfoWBC_.generalizedCoordinatesNum * i + 6 + jointNum_ + waistNum_;
          int arm_start_index_mpc = info.generalizedCoordinatesNum * i + 6 + jointNum_ + waistNum_;
          for (int j = 0; j < 2; j++) // 左右手
          {
            measuredRbdStateReal_.segment(arm_start_index + armDofReal_ * j, armDofMPC_) =
                measuredRbdState_.segment(arm_start_index_mpc + armDofMPC_ * j, armDofMPC_);

            // 简化的手臂关节部分从传感器数据获取
            vector_t joint_qv(sensors_data.jointPos_.size() * 2);
            joint_qv << sensors_data.jointPos_, sensors_data.jointVel_;
            int sensors_joint_num = sensors_data.jointPos_.size();
            measuredRbdStateReal_.segment(arm_start_index + armDofReal_ * j + armDofMPC_, armDofDiff_) =
              joint_qv.segment(sensors_joint_num * i + jointNum_ + waistNum_ + armDofReal_ * j + armDofMPC_, armDofDiff_);
          }
        }

        // obs
        currentObservationWBC_.state.head(info.stateDim) = currentObservation_.state;
        currentObservationWBC_.input.head(info.inputDim) = currentObservation_.input;
        currentObservationWBC_.state.tail(armNumReal_).setZero();
        currentObservationWBC_.input.tail(armNumReal_).setZero();
        // 共有部分
        for (int i = 0; i < 2; i++)
        {
          currentObservationWBC_.state.tail(armNumReal_).segment(i * armDofReal_, armDofMPC_) =
              currentObservation_.state.tail(armNum_).segment(i * armDofMPC_, armDofMPC_);
          currentObservationWBC_.input.tail(armNumReal_).segment(i * armDofReal_, armDofMPC_) =
              currentObservation_.input.tail(armNum_).segment(i * armDofMPC_, armDofMPC_);
        }
        // 手臂target后半简化部分
      int arm_start_index = 6 + jointNum_ + waistNum_;
        for (int i = 0; i < 2; i++)
        {
          currentObservationWBC_.state.tail(armNumReal_).segment(i * armDofReal_ + armDofMPC_, armDofDiff_) =
              measuredRbdStateReal_.segment(arm_start_index + armDofReal_ * i + armDofMPC_, armDofDiff_);
        }

        currentObservationWBC_.time = currentObservation_.time;
        currentObservationWBC_.mode = currentObservation_.mode;

      }
      else
      {
        currentObservationWBC_ = currentObservation_;
        measuredRbdStateReal_ = measuredRbdState_;
      }
      wbc_observation_publisher_.publish(ros_msg_conversions::createObservationMsg(currentObservationWBC_));
     
      // 手臂末端接触力估计，完整模型计算
      if(is_simplified_model_ && !is_roban_)
      {
        stateEstimate_->setArmForceInputs(measuredRbdStateReal_, activeTorqueWBC);
        stateEstimate_->estArmContactForce(period);
        ros_logger_->publishVector("/state_estimate/arm_contact_force", stateEstimate_->getEstArmContactForce());
      }

      setRobotState(measuredRbdStateReal_);
      ros_logger_->publishVector("/state_estimate/measuredRbdStateReal", measuredRbdStateReal_);

      // 对 /sensors_data_raw 读回的关节角做双手末端 FK，发布到 /sensors_data_raw/ee_fk/
      publishHandEndEffectorFK();

      // std::cout << "jointPosWBC_:" << jointPosWBC_.transpose() << std::endl;
    }
  }

  // 用 WBC 全关节模型（jointNamesReal）对实测关节角做双手末端 FK，并发布 PoseStamped：
  //   /sensors_data_raw/ee_fk/zarm_l7_end_effector
  //   /sensors_data_raw/ee_fk/zarm_r7_end_effector
  // 浮动基位置/姿态置零后再变到 base_link，得到与轮臂相同的纯关节 FK。
  void humanoidController::publishHandEndEffectorFK()
  {
    if (!pinocchioInterfaceWBCPtr_ || handFkPubs_.empty() || handFkFrameNames_.size() != handFkPubs_.size())
      return;

    const auto& info = centroidalModelInfoWBC_;
    if (jointPosWBC_.size() < static_cast<Eigen::Index>(info.actuatedDofNum))
    {
      ROS_WARN_THROTTLE(1.0, "[publishHandEndEffectorFK] jointPosWBC_ size %ld < actuatedDofNum %zu",
                        static_cast<long>(jointPosWBC_.size()), info.actuatedDofNum);
      return;
    }
    if (!jointPosWBC_.head(info.actuatedDofNum).allFinite())
      return;

    const auto& model = pinocchioInterfaceWBCPtr_->getModel();
    auto& data = pinocchioInterfaceWBCPtr_->getData();
    if (static_cast<size_t>(model.nq) != info.generalizedCoordinatesNum ||
        info.generalizedCoordinatesNum < info.actuatedDofNum)
    {
      ROS_WARN_THROTTLE(1.0, "[publishHandEndEffectorFK] model.nq %d != generalizedCoordinatesNum %zu",
                        static_cast<int>(model.nq), info.generalizedCoordinatesNum);
      return;
    }

    vector_t q = vector_t::Zero(model.nq);
    q.tail(info.actuatedDofNum) = jointPosWBC_.head(info.actuatedDofNum);
    pinocchio::framesForwardKinematics(model, data, q);

    const int baseFrameId = model.getFrameId(handFkBaseFrame_);
    if (baseFrameId < 0 || static_cast<size_t>(baseFrameId) >= model.frames.size()) {
      ROS_WARN_THROTTLE(1.0, "[publishHandEndEffectorFK] baseFrame %s not found in model",
                        handFkBaseFrame_.c_str());
      return;
    }
    const pinocchio::SE3 basePose = data.oMf[baseFrameId];
    const ros::Time stamp = ros::Time::now();

    for (size_t i = 0; i < handFkFrameNames_.size(); ++i)
    {
      const auto& eeFrame = handFkFrameNames_[i];
      const int eeFrameId = model.getFrameId(eeFrame);
      if (eeFrameId < 0 || static_cast<size_t>(eeFrameId) >= model.frames.size()) {
        ROS_WARN_THROTTLE(1.0, "[publishHandEndEffectorFK] eeFrame %s not found in model", eeFrame.c_str());
        continue;
      }
      const pinocchio::SE3 eeInBase = basePose.inverse() * data.oMf[eeFrameId];

      geometry_msgs::PoseStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = handFkBaseFrame_;
      msg.pose.position.x = eeInBase.translation()[0];
      msg.pose.position.y = eeInBase.translation()[1];
      msg.pose.position.z = eeInBase.translation()[2];
      const Eigen::Quaterniond quat(eeInBase.rotation());
      msg.pose.orientation.x = quat.x();
      msg.pose.orientation.y = quat.y();
      msg.pose.orientation.z = quat.z();
      msg.pose.orientation.w = quat.w();
      handFkPubs_[i].publish(msg);
    }
  }

  void humanoidController::publishHumanoidState(const vector_t& rbdState)
  {
    humanoidState_ << rbdState.segment(3, 3), rbdState.segment(0, 3), rbdState.segment(6 + jointNum_, jointArmNum_);
    humanoidState_.head(2) *= -1; // 坐标系转换为跟kuavo-ros-control仓库一致
    humanoidState_(2) -= initialStateRL_(8); // 减去默认的高度
    std_msgs::Float64MultiArray state_msg;
    state_msg.data.resize(humanoidState_.size());
    for (int i = 0; i < humanoidState_.size(); ++i)
    {
      state_msg.data[i] = humanoidState_(i);
    }
    humanoidStatePublisher_.publish(state_msg);
  }

  humanoidController::~humanoidController()
  {
    stopArmCmdStream();
    controllerRunning_ = false;
    if (mpcThread_.joinable())
    {
      mpcThread_.join();
    }
    std::cerr << "########################################################################";
    std::cerr << "\n### MPC Benchmarking";
    std::cerr << "\n###   Maximum : " << mpcTimer_.getMaxIntervalInMilliseconds() << "[ms].";
    std::cerr << "\n###   Average : " << mpcTimer_.getAverageInMilliseconds() << "[ms]." << std::endl;
    std::cerr << "########################################################################";
    std::cerr << "\n### WBC Benchmarking";
    std::cerr << "\n###   Maximum : " << wbcTimer_.getMaxIntervalInMilliseconds() << "[ms].";
    std::cerr << "\n###   Average : " << wbcTimer_.getAverageInMilliseconds() << "[ms].";
  }

  vector_t humanoidController::computeSeatOffsetCentroidalEnd(
      const humanoid_controller::SitControlManager::SeatJointTargets& end_targets,
      const vector_t& start_centroidal) {
    auto& infoWBC = centroidalModelInfoWBC_;
    if (!end_targets.valid || !rbdConversionsWBC_ || !eeKinematicsWBCPtr_ ||
        start_centroidal.size() != static_cast<Eigen::Index>(infoWBC.stateDim))
      return start_centroidal;

    vector_t rbd = rbdConversionsWBC_->computeRbdStateFromCentroidalModel(start_centroidal, optimizedInput2WBC_mrt_);
    const int j0 = 6;
    const int leg_n = static_cast<int>(std::min(static_cast<size_t>(jointNumReal_),
                                                humanoid_controller::SitControlManager::kLegDof));
    for (int i = 0; i < leg_n; ++i)
      rbd(j0 + i) = end_targets.leg[static_cast<size_t>(i)];
    if (waistNum_ > 0)
      rbd(j0 + jointNumReal_) = end_targets.waist;
    const int arm_base = jointNumReal_ + waistNum_;
    const int arm_n = static_cast<int>(std::min(static_cast<size_t>(armNumReal_),
                                                humanoid_controller::SitControlManager::kArmDof));
    for (int i = 0; i < arm_n; ++i)
      rbd(j0 + arm_base + i) = end_targets.arm[static_cast<size_t>(i)];

    const int v0 = infoWBC.generalizedCoordinatesNum;
    rbd.segment(v0 + j0, infoWBC.actuatedDofNum).setZero();
    rbd.segment(v0, 6).setZero();

    auto minFootHeight = [&](const vector_t& rbd_state) -> scalar_t {
      const vector_t cen = rbdConversionsWBC_->computeCentroidalStateFromRbdModel(rbd_state);
      const auto feet = eeKinematicsWBCPtr_->getPosition(cen);
      scalar_t min_z = 1e9;
      for (const auto& p : feet)
        min_z = std::min(min_z, static_cast<scalar_t>(p.z()));
      return min_z;
    };

    constexpr int kFlatFeetIters = 4;
    for (int iter = 0; iter < kFlatFeetIters; ++iter) {
      const scalar_t min_z = minFootHeight(rbd);
      if (std::abs(min_z) < 1e-5)
        break;
      rbd(5) -= min_z;
    }

    vector_t end_centroidal = rbdConversionsWBC_->computeCentroidalStateFromRbdModel(rbd);
    if (is_simplified_model_ && armNumReal_ > 0) {
      for (int i = 0; i < 2; ++i) {
        const int base = i * armDofReal_;
        for (int j = 0; j < armDofReal_; ++j) {
          const size_t ti = static_cast<size_t>(base + j);
          if (ti >= humanoid_controller::SitControlManager::kArmDof)
            break;
          end_centroidal.tail(armNumReal_)(base + j) = end_targets.arm[ti];
        }
      }
    }
    return end_centroidal;
  }

  void humanoidController::recomputeOptimizedState2WbcWithSeatTargets(
      const humanoid_controller::SitControlManager::SeatJointTargets& targets) {
    if (!targets.valid || !seat_offset_centroidal_plan_ready_)
      return;
    auto& infoWBC = centroidalModelInfoWBC_;
    if (seat_offset_centroidal_start_wbc_.size() != static_cast<Eigen::Index>(infoWBC.stateDim) ||
        seat_offset_centroidal_end_wbc_.size() != static_cast<Eigen::Index>(infoWBC.stateDim))
      return;

    const double a = targets.alpha;
    const vector_t planned =
        (1.0 - a) * seat_offset_centroidal_start_wbc_ + a * seat_offset_centroidal_end_wbc_;
    optimizedState2WBC_mrt_.head(infoWBC.stateDim) = planned;
    centroidal_model::getJointVelocities(optimizedInput2WBC_mrt_, infoWBC).setZero();

    if (is_simplified_model_ && armNumReal_ > 0) {
      for (int i = 0; i < 2; ++i) {
        const int base = i * armDofReal_;
        for (int j = 0; j < armDofReal_; ++j) {
          const size_t ti = static_cast<size_t>(base + j);
          if (ti >= humanoid_controller::SitControlManager::kArmDof)
            break;
          optimizedState2WBC_mrt_.tail(armNumReal_)(base + j) = targets.arm[ti];
        }
      }
      optimizedInput2WBC_mrt_.tail(armNumReal_).setZero();
    }

    ros_logger_->publishValue("/seat/wbc_com_z", planned.size() > 8 ? planned(8) : 0.0);
    ros_logger_->publishValue("/seat/leg_l3_target_rad", targets.leg[2]);
    ros_logger_->publishValue("/seat/centroidal_alpha", a);
  }

  void humanoidController::setupHumanoidInterface(const std::string &taskFile, const std::string &urdfFile, const std::string &referenceFile, const std::string &gaitCommandFile,
                                                  bool verbose,  RobotVersion rb_version)
  {
    HumanoidInterface_ = std::make_shared<HumanoidInterface>(taskFile, urdfFile, referenceFile, gaitCommandFile, rb_version);
    rbdConversions_ = std::make_shared<CentroidalModelRbdConversions>(HumanoidInterface_->getPinocchioInterface(),
                                                                      HumanoidInterface_->getCentroidalModelInfo());
    // **************** create the centroidal model for WBC ***********
    // PinocchioInterface
    auto &modelSettings_ = HumanoidInterface_->modelSettings();
    pinocchioInterfaceWBCPtr_.reset(new PinocchioInterface(centroidal_model::createPinocchioInterface(urdfFile, modelSettings_.jointNamesReal)));
    pinocchioInterfaceEstimatePtr_.reset(new PinocchioInterface(centroidal_model::createPinocchioInterface(urdfFile, modelSettings_.jointNamesReal)));

    vector_t defaultJointState(pinocchioInterfaceWBCPtr_->getModel().nq);
    defaultJointState.setZero();
    auto drake_interface_ = HighlyDynamic::HumanoidInterfaceDrake::getInstancePtr(rb_version, true, 2e-3);
    defaultJointState.head(6 + jointNum_) = drake_interface_->getInitialState().head(6 + jointNum_);

    // CentroidalModelInfo
    centroidalModelInfoWBC_ = centroidal_model::createCentroidalModelInfo(
        *pinocchioInterfaceWBCPtr_, centroidal_model::loadCentroidalType(taskFile), defaultJointState, modelSettings_.contactNames3DoF,
        modelSettings_.contactNames6DoF);
    rbdConversionsWBC_ = std::make_shared<CentroidalModelRbdConversions>(*pinocchioInterfaceWBCPtr_, centroidalModelInfoWBC_);
    CentroidalModelPinocchioMapping pinocchioMapping(centroidalModelInfoWBC_);

    eeKinematicsWBCPtr_ = std::make_shared<PinocchioEndEffectorKinematics>(*pinocchioInterfaceWBCPtr_, pinocchioMapping,
                                                                    modelSettings_.contactNames3DoF);
    eeKinematicsWBCPtr_->setPinocchioInterface(*pinocchioInterfaceWBCPtr_);
  
    eeSpatialKinematicsWBCPtr_ = std::make_shared<PinocchioEndEffectorSpatialKinematics>(*pinocchioInterfaceWBCPtr_, pinocchioMapping,
                                                                                         modelSettings_.contactNames6DoF);
    eeSpatialKinematicsWBCPtr_->setPinocchioInterface(*pinocchioInterfaceWBCPtr_);

    centroidalModelInfoEstimate_ = centroidal_model::createCentroidalModelInfo(
      *pinocchioInterfaceEstimatePtr_, centroidal_model::loadCentroidalType(taskFile), defaultJointState, modelSettings_.contactNames3DoF,
      modelSettings_.contactNames6DoF);



  }

  void humanoidController::joyCallback(const sensor_msgs::Joy::ConstPtr &joy_msg)
  {
    return;
    
  }

  
  void humanoidController::setupMpc()
  {
    if (use_external_mpc_)
      return;
    // mpc_ = std::make_shared<SqpMpc>(HumanoidInterface_->mpcSettings(), HumanoidInterface_->sqpSettings(),
    //                                 HumanoidInterface_->getOptimalControlProblem(), HumanoidInterface_->getInitializer());
    mpc_ = std::make_shared<GaussNewtonDDP_MPC>(HumanoidInterface_->mpcSettings(), HumanoidInterface_->ddpSettings(), HumanoidInterface_->getRollout(),
                                                HumanoidInterface_->getOptimalControlProblem(), HumanoidInterface_->getInitializer());


    // Gait receiver
    auto gaitReceiverPtr =
        std::make_shared<GaitReceiver>(controllerNh_, HumanoidInterface_->getSwitchedModelReferenceManagerPtr(), robotName_);
    // ROS ReferenceManager
    auto rosReferenceManagerPtr = std::make_shared<RosReferenceManager>(robotName_, HumanoidInterface_->getReferenceManagerPtr());
    rosReferenceManagerPtr->subscribe(controllerNh_);
    mpc_->getSolverPtr()->addSynchronizedModule(gaitReceiverPtr);
    mpc_->getSolverPtr()->setReferenceManager(rosReferenceManagerPtr);
    observationPublisher_ = controllerNh_.advertise<ocs2_msgs::mpc_observation>(robotName_ + "_mpc_observation", 1);
  }

  void humanoidController::setupMrt()
  {

    mrtRosInterface_ = std::make_shared<MRT_ROS_Interface>(robotName_);
    mrtRosInterface_->launchNodes(controllerNh_);
    return;
  }

  ocs2_msgs::mpc_flattened_controller humanoidController::createMpcPolicyMsg(const PrimalSolution &primalSolution,
                                                                             const CommandData &commandData,
                                                                             const PerformanceIndex &performanceIndices)
  {
    ocs2_msgs::mpc_flattened_controller mpcPolicyMsg;

    mpcPolicyMsg.initObservation = ros_msg_conversions::createObservationMsg(commandData.mpcInitObservation_);
    mpcPolicyMsg.planTargetTrajectories = ros_msg_conversions::createTargetTrajectoriesMsg(commandData.mpcTargetTrajectories_);
    mpcPolicyMsg.modeSchedule = ros_msg_conversions::createModeScheduleMsg(primalSolution.modeSchedule_);
    mpcPolicyMsg.performanceIndices =
        ros_msg_conversions::createPerformanceIndicesMsg(commandData.mpcInitObservation_.time, performanceIndices);

    switch (primalSolution.controllerPtr_->getType())
    {
    case ControllerType::FEEDFORWARD:
      mpcPolicyMsg.controllerType = ocs2_msgs::mpc_flattened_controller::CONTROLLER_FEEDFORWARD;
      break;
    case ControllerType::LINEAR:
      mpcPolicyMsg.controllerType = ocs2_msgs::mpc_flattened_controller::CONTROLLER_LINEAR;
      break;
    default:
      throw std::runtime_error("MPC_ROS_Interface::createMpcPolicyMsg: Unknown ControllerType");
    }

    // maximum length of the message
    const size_t N = primalSolution.timeTrajectory_.size();

    mpcPolicyMsg.timeTrajectory.clear();
    mpcPolicyMsg.timeTrajectory.reserve(N);
    mpcPolicyMsg.stateTrajectory.clear();
    mpcPolicyMsg.stateTrajectory.reserve(N);
    mpcPolicyMsg.data.clear();
    mpcPolicyMsg.data.reserve(N);
    mpcPolicyMsg.postEventIndices.clear();
    mpcPolicyMsg.postEventIndices.reserve(primalSolution.postEventIndices_.size());

    // time
    for (auto t : primalSolution.timeTrajectory_)
    {
      mpcPolicyMsg.timeTrajectory.emplace_back(t);
    }

    // post-event indices
    for (auto ind : primalSolution.postEventIndices_)
    {
      mpcPolicyMsg.postEventIndices.emplace_back(static_cast<uint16_t>(ind));
    }

    // state
    for (size_t k = 0; k < N; k++)
    {
      ocs2_msgs::mpc_state mpcState;
      mpcState.value.resize(primalSolution.stateTrajectory_[k].rows());
      for (size_t j = 0; j < primalSolution.stateTrajectory_[k].rows(); j++)
      {
        mpcState.value[j] = primalSolution.stateTrajectory_[k](j);
      }
      mpcPolicyMsg.stateTrajectory.emplace_back(mpcState);
    } // end of k loop

    // input
    for (size_t k = 0; k < N; k++)
    {
      ocs2_msgs::mpc_input mpcInput;
      mpcInput.value.resize(primalSolution.inputTrajectory_[k].rows());
      for (size_t j = 0; j < primalSolution.inputTrajectory_[k].rows(); j++)
      {
        mpcInput.value[j] = primalSolution.inputTrajectory_[k](j);
      }
      mpcPolicyMsg.inputTrajectory.emplace_back(mpcInput);
    } // end of k loop

    // controller
    scalar_array_t timeTrajectoryTruncated;
    std::vector<std::vector<float> *> policyMsgDataPointers;
    policyMsgDataPointers.reserve(N);
    for (auto t : primalSolution.timeTrajectory_)
    {
      mpcPolicyMsg.data.emplace_back(ocs2_msgs::controller_data());

      policyMsgDataPointers.push_back(&mpcPolicyMsg.data.back().data);
      timeTrajectoryTruncated.push_back(t);
    } // end of k loop

    // serialize controller into data buffer
    primalSolution.controllerPtr_->flatten(timeTrajectoryTruncated, policyMsgDataPointers);

    return mpcPolicyMsg;
  }

  void humanoidController::setupStateEstimate(const std::string &taskFile, bool verbose, const std::string &referenceFile)
  {
    // 这部分只有下肢，可能需要修改。
    stateEstimate_ = std::make_shared<KalmanFilterEstimate>(HumanoidInterface_->getPinocchioInterface(),
                                                            HumanoidInterface_->getCentroidalModelInfo(), *eeKinematicsPtr_);
    dynamic_cast<KalmanFilterEstimate &>(*stateEstimate_).loadSettings(taskFile, verbose, referenceFile);

    currentObservation_.time = 0;

    // 若 MPC 使用简化模型（例如手臂DOF从14降到8），则在估计器内部再配置一套 WBC/full Pinocchio 模型，仅用于手臂末端接触力估计（保持 MPC 估计主链路维度不变）
    if (is_simplified_model_ && pinocchioInterfaceWBCPtr_ && !is_roban_) 
    {
      std::cout << "set Full Arm Force Model." << std::endl;
      stateEstimate_->setFullArmForceModel(*pinocchioInterfaceWBCPtr_, centroidalModelInfoWBC_);
    }
  }

  void humanoidCheaterController::setupStateEstimate(const std::string & /*taskFile*/, bool /*verbose*/, const std::string & /*referenceFile*/)
  {
    stateEstimate_ = std::make_shared<FromTopicStateEstimate>(HumanoidInterface_->getPinocchioInterface(),
                                                              HumanoidInterface_->getCentroidalModelInfo(), *eeKinematicsPtr_, controllerNh_);
  }

  void humanoidKuavoController::setupStateEstimate(const std::string &taskFile, bool verbose, const std::string &referenceFile)
  {
#ifdef KUAVO_CONTROL_LIB_FOUND
    // auto [plant, context] = drake_interface_->getPlantAndContext();
    stateEstimate_ = std::make_shared<InEkfBaseFilter>(HumanoidInterface_->getPinocchioInterface(),
                                                       HumanoidInterface_->getCentroidalModelInfo(),
                                                       *eeKinematicsPtr_,
                                                       drake_interface_,
                                                       dt_,
                                                       ros_logger_);
    std::cout << "InEkfBaseFilter stateEstimate_ initialized" << std::endl;
#endif
  }

/*****************************************倒地起身*****************************************************************/ 
bool humanoidController::loadMotionTrajectory(const std::string& trajectoryFile) {
  std::ifstream file(trajectoryFile);
  if (!file.is_open()) {
      std::cerr << "Failed to open trajectory file: " << trajectoryFile << std::endl;
      return false;
  }
  
  std::vector<std::vector<double>> csvData;
  std::string line;
  bool firstLine = true;
  int lineNum = 0;
  const int expectedCols = 3 + 4 + (jointNum_ + jointArmNum_ + waistNum_) * 2;
  
  while (std::getline(file, line)) {
      lineNum++;
      if (line.empty()) continue;
      
      std::vector<double> row;
      std::stringstream ss(line);
      std::string value;
      bool parseError = false;
      
      while (std::getline(ss, value, '\t')) {
          if (value.empty()) continue;
          try {
              row.push_back(std::stod(value));
          } catch (const std::exception& e) {
              // 解析失败，可能是表头
              parseError = true;
              break;
          }
      }        
      // 如果是第一行且解析失败，认为是表头，跳过
      if (firstLine && parseError) {
          std::cout << "Detected header line, skipping: " << line.substr(0, std::min(80, (int)line.size())) << "..." << std::endl;
          firstLine = false;
          continue;
      }
      firstLine = false;
      
      if (row.size() == expectedCols) {
          csvData.push_back(row);
      } else if (row.size() > 0 && !parseError) {
          std::cerr << "Warning: Line " << lineNum << " has " << row.size() 
                   << " columns, expected " << expectedCols << " (49)" << std::endl;
      }
  }
  file.close();
  
  int timeSteps = csvData.size();
  if (timeSteps == 0) {
      std::cerr << "No valid data found in CSV file" << std::endl;
      return false;
  }
  
  const int numJoints = jointNum_ + jointArmNum_ + waistNum_;
  motionTrajectory_.time_step_total = timeSteps;
  motionTrajectory_.current_time_step = 0;
  
  motionTrajectory_.body_pos_w.resize(timeSteps, 3);
  motionTrajectory_.body_quat_w.resize(timeSteps, 4);
  motionTrajectory_.joint_pos.resize(timeSteps, numJoints);
  motionTrajectory_.joint_vel.resize(timeSteps, numJoints);
  
  for (int i = 0; i < timeSteps; ++i) {
      const auto& row = csvData[i];
      
      motionTrajectory_.body_pos_w(i, 0) = row[0];
      motionTrajectory_.body_pos_w(i, 1) = row[1];
      motionTrajectory_.body_pos_w(i, 2) = row[2];
      
      motionTrajectory_.body_quat_w(i, 0) = row[3];  // w
      motionTrajectory_.body_quat_w(i, 1) = row[4];  // x
      motionTrajectory_.body_quat_w(i, 2) = row[5];  // y
      motionTrajectory_.body_quat_w(i, 3) = row[6];  // z
      
      for (int j = 0; j < numJoints; ++j) {
          motionTrajectory_.joint_pos(i, j) = row[7 + j];
      }        
      for (int j = 0; j < numJoints; ++j) {
          motionTrajectory_.joint_vel(i, j) = row[7 + numJoints + j];
      }
  }
  if (timeSteps > 0) {
      Eigen::Quaterniond first_quat(
          motionTrajectory_.body_quat_w(0, 0),  // w
          motionTrajectory_.body_quat_w(0, 1),  // x
          motionTrajectory_.body_quat_w(0, 2),  // y
          motionTrajectory_.body_quat_w(0, 3)   // z
      );
      
      Eigen::Matrix3d ref_mat = first_quat.toRotationMatrix();        
      motionTrajectory_.reference_yaw = std::atan2(ref_mat(1, 2), ref_mat(0, 2));
  }    
  return true;
}

Eigen::VectorXd humanoidController::getTrajectoryCommand() {
  if (!trajectoryLoaded_) {
    return Eigen::VectorXd::Zero((jointNum_ + jointArmNum_ + waistNum_) * 2);
  }
  return motionTrajectory_.getCurrentCommand();
}
Eigen::VectorXd humanoidController::getTrajectoryAnchorPos() {
  return motionTrajectory_.getTargetAnchorPos();
}
Eigen::Quaterniond humanoidController::getTrajectoryAnchorQuat() {
  return motionTrajectory_.getTargetAnchorQuat();
}



// Get motion anchor position difference in body frame
Eigen::Vector3d humanoidController::getMotionAnchorPosB(const Eigen::Vector3d& currentBasePos, const Eigen::Quaterniond& currentBaseQuat) {
  if (!trajectoryLoaded_) {
    return Eigen::Vector3d::Zero();
  }
  
  // Get target anchor position and orientation from trajectory
  Eigen::Vector3d targetAnchorPos = motionTrajectory_.getTargetAnchorPos();
  
  // Calculate position difference in body frame using subtract_frame_transforms logic
  // T_12 = T_01^(-1) * T_02, where T_01 is current robot pose, T_02 is target pose
  Eigen::Quaterniond currentQuatInv = currentBaseQuat.inverse();
  Eigen::Vector3d positionDiff = currentQuatInv * (targetAnchorPos - currentBasePos);
  return positionDiff;
}

// Get motion anchor orientation difference in body frame  
Eigen::VectorXd humanoidController::getMotionAnchorOriB(const Eigen::Quaterniond& currentBaseQuat) {
  if (!trajectoryLoaded_) {
    return Eigen::VectorXd::Zero(6);
  }
  
  // Get target anchor orientation from trajectory
  Eigen::Quaterniond targetAnchorQuat = motionTrajectory_.getTargetAnchorQuat();
  // q12 = q10 * q02, where q10 = q01^(-1)
  Eigen::Quaterniond currentQuatInv = currentBaseQuat.inverse();
  Eigen::Quaterniond quatDiff = currentQuatInv * targetAnchorQuat;    
  Eigen::Matrix3d rotMat = quatDiff.toRotationMatrix();    
  // Extract first two columns and reshape row-wise (mat[..., :2].reshape(mat.shape[0], -1))
  Eigen::VectorXd oriDiff(6);
  oriDiff << 
      rotMat(0, 0), rotMat(0, 1),
      rotMat(1, 0), rotMat(1, 1),
      rotMat(2, 0), rotMat(2, 1);
  return oriDiff;
}

/*****************************************倒地起身*****************************************************************/ 


  bool humanoidController::updateSensorDataFromShm()
  {
    if (!use_shm_communication_ || !shm_manager_) {
        return false;
    }

    gazebo_shm::SensorsData sensors_data;
    if (shm_manager_->readSensorsData(sensors_data)) {
        // std::cout << "sensors_data.sensor_time: "<< sensors_data.sensor_time << std::endl;
        if (waistNum_ > 0)
        {
          for (size_t i = 0; i < waistNum_; ++i)
          {
            sensor_data_waist_.jointPos_(i) = sensors_data.joint_data[i].position;
            sensor_data_waist_.jointVel_(i) = sensors_data.joint_data[i].velocity;
            sensor_data_waist_.jointAcc_(i) = 0.0;
            sensor_data_waist_.jointTorque_(i) = sensors_data.joint_data[i].effort;
          }
        }

        SensorData sensor_data;
        sensor_data.resize_joint(jointNumReal_+ armNumReal_ + waistNum_);
        
        // 关节数据
        for (size_t i = 0; i < waistNum_+jointNumReal_+armNumReal_; ++i) {
            sensor_data.jointPos_(i) = sensors_data.joint_data[i].position;
            sensor_data.jointVel_(i) = sensors_data.joint_data[i].velocity;
            sensor_data.jointAcc_(i) = 0.0;  // 加速度在共享内存中未提供
            sensor_data.jointTorque_(i) = sensors_data.joint_data[i].effort;
        }
        
        // IMU数据
        sensor_data.quat_.coeffs() << sensors_data.imu_data.orientation[0],
                                    sensors_data.imu_data.orientation[1],
                                    sensors_data.imu_data.orientation[2],
                                    sensors_data.imu_data.orientation[3];
                                    
        sensor_data.angularVel_ << sensors_data.imu_data.angular_velocity[0],
                                  sensors_data.imu_data.angular_velocity[1],
                                  sensors_data.imu_data.angular_velocity[2];
                                  
        sensor_data.linearAccel_ << sensors_data.imu_data.linear_acceleration[0],
                                   sensors_data.imu_data.linear_acceleration[1],
                                   sensors_data.imu_data.linear_acceleration[2];

        // 填充IMU数据到ROS消息
        kuavo_msgs::sensorsData msg;
        msg.header.stamp = ros::Time(sensors_data.sensor_time);
        msg.header.frame_id = "base_link";
        
        // 关节数据
        for (size_t i = 0; i < waistNum_+jointNumReal_+armNumReal_; ++i) {
            msg.joint_data.joint_q.push_back(sensors_data.joint_data[i].position);
            msg.joint_data.joint_v.push_back(sensors_data.joint_data[i].velocity);
            msg.joint_data.joint_vd.push_back(0.0);
            msg.joint_data.joint_torque.push_back(sensors_data.joint_data[i].effort);
        }
        
        // IMU数据
        msg.imu_data.quat.w = sensors_data.imu_data.orientation[3];
        msg.imu_data.quat.x = sensors_data.imu_data.orientation[0];
        msg.imu_data.quat.y = sensors_data.imu_data.orientation[1];
        msg.imu_data.quat.z = sensors_data.imu_data.orientation[2];
        
        msg.imu_data.gyro.x = sensors_data.imu_data.angular_velocity[0];
        msg.imu_data.gyro.y = sensors_data.imu_data.angular_velocity[1];
        msg.imu_data.gyro.z = sensors_data.imu_data.angular_velocity[2];
        
        msg.imu_data.acc.x = sensors_data.imu_data.linear_acceleration[0];
        msg.imu_data.acc.y = sensors_data.imu_data.linear_acceleration[1];
        msg.imu_data.acc.z = sensors_data.imu_data.linear_acceleration[2];

        // 设置协方差矩阵为零
        sensor_data.orientationCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
        sensor_data.angularVelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
        sensor_data.linearAccelCovariance_ << Eigen::Matrix<scalar_t, 3, 3>::Zero();
        
        // 更新时间戳
        sensor_data.timeStamp_ = ros::Time(sensors_data.sensor_time);
        ros_logger_->publishVector("/state_estimate/imu_data_ori/linearAccel", sensor_data.linearAccel_);
        ros_logger_->publishVector("/state_estimate/imu_data_ori/angularVel", sensor_data.angularVel_);
        
        // 应用滤波器
        sensor_data.linearAccel_ = acc_filter_.update(sensor_data.linearAccel_);
        sensor_data.angularVel_ = gyro_filter_.update(sensor_data.angularVel_);
        
        // 记录数据
        ros_logger_->publishVector("/state_estimate/imu_data_filtered/linearAccel", sensor_data.linearAccel_);
        ros_logger_->publishVector("/state_estimate/imu_data_filtered/angularVel", sensor_data.angularVel_);
        
        // 添加到数据缓冲区
        sensors_data_buffer_ptr_->addData(sensor_data.timeStamp_.toSec(), sensor_data);
        
        // 处理头部关节数据（如果有）
        if (headNum_ > 0 && sensors_data.num_joints == jointNumReal_+armNumReal_+headNum_+waistNum_) {
            int head_start_index = sensors_data.num_joints - headNum_;
            for (size_t i = 0; i < headNum_; ++i) {
                sensor_data_head_.jointPos_(i) = sensors_data.joint_data[i + head_start_index].position;
                sensor_data_head_.jointVel_(i) = sensors_data.joint_data[i + head_start_index].velocity;
                sensor_data_head_.jointAcc_(i) = 0.0;
                sensor_data_head_.jointTorque_(i) = sensors_data.joint_data[i + head_start_index].effort;
                
                // 添加头部关节数据到ROS消息
                msg.joint_data.joint_q.push_back(sensors_data.joint_data[i + head_start_index].position);
                msg.joint_data.joint_v.push_back(sensors_data.joint_data[i + head_start_index].velocity);
                msg.joint_data.joint_vd.push_back(0.0);
                msg.joint_data.joint_torque.push_back(sensors_data.joint_data[i + head_start_index].effort);
            }
        }
        
        if (!is_initialized_) {
            is_initialized_ = true;
        }
        sensor_data_raw_pub_.publish(msg);
        return true;
    }
    return false;
  }

  void humanoidController::publishJointCmdToShm(const kuavo_msgs::jointCmd& jointCmdMsg)
  {
    if (!use_shm_communication_ || !shm_manager_) {
        return;
    }

    gazebo_shm::JointCommand joint_cmd;
    joint_cmd.num_joints = waistNum_ + jointNumReal_ + armNumReal_ + headNum_;

    // 从jointCmdMsg中复制数据到共享内存结构
    for (size_t i = 0; i < joint_cmd.num_joints; ++i) {
        joint_cmd.joint_q[i] = jointCmdMsg.joint_q[i];
        joint_cmd.joint_v[i] = jointCmdMsg.joint_v[i];
        joint_cmd.tau[i] = jointCmdMsg.tau[i];
        joint_cmd.tau_max[i] = jointCmdMsg.tau_max[i];
        joint_cmd.joint_kp[i] = jointCmdMsg.joint_kp[i];
        joint_cmd.joint_kd[i] = jointCmdMsg.joint_kd[i];
        joint_cmd.control_modes[i] = jointCmdMsg.control_modes[i];
    }

    // 写入共享内存
    shm_manager_->writeJointCommandNext(joint_cmd);
  }

  void humanoidController::publishControlCommands(kuavo_msgs::jointCmd& jointCmdMsg)
  {
    // 发布控制命令
#ifdef USE_DDS
    // Publish via DDS when DDS is enabled
    if (dds_client_) {
        // Convert jointCmdMsg to DDS LowCmd_
        unitree_hg::msg::dds_::LowCmd_ low_cmd;
        
        // Initialize motor commands array (35 motors)
        for (size_t i = 0; i < 35; ++i) {
            auto& motor_cmd = low_cmd.motor_cmd()[i];
            if (i < jointCmdMsg.joint_q.size()) {
                // Map data from jointCmdMsg to DDS motor command
                motor_cmd.mode(static_cast<uint8_t>(jointCmdMsg.control_modes[i]));
                motor_cmd.q(static_cast<float>(jointCmdMsg.joint_q[i]));
                motor_cmd.dq(static_cast<float>(jointCmdMsg.joint_v[i]));
                motor_cmd.tau(static_cast<float>(jointCmdMsg.tau[i]));
                motor_cmd.kp(static_cast<float>(jointCmdMsg.joint_kp[i]));
                motor_cmd.kd(static_cast<float>(jointCmdMsg.joint_kd[i]));
                motor_cmd.reserve(0);
            } else {
                // Zero out unused motors
                motor_cmd.mode(0);
                motor_cmd.q(0.0f);
                motor_cmd.dq(0.0f);
                motor_cmd.tau(0.0f);
                motor_cmd.kp(0.0f);
                motor_cmd.kd(0.0f);
                motor_cmd.reserve(0);
            }
        }
        
        // Set mode machine and mode_pr
        low_cmd.mode_machine(1);  // Default mode
        low_cmd.mode_pr(1);       // Default mode
        
        // Calculate and set CRC
        uint32_t crc = Crc32Core((uint32_t*)&low_cmd, (sizeof(low_cmd) >> 2) - 1);
        low_cmd.crc(crc);
        
        dds_client_->publishLowCmd(low_cmd);
    }
#else
    // Use ROS and SHM publishing when DDS is disabled
    if (use_shm_communication_){
      publishJointCmdToShm(jointCmdMsg);
    } 
    jointCmdPub_.publish(jointCmdMsg);
    
    // // 发布到共享内存
    // if (use_shm_communication_) {
    //     publishJointCmdToShm(jointCmdMsg);
    // }
#endif
  }

  void humanoidController::visualizeWrench(const Eigen::VectorXd &wrench, bool is_left)
  {
    if(wrench.size() != 6)
      ROS_ERROR_STREAM("wrench size is not 6");
    // 创建并填充 WrenchStamped 消息
    geometry_msgs::WrenchStamped wrench_msg;
    wrench_msg.header.stamp = ros::Time::now();  // 设置时间戳
    wrench_msg.header.frame_id = "zarm_r7_end_effector";
    if(is_left)
      wrench_msg.header.frame_id = "zarm_l7_end_effector";

    // TODO: 转换到局部坐标系
    // 将优化输入分割到力和力矩字段中
    wrench_msg.wrench.force.x = wrench(0); // 力 x
    wrench_msg.wrench.force.y = wrench(1); // 力 y
    wrench_msg.wrench.force.z = wrench(2); // 力 z

    wrench_msg.wrench.torque.x = wrench(3); // 力矩 x
    wrench_msg.wrench.torque.y = wrench(4); // 力矩 y
    wrench_msg.wrench.torque.z = wrench(5); // 力矩 z

    if(is_left)
      lHandWrenchPub_.publish(wrench_msg);
    else
      rHandWrenchPub_.publish(wrench_msg);
  }

  bool humanoidController::getCurrentGaitNameCallback(kuavo_msgs::getCurrentGaitName::Request &req, kuavo_msgs::getCurrentGaitName::Response &res) {
    if(gaitManagerPtr_) {
      res.gait_name = gaitManagerPtr_->getGaitName(currentObservation_.time);
      res.success = true;
    }
    else{
      res.gait_name = "none";
      res.success = false;
    }
    return true;
  }



  bool humanoidController::transportModeCommandCallback(
      kuavo_msgs::TransportModeCommand::Request &req,
      kuavo_msgs::TransportModeCommand::Response &res)
  {
    if (req.command == req.TRANSPORT_ENTER)
    {
      // TRANSPORT_ENTER: 启动 MPC 驱动插值到搬运低站姿
      if (transport_mode_state_ != TRANSPORT_INACTIVE)
      {
        res.success = false;
        if (transport_mode_state_ == TRANSPORT_INTERPOLATING)
          res.message = "Already entering transport, wait for READY";
        else if (transport_mode_state_ == TRANSPORT_READY)
          res.message = "Already in READY, use TRANSPORT_LOCK to lock joints or EXIT to cancel";
        else if (transport_mode_state_ == TRANSPORT_ACTIVE)
          res.message = "Already in transport ACTIVE mode";
        else
          res.message = "Already in transport mode";
        return true;
      }

      if (isPullUp_)
      {
        res.success = false;
        res.message = "Cannot enter transport: pull-up protection active";
        return true;
      }

      if (is_rl_controller_)
      {
        res.success = false;
        res.message = "Not in MPC mode";
        return true;
      }

      if (!is_stance_mode_)
      {
        res.success = false;
        res.message = "MPC is not in stance mode";
        return true;
      }

      startTransportMPCInterpolation();
      transport_mode_state_ = TRANSPORT_INTERPOLATING;
      ROS_INFO("[HumanoidController] Transport mode INTERPOLATING (MPC-driven)");
      res.success = true;
      res.message = "Transport mode entering";
    }
    else if (req.command == req.TRANSPORT_LOCK)
    {
      // TRANSPORT_LOCK: READY → ACTIVE，CSP 锁死关节
      if (transport_mode_state_ != TRANSPORT_READY)
      {
        res.success = false;
        if (transport_mode_state_ == TRANSPORT_INACTIVE)
          res.message = "Not in transport mode; use TRANSPORT_ENTER first";
        else if (transport_mode_state_ == TRANSPORT_INTERPOLATING)
          res.message = "Still interpolating, wait for READY";
        else if (transport_mode_state_ == TRANSPORT_ACTIVE)
          res.message = "Already locked (ACTIVE)";
        else
          res.message = "Cannot lock from current state";
        return true;
      }

      // 捕获当前关节位置作为 CSP 锁死目标（在 service 线程读，值可能晚一帧，可接受）
      transport_target_pos_.resize(actuatedDofNumReal_);
      transport_target_pos_.setZero();
      transport_target_pos_.head(jointNum_) = jointPosWBC_.head(jointNum_);

      transport_lock_pending_ = true;   // 主循环处理暂停 MPC + 切 ACTIVE
      ROS_INFO("[HumanoidController] Transport LOCK pending");
      res.success = true;
      res.message = "Transport LOCK pending, processing in main loop";
    }
    else if (req.command == req.TRANSPORT_HAND_OVER)
    {
      // TRANSPORT_HAND_OVER: READY/ACTIVE → HANDING_OVER，Joy 将协调 exit
      if (transport_mode_state_ != TRANSPORT_READY && transport_mode_state_ != TRANSPORT_ACTIVE)
      {
        res.success = false;
        res.message = "HAND_OVER only allowed from READY or ACTIVE";
        return true;
      }
      if (transport_mode_state_ == TRANSPORT_READY)
      {
        reset_mpc_ = true;  // 退出 RESET_BASE 插值
        transport_reset_mpc_pending_ = true;  // 主循环先对齐当前状态再插值
      }
      else  // ACTIVE: CSP 锁死期间已暂停 MPC
      {
        reset_mpc_ = true;
        transport_reset_mpc_pending_ = true;  // 同上
      }
      transport_mode_state_ = TRANSPORT_HANDING_OVER;
      ROS_INFO("[HumanoidController] Transport mode HANDING_OVER");
      res.success = true;
      res.message = "Handing over";
    }
    else if (req.command == req.TRANSPORT_FALL_DOWN)
    {
      if (transport_mode_state_ != TRANSPORT_ACTIVE)
      {
        res.success = false;
        res.message = "Fall-down only allowed during transport ACTIVE state";
        return true;
      }
      transport_handoff_to_fallstand_ = true;
      ROS_INFO("[HumanoidController] Transport FALL_DOWN command received, handoff pending");
      res.success = true;
      res.message = "Fall-down triggered";
    }
    else if (req.command == req.TRANSPORT_EXIT)
    {
      if (transport_mode_state_ != TRANSPORT_HANDING_OVER)
      {
        res.success = false;
        if (transport_mode_state_ == TRANSPORT_INTERPOLATING)
          res.message = "Cannot exit during interpolation";
        else if (transport_mode_state_ == TRANSPORT_INACTIVE)
          res.message = "Not in transport mode";
        else
          res.message = "Must HAND_OVER first";
        return true;
      }
      transport_mode_state_ = TRANSPORT_INACTIVE;
      ROS_INFO("[HumanoidController] Transport mode EXITED");
      res.success = true;
      res.message = "Transport mode exited";
    }
    else
    {
      res.success = false;
      res.message = "Unknown command";
    }
    return true;
  }


  void humanoidController::waistCmdCallback(const kuavo_msgs::robotWaistControl::ConstPtr &msg)
  {
    return;
  }


  void humanoidController::getEnableMpcFlagCallback(const std_msgs::Bool::ConstPtr &msg)
  {
    if(msg->data == disable_mpc_)
    {
      ROS_INFO("Received enable mpc value: %s", msg->data ? "true" : "false");
      disable_mpc_ = !msg->data;
    }
    
    if(false == disable_mpc_)
    {
      ROS_INFO("reset Mpc controller");
      reset_mpc_ = true;
    }
  }

  void humanoidController::getEnableWbcFlagCallback(const std_msgs::Bool::ConstPtr &msg)
  {
    if(msg->data == disable_wbc_)
    {
      ROS_INFO("Received enable wbc value: %s", msg->data ? "true" : "false");
      disable_wbc_ = !msg->data;
    }
  }

  void humanoidController::publishWbcArmEndEffectorPose()
  {
    auto& infoWBC = centroidalModelInfoWBC_;
    // publish arm eef pose from WBC
    if (infoWBC.numSixDofContacts > 0 && eeSpatialKinematicsWBCPtr_)
    {
        // Manually update the pinocchio data for the WBC interface, similar to how WBC does it internally.
        auto& wbc_pinocchio_model = pinocchioInterfaceWBCPtr_->getModel();
        auto& wbc_pinocchio_data = pinocchioInterfaceWBCPtr_->getData();
        const auto q_wbc = CentroidalModelPinocchioMapping(centroidalModelInfoWBC_).getPinocchioJointPosition(currentObservationWBC_.state);
        pinocchio::forwardKinematics(wbc_pinocchio_model, wbc_pinocchio_data, q_wbc);
        pinocchio::updateFramePlacements(wbc_pinocchio_model, wbc_pinocchio_data);

        // Call with empty vector to use the pre-updated data
        const auto armPositions = eeSpatialKinematicsWBCPtr_->getPosition(vector_t());
        const auto armOrientations = eeSpatialKinematicsWBCPtr_->getOrientation(vector_t());

        if (armPositions.size() == infoWBC.numSixDofContacts)
        {
            std_msgs::Float64MultiArray pose_msg;
            pose_msg.data.resize(armPositions.size() * 7);
            for (size_t i = 0; i < armPositions.size(); ++i)
            {
                pose_msg.data[i * 7 + 0] = armPositions[i].x();
                pose_msg.data[i * 7 + 1] = armPositions[i].y();
                pose_msg.data[i * 7 + 2] = armPositions[i].z();
                pose_msg.data[i * 7 + 3] = armOrientations[i].x();
                pose_msg.data[i * 7 + 4] = armOrientations[i].y();
                pose_msg.data[i * 7 + 5] = armOrientations[i].z();
                pose_msg.data[i * 7 + 6] = armOrientations[i].w();
            }
            armEefWbcPosePublisher_.publish(pose_msg);
        }
    }
  }

  bool humanoidController::setupCpuIsolation()
  {
    // 先确认 ROS master 可达，避免把“master 偶发不通”误判为“/isolated_cpus 未设”
    if (!ros::master::check()) {
      std::cerr << "[setupCpuIsolation] ROS master " << ros::master::getURI()
                << " unreachable, cannot read /isolated_cpus" << std::endl;
      return false;
    }

    // 从ROS参数获取隔离的CPU核心索引
    std::vector<int> isolated_cpus;
    std::vector<int> actually_isolated_cpus;
    
    // 从全局参数服务器获取隔离CPU列表
    if (ros::param::has("/isolated_cpus")) {
      XmlRpc::XmlRpcValue xml_cpus;
      if (ros::param::get("/isolated_cpus", xml_cpus)) {
        if (xml_cpus.getType() == XmlRpc::XmlRpcValue::TypeArray) {
          for (int i = 0; i < xml_cpus.size(); ++i) {
            try {
              // 检查数组元素是否存在
              if (xml_cpus[i].getType() == XmlRpc::XmlRpcValue::TypeInvalid) {
                std::cerr << "Error: array element " << i << " is invalid" << std::endl;
                continue;
              }
              
              // 尝试转换为double
              double value;
              if (xml_cpus[i].getType() == XmlRpc::XmlRpcValue::TypeInt) {
                value = static_cast<int>(xml_cpus[i]);
              } else if (xml_cpus[i].getType() == XmlRpc::XmlRpcValue::TypeDouble) {
                value = static_cast<double>(xml_cpus[i]);
              } else {
                std::cerr << "Error: array element " << i << " is not a number, type: " << xml_cpus[i].getType() << std::endl;
                continue;
              }
              
              isolated_cpus.push_back(static_cast<int>(value));
            } catch (const std::exception& e) {
              std::cerr << "Error: parameter conversion failed, index " << i << ": " << e.what() << std::endl;
            }
          }
        }
        else{
          std::cerr << "Error: isolated_cpus is not an array, type: " << xml_cpus.getType() << std::endl;
        }
      }
      else{
        std::cerr << "Error: failed to get isolated_cpus parameter" << std::endl;
      }
    } else {
      std::cout << "未设置 /isolated_cpus 参数，跳过CPU亲和性设置" << std::endl;
      return false;
    }
    
    // 检查是否有隔离的核心
    if (isolated_cpus.size() >= 1) {
      bool ruiwo_isolated_core_ = false;
      // 检查CPU核心编号是否有效
      int max_cpu = sysconf(_SC_NPROCESSORS_ONLN);
      std::cout << "系统CPU核心数: " << max_cpu << std::endl;
      
      for (size_t i = 0; i < isolated_cpus.size(); ++i) {
        if (isolated_cpus[i] < 0 || isolated_cpus[i] >= max_cpu) {
          std::cerr << "警告: CPU核心 " << isolated_cpus[i] << " 超出有效范围 [0, " << max_cpu-1 << "]" << std::endl;
          return false;
        }
      }
      
      // 获取 /proc/cmdline 中的 isolcpus 参数列表
      std::vector<int> isolcpus_list;
      std::ifstream cmdline_file("/proc/cmdline");
      if (cmdline_file.is_open()) {
        std::string line;
        std::getline(cmdline_file, line);
        cmdline_file.close();
        
        // 查找 isolcpus 参数
        size_t isolcpus_pos = line.find("isolcpus=");
        if (isolcpus_pos != std::string::npos) {
          size_t start = isolcpus_pos + 9; // "isolcpus=" 长度为9
          size_t end = line.find(' ', start);
          if (end == std::string::npos) end = line.length();
          
          std::string isolcpus_value = line.substr(start, end - start);
          
          // 解析 isolcpus 参数 (格式如: "1,3-5,7")
          size_t pos = 0;
          while (pos < isolcpus_value.length()) {
            size_t comma_pos = isolcpus_value.find(',', pos);
            std::string range = isolcpus_value.substr(pos, comma_pos - pos);
            
            size_t dash_pos = range.find('-');
            if (dash_pos != std::string::npos) {
              // 处理范围
              int start_cpu = std::stoi(range.substr(0, dash_pos));
              int end_cpu = std::stoi(range.substr(dash_pos + 1));
              for (int j = start_cpu; j <= end_cpu; ++j) {
                isolcpus_list.push_back(j);
              }
            } else {
              // 处理单个CPU
              isolcpus_list.push_back(std::stoi(range));
            }
            
            if (comma_pos == std::string::npos) break;
            pos = comma_pos + 1;
          }
          std::cout << "已隔离CPU列表: ";
          for (size_t i = 0; i < isolcpus_list.size(); ++i) {
            if (isolcpus_list[i] == 7){
              ruiwo_isolated_core_ = true;
            }
            std::cout << isolcpus_list[i];
            if (i < isolcpus_list.size() - 1) std::cout << ", ";
          }
          std::cout << std::endl;
        } else {
          std::cout << "未在 /proc/cmdline 中找到 isolcpus 参数" << std::endl;
        }
      } else {
        std::cerr << "警告: 无法打开 /proc/cmdline 文件" << std::endl;
      }
      

      // 判断每个CPU是否在隔离列表中
      for (size_t i = 0; i < isolated_cpus.size(); ++i) {
        int cpu_id = isolated_cpus[i];
        // 检查是否在 isolcpus 列表中
        if (std::find(isolcpus_list.begin(), isolcpus_list.end(), cpu_id) != isolcpus_list.end()) {
          actually_isolated_cpus.push_back(cpu_id);
          std::cout << "CPU " << cpu_id << " 已隔离" << std::endl;
        } else {
          std::cout << "CPU " << cpu_id << " 未隔离" << std::endl;
        }
      }
      if (!ruiwo_isolated_core_){    // 7 号核心未隔离，不允许启动
        std::cout << "7 号核心未隔离，跳过CPU亲和性设置" << std::endl;
        return false;
      }
    } else {
      std::cout << "隔离的核心列表为空，跳过CPU亲和性设置" << std::endl;
      return false;
    }

    // 只有在有真正隔离的CPU时才设置亲和性
    if (actually_isolated_cpus.size() >= 2) {           // 新版本至少需要两个核心： 2 个核心绑定 WBC
      // 设置CPU亲和性到隔离的核心
      cpu_set_t cpuset;
      CPU_ZERO(&cpuset);
      
      // 将所有真正隔离的核心添加到CPU集合中
      for (size_t i = 0; i < actually_isolated_cpus.size(); ++i) {
        CPU_SET(actually_isolated_cpus[i], &cpuset);
      }
      
      std::cout << "设置WBC线程亲和性到隔离核心: ";
      for (size_t i = 0; i < actually_isolated_cpus.size(); ++i) {
        std::cout << actually_isolated_cpus[i];
        if (i < actually_isolated_cpus.size() - 1) std::cout << ", ";
      }
      std::cout << std::endl;
      
      // 设置当前线程的CPU亲和性
      int result = pthread_setaffinity_np(pthread_self(), sizeof(cpuset), &cpuset);
      if (result != 0) {
        std::cerr << "警告: 设置线程CPU亲和性失败，错误码: " << result << " (" << strerror(result) << ")" << std::endl;
        return false;
      } else {
        std::cout << "成功设置CPU亲和性到隔离核心" << std::endl;
        return true;
      }
    } else {
      std::cout << "没有真正隔离的CPU核心或隔离的CPU核心数不足（至少需要2个核心，2个核心绑定WBC控制线程），跳过CPU亲和性设置" << std::endl;
      return false;
    }
  }

  
  bool humanoidController::finishRlToMpcInterpolation(double current_time)
  {
    if (!std::isfinite(current_time) || !currentObservation_.state.allFinite() ||
        currentObservation_.input.size() == 0)
    {
      ROS_ERROR_THROTTLE(1.0, "[Switch/RL->MPC] measured state is not finite, keep RESET_BASE");
      return false;
    }

    if (!mpc_handoff_realign_pending_)
    {
      // 插值计时结束不等于身体已经站稳。速度还在时继续保持终点姿态。
      constexpr double kBaseLinearVelocityLimit = 0.05;   // m/s，与站立切换阈值一致
      constexpr double kBaseAngularVelocityLimit = 0.05;  // rad/s
      constexpr double kArmVelocityLimit = 0.20;          // rad/s
      const int arm_start = jointNumReal_ + waistNum_;
      const bool arm_measured = armNumReal_ > 0 &&
                                jointVelWBC_.size() >= arm_start + armNumReal_ &&
                                jointPosWBC_.size() >= arm_start + armNumReal_;
      const double arm_velocity = arm_measured
                                      ? jointVelWBC_.segment(arm_start, armNumReal_).lpNorm<Eigen::Infinity>()
                                      : std::numeric_limits<double>::infinity();
      vector_t torso_state;
      if (stateEstimate_)
        torso_state = stateEstimate_->getTorsoState();
      const bool torso_ready = torso_state.size() >= 12 && torso_state.allFinite() &&
                               torso_state.segment<3>(6).norm() <= kBaseLinearVelocityLimit &&
                               torso_state.segment<3>(9).norm() <= kBaseAngularVelocityLimit &&
                               stateEstimate_->isTorsoVelocityStable();
      const bool arm_ready = armNumReal_ <= 0 ||
                             (arm_measured &&
                              jointVelWBC_.segment(arm_start, armNumReal_).allFinite() &&
                              arm_velocity <= kArmVelocityLimit);
      if (stateEstimate_ && (!torso_ready || !arm_ready))
      {
        ROS_INFO_THROTTLE(1.0, "[Switch/RL->MPC] measured motion still above stance threshold, keep RESET_BASE (arm_vel=%.3f)",
                          arm_velocity);
        return false;
      }

      vector_t target_input = vector_t::Zero(currentObservation_.input.size());
      const auto& info = centroidalModelInfo_;
      const int force_dim = static_cast<int>(3 * info.numThreeDofContacts);
      if (force_dim >= 24 && target_input.size() >= force_dim && contactForce_.size() >= 9)
      {
        const double fz_left = std::max(0.0, static_cast<double>(contactForce_(2)));
        const double fz_right = std::max(0.0, static_cast<double>(contactForce_(8)));
        for (int i = 0; i < 4; ++i)
          target_input(3 * i + 2) = fz_left / 4.0;
        for (int i = 4; i < 8; ++i)
          target_input(3 * i + 2) = fz_right / 4.0;
      }
      currentObservation_.input = target_input;
      vector_t reset_state = currentObservation_.state;
      if (reset_state.size() >= 6)
        reset_state.head(6).setZero();
      if (arm_measured)
        mpc_handoff_measured_arm_ = jointPosWBC_.segment(arm_start, armNumReal_);
      else
        mpc_handoff_measured_arm_.resize(0);
      const TargetTrajectories target({current_time}, {reset_state}, {target_input});
      mrtRosInterface_->resetMpcNode(target);
      mpc_handoff_realign_pending_ = true;
      ROS_INFO("[Switch/RL->MPC] interpolation done, realign MPC to measured state");
      return false;
    }

    // 重置在独立线程里清计数，主循环可能先收到新策略。用重置代号判断这一轮是否已经完成。
    const auto reset_observation = mrtRosInterface_->getResetObservation();
    const bool reset_settled = reset_observation.requested != 0 &&
                               reset_observation.completed == reset_observation.requested &&
                               reset_observation.policies_since_reset > 1;
    const bool ready = reset_settled &&
                       mrtRosInterface_->initialPolicyReceived() &&
                       mrtRosInterface_->updatePolicy() &&
                       mrtRosInterface_->isPolicyUpdated();
    if (!ready)
    {
      ROS_INFO_THROTTLE(1.0, "[Switch/RL->MPC] waiting for realigned MPC policy (requested=%llu completed=%llu policies=%zu)",
                        static_cast<unsigned long long>(reset_observation.requested),
                        static_cast<unsigned long long>(reset_observation.completed),
                        reset_observation.policies_since_reset);
      return false;
    }

    mpc_handoff_realign_pending_ = false;
    ROS_INFO("[Switch/RL->MPC] realigned MPC policy ready, enter NORMAL");
    return true;
  }

  // ==================== MPC-RL 插值系统实现 ====================
  // 注意：target_torso_pose 输入约定为 [x,y,z, roll,pitch,yaw]，
  // 但 torso_interpolation_result_ 输出到 WBC 时约定为 [x,y,z, yaw,pitch,roll]，
  // 因此代码中会出现 (3)=yaw, (5)=0(roll) 的转换。
  bool humanoidController::startMPCRLInterpolation(double current_time, const vector6_t& target_torso_pose,
                                                  const vector_t& target_arm_pos, bool synchronize_posture)
  {
    const int body_dof = jointNumReal_ + waistNum_ + armNumReal_;
    auto reject = [this](const std::string& reason) {
      ROS_ERROR_STREAM("[Switch/Posture] transition rejected: " << reason);
      haltArmCmdStream();
      std_msgs::Bool stop_msg;
      stop_msg.data = true;
      stop_pub_.publish(stop_msg);
      return false;
    };
    // Validate the complete snapshot before publishing any new trajectory state.
    if (!std::isfinite(current_time) || !target_torso_pose.allFinite() ||
        target_arm_pos.size() != armNumReal_ || !target_arm_pos.allFinite() ||
        jointPosWBC_.size() < body_dof || !jointPosWBC_.head(body_dof).allFinite() ||
        currentObservation_.state.size() < 12 + jointNumReal_ ||
        !currentObservation_.state.allFinite() ||
        initial_status_.size() < 12 + jointNumReal_)
      return reject("invalid pose or joint dimensions");

    vector6_t current_torso_pose = vector6_t::Zero();  // [x,y,z, roll,pitch,yaw]
    current_torso_pose.head<3>() = currentObservation_.state.segment<3>(6);
    current_torso_pose(4) = currentObservation_.state(10);
    current_torso_pose(5) = currentObservation_.state(9);
    const vector_t current_arm_pos = jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_);
    const vector_t current_leg_pos = jointPosWBC_.head(jointNumReal_);
    vector_t leg_start, leg_target;
    try
    {
      // A common measured start prevents a leg-only IK projection on entry.
      leg_start = synchronize_posture ? current_leg_pos :
          torso_position_interpolator_ptr_->getlegJointAngles(
              currentObservation_.state, current_torso_pose, current_leg_pos);
      // Keep the existing fixed-foot, knee-protected IK for the endpoint.
      leg_target = torso_position_interpolator_ptr_->getlegJointAngles(
          currentObservation_.state, target_torso_pose, initial_status_.segment(12, jointNumReal_));
    }
    catch (const std::exception& error)
    {
      return reject(error.what());
    }
    if (leg_start.size() != jointNumReal_ || leg_target.size() != jointNumReal_ ||
        !leg_start.allFinite() || !leg_target.allFinite())
      return reject("invalid leg IK result");

    vector_t joint_start(body_dof), joint_delta(body_dof);
    joint_start.head(jointNumReal_) = leg_start;
    joint_start.segment(jointNumReal_, waistNum_) = jointPosWBC_.segment(jointNumReal_, waistNum_);
    joint_start.tail(armNumReal_) = current_arm_pos;
    joint_delta.head(jointNumReal_) = leg_target - leg_start;
    joint_delta.segment(jointNumReal_, waistNum_) = -joint_start.segment(jointNumReal_, waistNum_);
    joint_delta.tail(armNumReal_) = target_arm_pos - current_arm_pos;
    if (!joint_start.allFinite() || !joint_delta.allFinite())
      return reject("invalid MPC/RL joint interpolation");

    const double torso_distance = std::abs(target_torso_pose(2) - current_torso_pose(2));
    const double arm_distance = joint_delta.tail(armNumReal_).norm();
    const double torso_speed = std::isfinite(torso_interpolation_max_velocity_) && torso_interpolation_max_velocity_ > 0.0
        ? torso_interpolation_max_velocity_ : 0.1;
    const double arm_speed = std::isfinite(arm_interpolation_max_velocity_) && arm_interpolation_max_velocity_ > 0.0
        ? arm_interpolation_max_velocity_ : 1.0;
    constexpr double peak_velocity_factor = 1.875;
    double duration = std::max(torso_distance / torso_speed, arm_distance / arm_speed);
    if (synchronize_posture)
      duration *= peak_velocity_factor;
    duration = std::max(duration, std::max(dt_, 1e-3));

    // 只截断 MPC→AMP。近姿态的原时长低于上限，速度不变；抬手的长插值被压到上限。
    // 关节硬件限速在截断之后计算，仍可以把时长再拉长。
    const bool entering_amp = synchronize_posture && is_rl_controller_ && current_controller_ptr_ &&
        (current_controller_ptr_->getType() == RLControllerType::AMP_CONTROLLER ||
         current_controller_ptr_->getType() == RLControllerType::AMP_WAQ_CONTROLLER ||
         current_controller_ptr_->getType() == RLControllerType::AMP_WILD_IMP_CONTROLLER);
    const double planned_duration = duration;
    constexpr double mpc_to_amp_posture_max_duration = 3.0;
    if (entering_amp)
      duration = std::min(duration, mpc_to_amp_posture_max_duration);

    if (synchronize_posture)
    {
      const auto& velocity_limits = kuavo_settings_.hardware_settings.joint_velocity_limits;
      for (int i = 0; i < body_dof && i < static_cast<int>(velocity_limits.size()); ++i)
      {
        const double limit = velocity_limits[i];
        if (std::isfinite(limit) && limit > 0.0)
          duration = std::max(duration, peak_velocity_factor * std::abs(joint_delta(i)) / limit);
      }
    }
    if (!std::isfinite(duration) || duration <= 0.0)
      return reject("invalid MPC/RL posture interpolation");

    // Commit all limbs and the torso together after validation succeeds.
    synchronize_mpc_rl_posture_ = synchronize_posture;
    joint_interpolation_start_pose_ = std::move(joint_start);
    joint_interpolation_delta_ = std::move(joint_delta);
    torso_interpolation_start_pose_ = current_torso_pose;
    torso_interpolation_target_pose_ = target_torso_pose;
    torso_transition_clock_.reset(current_time);
    torso_interpolation_duration_ = duration;
    torso_interpolation_result_ = current_torso_pose;
    torso_interpolation_result_(3) = current_torso_pose(5);  // WBC: yaw,pitch,roll
    torso_interpolation_result_(5) = 0.0;
    leg_interpolation_result_ = joint_interpolation_start_pose_.head(jointNumReal_ + waistNum_);
    if (!synchronize_posture)
      leg_interpolation_result_.tail(waistNum_).setZero();
    arm_interpolation_result_ = current_arm_pos;
    joint_interpolation_velocity_ = vector_t::Zero(body_dof);
    is_torso_interpolation_active_ = true;
    mpc_handoff_realign_pending_ = false;
    if (planned_duration > duration + 1e-3)
      ROS_INFO("[Switch/%s] synchronized=%d torso %.2fs capped from %.2fs (t=%.2fm a=%.2frad)",
               is_rl_controller_ ? "MPC->RL" : "RL->MPC", synchronize_posture,
               duration, planned_duration, torso_distance, arm_distance);
    else
      ROS_INFO("[Switch/%s] synchronized=%d torso %.2fs (t=%.2fm a=%.2frad)",
               is_rl_controller_ ? "MPC->RL" : "RL->MPC", synchronize_posture,
               duration, torso_distance, arm_distance);
    return true;
  }

  void humanoidController::updateMPCRLInterpolation(double current_time)
  {
    if (!is_torso_interpolation_active_)
      return;
    
    const double elapsed_time = torso_transition_clock_.advance(current_time);
    if (torso_transition_clock_.discontinuity())
      ROS_WARN_THROTTLE(1.0, "[Switch/Posture] control time discontinuity; hold posture phase");
    
    // 计算目标方向向量（xyz）
    // auto mpc_target_pose = mpc_current_target_trajectories_.getDesiredState(current_time).segment<6>(6);
    
    // 基于6D位姿计算距离和方向
    vector6_t direction = torso_interpolation_target_pose_ - currentObservation_.state.segment<6>(6);
    vector3_t pos_direction = direction.segment<3>(0);
    double distance_to_target = std::abs(pos_direction[2]);
    // 计算基于时间的插值进度
    double alpha = std::clamp(elapsed_time / torso_interpolation_duration_, 0.0, 1.0);
    ros_logger_->publishValue("/humanoid_controller/posture_interpolation/alpha", alpha);
    vector6_t interpolated_pose;
    const double progress = synchronize_mpc_rl_posture_ ? quinticBlend(alpha) : alpha;
    interpolated_pose = torso_interpolation_start_pose_ +
                        progress * (torso_interpolation_target_pose_ - torso_interpolation_start_pose_);
    leg_interpolation_result_.head(jointNumReal_) =
        joint_interpolation_start_pose_.head(jointNumReal_) +
        progress * joint_interpolation_delta_.head(jointNumReal_);
    arm_interpolation_result_ =
        joint_interpolation_start_pose_.tail(armNumReal_) +
        progress * joint_interpolation_delta_.tail(armNumReal_);
    if (synchronize_mpc_rl_posture_)
    {
      leg_interpolation_result_.tail(waistNum_) =
          joint_interpolation_start_pose_.segment(jointNumReal_, waistNum_) +
          progress * joint_interpolation_delta_.segment(jointNumReal_, waistNum_);
      const double rate = torso_transition_clock_.discontinuity() ? 0.0 :
          30.0 * alpha * alpha * (1.0 - alpha) * (1.0 - alpha) / torso_interpolation_duration_;
      joint_interpolation_velocity_ = rate * joint_interpolation_delta_;
    }
    // 更新位姿
    torso_interpolation_result_ = interpolated_pose;
    torso_interpolation_result_(3) = stanceState_mrt_(9);  // yaw 保持 stance yaw
    torso_interpolation_result_(5) = 0.0;                  // roll 置 0

    // 发布 /cmd_pose_world 话题 (geometry_msgs::Twist)
    // 注意：Twist 消息中 angular 字段按 [roll, pitch, yaw] 发布
    geometry_msgs::Twist twist_msg;
    twist_msg.linear.x = interpolated_pose(0);  // x位置
    twist_msg.linear.y = interpolated_pose(1);  // y位置
    const vector6_t& command_pose = synchronize_mpc_rl_posture_ ? interpolated_pose : torso_interpolation_target_pose_;
    twist_msg.linear.z = command_pose(2) - default_state_[8];
    twist_msg.angular.x = command_pose(3); // roll
    twist_msg.angular.y = command_pose(4); // pitch
    twist_msg.angular.z = command_pose(5); // yaw
    
    cmdPoseWorldPublisher_.publish(twist_msg);

    // Publish/sample the full endpoint before declaring completion; the last
    // WBC frame must contain the final pose for both legs and arms.
    bool interpolation_done = false;
    if (synchronize_mpc_rl_posture_)
    {
      if (elapsed_time >= torso_interpolation_duration_)
      {
        const int body_dof = jointNumReal_ + waistNum_ + armNumReal_;
        const double torso_vz = std::abs(currentObservation_.state(2));
        const double max_arm_err =
            armNumReal_ > 0 && jointPosWBC_.size() >= body_dof
                ? (arm_interpolation_result_ - jointPosWBC_.segment(jointNumReal_ + waistNum_, armNumReal_))
                      .cwiseAbs()
                      .maxCoeff()
                : 0.0;
        const double max_joint_vel =
            jointVelWBC_.size() >= body_dof
                ? jointVelWBC_.head(body_dof).cwiseAbs().maxCoeff()
                : 0.0;
        const bool settled = distance_to_target < 0.015 &&
                             max_arm_err < 0.05 &&
                             torso_vz < 0.03 &&
                             max_joint_vel < 0.2;
        interpolation_done =
            settled || elapsed_time > torso_interpolation_duration_ + switch_timeout_base_threshold_;
      }
    }
    else
    {
      interpolation_done =
          elapsed_time >= torso_interpolation_duration_ + 0.1 &&
          (distance_to_target < switch_distance_threshold_ ||
           elapsed_time > torso_interpolation_duration_ + switch_timeout_base_threshold_);
    }

    if (interpolation_done)
    {
      is_torso_interpolation_active_ = false;
      is_arm_interpolating_ = false;
      ROS_INFO("[Switch/%s] torso done %.2fs", is_rl_controller_ ? "MPC->RL" : "RL->MPC", elapsed_time);
    }
  }


  //waao:RL发送关节控制信号
  bool humanoidController::buildRLControllerJointCmd(RLControllerBase* controller,
                                                     const ros::Time& time,
                                                     kuavo_msgs::jointCmd& joint_cmd)
  {
    if (controller == nullptr)
    {
      return false;
    }

    joint_cmd = kuavo_msgs::jointCmd();
    joint_cmd.header.stamp = time;

    if (controller->supportsWalkingPhaseSyncSwitch())
    {
      const bool use_phase_sync = rl_to_rl_walking_phase_sync_active_ &&
                                  (controller->getExecutionController() == rl_to_rl_phase_sync_source_controller_ptr_ ||
                                   controller->getExecutionController() == rl_to_rl_phase_sync_target_controller_ptr_);
      controller->setExternalPhaseOverride(use_phase_sync,
                                           std::sin(rl_to_rl_phase_sync_phi_rad_),
                                           std::cos(rl_to_rl_phase_sync_phi_rad_),
                                           rl_to_rl_phase_sync_frequency_hz_);
    }

    vector_t feetPositions = stateEstimate_->getEndEffectorPositions();
    vector_t baseState = stateEstimate_->getTorsoState();
    controller->applyFeetPositions(feetPositions);
    controller->applyBaseState(baseState);
    if (!controller->update(time, getRobotSensorData(), getRobotState(), joint_cmd)) return false;

    const size_t expected_size = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_ + headNum_);

    auto resize_double = [expected_size](std::vector<double>& values, double fill) {
      values.resize(expected_size, fill);
    };

    auto resize_int = [expected_size](std::vector<int>& values, int fill) {
      values.resize(expected_size, fill);
    };

    resize_double(joint_cmd.joint_q, 0.0);
    resize_double(joint_cmd.joint_v, 0.0);
    resize_double(joint_cmd.tau, 0.0);
    resize_double(joint_cmd.tau_ratio, 1.0);
    resize_double(joint_cmd.tau_max, 0.0);
    resize_double(joint_cmd.joint_kp, 0.0);
    resize_double(joint_cmd.joint_kd, 0.0);
    resize_int(joint_cmd.control_modes, 2);

    if (headNum_ > 0)
    {
      vector_t get_head_pos = vector_t::Zero(headNum_);
      head_mtx.lock();
      get_head_pos = desire_head_pos_;
      head_mtx.unlock();
      auto& hardware_settings = kuavo_settings_.hardware_settings;
      const auto& running_settings = kuavo_settings_.running_settings;
      vector_t head_feedback_tau = vector_t::Zero(headNum_);
      if (!is_real_)
      {
        head_feedback_tau =
            head_kp_.cwiseProduct(get_head_pos - sensor_data_head_.jointPos_) +
            head_kd_.cwiseProduct(-sensor_data_head_.jointVel_);
      }

      for (int i3 = 0; i3 < headNum_; ++i3)
      {
        auto vel = (get_head_pos[i3] - sensor_data_head_.jointPos_[i3]) * TO_DEGREE / dt_ * ruiwo_motor_velocities_factor_;
        const double head_limit_vel = hardware_settings.joint_velocity_limits[jointNumReal_ + waistNum_ + armNumReal_ + i3];
        vel = std::clamp(vel, -head_limit_vel, head_limit_vel) * TO_RADIAN;
        (void)vel;

        const auto head_start_index = jointNumReal_ + waistNum_ + armNumReal_;
        double head_kp_cmd = 0.0;
        double head_kd_cmd = 0.0;
        const int n_ruiwo = static_cast<int>(running_settings.ruiwo_kp.size());
        if (!running_settings.ruiwo_kp.empty() &&
            !running_settings.ruiwo_kd.empty() &&
            running_settings.ruiwo_kp.size() == running_settings.ruiwo_kd.size() &&
            n_ruiwo >= headNum_)
        {
          const int base = n_ruiwo - headNum_;
          head_kp_cmd = static_cast<double>(running_settings.ruiwo_kp[base + i3]);
          head_kd_cmd = static_cast<double>(running_settings.ruiwo_kd[base + i3]);
        }
        joint_cmd.joint_q[head_start_index + i3] = get_head_pos(i3);
        joint_cmd.joint_v[head_start_index + i3] = 0.0;
        joint_cmd.joint_kp[head_start_index + i3] = head_kp_cmd;
        joint_cmd.joint_kd[head_start_index + i3] = head_kd_cmd;
        joint_cmd.tau[head_start_index + i3] = head_feedback_tau(i3);
        joint_cmd.tau_ratio[head_start_index + i3] = 1.0;
        joint_cmd.tau_max[head_start_index + i3] = 10.0;
        joint_cmd.control_modes[head_start_index + i3] = 2;
      }
    }

    if (controller->getUseDefaultMotorCspKpkd())
    {
      replaceDefaultEcMotorPdoGait(joint_cmd);
    }

    return true;
  }

  bool humanoidController::tryActivateRLToRLWalkingPhaseSync(RLControllerBase* source_controller,
                                                             RLControllerBase* target_controller,
                                                             double current_time)
  {
    if (source_controller == nullptr || target_controller == nullptr)
    {
      return false;
    }

    source_controller = source_controller->getExecutionController();
    target_controller = target_controller->getExecutionController();
    const bool is_internal_amp_pair = rl_to_rl_blend_owner_ != nullptr;
    ocs2::humanoid::CommandDataRL target_command;
    const bool target_walking = target_controller->getGaitCommandState(target_command) &&
                                target_command.cmdStance_ < 0.5;
    const bool is_amp_depth_pair =
        (source_controller->getType() == RLControllerType::AMP_CONTROLLER &&
         target_controller->getType() == RLControllerType::DEPTH_LOCO_CONTROLLER) ||
        (source_controller->getType() == RLControllerType::DEPTH_LOCO_CONTROLLER &&
         target_controller->getType() == RLControllerType::AMP_CONTROLLER);
    if ((!is_amp_depth_pair && !is_internal_amp_pair) ||
        (is_internal_amp_pair && (!target_walking || !target_controller->hasValidWalkingPhase() ||
         source_controller->getType() == RLControllerType::AMP_WILD_IMP_CONTROLLER ||
         target_controller->getType() == RLControllerType::AMP_WILD_IMP_CONTROLLER)) ||
        !source_controller->supportsWalkingPhaseSyncSwitch() ||
        !target_controller->supportsWalkingPhaseSyncSwitch() ||
        !source_controller->hasValidWalkingPhase())
    {
      clearRLToRLWalkingPhaseSync();
      return false;
    }

    const double source_phi = source_controller->getWalkingPhaseRad();
    const bool target_has_phase = target_controller->hasValidWalkingPhase();
    const double target_phi = target_has_phase ? target_controller->getWalkingPhaseRad() : source_phi;
    const double source_sin = std::sin(source_phi);
    const double target_sin = std::sin(target_phi);
    //waao：两个策略的步态相位必须都在同样的相位
    const bool same_sign = (source_sin * target_sin) >= 0.0;
    //waao：避免在0附近切换
    const bool away_from_boundary = std::abs(source_sin) > rl_to_rl_phase_sync_sin_guard_ &&
                                    std::abs(target_sin) > rl_to_rl_phase_sync_sin_guard_;
    //waao：计算相位差                                
    const double delta_phi = std::atan2(std::sin(source_phi - target_phi),
                                        std::cos(source_phi - target_phi));
    //waao：相位差要足够小才能切换                                    
    const bool delta_small = std::abs(delta_phi) <= rl_to_rl_phase_sync_phi_thresh_rad_;
    if (!same_sign || !away_from_boundary || !delta_small)
    {
      clearRLToRLWalkingPhaseSync();
      ROS_WARN_THROTTLE(0.5,
                        "[Switch/RL->RL] reject: phase sync gate, same_sign=%d away_from_boundary=%d delta=%.3f thresh=%.3f",
                        static_cast<int>(same_sign),
                        static_cast<int>(away_from_boundary),
                        delta_phi,
                        rl_to_rl_phase_sync_phi_thresh_rad_);
      return false;
    }

    rl_to_rl_walking_phase_sync_active_ = true;
    rl_to_rl_phase_sync_source_controller_ptr_ = source_controller;
    rl_to_rl_phase_sync_target_controller_ptr_ = target_controller;
    rl_to_rl_phase_sync_phi_rad_ = source_phi;
    rl_to_rl_phase_sync_source_frequency_hz_ = std::max(source_controller->getWalkingFrequencyHz(), 1e-3);
    rl_to_rl_phase_sync_target_frequency_hz_ =
        std::max(target_has_phase ? target_controller->getWalkingFrequencyHz()
                                  : rl_to_rl_phase_sync_source_frequency_hz_,
                 1e-3);
    rl_to_rl_phase_sync_frequency_hz_ = rl_to_rl_phase_sync_source_frequency_hz_;
    rl_to_rl_phase_sync_delta_phi_rad_ = delta_phi;
    rl_to_rl_phase_sync_last_update_time_ = current_time;

    const double sync_sin = std::sin(rl_to_rl_phase_sync_phi_rad_);
    const double sync_cos = std::cos(rl_to_rl_phase_sync_phi_rad_);
    source_controller->setExternalPhaseOverride(true, sync_sin, sync_cos, rl_to_rl_phase_sync_frequency_hz_);
    target_controller->setExternalPhaseOverride(true, sync_sin, sync_cos, rl_to_rl_phase_sync_frequency_hz_);
    ROS_INFO("[Switch/RL->RL] phase sync phi=%.2f", rl_to_rl_phase_sync_phi_rad_);
    return true;
  }

  void humanoidController::refreshRLToRLSwitchParams()
  {
    controllerNh_.param("/rl_to_rl_switch_duration", rl_to_rl_switch_duration_, rl_to_rl_switch_duration_);
    controllerNh_.param("/rl_to_rl_phase_sync_phi_thresh_rad", rl_to_rl_phase_sync_phi_thresh_rad_, rl_to_rl_phase_sync_phi_thresh_rad_);
    controllerNh_.param("/rl_to_rl_phase_sync_sin_guard", rl_to_rl_phase_sync_sin_guard_, rl_to_rl_phase_sync_sin_guard_);
    controllerNh_.param("/rl_to_rl_phase_sync_k0", rl_to_rl_phase_sync_k0_, rl_to_rl_phase_sync_k0_);
    controllerNh_.param("/rl_to_rl_phase_sync_decay_power", rl_to_rl_phase_sync_decay_power_, rl_to_rl_phase_sync_decay_power_);
    controllerNh_.param("/rl_to_rl_phase_sync_frequency_min_hz", rl_to_rl_phase_sync_frequency_min_hz_, rl_to_rl_phase_sync_frequency_min_hz_);
    controllerNh_.param("/rl_to_rl_phase_sync_frequency_max_hz", rl_to_rl_phase_sync_frequency_max_hz_, rl_to_rl_phase_sync_frequency_max_hz_);
    controllerNh_.param("/rl_to_rl_velocity_dip_enabled", rl_to_rl_velocity_dip_enabled_, rl_to_rl_velocity_dip_enabled_);
    controllerNh_.param("/rl_to_rl_velocity_dip_min_scale", rl_to_rl_velocity_dip_min_scale_, rl_to_rl_velocity_dip_min_scale_);
    controllerNh_.param("/rl_to_rl_velocity_dip_midpoint", rl_to_rl_velocity_dip_midpoint_, rl_to_rl_velocity_dip_midpoint_);
    controllerNh_.param("/rl_to_rl_vmp_amp_target_warmup_duration",
                        rl_to_rl_vmp_amp_target_warmup_duration_,
                        rl_to_rl_vmp_amp_target_warmup_duration_);
    rl_to_rl_velocity_dip_min_scale_ = std::clamp(rl_to_rl_velocity_dip_min_scale_, 0.0, 1.0);
    rl_to_rl_velocity_dip_midpoint_ = std::clamp(rl_to_rl_velocity_dip_midpoint_, 0.05, 0.95);
    rl_to_rl_vmp_amp_target_warmup_duration_ = std::max(rl_to_rl_vmp_amp_target_warmup_duration_, 0.0);
  }

  void humanoidController::applyRLToRLSwitchVelocityProfile(double current_time)
  {
    const auto apply_scale = [](RLControllerBase* controller, double scale) {
      if (controller != nullptr)
      {
        controller->setSwitchVelocityScale(scale);
      }
    };

    if (!rl_to_rl_velocity_dip_enabled_ || !is_rl_to_rl_interpolation_active_ ||
        rl_to_rl_skip_velocity_dip_for_pair_)
    {
      apply_scale(rl_to_rl_live_source_controller_ptr_, 1.0);
      apply_scale(current_controller_ptr_, 1.0);
      return;
    }

    const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);
    const double elapsed = std::max(0.0, current_time - rl_to_rl_switch_start_time_);
    const double alpha = std::clamp(elapsed / duration, 0.0, 1.0);
    const double velocity_scale =
        computeRlToRlVelocityDipScale(alpha, rl_to_rl_velocity_dip_min_scale_, rl_to_rl_velocity_dip_midpoint_);

    apply_scale(rl_to_rl_live_source_controller_ptr_, velocity_scale);
    apply_scale(current_controller_ptr_, velocity_scale);
  }

  void humanoidController::updateRLToRLWalkingPhaseSync(double current_time)
  {
    if (!rl_to_rl_walking_phase_sync_active_ ||
        rl_to_rl_phase_sync_source_controller_ptr_ == nullptr ||
        rl_to_rl_phase_sync_target_controller_ptr_ == nullptr)
    {
      return;
    }

    const double dt_sync = std::max(0.0, current_time - rl_to_rl_phase_sync_last_update_time_);
    rl_to_rl_phase_sync_last_update_time_ = current_time;
    if (dt_sync <= 0.0)
    {
      return;
    }

    const double source_phi = rl_to_rl_phase_sync_source_controller_ptr_->getWalkingPhaseRad();
    const double target_phi = rl_to_rl_phase_sync_target_controller_ptr_->hasValidWalkingPhase()
                                  ? rl_to_rl_phase_sync_target_controller_ptr_->getWalkingPhaseRad()
                                  : source_phi;
    rl_to_rl_phase_sync_source_frequency_hz_ =
        std::max(rl_to_rl_phase_sync_source_controller_ptr_->getWalkingFrequencyHz(), 1e-3);
    rl_to_rl_phase_sync_target_frequency_hz_ =
        std::max(rl_to_rl_phase_sync_target_controller_ptr_->hasValidWalkingPhase()
                     ? rl_to_rl_phase_sync_target_controller_ptr_->getWalkingFrequencyHz()
                     : rl_to_rl_phase_sync_target_frequency_hz_,
                 1e-3);
    rl_to_rl_phase_sync_delta_phi_rad_ = std::atan2(std::sin(source_phi - target_phi),
                                                    std::cos(source_phi - target_phi));

    const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);
    const double alpha_linear =
        std::clamp((current_time - rl_to_rl_switch_start_time_) / duration, 0.0, 1.0);
    //waao：五次多项式插值    
    const double alpha = quinticBlend(alpha_linear);
    const double f_interp = (1.0 - alpha) * rl_to_rl_phase_sync_source_frequency_hz_ +
                            alpha * rl_to_rl_phase_sync_target_frequency_hz_;
    //waao：衰减系数                        
    const double k = rl_to_rl_phase_sync_k0_ *
                     std::pow(std::max(0.0, 1.0 - alpha), rl_to_rl_phase_sync_decay_power_);
    rl_to_rl_phase_sync_frequency_hz_ = rl_to_rl_phase_sync_source_frequency_hz_;
    // rl_to_rl_phase_sync_frequency_hz_ = std::clamp(f_interp + k * rl_to_rl_phase_sync_delta_phi_rad_,
    //                                                rl_to_rl_phase_sync_frequency_min_hz_,
    //                                                rl_to_rl_phase_sync_frequency_max_hz_);
    rl_to_rl_phase_sync_phi_rad_ += 2.0 * M_PI * rl_to_rl_phase_sync_frequency_hz_ * dt_sync;
    rl_to_rl_phase_sync_phi_rad_ = std::fmod(rl_to_rl_phase_sync_phi_rad_, 2.0 * M_PI);
    if (rl_to_rl_phase_sync_phi_rad_ < 0.0)
    {
      rl_to_rl_phase_sync_phi_rad_ += 2.0 * M_PI;
    }
  }

  void humanoidController::clearRLToRLWalkingPhaseSync()
  {
    if (rl_to_rl_phase_sync_source_controller_ptr_ != nullptr)
    {
      rl_to_rl_phase_sync_source_controller_ptr_->setExternalPhaseOverride(false, 0.0, 1.0, 0.0);
    }
    if (rl_to_rl_phase_sync_target_controller_ptr_ != nullptr)
    {
      rl_to_rl_phase_sync_target_controller_ptr_->setExternalPhaseOverride(false, 0.0, 1.0, 0.0);
    }
    rl_to_rl_walking_phase_sync_active_ = false;
    rl_to_rl_phase_sync_source_controller_ptr_ = nullptr;
    rl_to_rl_phase_sync_target_controller_ptr_ = nullptr;
    rl_to_rl_phase_sync_phi_rad_ = 0.0;
    rl_to_rl_phase_sync_frequency_hz_ = 0.0;
    rl_to_rl_phase_sync_source_frequency_hz_ = 0.0;
    rl_to_rl_phase_sync_target_frequency_hz_ = 0.0;
    rl_to_rl_phase_sync_delta_phi_rad_ = 0.0;
    rl_to_rl_phase_sync_last_update_time_ = 0.0;
  }

  void humanoidController::activateRLToRLLiveSourceController(RLControllerBase* source_controller,
                                                              const std::string& source_controller_name,
                                                              const std::string& target_controller_name,
                                                              double current_time,
                                                              const kuavo_msgs::jointCmd& target_joint_cmd,
                                                              bool enable_target_warmup)
  {
    if (source_controller == nullptr)
    {
      stopRLToRLInterpolation();
      return;
    }

    if (rl_to_rl_live_source_controller_ptr_ != nullptr &&
        rl_to_rl_live_source_controller_ptr_ != source_controller)
    {
      if (auto* arm_controller = rl_to_rl_live_source_controller_ptr_->getArmController())
      {
        arm_controller->cancelDefaultPoseReturnForSwitch();
      }
      if (!rl_to_rl_frozen_dance_source_active_)
      {
        rl_to_rl_live_source_controller_ptr_->pause();
      }
      rl_to_rl_live_source_controller_ptr_ = nullptr;
      rl_to_rl_frozen_dance_source_active_ = false;
      rl_to_rl_frozen_dance_source_joint_cmd_ = kuavo_msgs::jointCmd();
    }

    const bool freeze_dance_source =
        source_controller->getType() == RLControllerType::DANCE_CONTROLLER;
    const size_t body_joint_count = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
    if (freeze_dance_source)
    {
      // 切换管理器通常已经暂停 Dance；这里再次保证它保持暂停，pause() 不重置舞蹈时间步。
      source_controller->pause();
      const bool cached_cmd_complete =
          has_last_rl_joint_cmd_ &&
          last_rl_joint_cmd_.joint_q.size() >= body_joint_count &&
          last_rl_joint_cmd_.joint_v.size() >= body_joint_count &&
          last_rl_joint_cmd_.tau.size() >= body_joint_count &&
          last_rl_joint_cmd_.tau_ratio.size() >= body_joint_count &&
          last_rl_joint_cmd_.tau_max.size() >= body_joint_count &&
          last_rl_joint_cmd_.joint_kp.size() >= body_joint_count &&
          last_rl_joint_cmd_.joint_kd.size() >= body_joint_count &&
          last_rl_joint_cmd_.control_modes.size() >= body_joint_count;
      if (!cached_cmd_complete)
      {
        ROS_ERROR("[RL->RL] Refusing to resume Dance source: cached terminal joint_cmd is incomplete.");
        stopRLToRLInterpolation();
        return;
      }
      rl_to_rl_frozen_dance_source_joint_cmd_ = last_rl_joint_cmd_;
      rl_to_rl_frozen_dance_source_active_ = true;
    }
    else
    {
      rl_to_rl_frozen_dance_source_active_ = false;
      rl_to_rl_frozen_dance_source_joint_cmd_ = kuavo_msgs::jointCmd();
    }

    rl_to_rl_live_source_controller_ptr_ = source_controller;
    rl_to_rl_switch_start_time_ = current_time;
    rl_to_rl_source_controller_name_ = source_controller_name;
    rl_to_rl_target_controller_name_ = target_controller_name;
    is_rl_to_rl_interpolation_active_ = true;
    rl_to_rl_target_warmup_active_ = enable_target_warmup;
    rl_to_rl_warmup_blend_armed_ = false;
    if (rl_to_rl_target_warmup_active_)
    {
      rl_to_rl_target_warmup_end_time_ =
          current_time + rl_to_rl_vmp_amp_target_warmup_duration_;
    }
    else
    {
      rl_to_rl_target_warmup_end_time_ = 0.0;
    }
    // A family source is already running and has completed its exit preparation.
    // Resuming SOFT here would request impedance again after its handover to WALK.
    if (!freeze_dance_source && !rl_to_rl_live_source_controller_ptr_->isActive())
    {
#if RL_TO_RL_USE_WARM_RESUME
      rl_to_rl_live_source_controller_ptr_->resumeWarm();
#else
      rl_to_rl_live_source_controller_ptr_->resume();
#endif
    }

    size_t mode_change_count = 0;
    const size_t valid_joint_count = std::min({body_joint_count,
                                               last_rl_joint_cmd_.control_modes.size(),
                                               target_joint_cmd.control_modes.size()});
    for (size_t i = 0; i < valid_joint_count; ++i)
    {
      if (last_rl_joint_cmd_.control_modes[i] != target_joint_cmd.control_modes[i])
      {
        ++mode_change_count;
      }
    }

    ROS_INFO("[RL->RL] Start quintic %s joint_cmd interpolation: %s -> %s, duration=%.3fs, mode_changes=%zu%s",
             freeze_dance_source ? "frozen-Dance-source" : "live",
             source_controller_name.c_str(),
             target_controller_name.c_str(),
             rl_to_rl_switch_duration_,
             mode_change_count,
             rl_to_rl_target_warmup_active_ ? " (target warmup)" : "");
    publishRLToRLSwitchDebugState(0.0,
                                  freeze_dance_source ? "started_frozen_dance" :
                                  (enable_target_warmup ? "started_live_warmup" : "started_live"),
                                  current_time);
  }

  void humanoidController::applyRLToRLLiveInterpolation(double current_time,
                                                        const kuavo_msgs::jointCmd& source_joint_cmd,
                                                        kuavo_msgs::jointCmd& target_joint_cmd)
  {
    if (!is_rl_to_rl_interpolation_active_ || rl_to_rl_live_source_controller_ptr_ == nullptr)
    {
      return;
    }

    const size_t body_joint_count = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
    if (rl_to_rl_target_warmup_active_)
    {
      if (current_time < rl_to_rl_target_warmup_end_time_ ||
          !current_controller_ptr_ || !current_controller_ptr_->isReadyForInterpolation())
      {
        publishRLToRLSwitchDebugState(0.0, "warmup_live", current_time);
        const size_t valid_joint_count = std::min({body_joint_count,
                                                   source_joint_cmd.joint_q.size(),
                                                   source_joint_cmd.joint_v.size(),
                                                   source_joint_cmd.tau.size(),
                                                   source_joint_cmd.tau_max.size(),
                                                   source_joint_cmd.tau_ratio.size(),
                                                   source_joint_cmd.joint_kp.size(),
                                                   source_joint_cmd.joint_kd.size(),
                                                   source_joint_cmd.control_modes.size(),
                                                   target_joint_cmd.joint_q.size(),
                                                   target_joint_cmd.joint_v.size(),
                                                   target_joint_cmd.tau.size(),
                                                   target_joint_cmd.tau_max.size(),
                                                   target_joint_cmd.tau_ratio.size(),
                                                   target_joint_cmd.joint_kp.size(),
                                                   target_joint_cmd.joint_kd.size(),
                                                   target_joint_cmd.control_modes.size()});
        for (size_t i = 0; i < valid_joint_count; ++i)
        {
          target_joint_cmd.joint_q[i] = source_joint_cmd.joint_q[i];
          target_joint_cmd.joint_v[i] = source_joint_cmd.joint_v[i];
          target_joint_cmd.tau[i] = source_joint_cmd.tau[i];
          target_joint_cmd.tau_ratio[i] = source_joint_cmd.tau_ratio[i];
          target_joint_cmd.tau_max[i] = source_joint_cmd.tau_max[i];
          target_joint_cmd.joint_kp[i] = source_joint_cmd.joint_kp[i];
          target_joint_cmd.joint_kd[i] = source_joint_cmd.joint_kd[i];
          target_joint_cmd.control_modes[i] = source_joint_cmd.control_modes[i];
        }
        return;
      }
      if (!rl_to_rl_warmup_blend_armed_)
      {
        rl_to_rl_warmup_blend_armed_ = true;
        rl_to_rl_target_warmup_active_ = false;
        rl_to_rl_switch_start_time_ = current_time;
        ROS_INFO("[RL->RL] target warmup done, begin blend %s -> %s",
                 rl_to_rl_source_controller_name_.c_str(),
                 rl_to_rl_target_controller_name_.c_str());
      }
    }

    const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);
    const double elapsed = std::max(0.0, current_time - rl_to_rl_switch_start_time_);
    const double alpha = std::clamp(elapsed / duration, 0.0, 1.0);
    const double blend = quinticBlend(alpha);
    publishRLToRLSwitchDebugState(alpha,
                                  rl_to_rl_frozen_dance_source_active_ ?
                                      "in_progress_frozen_dance" : "in_progress_live",
                                  current_time);

    const size_t valid_joint_count = std::min({body_joint_count,
                                               source_joint_cmd.joint_q.size(),
                                               source_joint_cmd.joint_v.size(),
                                               source_joint_cmd.tau.size(),
                                               source_joint_cmd.tau_max.size(),
                                               source_joint_cmd.tau_ratio.size(),
                                               source_joint_cmd.joint_kp.size(),
                                               source_joint_cmd.joint_kd.size(),
                                               source_joint_cmd.control_modes.size(),
                                               target_joint_cmd.joint_q.size(),
                                               target_joint_cmd.joint_v.size(),
                                               target_joint_cmd.tau.size(),
                                               target_joint_cmd.tau_max.size(),
                                               target_joint_cmd.tau_ratio.size(),
                                               target_joint_cmd.joint_kp.size(),
                                               target_joint_cmd.joint_kd.size(),
                                               target_joint_cmd.control_modes.size()});

    for (size_t i = 0; i < valid_joint_count; ++i)
    {
      const double source_joint_q_msg = source_joint_cmd.joint_q[i];
      const double source_joint_v_msg = source_joint_cmd.joint_v[i];
      const double source_tau_msg = source_joint_cmd.tau[i];
      const double source_tau_ratio_msg = source_joint_cmd.tau_ratio[i];
      const double source_tau_max_msg = source_joint_cmd.tau_max[i];
      const double source_joint_kp_msg = source_joint_cmd.joint_kp[i];
      const double source_joint_kd_msg = source_joint_cmd.joint_kd[i];
      const int source_control_mode = source_joint_cmd.control_modes[i];
      const double target_joint_q_msg = target_joint_cmd.joint_q[i];
      const double target_joint_v_msg = target_joint_cmd.joint_v[i];
      const double target_tau_msg = target_joint_cmd.tau[i];
      const double target_tau_ratio_msg = target_joint_cmd.tau_ratio[i];
      const double target_tau_max_msg = target_joint_cmd.tau_max[i];
      const double target_joint_kp_msg = target_joint_cmd.joint_kp[i];
      const double target_joint_kd_msg = target_joint_cmd.joint_kd[i];
      const int target_control_mode = target_joint_cmd.control_modes[i];
      const double interpolated_kp_msg = blendScalar(source_joint_kp_msg, target_joint_kp_msg, blend);
      double interpolated_kd_msg = blendScalar(source_joint_kd_msg, target_joint_kd_msg, blend);
#if RL_TO_RL_USE_KD_LOCK
      if (source_joint_kp_msg > 1e-6 && interpolated_kp_msg >= 0.0)
      {
        interpolated_kd_msg = source_joint_kd_msg * std::sqrt(interpolated_kp_msg / source_joint_kp_msg);
      }
      else if (std::abs(source_joint_kp_msg) <= 1e-6)
      {
        interpolated_kd_msg = target_joint_kd_msg;
      }
#endif

      target_joint_cmd.joint_q[i] = blendScalar(source_joint_q_msg, target_joint_q_msg, blend);
      target_joint_cmd.joint_v[i] = blendScalar(source_joint_v_msg, target_joint_v_msg, blend);
      target_joint_cmd.tau[i] = blendScalar(source_tau_msg, target_tau_msg, blend);
      target_joint_cmd.tau_ratio[i] = blendScalar(source_tau_ratio_msg, target_tau_ratio_msg, blend);
      target_joint_cmd.tau_max[i] = blendScalar(source_tau_max_msg, target_tau_max_msg, blend);
      target_joint_cmd.joint_kp[i] = interpolated_kp_msg;
      target_joint_cmd.joint_kd[i] = interpolated_kd_msg;
      target_joint_cmd.control_modes[i] = (alpha < 1.0) ? source_control_mode : target_control_mode;
    }

    if (alpha >= 1.0)
    {
      is_rl_to_rl_interpolation_active_ = false;
      applyRLToRLSwitchVelocityProfile(current_time);
      clearRLToRLWalkingPhaseSync();
      if (rl_to_rl_live_source_controller_ptr_ != nullptr)
      {
        if (auto* arm_controller = rl_to_rl_live_source_controller_ptr_->getArmController())
        {
          arm_controller->cancelDefaultPoseReturnForSwitch();
        }
        if (!rl_to_rl_frozen_dance_source_active_)
        {
          rl_to_rl_live_source_controller_ptr_->pause();
        }
        rl_to_rl_live_source_controller_ptr_ = nullptr;
      }
      const bool finished_frozen_dance = rl_to_rl_frozen_dance_source_active_;
      rl_to_rl_frozen_dance_source_active_ = false;
      rl_to_rl_frozen_dance_source_joint_cmd_ = kuavo_msgs::jointCmd();
      ROS_INFO("[Switch/RL->RL] %s done %s -> %s",
               finished_frozen_dance ? "frozen Dance source" : "live",
               rl_to_rl_source_controller_name_.c_str(),
               rl_to_rl_target_controller_name_.c_str());
      publishRLToRLSwitchDebugState(1.0,
                                    finished_frozen_dance ? "finished_frozen_dance" : "finished_live",
                                    current_time);
      finishRLToRLBlendOwner(true);
    }
  }

  //waao
  /********************************************************************************RL->RL插值实现********************************************************************************/
  void humanoidController::startRLToRLInterpolation(double current_time,
                                                   const std::string& source_controller,
                                                   const std::string& target_controller,
                                                   const Eigen::VectorXd& start_joint_reference,
                                                   const Eigen::VectorXd& target_joint_reference,
                                                   const Eigen::VectorXd& start_joint_kp,
                                                   const Eigen::VectorXd& start_joint_kd,
                                                   const Eigen::VectorXd& start_joint_tau_max,
                                                   const Eigen::VectorXd& start_joint_control_modes,
                                                   const Eigen::VectorXd& start_joint_pd_modes,
                                                   const Eigen::VectorXd& target_joint_kp,
                                                   const Eigen::VectorXd& target_joint_kd,
                                                   const Eigen::VectorXd& target_joint_tau_max,
                                                   const Eigen::VectorXd& target_joint_control_modes,
                                                   const Eigen::VectorXd& target_joint_pd_modes,
                                                   const kuavo_msgs::jointCmd& target_joint_cmd)
  {
    if (rl_to_rl_live_source_controller_ptr_ != nullptr)
    {
      if (auto* arm_controller = rl_to_rl_live_source_controller_ptr_->getArmController())
      {
        arm_controller->cancelDefaultPoseReturnForSwitch();
      }
      if (!rl_to_rl_frozen_dance_source_active_)
      {
        rl_to_rl_live_source_controller_ptr_->pause();
      }
      rl_to_rl_live_source_controller_ptr_ = nullptr;
    }
    rl_to_rl_frozen_dance_source_active_ = false;
    rl_to_rl_frozen_dance_source_joint_cmd_ = kuavo_msgs::jointCmd();

    const size_t body_joint_count = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
    const bool size_ok = start_joint_reference.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_reference.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         start_joint_kp.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         start_joint_kd.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         start_joint_tau_max.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         start_joint_control_modes.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         start_joint_pd_modes.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_kp.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_kd.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_tau_max.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_control_modes.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         target_joint_pd_modes.size() >= static_cast<Eigen::Index>(body_joint_count) &&
                         last_rl_joint_cmd_.joint_q.size() >= body_joint_count &&
                         last_rl_joint_cmd_.joint_v.size() >= body_joint_count &&
                         last_rl_joint_cmd_.tau.size() >= body_joint_count &&
                         last_rl_joint_cmd_.tau_ratio.size() >= body_joint_count &&
                         last_rl_joint_cmd_.tau_max.size() >= body_joint_count &&
                         last_rl_joint_cmd_.joint_kp.size() >= body_joint_count &&
                         last_rl_joint_cmd_.joint_kd.size() >= body_joint_count &&
                         last_rl_joint_cmd_.control_modes.size() >= body_joint_count &&
                         target_joint_cmd.joint_q.size() >= body_joint_count &&
                         target_joint_cmd.joint_v.size() >= body_joint_count &&
                         target_joint_cmd.tau.size() >= body_joint_count &&
                         target_joint_cmd.tau_ratio.size() >= body_joint_count &&
                         target_joint_cmd.tau_max.size() >= body_joint_count &&
                         target_joint_cmd.joint_kp.size() >= body_joint_count &&
                         target_joint_cmd.joint_kd.size() >= body_joint_count &&
                         target_joint_cmd.control_modes.size() >= body_joint_count;
    if (!size_ok)
    {
      ROS_WARN("[Switch/RL->RL] skip: cached RL command dimensions incomplete");
      stopRLToRLInterpolation();
      return;
    }

    rl_to_rl_switch_start_time_ = current_time;
    rl_to_rl_source_controller_name_ = source_controller;
    rl_to_rl_target_controller_name_ = target_controller;
    rl_to_rl_start_joint_reference_ = start_joint_reference.head(body_joint_count);
    rl_to_rl_target_joint_reference_ = target_joint_reference.head(body_joint_count);
    rl_to_rl_start_joint_q_msg_.resize(body_joint_count);
    rl_to_rl_start_joint_v_msg_.resize(body_joint_count);
    rl_to_rl_start_joint_tau_msg_.resize(body_joint_count);
    rl_to_rl_start_joint_tau_ratio_msg_.resize(body_joint_count);
    rl_to_rl_start_joint_kp_.resize(body_joint_count);
    rl_to_rl_start_joint_kd_.resize(body_joint_count);
    rl_to_rl_start_joint_tau_max_.resize(body_joint_count);
    rl_to_rl_start_joint_control_modes_.resize(body_joint_count);
    for (size_t i = 0; i < body_joint_count; ++i)
    {
      rl_to_rl_start_joint_q_msg_[i] = last_rl_joint_cmd_.joint_q[i];
      rl_to_rl_start_joint_v_msg_[i] = last_rl_joint_cmd_.joint_v[i];
      rl_to_rl_start_joint_tau_msg_[i] = last_rl_joint_cmd_.tau[i];
      rl_to_rl_start_joint_tau_ratio_msg_[i] = last_rl_joint_cmd_.tau_ratio[i];
      rl_to_rl_start_joint_kp_[i] = last_rl_joint_cmd_.joint_kp[i];
      rl_to_rl_start_joint_kd_[i] = last_rl_joint_cmd_.joint_kd[i];
      rl_to_rl_start_joint_tau_max_[i] = last_rl_joint_cmd_.tau_max[i];
      rl_to_rl_start_joint_control_modes_[i] = static_cast<double>(last_rl_joint_cmd_.control_modes[i]);
    }
    rl_to_rl_start_joint_pd_modes_ = start_joint_pd_modes.head(body_joint_count);
    rl_to_rl_target_joint_kp_ = target_joint_kp.head(body_joint_count);
    rl_to_rl_target_joint_kd_ = target_joint_kd.head(body_joint_count);
    rl_to_rl_target_joint_tau_max_ = target_joint_tau_max.head(body_joint_count);
    rl_to_rl_target_joint_control_modes_ = target_joint_control_modes.head(body_joint_count);
    rl_to_rl_target_joint_pd_modes_ = target_joint_pd_modes.head(body_joint_count);
    is_rl_to_rl_interpolation_active_ = true;

    ROS_INFO("[Switch/RL->RL] %s -> %s %.2fs",
             source_controller.c_str(), target_controller.c_str(), rl_to_rl_switch_duration_);
    publishRLToRLSwitchDebugState(0.0, "started", current_time);
  }

  void humanoidController::applyRLToRLInterpolation(double current_time, kuavo_msgs::jointCmd& joint_cmd)
  {
    if (!is_rl_to_rl_interpolation_active_ || current_controller_ptr_ == nullptr)
    {
      applyRLToRLSwitchVelocityProfile(current_time);
      return;
    }

    applyRLToRLSwitchVelocityProfile(current_time);

    const size_t body_joint_count = static_cast<size_t>(jointNumReal_ + waistNum_ + armNumReal_);
    const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);
    const double elapsed = std::max(0.0, current_time - rl_to_rl_switch_start_time_);
    const double alpha = std::clamp(elapsed / duration, 0.0, 1.0);
    const double blend = quinticBlend(alpha);
    publishRLToRLSwitchDebugState(alpha, "in_progress", current_time);

    const size_t valid_joint_count = std::min({body_joint_count,
                                               joint_cmd.joint_q.size(),
                                               joint_cmd.joint_v.size(),
                                               joint_cmd.tau.size(),
                                               joint_cmd.tau_max.size(),
                                               joint_cmd.tau_ratio.size(),
                                               joint_cmd.joint_kp.size(),
                                               joint_cmd.joint_kd.size(),
                                               joint_cmd.control_modes.size(),
                                               static_cast<size_t>(rl_to_rl_start_joint_q_msg_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_v_msg_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_tau_msg_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_tau_ratio_msg_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_kp_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_kd_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_tau_max_.size()),
                                               static_cast<size_t>(rl_to_rl_start_joint_control_modes_.size()),
                                               static_cast<size_t>(rl_to_rl_target_joint_reference_.size())});

    for (size_t i = 0; i < valid_joint_count; ++i)
    {
      const double start_joint_q_msg = rl_to_rl_start_joint_q_msg_[i];
      const double start_joint_v_msg = rl_to_rl_start_joint_v_msg_[i];
      const double start_tau_msg = rl_to_rl_start_joint_tau_msg_[i];
      const double start_tau_ratio_msg = rl_to_rl_start_joint_tau_ratio_msg_[i];
      const double start_tau_max_msg = rl_to_rl_start_joint_tau_max_[i];
      const double start_joint_kp_msg = rl_to_rl_start_joint_kp_[i];
      const double start_joint_kd_msg = rl_to_rl_start_joint_kd_[i];
      const int start_control_mode = static_cast<int>(std::lround(rl_to_rl_start_joint_control_modes_[i]));
      const double target_joint_q_msg = joint_cmd.joint_q[i];
      const double target_joint_v_msg = joint_cmd.joint_v[i];
      const double target_tau_msg = joint_cmd.tau[i];
      const double target_tau_ratio_msg = joint_cmd.tau_ratio[i];
      const double target_tau_max_msg = joint_cmd.tau_max[i];
      const double target_joint_kp_msg = joint_cmd.joint_kp[i];
      const double target_joint_kd_msg = joint_cmd.joint_kd[i];
      const int target_control_mode_msg = joint_cmd.control_modes[i];
      const double interpolated_kp_msg = blendScalar(start_joint_kp_msg, target_joint_kp_msg, blend);
      double interpolated_kd_msg = blendScalar(start_joint_kd_msg, target_joint_kd_msg, blend);
#if RL_TO_RL_USE_KD_LOCK
      if (start_joint_kp_msg > 1e-6 && interpolated_kp_msg >= 0.0)
      {
        interpolated_kd_msg = start_joint_kd_msg * std::sqrt(interpolated_kp_msg / start_joint_kp_msg);
      }
      else if (std::abs(start_joint_kp_msg) <= 1e-6)
      {
        interpolated_kd_msg = target_joint_kd_msg;
      }
#endif

      joint_cmd.joint_q[i] = blendScalar(start_joint_q_msg, target_joint_q_msg, blend);
      joint_cmd.joint_v[i] = blendScalar(start_joint_v_msg, target_joint_v_msg, blend);
      joint_cmd.tau[i] = blendScalar(start_tau_msg, target_tau_msg, blend);
      joint_cmd.tau_ratio[i] = blendScalar(start_tau_ratio_msg, target_tau_ratio_msg, blend);
      joint_cmd.tau_max[i] = blendScalar(start_tau_max_msg, target_tau_max_msg, blend);
      joint_cmd.joint_kp[i] = interpolated_kp_msg;
      joint_cmd.joint_kd[i] = interpolated_kd_msg;
      joint_cmd.control_modes[i] = (alpha < 1.0) ? start_control_mode : target_control_mode_msg;
    }

    if (alpha >= 1.0)
    {
      is_rl_to_rl_interpolation_active_ = false;
      applyRLToRLSwitchVelocityProfile(current_time);
      clearRLToRLWalkingPhaseSync();
      ROS_INFO("[Switch/RL->RL] done %s -> %s",
               rl_to_rl_source_controller_name_.c_str(), rl_to_rl_target_controller_name_.c_str());
      publishRLToRLSwitchDebugState(1.0, "finished", current_time);
      finishRLToRLBlendOwner(true);
    }
  }

  void humanoidController::stopRLToRLInterpolation()
  {
    if (is_rl_to_rl_interpolation_active_)
    {
      const double current_time = currentObservation_.time;
      const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);
      const double elapsed = std::max(0.0, current_time - rl_to_rl_switch_start_time_);
      const double progress = std::clamp(elapsed / duration, 0.0, 1.0);
      ROS_WARN("[Switch/RL->RL] stop: %s -> %s at %.1f%%",
               rl_to_rl_source_controller_name_.c_str(),
               rl_to_rl_target_controller_name_.c_str(),
               progress * 100.0);
      publishRLToRLSwitchDebugState(progress, "stopped", current_time);
    }
    else
    {
      publishRLToRLSwitchDebugState(0.0, "idle", currentObservation_.time);
    }
    is_rl_to_rl_interpolation_active_ = false;
    applyRLToRLSwitchVelocityProfile(currentObservation_.time);
    clearRLToRLWalkingPhaseSync();
    rl_to_rl_target_warmup_active_ = false;
    rl_to_rl_warmup_blend_armed_ = false;
    rl_to_rl_target_warmup_end_time_ = 0.0;
    //waao：状态机切换结束后暂停原策略推理
    if (rl_to_rl_live_source_controller_ptr_ != nullptr)
    {
      if (auto* arm_controller = rl_to_rl_live_source_controller_ptr_->getArmController())
      {
        arm_controller->cancelDefaultPoseReturnForSwitch();
      }
      if (!rl_to_rl_frozen_dance_source_active_)
      {
        rl_to_rl_live_source_controller_ptr_->pause();
      }
      rl_to_rl_live_source_controller_ptr_ = nullptr;
    }
    rl_to_rl_frozen_dance_source_active_ = false;
    rl_to_rl_frozen_dance_source_joint_cmd_ = kuavo_msgs::jointCmd();
    rl_to_rl_source_controller_name_.clear();
    rl_to_rl_target_controller_name_.clear();
    finishRLToRLBlendOwner(false);
  }

  void humanoidController::finishRLToRLBlendOwner(bool success)
  {
    auto* owner = rl_to_rl_blend_owner_;
    rl_to_rl_blend_owner_ = nullptr;
    rl_to_rl_skip_velocity_dip_for_pair_ = false;
    if (owner) owner->finishSwitchBlend(success);
  }

  void humanoidController::publishRLToRLSwitchDebugState(double progress,
                                                         const std::string& phase,
                                                         double current_time)
  {
    if (ros_logger_ == nullptr)
      return;

    const double duration = std::max(rl_to_rl_switch_duration_, 1e-3);  //waao：切换时间不能太短
    const double elapsed = std::max(0.0, current_time - rl_to_rl_switch_start_time_);

    ros_logger_->publishValue("/humanoid_controller/rl_to_rl_switch/active",
                              is_rl_to_rl_interpolation_active_ ? 1.0 : 0.0);
    ros_logger_->publishValue("/humanoid_controller/rl_to_rl_switch/progress", progress);
    ros_logger_->publishValue("/humanoid_controller/rl_to_rl_switch/elapsed_time", elapsed);
    ros_logger_->publishValue("/humanoid_controller/rl_to_rl_switch/duration", duration);
    ros_logger_->publishText("/humanoid_controller/rl_to_rl_switch/phase", phase);
    ros_logger_->publishText("/humanoid_controller/rl_to_rl_switch/source_name", rl_to_rl_source_controller_name_);
    ros_logger_->publishText("/humanoid_controller/rl_to_rl_switch/target_name", rl_to_rl_target_controller_name_);
  }
  /****************************************************************************************************************************************************************/

  void humanoidController::startTransportMPCInterpolation()
  {
    // 目标计算方式与 MPC→RL 一致：
    //   x,y = 双脚中心（世界系），脚不动，身体相对脚移动
    //   z   = transport_base_height_（搬运低站姿）
    //   roll = pitch = 0, yaw = 当前
    vector3_t feet_center = stateEstimate_->getFeetCenterPosition();
    feet_center(2) = transport_base_height_;
    vector6_t target_torso = vector6_t::Zero();
    target_torso.segment<3>(0) = feet_center;
    target_torso(3) = 0.0;                       // roll
    target_torso(4) = 0.0;                       // pitch
    target_torso(5) = currentObservation_.state(9);  // yaw

    // 手臂目标：零位（自然下垂，WBC arm tracking 动力学控制）
    vector_t target_arm = vector_t::Zero(armNumReal_);

    stanceState_mrt_ = currentObservation_.state;
    stanceInput_mrt_ = initialInput2WBC_mrt_;
    startMPCRLInterpolation(currentObservation_.time, target_torso, target_arm, false);
    resetting_mpc_state_ = ResettingMpcState::RESET_BASE;


    ROS_INFO("[Switch/Transport] torso z=%.2f", transport_base_height_);
  }

  void humanoidController::waitForNextCycle()
  {
    // 根据当前控制模式选择对应的频率控制
    if (is_rl_controller_ && current_controller_ptr_ != nullptr)
    {
      // RL 模式：委托给当前 RL 控制器的 waitForNextCycle
      current_controller_ptr_->waitForNextCycle();
    }
    else
    {
      // MPC 模式：使用自身的 wbc_rate_
      wbc_rate_->sleep();
    }
  }

  double humanoidController::getControlFrequency() const
  {
    // 根据当前控制模式返回对应的控制频率
    if (is_rl_controller_ && current_controller_ptr_ != nullptr)
    {
      // RL 模式：返回当前 RL 控制器的控制频率
      return current_controller_ptr_->getControlFrequency();
    }
    else
    {
      // MPC 模式：返回 WBC 频率
      return wbc_frequency_;
    }
  }

 } // namespace humanoid_controller
// PLUGINLIB_EXPORT_CLASS(humanoid_controller::humanoidController)
// PLUGINLIB_EXPORT_CLASS(humanoid_controller::humanoidCheaterController)
