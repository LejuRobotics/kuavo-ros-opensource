#pragma once

#include "humanoid_controllers/rl/RLControllerBase.h"
#include "humanoid_controllers/rl/rl_switch_config.h"
#include "humanoid_controllers/rl/rl_controller_types.h"
#include "humanoid_interface/common/TopicLogger.h"
#include "kuavo_msgs/switchController.h"
#include "kuavo_msgs/getControllerList.h"
#include "kuavo_msgs/switchToNextController.h"
#include "kuavo_msgs/ControllerSwitchEvent.h"
#include "kuavo_msgs/GetStringList.h"
#include "kuavo_msgs/SetString.h"
#include "kuavo_msgs/DanceTrajectoryState.h"
#include "kuavo_msgs/robotWaistControl.h"
#include "humanoid_plan_arm_trajectory/RobotActionState.h"
#include "std_srvs/SetBool.h"
#include "std_srvs/Trigger.h"
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>
#include "std_msgs/Int32.h"
#include <map>
#include <vector>
#include <string>
#include <memory>
#include <mutex>
#include <functional>
#include <optional>
#include <ros/ros.h>

#include "humanoid_controllers/util/TopicMonitor.h"

namespace humanoid_controller
{
  class AmpAssembleController;
  /**
   * @brief RL控制器管理类
   * 提供控制器的加载、切换、查询等功能
   */
  class RLControllerManager
  {
  public:
    enum class SwitchMotionState
    {
      STANCE,
      STATIONARY,
      WALKING
    };

    /**
     * @brief 构造函数
     */
    RLControllerManager();

    /**
     * @brief 析构函数
     */
    ~RLControllerManager();

    /**
     * @brief 添加控制器
     * @param name 控制器名称
     * @param controller 控制器指针（所有权转移）
     * @return 是否添加成功
     */
    bool addController(const std::string& name, std::unique_ptr<RLControllerBase> controller);

    /**
     * @brief 根据名称获取控制器
     * @param name 控制器名称
     * @return 控制器指针，如果不存在返回nullptr
     */
    RLControllerBase* getControllerByName(const std::string& name);

    /**
     * @brief 根据索引获取控制器
     * @param index 控制器索引（从0开始）
     * @return 控制器指针，如果索引无效返回nullptr
     */
    RLControllerBase* getControllerByIndex(size_t index);

    /**
     * @brief 根据类型获取控制器
     * @param type 控制器类型
     * @return 控制器指针，如果不存在返回nullptr
     */
    RLControllerBase* getControllerByType(RLControllerType type);

    /**
     * @brief 根据名称获取控制器类型
     * @param name 控制器名称
     * @return 控制器类型，如果不存在返回RLControllerType::MPC
     */
    RLControllerType getControllerTypeByName(const std::string& name);

    /**
     * @brief 根据索引获取控制器类型
     * @param index 控制器索引
     * @return 控制器类型，如果索引无效返回RLControllerType::MPC
     */
    RLControllerType getControllerTypeByIndex(size_t index);

    /**
     * @brief 切换当前控制器
     * @param name 控制器名称（空字符串表示切换到MPC控制器）
     * @return 请求是否被接受；VMP->AMP 返回 true 时可能仍在等待手臂归零
     */
    bool switchController(const std::string& name);

    /**
     * @brief 切换当前控制器（根据类型）
     * @param type 控制器类型
     * @return 是否切换成功
     */
    bool switchController(RLControllerType type);

    /**
     * @brief 获取当前控制器指针
     * @return 当前控制器指针，如果当前是MPC控制器则返回nullptr
     */
    RLControllerBase* getCurrentController();

    /**
     * @brief 当前 RL 控制器是否允许手臂动作期间继续行走
     */
    bool currentControllerAllowsWalkingDuringArmAction() const;

    RLControllerBase* getLastController()
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      return last_controller_ptr_;
    }

    void registerWalkingCommandBlockCallback(std::function<bool()> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      walking_command_block_callback_ = std::move(callback);
    }

    /**
     * @brief 注册控制器激活完成回调
     *
     * RL 回调发生在目标控制器 resume/reset 完成且 current_controller_name_ 已更新之后；
     * 切回 MPC 时使用名称 "mpc" 和类型 MPC。
     * 用于让上层清理仅属于上一个控制器的待处理命令。
     * 返回 true 表示该次激活还需要把全局手臂模式重置为 mode1。
     */
    void registerControllerActivatedCallback(
        std::function<bool(const std::string&, RLControllerType)> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      controller_activated_callback_ = std::move(callback);
    }

    /**
     * @brief 获取当前控制器类型
     * @return 当前控制器类型
     */
    RLControllerType getCurrentControllerType();

    /**
     * @brief 获取当前控制器名称
     * @return 当前控制器名称，如果是MPC控制器则返回空字符串
     */
    std::string getCurrentControllerName();

    /**
     * @brief 检查控制器是否存在
     * @param name 控制器名称
     * @return 是否存在
     */
    bool hasController(const std::string& name);

    /**
     * @brief 检查指定类型的控制器是否存在
     * @param type 控制器类型
     * @return 是否存在
     */
    bool hasController(RLControllerType type);

    /**
     * @brief 获取所有控制器名称列表
     * @return 控制器名称列表
     */
    std::vector<std::string> getControllerNames();

    /**
     * @brief 获取控制器数量
     * @return 控制器数量
     */
    size_t getControllerCount();

    /**
     * @brief 切换到BASE控制器（MPC控制器）
     */
    void switchToBaseController();

    /**
     * @brief 检查当前是否为BASE控制器
     * @return 是否为BASE控制器
     */
    bool isBaseController();

    /**
     * @brief 从配置文件加载控制器列表
     * @param config_file 控制器列表配置文件路径（YAML格式）
     * @param version_config_dir 版本配置目录路径（用于解析相对路径）
     * @param nh ROS节点句柄
     * @param ros_logger ROS日志发布器（可选，可以为nullptr）
     * @return 是否加载成功
     */
    bool loadControllersFromConfig(const std::string& config_file, 
                                   const std::string& version_config_dir,
                                   ros::NodeHandle& nh,
                                   ocs2::humanoid::TopicLogger* ros_logger = nullptr);

    /**
     * @brief 获取倒地起身控制器的名称
     * @return 倒地起身控制器的名称，如果不存在返回空字符串
     */
    std::string getFallStandControllerName();

    /**
     * @brief 检查当前是否为BASE控制器（用于更新is_rl_controller_状态）
     * @return 如果当前是BASE控制器返回true，否则返回false
     */
    bool isBaseControllerActive();

    /**
     * @brief 初始化ROS服务
     * @param nh ROS节点句柄
     * @return 是否初始化成功
     */
    bool initializeRosServices(ros::NodeHandle& nh);
    
    /**
     * @brief 设置是否直接切换到RL控制器（跳过MPC过渡）
     */
    void setDirectSwitchToRL(bool direct)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      direct_switch_to_rl_ = direct;
    }

    /**
     * @brief 获取当前是否直接切换到RL控制器（跳过MPC过渡）
     */
    bool getDirectSwitchToRL() const
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      return direct_switch_to_rl_;
    }

    /**
     * @brief 更新MPC控制器的stance状态（由humanoidController调用）
     * @param is_stance 是否处于stance模式
     * @param gait_name 当前步态名称
     */
    void setMpcStanceState(bool is_stance, const std::string& gait_name);

    // AMP→MPC 归位终点。空向量表示仍用手臂控制器自己的默认位。
    void setMpcStandArmPos(const Eigen::VectorXd& arm_pos);

    /**
     * @brief 获取WALK_CONTROLLER类型的控制器列表（包括BASE控制器）
     * @return WALK_CONTROLLER类型的控制器名称列表
     */
    std::vector<std::string> getWalkControllerList();

    /**
     * @brief 获取已加载的舞蹈控制器名称列表（顺序与 rl_controllers.yaml 中 DANCE_CONTROLLER 项一致）
     */
    std::vector<std::string> getDanceControllerList();

    /**
     * @brief 按名称切换到指定舞蹈控制器（须为 getDanceControllerList() 中的名字）
     * @return 是否切换成功
     */
    bool switchToDanceControllerByName(const std::string& name);

    /**
     * @brief 按在舞蹈列表中的索引切换（0 为第一个舞蹈）
     * @return 是否切换成功
     */
    bool switchToDanceControllerByIndex(size_t index);

    /**
     * @brief 若当前为舞蹈控制器，返回其在 getDanceControllerList() 中的索引；否则返回 -1
     */
    int getCurrentDanceControllerIndex() const;

    /**
     * @brief 获取共享的 dance_trajectory_state publisher 句柄
     *
     * 所有 DanceController 共用此 publisher，避免每个实例自行 advertise 制造启动期
     * 多 publisher race。
     * 返回值 ros::Publisher 内部为引用计数共享，拷贝安全。
     */
    const ros::Publisher& getDanceTrajectoryStatePublisher() const
    {
      return dance_trajectory_state_pub_;
    }

    /**
     * @brief 注册倒地状态回调函数
     * @param callback 回调函数，参数为FallStandState枚举值（0=STANDING, 1=FALL_DOWN）
     */
    void registerFallDownStateCallback(std::function<void(int)> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      fall_down_state_callback_ = callback;
    }

    /**
     * @brief 注册躯干速度回调函数
     * @param callback 回调函数，返回12维躯干状态向量 [x, y, z, yaw, pitch, roll, vx, vy, vz, angularVx, angularVy, angularVz]
     */
    // Called by the control loop after estimation; service threads read a locked snapshot.
    void updateAmpMpcSafety(bool stationary, const ros::Time& sensor_stamp);

    void registerTorsoStabilityCallback(std::function<bool()> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      torso_stability_callback_ = callback;
    }

    /**
     * @brief 注册静止物理条件回调（躯干线速度接近零且双脚可靠接触）
     */
    void registerStationaryPhysicalStateCallback(std::function<bool()> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      stationary_physical_state_callback_ = callback;
    }

    /**
     * @brief 注册 walking 相位同步切换保护回调
     * @param callback 回调函数。返回 true 表示允许切换，false 表示阻止切换，并通过 message 给出原因
     */
    void registerWalkingPhaseSyncSwitchGuardCallback(
        std::function<bool(const std::string&, const std::string&, std::string&)> callback)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex_);
      walking_phase_sync_switch_guard_callback_ = callback;
    }

    /**
     * @brief 检查躯干速度是否稳定（从状态估计器获取）
     * @return 如果速度稳定返回true，否则返回false
     */
    bool isTorsoVelocityStable();

    /**
     * @brief walking 状态下 AMP/DEPTH 直切的额外保护检查
     * @param target_name 目标控制器名称
     * @param message 检查失败时返回原因
     * @return true 表示允许切换
     */
    bool checkWalkingPhaseSyncSwitchGuard(const std::string& target_name, std::string& message);

    /**
     * @brief 当前切换请求是否允许在walking状态下绕过torso稳定性检查
     */
    bool allowWalkingPhaseSyncSwitchRequest(const std::string& target_name);

    /**
     * @brief 处理挂起的行走态 RL->RL 切换请求
     */
    void processPendingWalkingSwitchRequest();

    /**
     * @brief 在控制周期中更新当前 RL 控制器的站立/静止/行走状态
     */
    void updateSwitchMotionState();

    /**
     * @brief 获取最近一次成功切换采用的运动状态
     */
    SwitchMotionState getLastSwitchMotionState() const;

    /**
     * @brief 当前是否存在挂起的行走态 RL->RL 切换请求
     */
    bool hasPendingWalkingSwitchRequest() const;

    /**
     * @brief 获取挂起的行走态 RL->RL 切换目标控制器名称
     */
    std::string getPendingWalkingSwitchTargetName() const;

    /**
     * @brief 处理按名称切换控制器的公共逻辑
     */
    bool handleSwitchControllerByNameRequest(const std::string& target_name,
                                             bool only_rl_to_rl,
                                             std::string& message);

    /**
     * @brief 记录外部手臂控制活动。由 humanoidController 在手臂控制模式切到 external control 后调用。
     */
    void notifyExternalArmControlActivity();

    /**
     * @brief 控制周期中处理自动控制器切换。
     */
    void processAutoControllerSwitch(bool outer_blend_active = false);

    /**
     * @brief 自动切换缓冲期间是否应暂缓行走速度命令执行。
     */
    bool shouldBufferWalkingCommand() const;

    /**
     * @brief 自动切换缓冲期间是否应暂缓手臂/腰外部控制命令执行。
     */
    bool shouldBufferExternalControlCommand() const;

    /**
     * @brief 当前控制器是否允许执行行走速度命令。
     */
    bool isWalkingCommandExecutionAllowed() const;

    /**
     * @brief 当前控制器是否允许执行手臂/腰外部控制命令。
     */
    bool isExternalControlCommandExecutionAllowed() const;

    /**
     * @brief 待切换MPC：手臂归位后自动补触发
     * @return 已触发返回 true；仍在等返回 false
     */
    bool tryPendingMpcSwitch();

    /**
     * @brief Complete a deferred VMP->AMP switch after the VMP arm reaches its default pose.
     */
    bool tryPendingVmpToAmpSwitch();

    bool isVmpToAmpSwitchPending() const;

  private:
    bool ampMpcSwitchReadyLocked() const;
    bool ampMpcSampleFreshLocked() const;
    bool ampMpcStationarySampleReadyLocked() const;
    bool directMpcManipulateEntryReadyLocked() const;
    bool amp_mpc_stationary_ = false;
    ros::Time amp_mpc_sensor_stamp_;
    ros::WallTime amp_mpc_sample_wall_time_;
    bool direct_mpc_stopped_command_ = false;
    bool direct_mpc_walking_intent_ = false;
    bool direct_mpc_arm_auto_ready_ = false;
    bool switchControllerWithEntryMember(const std::string& name, const std::string& entry_member);
    enum class AutoSwitchCommandBufferType
    {
      NONE,
      WALKING,
      EXTERNAL_CONTROL
    };

    struct AutoControllerSwitchConfig
    {
      bool enabled = false;
      std::string manipulation_controller;
      std::string walking_controller;
      double cmd_vel_linear_threshold = 0.02;
      double cmd_vel_angular_threshold = 0.02;
      double cmd_vel_command_hold_time = 0.5;
      double external_command_hold_time = 0.5;
      double min_switch_interval = 1.0;
      bool walking_switch_require_stance = true;
      double switch_command_buffer_time = 0.0;
    };

    void loadAutoControllerSwitchConfig(const std::string& config_file);
    void cmdVelAutoSwitchCallback(const geometry_msgs::Twist::ConstPtr& msg);
    void gaitNameAutoSwitchCallback(const std_msgs::String::ConstPtr& msg);
    void armControlModeAutoSwitchCallback(const std_msgs::Float64MultiArray::ConstPtr& msg);
    void waistAutoSwitchCallback(const kuavo_msgs::robotWaistControl::ConstPtr& msg);
    void waistEnableAutoSwitchCallback(const std_msgs::Bool::ConstPtr& msg);
    void robotActionStateAutoSwitchCallback(const humanoid_plan_arm_trajectory::RobotActionState::ConstPtr& msg);
    bool isRobotActionActiveForAutoSwitchLocked(const ros::Time& now) const;
    void recordExternalArmControlActivityLocked(const ros::Time& now);
    void recordExternalWaistControlActivityLocked(const ros::Time& now);
    bool hasRecentExternalControlActivityLocked(const ros::Time& now) const;
    bool latestCmdVelRequestsWalkingLocked() const;
    bool latestGaitNameRequestsWalkingLocked() const;
    bool shouldBufferCommandLocked(AutoSwitchCommandBufferType type, const ros::Time& now) const;
    void armAutoSwitchCommandBufferLocked(AutoSwitchCommandBufferType type, const ros::Time& now);
    void evaluateAutoControllerSwitch(const std::string& reason);

    /**
     * @brief mode0 的 AMP 手臂先归位到 mode1，再允许切入行走控制器
     * @return true 表示本次切换已经进入等待队列，调用方不应立即切换
     */
    bool deferWalkingSwitchUntilArmReadyLocked(const std::string& target_name);

    /**
     * @brief 处理 AMP 手臂归位完成后挂起的 AMP->AMP_Wild 切换
     */
    void processPendingArmPreparedSwitch();

    /**
     * @brief 清除 AMP 手臂归位切换请求，调用方必须持有 mutex_
     */
    void clearPendingArmPreparedSwitchLocked(const std::string& reason = "");

    /**
     * @brief 异步切换手臂控制模式
     * @param mode 目标手臂控制模式
     */
    void changeArmCtrlModeAsync(int mode, const std::string& expected_controller_name = "",
                                 bool restart_incremental_ik = false);
    void publishQuestArmMode(int mode);

    /**
     * @brief 加载 depth_loco_controller 切换前检查的 ROS 参数
     */
    void loadDepthHistoryCheckParams(ros::NodeHandle& nh);

    /**
     * @brief 检查 depth_loco_controller 切换前的深度历史话题状态
     * @param log 是否打印检查结果日志（仅做"能否切换"探测时传 false 以免刷屏）
     */
    bool isDepthHistoryTopicAvailable(bool log = true);

    /**
     * @brief 周期刷新 depth_loco_controller 是否允许切换的缓存标志
     */
    void updateDepthHistorySwitchFlag(const ros::TimerEvent& event);

    /**
     * @brief 读取 depth_loco_controller 是否允许切换的缓存标志
     */
    bool canSwitchToDepthWalkController() const;

    /**
     * @brief 只读探测：在不改变任何状态的前提下，判断"此刻"能否切换到名为 name 的控制器
     *        （name 为空字符串表示 MPC）。只检查目标侧的前置条件（目标已加载、当前在 MPC 时
     *        需处于 stance、depth_loco_controller 需深度话题可用等），不检查"当前控制器是否
     *        允许退出"——后者由调用方在循环外做一次性硬前置判断。
     */
    bool canSwitchTo(const std::string& name, std::string* reason = nullptr);

    /**
     * @brief 从 current_index 出发，沿 dir 方向（+1=下一个，-1=上一个）在 walk_controllers_
     *        环里找第一个"此刻可切换"的控制器索引（用 canSwitchTo 判定，跳过不可用的）。
     * @return 找到则返回该索引；环里没有任何可切换的控制器则返回 -1。
     */
    int findNextSwitchableIndex(int current_index, int dir,
                                std::vector<std::string>* skipped_reasons = nullptr);

    /**
     * @brief 将主动切换失败原因写入 ROS log
     */
    void logSwitchBlocked(const std::string& reason) const;

    /**
     * @brief 启动深度历史话题后台监控（常驻订阅 + 频率缓存）
     */
    void startDepthHistoryMonitor();

    /**
     * @brief 深度历史话题回调（更新频率缓存）
     */
    // 已迁移到 TopicMonitor 内部回调

    /**
     * @brief ROS服务回调：切换控制器
     */
    bool switchControllerCallback(kuavo_msgs::switchController::Request &req, 
                                   kuavo_msgs::switchController::Response &res);

    /**
     * @brief ROS话题回调：外部导航按名字请求RL->RL切换
     */
    void navSwitchControllerByNameCallback(const std_msgs::String::ConstPtr& msg);

    /**
     * @brief ROS服务回调：获取控制器列表
     */
    bool getControllerListCallback(kuavo_msgs::getControllerList::Request &req, 
                                   kuavo_msgs::getControllerList::Response &res);

    /**
     * @brief ROS服务回调：切换到下一个控制器
     */
    bool switchToNextControllerCallback(kuavo_msgs::switchToNextController::Request &req, 
                                        kuavo_msgs::switchToNextController::Response &res);

    /**
     * @brief ROS服务回调：切换到上一个控制器
     */
    bool switchToPreviousControllerCallback(kuavo_msgs::switchToNextController::Request &req, 
                                            kuavo_msgs::switchToNextController::Response &res);
    
    /**
     * @brief ROS服务回调：设置RL切换模式（是否直接切换）
     */
    bool setRLSwitchModeCallback(std_srvs::SetBool::Request &req,
                                 std_srvs::SetBool::Response &res);

    /**
     * @brief ROS服务回调：设置倒地状态
     */
    bool setFallDownStateCallback(std_srvs::SetBool::Request &req,
                                  std_srvs::SetBool::Response &res);

    /**
     * @brief ROS服务回调：切换到VMP控制器
     */
    bool switchToVMPControllerCallback(std_srvs::Trigger::Request &req,
                                       std_srvs::Trigger::Response &res);

    /**
     * @brief ROS服务回调：/humanoid_controller/switch_to_dance_controller (SetString)
     * data 空：第一个舞蹈；#0/#1 为列表下标；否则为舞蹈控制器名
     */
    bool switchDanceControllerByStringCallback(kuavo_msgs::SetString::Request &req,
                                               kuavo_msgs::SetString::Response &res);

    /**
     * @brief ROS服务回调：获取舞蹈控制器名称列表
     */
    bool getDanceControllerListCallback(kuavo_msgs::GetStringList::Request &req,
                                        kuavo_msgs::GetStringList::Response &res);

    /**
     * @brief 更新按类型分组的控制器列表
     */
    void updateControllerListsByType();

    /**
     * @brief 挂起一个行走态 RL->RL 切换请求，等待 guard 条件满足后自动执行
     */
    void queuePendingWalkingSwitchRequest(const std::string& target_name, const std::string& reason);

    /**
     * @brief 清除挂起的行走态 RL->RL 切换请求
     */
    void clearPendingWalkingSwitchRequest(const std::string& reason = "");

    /**
     * @brief 发布控制器切换事件
     */
    void publishControllerSwitchEvent(const std::string& from_controller,
                                      const std::string& to_controller);

    void clearPendingVmpToAmpSwitchLocked(const std::string& reason,
                                          bool cancel_arm_return);

    void publishDepthHistoryStatus(TopicMonitor::CheckResult result);

    void updateSwitchMotionStateLocked();

    // The family occupies one outer index; member names are request aliases only.
    std::string resolveControllerNameLocked(const std::string& name) const;
    AmpAssembleController* currentAmpFamilyLocked() const;
    void clearPendingAmpFamilyExitLocked(bool cancel_exit);
    // nullopt continues through the unchanged outer-controller lifecycle.
    std::optional<bool> routeAmpFamilySwitchLocked(const std::string& name);
    // Owns its lock boundary: child advance must run without mutex_.
    bool processAmpFamilySwitch(bool outer_blend_active);
    bool notifyAmpFamilyExternalControlLocked(bool waist = false);
    void applyPendingAmpMemberRequestLocked();
    bool logAmpFamilyExitRetry(const std::string& message) const;


  private:
    std::map<std::string, std::unique_ptr<RLControllerBase>> controllers_;  ///< 控制器映射表
    std::map<std::string, ControllerClass> controller_classes_;              ///< 控制器大类映射表
    RLControllerBase* last_controller_ptr_ = nullptr;                       ///< 上一个控制器指针（不拥有所有权，仅做记录）
    std::vector<std::string> controller_names_;                             ///< 控制器名称列表（保持顺序）
    std::string current_controller_name_;                                    ///< 当前控制器名称（空字符串表示BASE）
    mutable std::recursive_mutex mutex_;                                    ///< 线程安全锁（递归锁，允许同一线程重入）

    // 按类型分组的控制器列表（不包括BASE）
    std::map<RLControllerType, std::vector<std::string>> controllers_by_type_;  ///< 按类型分组的控制器列表
    std::vector<std::string> walk_controllers_;                                ///< WALK_CONTROLLER类型列表（包括BASE，BASE在索引0）
    std::vector<std::string> dance_controllers_;                               ///< DANCE_CONTROLLER 项名称列表（顺序同 yaml）

    // ROS服务
    ros::ServiceServer switch_controller_srv_;      ///< 切换控制器服务
    ros::ServiceServer get_controller_list_srv_;     ///< 获取控制器列表服务
    ros::ServiceServer switch_to_next_controller_srv_;  ///< 切换到下一个控制器服务
    ros::ServiceServer switch_to_previous_controller_srv_;  ///< 切换到上一个控制器服务
    ros::ServiceServer set_rl_switch_mode_srv_;       ///< 设置RL切换模式服务
    ros::ServiceServer set_fall_down_state_srv_;     ///< 设置倒地状态服务
    ros::ServiceServer switch_to_vmp_controller_srv_; ///< 切换到VMP控制器服务
    ros::Subscriber nav_switch_controller_sub_;      ///< 外部导航按名字切换RL控制器话题
    ros::Subscriber auto_switch_cmd_vel_sub_;
    ros::Subscriber auto_switch_gait_name_sub_;
    ros::Subscriber auto_switch_arm_control_mode_sub_;
    ros::Subscriber auto_switch_waist_sub_;
    ros::Subscriber auto_switch_waist_enable_sub_;
    ros::Subscriber auto_switch_robot_action_state_sub_;
    ros::ServiceServer switch_to_dance_controller_srv_; ///< SetString: 空/#索引/名 切换舞蹈
    ros::ServiceServer get_dance_controller_list_srv_;  ///< 获取舞蹈控制器名列表
    ros::Publisher controller_switch_event_pub_;     ///< 控制器切换事件发布器
    ros::Publisher quest_arm_mode_pub_;              ///< 同步增量 IK 的 /quest3/triger_arm_mode
    ros::Publisher depth_history_status_pub_;        ///< 深度历史话题检查状态发布器
    /// 舞蹈轨迹状态发布器（所有 DanceController 共用一份，避免启动期 race）
    ros::Publisher dance_trajectory_state_pub_;
    ros::Timer depth_history_check_timer_;           ///< 深度历史话题检查定时器
    ros::NodeHandle* nh_ptr_;                       ///< ROS节点句柄指针

    // RL切换模式：true 直接切换到RL；false 使用MPC过渡
    bool direct_switch_to_rl_ = true;
    // 倒地状态回调函数
    std::function<void(int)> fall_down_state_callback_;  ///< 设置倒地状态的回调函数
    // 躯干速度检查相关
    std::function<bool()> torso_stability_callback_;          ///< 获取躯干稳定性状态的回调函数
    std::function<bool()> stationary_physical_state_callback_; ///< 躯干线速度和双脚接触条件
    std::function<bool()> walking_command_block_callback_; ///< 额外的行走速度命令屏蔽条件
    std::function<bool(const std::string&, RLControllerType)> controller_activated_callback_;
    std::function<bool(const std::string&, const std::string&, std::string&)> walking_phase_sync_switch_guard_callback_;
        ///< walking 状态下 AMP/DEPTH 直切的额外保护回调

    bool mpc_is_stance_mode_ = false;               ///< MPC控制器是否处于stance模式
    bool pending_mpc_switch_ = false;               ///< 手臂归位后自动触发MPC切换
    Eigen::VectorXd mpc_stand_arm_pos_;             ///< WBC 站立手臂，AMP→MPC 归位终点
    bool pending_amp_family_exit_ = false;         ///< Includes an empty target for MPC.
    bool pending_direct_mpc_exit_ = false;          ///< Explicit stationary MANIPULATE -> MPC only.
    std::optional<ros::SteadyTime> amp_mpc_arm_return_start_;  ///< 仅本次 AMP 族退出持有手臂归位请求
    bool completing_amp_family_exit_ = false;      ///< Only the control cycle commits a queued exit.
    bool outer_blend_active_ = false;
    std::string pending_amp_family_exit_source_name_;
    std::string pending_amp_family_exit_target_name_;
    std::string pending_amp_member_request_;       ///< Member requested during VMP arm return.
    std::string pending_amp_member_target_name_;   ///< Family that owns the deferred member request.
    bool pending_vmp_to_amp_switch_ = false;        ///< VMP手臂归零后自动触发AMP切换
    bool pending_vmp_to_amp_switch_completing_ = false;
    std::string pending_vmp_to_amp_source_name_;
    std::string pending_vmp_to_amp_target_name_;
    ros::Time pending_vmp_to_amp_start_time_;
    std::string mpc_current_gait_name_ = "stance";  ///< MPC控制器当前步态名称
    bool has_pending_walking_switch_request_ = false;
    std::string pending_walking_switch_source_name_;
    std::string pending_walking_switch_target_name_;
    std::string pending_walking_switch_reason_;
    bool pending_arm_prepared_switch_ = false;       ///< AMP mode0/mode2 实际归位稳定后再切 AMP_Wild
    std::string pending_arm_switch_source_name_;
    std::string pending_arm_switch_target_name_;
    ros::Time pending_arm_switch_start_time_;
    double pending_arm_switch_timeout_ = 3.0;
    SwitchMotionState switch_motion_state_ = SwitchMotionState::STANCE;
    SwitchMotionState last_switch_motion_state_ = SwitchMotionState::STANCE;
    ros::Time stationary_candidate_start_time_;
    bool stationary_candidate_active_ = false;
    AutoControllerSwitchConfig auto_switch_config_;
    bool auto_switch_config_loaded_ = false;
    ros::Time last_external_arm_control_time_;
    ros::Time last_external_waist_control_time_;
    ros::Time last_cmd_vel_time_;
    ros::Time last_gait_name_time_;
    ros::Time last_robot_action_active_time_;
    ros::Time last_auto_switch_attempt_time_;
    ros::Time last_manual_switch_time_;           ///< 手动切换时间戳（冷却期防快速连切）
    double manual_switch_min_interval_ = 3.0;     ///< 手动切换最小间隔（秒），默认3秒对齐G12
    geometry_msgs::Twist latest_cmd_vel_;
    std::string latest_gait_name_;
    bool robot_action_active_for_auto_switch_ = false;
    double robot_action_active_timeout_ = 0.5;
    AutoSwitchCommandBufferType auto_switch_command_buffer_type_ = AutoSwitchCommandBufferType::NONE;
    ros::Time auto_switch_command_buffer_until_;
    double depth_history_min_frequency_hz_ = 9.0;  ///< depth 历史话题最低频率要求
    double depth_history_wait_timeout_sec_ = 0.2;   ///< depth 历史话题最大消息过期时间
    int depth_history_required_samples_ = 1;       ///< depth 历史话题最少采样点数
    double depth_history_sample_timeout_sec_ = 0.2; ///< 单次等待消息的超时

    // 深度历史话题后台监控（避免切换路径上阻塞等待）
    TopicMonitor depth_history_monitor_;
    bool can_switch_to_depth_walk_controller_ = false;  ///< 是否允许切换到 depth walk 控制器
  };

} // namespace humanoid_controller
