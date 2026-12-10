#pragma once

// Pinocchio must be included before Boost headers
#include <pinocchio/fwd.hpp>

#include "humanoid_controllers/rl/RLControllerBase.h"
#include "humanoid_controllers/rl/RlGaitReceiver.h"
#include "humanoid_controllers/LowPassFilter.h"
#include "humanoid_controllers/rl/ArmTakeoverBlender.h"
#include "humanoid_controllers/rl/armController.h"
#include "humanoid_controllers/rl/waistController.h"
#include "kuavo_solver/ankle/ankle_solver.h"
#include "kuavo_msgs/ExecuteArmAction.h"
#include "kuavo_msgs/changeArmCtrlMode.h"
#include <openvino/openvino.hpp>
#include <memory>
#include <map>
#include <mutex>
#include <deque>

namespace humanoid_controller
{
  class AmpWalkController : public RLControllerBase
  {
  protected:
    // 供派生控制器（如 AmpWildImpController）复用 AMP 的完整实现，
    // 仅替换控制器类型与配置文件（观测/推理/指令映射完全一致）
    AmpWalkController(const std::string& name,
                      RLControllerType type,
                      const std::string& config_file,
                      ros::NodeHandle& nh,
                      ocs2::humanoid::TopicLogger* ros_logger = nullptr);

  public:
    AmpWalkController(const std::string& name,
                      const std::string& config_file,
                      ros::NodeHandle& nh,
                      ocs2::humanoid::TopicLogger* ros_logger = nullptr);

    ~AmpWalkController() override = default;

    bool initialize() override;
    bool loadConfig(const std::string& config_file) override;
    void reset() override;
    void pause() override;
    void resume() override;
    void resumeWarm() override;

    // Configure before starting inference. Family members always log separately;
    // only the selected child also owns the legacy observation topics.
    void setFamilyObservationOwner(std::function<bool()> is_owner) {
      observation_owner_ = std::move(is_owner);
    }

    /**
     * @brief 是否请求退出当前 RL 模式（与 RLControllerBase 一致）
     * 当估计的 roll/pitch 绝对值超过约 60°（判为跌倒）时返回 true，供上层切出行走模式。
     * @return 判为跌倒时为 true
     */
    bool requestToExit() const override;

    /**
     * @brief 是否允许从本控制器切换走（与 RLControllerBase 一致）
     * 当步态接收器当前指令为 stance 站立（cmdStance_ ≥ 0.5，实现中与 AmpWalk 一致）时返回 true，便于站立静止时切回 MPC 等；行走中一般为 false。
     * @return stance 指令成立时为 true
     */
    bool isAllowToExit() const override;

    /**
     * @brief 更新速度限制到rosparam（重写基类方法）
     * 使用从配置文件加载的velocityLimits_设置速度限制
     */
    void updateVelocityLimitsParam(ros::NodeHandle& nh) override;
    /**
     * @waao 计算当前的关节参考
     */
    Eigen::VectorXd getCurrentJointReference() const override;

    //waao：相位对齐
    bool supportsWalkingPhaseSyncSwitch() const override { return true; }
    bool hasValidWalkingPhase() const override { return has_valid_phase_; }
    double getWalkingPhaseRad() const override;
    double getWalkingFrequencyHz() const override;
    void setExternalPhaseOverride(bool enabled,
                                  double sin_phase,
                                  double cos_phase,
                                  double gait_frequency_hz) override;
    void resetGaitCommandState(bool stance_mode = true) override;
    bool getGaitCommandState(ocs2::humanoid::CommandDataRL& command) const override;
    void setGaitCommandState(const ocs2::humanoid::CommandDataRL& command) override;
    void inheritGaitCommandState(const AmpWalkController& source);
    void setSwitchVelocityScale(double scale) override;
    void setGaitExecutionGate(bool blocked, bool stance) override;
    void setCommandBufferCallback(std::function<bool()> callback) override;
    void setExternalCommandBufferCallback(std::function<bool()> callback) override;
    bool hasNearZeroGaitCommand(double linear_thresh, double angular_thresh) const override;
    bool isInPlaceSteppingActive() const override;
    bool isInPlaceWalkingCommand(double linear_thresh, double angular_thresh) const override;
    bool allowsWalkingDuringArmAction() const noexcept override;

  protected:
    // Optional postprocessing before the existing PD and joint-command mapping.
    virtual void processJointReference(Eigen::VectorXd&) {}
    virtual bool subscribeGaitNameTopic() const { return true; }
    ocs2::humanoid::RlGaitReceiver* gaitReceiver() { return gait_receiver_.get(); }
    const Eigen::Matrix<double, 4, 1>& commandVelocityLimits() const { return velocityLimits_; }
    ov::CompiledModel& policyModel() { return compiled_model_; }
    CommandDataRL policyCommand() const { return gait_receiver_->getPolicyCommand(); }
    void publishPolicyObservation(const std::string& field, const Eigen::VectorXd& value);
    void applyYawCompensation(CommandDataRL& command) const;

    // 阻抗控制配置查询（供手臂阻抗服务回调使用）
    bool armImpedanceEnabled() const { return arm_impedance_enabled_; }
    bool armCartesianImpedanceEnabled() const { return arm_cartesian_impedance_enabled_; }

    /// 是否实机（/is_real），供派生控制器复用，避免重复读同一参数
    bool isRealRobot() const { return is_real_; }

    // 是否忽略所有 twist 指令（/cmd_vel）与 scalar command：由配置文件 ignoreTwistCmd 控制。
    // 屏蔽 twist 与行走步态输入；模型仍可根据受力或手臂角度变化产生运动。
    bool ignore_twist_cmd_ = false;

    // 主循环：从 RLControllerBase::update 调用
    bool updateImpl(const ros::Time& time,
                    const SensorData& sensor_data,
                    const Eigen::VectorXd& measuredRbdState,
                    kuavo_msgs::jointCmd& joint_cmd) override;

    // 推理：和 humanoidController_rl.cpp::inference 逻辑一致
    bool inference(const Eigen::VectorXd& observation,
                   Eigen::VectorXd& action) override;

    // 观测构造：和 humanoidController_rl.cpp::updateObservation / updatePhase 一致
    void updateObservation(const Eigen::VectorXd& state_est,
                           const SensorData& sensor_data) override;

    // 将 RL 输出的 actuation 映射到 jointCmd（基本照 humanoidController_rl.cpp::update 里 RL 分支）
    void actionToJointCmd(const Eigen::VectorXd& actuation,
                          const Eigen::VectorXd& measuredRbdState,
                          kuavo_msgs::jointCmd& joint_cmd) override;

    // 若需要，可限制什么时候跑 RL 推理
    bool shouldRunInference() const override;

    void preprocessSensorData(SensorData& sensor_data) override;

    // 更新手臂指令（可选功能，用于替换jointCmdMsg中的手臂部分）
    bool updateArmCommand(const ros::Time& time,
                         const SensorData& sensor_data,
                         kuavo_msgs::jointCmd& joint_cmd) override;

    // 更新腰部指令（可选功能，用于替换jointCmdMsg中的腰部部分）
    bool updateWaistCommand(const ros::Time& time,
                         const SensorData& sensor_data,
                         kuavo_msgs::jointCmd& joint_cmd) override;

  private:
    std::function<bool()> observation_owner_;
    // === 来自 humanoidController_rl.cpp::loadSettings 的关键参数 ===
    double dt_{0.002};                    // 控制周期，和 /wbc_frequency 一致
    double actionScale_{1.0};
    double clipActions_{1.0};
    bool withArm_{true};
    CommandDataRL initial_cmd_;

    // 步态周期/phase 相关
    double cycleTime_{0.6};
    double cycleTime_short_{0.4};
    double switch_ratio_{0.5};
    double phase_{0.0};
    double currentCycleTime_{0.6};
    int episodeLength_{0};
    Eigen::Vector2d commandPhase_{Eigen::Vector2d::Zero()};
    Eigen::VectorXd commanState_{Eigen::VectorXd::Zero(1)};
    ModeNumber rl_plannedMode_{ModeNumber::SS};
    bool has_valid_phase_{false};
    bool external_phase_override_enabled_{false};
    double external_phase_sin_{0.0};
    double external_phase_cos_{1.0};
    double external_phase_frequency_hz_{0.0};

    // 观测相关
    int frameStack_{1};
    // frameStack 覆盖开关（如 amp_wild 六帧输入）：
    // frameStackOverrideEnabled=true 时用 frameStackOverride 覆盖 frameStack_，
    // 缺省（false）时保持 info 中 frameStack 原值，不影响其他 AMP 控制器。
    bool frameStackOverrideEnabled_{false};
    int frameStackOverride_{6};
    // term-major 布局开关（H6 六帧模型专用）：
    // frameStackTermMajor=true 时，networkInputDataRL_ 按训练端（mjlab observation_manager）
    // term-major 顺序堆叠：[term0: f0..f5][term1: f0..f5]...[termN: f0..f5]，
    // 即每个观测 term 的所有帧连续（与默认 frame-major 逐帧拼接相反）。
    // 缺省（false）时保持逐帧拼接（frame-major），不影响其它控制器。
    bool frameStackTermMajor_{false};
    // waao：热启动清历史开关（WAQ 多帧模型用）：
    // clearHistoryOnWarmResume=true 时 resumeWarm() 清零 inputDeque_ 历史帧，与训练端 reset 零填充一致，
    // 避免走切跑时带入上一次运行残留的历史；缺省（false）保持原热启动行为。
    bool clearHistoryOnWarmResume_{false};
    std::atomic<bool> clear_history_requested_{false};
    ros::Time last_pause_time_;  // 最近一次 pause 的时间，用于判断热启动时历史是否已过期
    int numSingleObs_{0};
    std::vector<std::string> singleInputDataKeys_;
    std::deque<Eigen::VectorXd> inputDeque_; // 用于多个历史的存储输入
    // key -> {startIdx, numIdx, obsScale}
    std::map<std::string, Eigen::Vector3d> singleInputDataID_;
    Eigen::VectorXd singleInputData_;
    // networkInputDataRL_ 已在 RLControllerBase 里定义

    // 速度命令限制（简化版：4 维统一上限 + X 负向单独缩放系数）
    // 格式：[linear_x, linear_y, linear_z, angular_z]
    Eigen::Matrix<double, 4, 1> velocityLimits_{Eigen::Matrix<double, 4, 1>::Zero()};
    double cmdVelLineXLow_{0.0};  ///< amp_hand_controller 手柄十字键下档 X 速度限制
    double cmdVelLineXUp_{0.0};   ///< amp_hand_controller 手柄十字键高档 X 速度限制
    double cmdVelLineXNeg_{0.45}; ///< amp_hand_controller cmd_x 负向速度限制 (m/s)
    double squatHeightMin_{-0.3};  ///< amp_hand_controller 手柄 posture 模式最大下蹲深度 (m)
    double squatHeightMax_{0.01};   ///< amp_hand_controller 手柄 posture 模式最大站起高度 (m)
    double ampVRcmdvelLinearXLimit_{0.60};   ///< amp_hand VR 前进最大速度 (m/s)
    double ampVRcmdvelLinearYLimit_{0.0};    ///< amp_hand VR 侧向最大速度 (m/s)
    double ampVRcmdvelLinearZLimit_{0.0};    ///< amp_hand VR 高度通道最大速度 (m/s)
    double ampVRcmdvelAngularYAWLimit_{0.9}; ///< amp_hand VR yaw 最大角速度 (rad/s)
    double cmdVelLineXNegScale_{1.0};  ///< X 负向单独缩放系数（用于实现不对称速度限制：neg_limit = limit * this_scale）
    double cmdVelLineXNegScaleExternalArm_{1.0};  ///< amp_hand 外部手臂控制时 X 负向缩放系数

    // yaw 对齐
    double my_yaw_offset_{0.0};
    bool yaw_offset_initialized_{false};

    // OpenVINO
    std::string networkModelPath_;
    ov::Core core_;
    ov::CompiledModel compiled_model_;
    ov::InferRequest infer_request_;

    // gait 指令来源（替代 humanoidController_rl.cpp 中的 CommandData）
    std::unique_ptr<ocs2::humanoid::RlGaitReceiver> gait_receiver_;

    // 真实/机型配置
    bool is_real_{false};
    bool use_arm_angle_policy_{false};
    Eigen::VectorXd previous_raw_policy_action_;  // SOFT observation history, owned by the inference thread.
    bool is_roban_{false};
    kuavo_solver::AnkleSolver ankleSolver_;


    // AMP
    LowPassFilter2ndOrder jointCmdFilter_;
    Eigen::VectorXd jointCmdFilterState_;
    bool use_jointcmd_filter_{false};  // 是否使用关节指令滤波，由 skw_rl_param.info 中 use_jointcmd_filter 配置

    // 手臂控制相关（可选功能，arm_controller_ 已移至 RLControllerBase）
    double arm_max_tracking_velocity_{0.5}; ///< 手臂最大跟踪速度 (rad/s)，从配置文件加载
    double arm_tracking_error_threshold_{0.05}; ///< 手臂跟踪误差阈值 (rad)，从配置文件加载
    double arm_mode_interpolation_velocity_{1.0}; ///< 模式2的插值速度 (rad/s)，从配置文件加载
    bool arm_rl_takeover_blend_enabled_{false}; ///< 是否启用站立外部手臂到行走RL手臂的平滑接管
    double arm_rl_takeover_blend_duration_{0.3}; ///< 手臂平滑接管时长（秒）
    bool arm_zero_action_in_standing_{false}; ///< 是否在站立状态下将RL手臂action输出置0
    int robot_version_int_{0};
    bool last_stance_state_for_blend_{true}; ///< 用于手臂接管混合的站立状态跟踪
    ArmTakeoverBlender arm_takeover_blender_; ///< 站立到行走时的手臂RL接管混合器

    // 腰部控制相关（可选功能）
    double waist_mode_interpolation_velocity_{1.0}; ///< 腰部模式切换时的插值速度 (rad/s)，从配置文件加载，用于三次多项式插值
    double waist_mode2_cutoff_freq_{1.0}; ///< 腰部模式2外部输入的截止频率 (Hz)，从配置文件加载，默认5Hz
    Eigen::VectorXd waist_kp_from_config_; ///< 从配置文件读取的腰部 kp 参数
    Eigen::VectorXd waist_kd_from_config_; ///< 从配置文件读取的腰部 kd 参数
    std::unique_ptr<WaistController> waist_controller_; ///< 腰部控制器
    std::function<bool()> external_command_buffer_callback_;
    bool waist_zero_tracking_enabled_{false}; ///< 行走时是否启用腰部0位跟踪（忽略RL输出，强制跟踪默认位置）

    // ==================== 手臂阻抗控制配置（柔顺交互，Phase 1/2） ====================
    // 仅 amp_wild_imp_rl_param.info 会写入 armImpedance / armCartesianImpedance 段，
    // 其他控制器不配置则全部保持默认值（false/空），行为完全不变。
    bool arm_impedance_enabled_{false};                    ///< 关节空间阻抗是否启用（模式3）
    Eigen::VectorXd arm_impedance_kp_;                     ///< 关节阻抗刚度（arm-sized，默认空）
    Eigen::VectorXd arm_impedance_kd_;                     ///< 关节阻抗阻尼（arm-sized，默认空）
    int arm_impedance_target_source_{0};                   ///< 0=弹簧回默认位，1=保持进入时位姿
    double arm_impedance_max_joint_vel_{1.5};              ///< 关节最大速度限制 (rad/s)
    double arm_impedance_force_limit_{20.0};               ///< 关节力矩上限 (N·m)
    bool arm_impedance_use_cst_{true};                     ///< 使用 CST 力矩模式（避免 PDO 覆盖）
    bool arm_obs_input_enabled_{true};                     ///< 阻抗模式下手臂观测是否喂给模型（armImpedance.obsInputEnabled；true=真实值，false=清零隔离）
    double arm_obs_pitch_clip_deg_{0.0};                   ///< 喂给模型的手臂 pitch（肩/腕 pitch）角度限幅（armImpedance.obsPitchClipDeg，度；<=0 关闭）
    double arm_obs_roll_clip_deg_{0.0};                    ///< 左右肩 roll 的角度观测限幅（度；<=0 关闭）
    double arm_obs_yaw_clip_deg_{0.0};                     ///< 左右肩 yaw 的角度观测限幅（度；<=0 关闭）
    double arm_obs_turn_forward_min_scale_{1.0};           ///< 肩 yaw 达到满幅转向阈值时，保留的肩 pitch 角度观测比例
    double arm_obs_turn_full_deg_{0.0};                    ///< 肩 roll/yaw 完全触发前后向衰减的偏角（度；<=0 沿用各轴观测限幅）
    double arm_obs_turn_pitch_clip_deg_{0.0};              ///< 大转向时双肩 pitch 相对默认位的观测限幅（度；<=0 关闭）
    double arm_obs_elbow_clip_deg_{0.0};                    ///< 喂给模型的肘关节角度限幅（armImpedance.obsElbowClipDeg，度；<=0 时沿用 obsPitchClipDeg）
    bool arm_impedance_lock_wrist_{true};                  ///< 阻抗模式（模式3）锁死手腕关节（armImpedance.lockWristJoints；true=手腕目标固定默认位，CSP+高增益锁定，不参与柔顺）
    double arm_impedance_handover_duration_{0.0};           ///< 退出阻抗时手臂（joint_q + kp/kd）过渡时长（armImpedance.handoverDuration；<=0 关闭）
    double arm_impedance_switch_guard_deg_{10.0};           ///< 阻抗模式下允许切出控制器的手臂关节最大偏差（armImpedance.switchGuardDeg，度；<=0 关闭门禁）
    bool arm_elbow_follow_enabled_{false};                  ///< 肘随肩pitch负向随动（armImpedance.elbowFollowEnabled；仅模式3，CSP位置控制）
    bool arm_hold_elbow_position_{false};                  ///< 模式3下以 CSP 保持肘关节参考位
    double arm_elbow_follow_ratio_{0.5};                    ///< 随动比例系数 k（armImpedance.elbowFollowRatio）
    double arm_elbow_follow_max_offset_deg_{30.0};          ///< 随动角度上限（度，armImpedance.elbowFollowMaxOffsetDeg；<=0 不限制）
    bool arm_cartesian_impedance_enabled_{false};          ///< 笛卡尔空间阻抗是否启用（模式4）
    double arm_cartesian_kx_{100.0};                       ///< 笛卡尔平移刚度 (N/m)
    double arm_cartesian_dx_{5.0};                         ///< 笛卡尔平移阻尼 (N·s/m)
    int arm_cartesian_ee_frame_mode_{0};                   ///< 0=zarm_l7_end_effector，1=zarm_r7_end_effector
    double arm_cartesian_force_est_gain_{10.0};            ///< 外力估计增益（动量观测器），0=禁用

    // 站立切换到行走时的支撑腿髋关节roll偏置参数
    double stanceToWalkHipRollBias_{0.0}; ///< 初始偏置值（弧度）
    double stanceToWalkBiasDuration_{0.0}; ///< 偏置衰减时间（秒）
    ros::Time stanceToWalkBiasStartTime_; ///< 偏置开始时间
    bool isStanceToWalkBiasActive_{false}; ///< 是否正在应用偏置
    int stanceToWalkBiasSupportLeg_{0}; ///< 支撑腿标识：-1左腿支撑，1右腿支撑

    // 状态跟踪（用于检测站立->行走切换）
    bool lastStanceState_{true}; ///< 上一帧是否站立

    // 髋关节pitch角度索引（预计算）
    int leftHipPitchIdx_{0};     ///< 左髋pitch关节索引（leg_l3_joint）
    int rightHipPitchIdx_{0};    ///< 右髋pitch关节索引（leg_r3_joint）

    // 髋关节pitch角速度数据收集（用于判断支撑腿）
    static constexpr double kHipPitchCollectionDuration_ = 0.08; ///< 髋关节pitch数据收集时间段（秒）
    static constexpr double kHipPitchVelIntegralThreshold_ = 0.0001; ///< 髋关节pitch角速度积分阈值
    ros::Time stanceToWalkHipPitchCollectionStartTime_; ///< 站立切换到行走的时间点
    double leftHipPitchVelIntegral_{0.0}; ///< 左髋pitch角速度累积积分值
    double rightHipPitchVelIntegral_{0.0}; ///< 右髋pitch角速度累积积分值
    bool isHipPitchDataCollected_{false}; ///< 是否已完成髋关节pitch数据收集

    // 髋关节action历史值（用于方向变化判断）- 保留用于其他逻辑
    double lastLeftHipAction_{0.0}; ///< 上一帧左髋关节action
    double lastRightHipAction_{0.0}; ///< 上一帧右髋关节action
    double lastActionDiffHip_{0.0}; ///< 上一帧左右髋关节action差值

    // 滑动窗口历史值（已废弃，保留用于兼容性）
    static const int kSlidingWindowSize = 5; ///< 滑动窗口大小
    std::deque<double> leftHipActionHistory_; ///< 左髋action历史队列
    std::deque<double> rightHipActionHistory_; ///< 右髋action历史队列

    // YAW补偿参数（用于旋转时X轴速度补偿）
    bool yaw_compensation_enabled_{false};        ///< 是否启用YAW补偿
    double yaw_compensation_x_bias_{0.0};         ///< 通用X轴偏置
    double yaw_compensation_threshold_{0.0};      ///< YAW阈值（角速度绝对值超过此值才补偿）
    double yaw_compensation_x_velocity_threshold_{0.01}; ///< X方向速度阈值
    bool yaw_compensation_separate_enabled_{false}; ///< 是否启用分开补偿（顺时针/逆时针）
    double yaw_compensation_x_bias_clockwise_{0.0};     ///< 顺时针旋转时X轴偏置
    double yaw_compensation_x_bias_counterclockwise_{0.0}; ///< 逆时针旋转时X轴偏置

    // amp_hand_controller 专用：外部手臂接管时 RL 使用虚拟手臂观测（仅 use_virtual_arm_obs 来自配置）
    bool is_amp_hand_controller_{false};
    bool use_virtual_arm_obs_{false};
    static constexpr double kVirtualArmObsPitchBaseDeg_{0.35};
    static constexpr double kVirtualArmObsPitchCompensationDeg_{1.5};
    static constexpr double kVirtualArmObsPitchBaseDegNeg_{0.5};
    static constexpr double kVirtualArmObsPitchCompensationDegNeg_{0.0};
    static constexpr double kVirtualArmObsArm1BackSumMaxRad_{4.0};          ///< zarm_l1+zarm_r1 后伸合计上限 (rad)，单臂 [0,2]
    static constexpr double kVirtualArmObsArm1BackSumPitchReductionFullRad_{0.8}; ///< 合计达到该值时削弱量封顶 (rad)
    static constexpr double kVirtualArmObsArm1BackPitchReductionMaxDeg_{1.5}; ///< 满后伸时削弱后仰补偿量 (deg)
    static constexpr double kVirtualArmObsArm1BackVelSumPitchReductionFullRadPerSec_{1.0}; ///< 后甩速度合计达到该值时削弱量封顶 (rad/s)
    static constexpr double kVirtualArmObsArm1BackVelPitchReductionMaxDeg_{0.2}; ///< 满后甩速度时削弱后仰补偿量 (deg)
    bool lateral_elbow_fix_{false};
    static constexpr double kLateralElbowFixScale_{0.5};
    bool enable_elbow_scale_{false};
    bool enable_elbow_upper_{false};
    bool enable_back_arm_enhance_{false};
    static constexpr double kBackArmEnhanceScale_{0.22};
    static constexpr double kBackArmEnhanceCmdXThreshold_{-0.2};
    bool enable_standup_enhance_{false};
    static constexpr double kStandUpGravityPitchBiasDeg_{-3.0};     ///< 起身时 projected_gravity 后仰偏置 (deg)
    static constexpr double kStandUpPitchFullBiasKneeEnd_{1.2};   ///< 满偏置区间深端 (rad)，>1.2 不偏
    static constexpr double kStandUpPitchFadeKneeStart_{0.6};    ///< 满偏置浅端，[0.6,1.2] 满偏，<0.6 线性淡出 (rad)
    static constexpr double kStandUpKneeDecreasingEpsilon_{1e-3}; ///< 膝角减小判据阈值 (rad)
    // defaultJointState 顺序：waist(0), leg_l1(1)..leg_l6(6), leg_r1(7)..leg_r6(12)
    static constexpr int kStandUpLegL1ActionIdx_{1};              ///< leg_l1_joint
    static constexpr int kStandUpLegL3ActionIdx_{3};              ///< leg_l3_joint
    static constexpr int kStandUpLegL4ActionIdx_{4};              ///< leg_l4_joint（左膝）
    static constexpr int kStandUpLegR1ActionIdx_{7};              ///< leg_r1_joint
    static constexpr int kStandUpLegR3ActionIdx_{9};              ///< leg_r3_joint
    static constexpr int kStandUpLegR4ActionIdx_{10};             ///< leg_r4_joint（右膝）
    static constexpr double kStandUpKneeFullEnhanceRad_{1.2};     ///< 膝角补偿区间上限（深蹲）
    static constexpr double kStandUpKneeNoEnhanceRad_{0.55};      ///< 膝角补偿区间下限（接近站立）
    static constexpr double kStandUpLeg1ActionBias_{0.05};         ///< 起身膝角范围内 leg_l1/leg_r1 统一偏置
    static constexpr double kStandUpKneeActionBias_{-0.6};       ///< 起身膝角范围内 leg_l4/leg_r4 统一偏置
    bool stand_up_rising_active_{false};                            ///< 本周期是否处于起身上升阶段
    double prev_stand_up_knee_rad_{0.0};                            ///< 上一周期平均膝角 (rad)，用于起身判据
    bool stand_up_knee_prev_initialized_{false};
    bool enable_roll_compensation_closed_loop_{false};
    bool roll_compensation_closed_loop_initialized_{false};
    double roll_compensation_filtered_roll_rad_{0.0};
    double roll_compensation_target_roll_rad_{0.0};
    double roll_compensation_integral_rad_sec_{0.0};
    bool enable_off_cmdy_by_cmdx_{false};
    static constexpr double kOffCmdyByCmdXThreshold_{0.3};   ///< cmdx 超过该值时关闭 cmdy
    static constexpr double kOffCmdxByCmdYThreshold_{0.3};  ///< abs(cmdy) 超过该值时关闭 cmdx
    bool enable_off_cmdy_by_cmdangz_{false};
    static constexpr double kOffCmdyByCmdAngZThreshold_{0.3};   ///< abs(cmdangz) 超过该值时关闭 cmdy
    static constexpr double kOffCmdAngZByCmdYThreshold_{0.3};   ///< abs(cmdy) 超过该值时关闭 cmdangz
    bool tiny_cmdx_clip_enabled_{false};
    double tiny_cmdx_clip_min_{0.0};  ///< cmd_x 正向截断区间最小值
    double tiny_cmdx_clip_max_{0.0};  ///< cmd_x 正向截断区间最大值，区间内值截断为该值
    bool tiny_cmdy_clip_enabled_{false};
    double tiny_cmdy_clip_min_{0.0};  ///< abs(cmd_y) 截断区间最小值
    double tiny_cmdy_clip_max_{0.0};  ///< abs(cmd_y) 截断区间最大值，区间内值截断为该值
    bool low_speed_kick_enabled_{false};
    double low_speed_kick_velocity_{0.60};
    int low_speed_kick_duration_steps_{10};
    double low_speed_kick_rest_threshold_{0.05};
    double low_speed_kick_trigger_velocity_{0.45};
    double low_speed_kick_trigger_tolerance_{0.05};
    double low_speed_kick_lateral_threshold_{0.15};
    double low_speed_kick_yaw_threshold_{0.20};
    int low_speed_kick_remaining_steps_{0};
    double prev_raw_cmd_vel_line_x_{0.0};   ///< 上一帧脉冲前的原始 cmd_x（用于加减速判据）
    bool low_speed_yaw_kick_enabled_{false};
    double low_speed_yaw_kick_angular_velocity_{1.0};
    int low_speed_yaw_kick_duration_steps_{10};
    double low_speed_yaw_kick_rest_threshold_{0.2};
    double low_speed_yaw_kick_trigger_angular_velocity_{0.5};
    double low_speed_yaw_kick_trigger_tolerance_{0.25};
    double low_speed_yaw_kick_forward_threshold_{0.2};
    double low_speed_yaw_kick_lateral_threshold_{0.2};
    int low_speed_yaw_kick_remaining_steps_{0};
    double low_speed_yaw_kick_sign_{1.0};
    double prev_raw_cmd_vel_angular_z_{0.0};  ///< 上一帧脉冲前的原始 cmd_angz（用于加减速判据）
    static constexpr double kTurnRollCompensationDeg_{-0.7};        ///< 走弧线开环 roll 补偿系数 (deg/(rad/s))
    static constexpr double kTurnRollCompensationCmdXMin_{0.2};     ///< 开环补偿生效 cmd_x 下限 (m/s)
    static constexpr double kTurnRollCompensationAbsAngZMin_{0.5}; ///< 开环补偿生效 |cmd_angz| 下限 (rad/s)
    double roll_compensation_closed_loop_cmd_x_min_{0.3};
    double roll_compensation_closed_loop_cmd_x_max_{0.65};
    double roll_compensation_closed_loop_abs_cmd_y_max_{0.1};
    double roll_compensation_closed_loop_abs_cmd_ang_z_max_{0.2};
    double roll_compensation_closed_loop_filter_time_constant_sec_{0.8};
    double roll_compensation_closed_loop_target_time_constant_sec_{2.0};
    double roll_compensation_closed_loop_kp_{0.30};
    double roll_compensation_closed_loop_ki_{0.06};
    double roll_compensation_closed_loop_max_deg_{1.0};
    double roll_compensation_closed_loop_target_learning_max_abs_roll_deg_{5.0};

    // AMP 模型模式（影响 command_state 第 0 维：0 纯 AMP 走路，1 站立/弯腰/下蹲动手，2 走路动手）
    int amp_mode_{0};
    ros::ServiceServer change_amp_mode_srv_;
    ros::Publisher amp_mode_event_pub_;

    // 站立模式下 posture 高度命令处理（仅 amp_hand_controller）
    double max_stance_squat_depth_{0.15};             ///< 最大下蹲深度 (m)，高度命令下限为 -max_stance_squat_depth_
    double smoothed_stance_height_cmd_{0.0};          ///< 平滑后的下蹲高度命令
    bool squat_height_low_pass_enabled_{false};       ///< roban17 amp_hand posture 高度命令低通滤波
    double squat_height_low_pass_cutoff_freq_{2.0};   ///< 高度命令低通截止频率 (Hz)
    double filtered_squat_height_cmd_{0.0};           ///< 低通后的高度目标

    // 下蹲守备（控制器端）：深蹲时拦截退出并屏蔽走/转；物理起身后自动退出 posture 并广播 amp_mode
    bool squat_posture_defense_enabled_{false};
    double squat_posture_defense_height_threshold_{1.3};  ///< leg_l4/leg_r4 均高于该值视为深蹲 (rad)
    bool squat_posture_deep_seen_{false};  ///< 曾处于深蹲，用于检测物理起身后退出 posture

    bool changeAmpModeCallback(kuavo_msgs::changeArmCtrlMode::Request &req,
                               kuavo_msgs::changeArmCtrlMode::Response &res);

    Eigen::VectorXd standDefaultJointPosRL_;
    bool use_stand_default_joint_state_{false};
    bool has_stand_default_joint_state_{false};
    double stand_velocity_threshold_{0.1};
    double stand_angular_velocity_threshold_{0.1};

  private:
    const Eigen::VectorXd& getActiveDefaultJointPos(const ocs2::humanoid::CommandDataRL& cmd) const;

    void updatePhase(const ocs2::humanoid::CommandDataRL& cmd);
    Eigen::VectorXd updateRLcmd(const Eigen::VectorXd& measuredRbdState);
    void applyArmTakeoverBlend(Eigen::VectorXd& action, const ros::Time& time, bool is_standing);
    Eigen::VectorXd getDefaultArmJointPos() const;
    Eigen::VectorXd getArmActionScaleTest() const;
    Eigen::VectorXd getCurrentArmJointPos(const SensorData& sensor_data) const;
    
    // 手臂控制辅助函数
    void initArmControl(const std::string& urdf_path);
    
    // 腰部控制辅助函数
    void initWaistControl();

    double applyTinyCmdXClip(double cmdx) const;
    double applyTinyCmdYClip(double cmdy) const;
    void applyLowSpeedKickStart(CommandDataRL& cmd);
    void applyLowSpeedYawKickStart(CommandDataRL& cmd);
    void applyStanceHeightStandUpSmoothing(CommandDataRL& cmd,
                                           const SensorData& sensor_data);
    void applySquatPostureDefense(CommandDataRL& cmd, const SensorData& sensor_data);
    void publishAmpModeEvent();
    bool isSquatPostureDefenseActive() const;

  };
}
