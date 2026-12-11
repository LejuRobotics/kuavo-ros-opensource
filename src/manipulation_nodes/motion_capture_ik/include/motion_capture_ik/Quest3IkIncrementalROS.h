#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>
#include "motion_capture_ik/json.hpp"

#include <ros/ros.h>
#include <geometry_msgs/Point.h>

#include <noitom_hi5_hand_udp_python/PoseInfoList.h>
#include <leju_utils/define.hpp>
#include "motion_capture_ik/ArmControlBaseROS.h"
#include "motion_capture_ik/OneStageIKEndEffector.h"
#include "motion_capture_ik/IncrementalControlModule.h"
#include "motion_capture_ik/HandSmoother.h"
#include "DrakeElbowHandPointOpt.hpp"
#include "motion_capture_ik/WheelNaturalElbowGuide.h"
#include <drake/multibody/plant/multibody_plant.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/Float64.h>
#include <kuavo_msgs/SetIncrementalArmTrajLink.h>
#include "motion_capture_ik/ArmTrajWriter.h"
#include "motion_capture_ik/SG100VrGestureClient.h"
#include "humanoid_wheel_interface/filters/KinemicLimitFilter.h"

namespace HighlyDynamic {

struct DrakeVelocityIKBoundsConfig {
  // Upper bound x component offset: ub.x = p0.x + xUpperOffset
  double xUpperOffset = 0.6;

  // Lower bound z component (absolute): lb.z = zLower
  double zLower = -0.3;

  // Upper bound z component offset: ub.z = p0.z + zUpperOffset
  double zUpperOffset = 0.1;

  // Left arm y lower bound (absolute): lb.y = leftYLower
  double leftYLower = -0.2;

  // Left arm y upper bound offset: ub.y = p0.y + leftYUpperOffset
  double leftYUpperOffset = 0.5;

  // Right arm y lower bound offset: lb.y = p0.y + rightYLowerOffset
  double rightYLowerOffset = -0.5;

  // Right arm y upper bound (absolute): ub.y = rightYUpper
  double rightYUpper = 0.2;
};

class Quest3IkIncrementalROS final : public ArmControlBaseROS {
 public:
  explicit Quest3IkIncrementalROS(ros::NodeHandle& nodeHandle,
                                  double publishRate,
                                  bool debugPrint = false,
                                  ArmIdx ctrlArmIdx = ArmIdx::BOTH);

  ~Quest3IkIncrementalROS();

  void initialize(const nlohmann::json& configJson) override;
  void run() override;

 protected:
  void activateController() override;
  void deactivateController() override;

  void armCtrlModeCallback(const std_msgs::Float64MultiArray::ConstPtr& msg);
  void armModeCallback(const std_msgs::Int32::ConstPtr& msg) override;
  std::atomic<int> armControlMode_ = 0;
  std::atomic<int> lastArmControlMode_ = 0;
  int arm_ctrl_mode_;
  int currentArmCtrlMode_{0};   // 对应 Python __arm_control_mode = data[0]（current_mode）

  // 超时机制相关
  ros::Time mode2EnterTime_;                              // 记录进入 mode 2 的时间戳
  std::mutex mode2EnterTimeMutex_;                        // 保护时间戳的互斥锁
  static constexpr double MODE_2_TIMEOUT_DURATION = 1.0;  // 超时时间：1秒
  bool resetJointToDefault_ = true;                  // 是否在进入mode2时将手臂重置到零位（与轮臂一致）
  Eigen::VectorXd q_init_cmd_;                            // mode2进入时保存的初始关节命令（用于平滑过渡）

  void fsmEnter() override;
  void fsmChange() override;
  void fsmProcess() override;
  void fsmExit() override;

  PointTrackIKSolverConfig loadPointTrackIKSolverConfigFromJson(const nlohmann::json& configJson);

  DrakeVelocityIKWeightConfig loadDrakeVelocityIKWeightsFromJson(const nlohmann::json& configJson);

  DrakeVelocityIKBoundsConfig loadDrakeVelocityIKBoundsFromJson(const nlohmann::json& configJson);

  void loadDrakeVelocityIKGeometryFromJson(const nlohmann::json& configJson);

 private:
  void solveIkHandElbowThreadFunction();
  void applyWorkerThreadScheduling(const char* threadName, int priority) const;
  bool requestWbcArmTrajectoryControl(int controlMode, bool requireIncrementalMode, const char* context);
  bool requestArmTrajInterpolator(bool enable, bool requireIncrementalMode, const char* context);
  bool isInMode2EnterTimeout();

  static constexpr int DEFAULT_ARM_TRAJ_PUBLISH_THREAD_PRIORITY = 50;
  static constexpr int DEFAULT_IK_SOLVE_THREAD_PRIORITY = 50;

  // 从 sensorData 抽取 14 维双臂关节角（rad），并做指数均值滤波：q = 0.99*q + 0.01*qnew
  void updateSensorArmJointMeanFromSensorData();

  // 将位置裁到 URDF 限位；若提供速度，贴边时清掉朝限位外的速度
  void clampArmJointCommand(int index, double& position, double* velocity) const;
  void loadArmJointLimitsFromPlant(const drake::multibody::MultibodyPlant<double>& plant);
  // 从 kuavo.json 的 joint_velocity_limits 取出手臂各关节速度上限，且不超过 max_joint_velocity
  void loadArmJointVelocityLimits(const nlohmann::json& configJson);
  double armJointVelocityLimit(int index) const;

  ros::Subscriber arm_ctrl_mode_vr_sub_;
  std::mutex wbcArmTrajectoryControlMutex_;
  ros::ServiceClient enableArmTrajInterpolatorClient_;
  int lastRequestedWbcArmTrajMode_{-1};
  bool lastArmTrajInterpolatorEnable_{false};
  bool hasLastArmTrajInterpolatorEnable_{false};

  // FK 辅助函数：计算左手末端执行器姿态
  void computeLeftEndEffectorFK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);
  // FK 辅助函数：计算右手末端执行器姿态
  void computeRightEndEffectorFK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);
  // FK 辅助函数：计算左右臂 link4 姿态（仅用于透传到增量控制模块）
  void computeLeftLink4FK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);
  void computeRightLink4FK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);
  void computeLeftLink6FK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);
  void computeRightLink6FK(Eigen::Vector3d& pOut, Eigen::Quaterniond& qOut);

  // 左右手独立处理模式切换数据
  bool processChangingDataLeftArm(bool leftHandCtrlModeChanged);
  bool processChangingDataRightArm(bool rightHandCtrlModeChanged);

  // 左右手独立处理正常运动数据
  bool processDataLeftArm();
  bool processDataRightArm();

  // #4746: 连续跟踪用轮臂同款自然肘圆导引，替代仅锁 ElbowFixedPoint 的刚性参考。
  // 返回 false 表示实测肘还没有可靠弯曲平面，调用方要把求解器钉在导引肘上。
  bool applyNaturalElbowTrackingRefs(bool isLeft,
                                     const Eigen::Vector3d& handTarget,
                                     const Eigen::Vector3d& currentElbowFk);
  std::pair<Eigen::Vector3d, Eigen::Vector3d> solveArmPoint(bool isLeft,
                                                            bool planeTrusted,
                                                            const Eigen::Vector3d& p1Ref,
                                                            const Eigen::Vector3d& p1Fixed,
                                                            const Eigen::Vector3d& p2Ref,
                                                            bool* success);
  void resetNaturalElbowGuides();
  // 握把刚按下时，把关节逆解和滤波器拉回当前正在保持的姿态。
  // 模式切换期间的最后一次求解可能已经朝外翻支路迈了一步，不能留到抬手后才发布。
  void holdIncrementalArmAtCommandedPose(bool isLeft);


  void solveIk();
  void processVisual();

  // 重写基类 processBonePoses，在VR数据到达时记录接收时刻、序列号、VR时间戳，
  // 并测量 VR数据处理层→人形增量IK节点 的通信延迟
  void processBonePoses(const noitom_hi5_hand_udp_python::PoseInfoList::ConstPtr& msg) override;

  bool detectLeftArmMove();
  bool detectRightArmMove();

  // 【数据校验】3点跳变检测
  bool validateVrPose(const ArmPose& currentPose, ArmPose& validatedPose, const std::string& side, bool isArmActive);

  bool updateLatestIncrementalResult();

  void updateLeftConstraintList(const Eigen::Vector3d& leftHandPos,
                                const Eigen::Quaterniond& leftHandQuat,
                                const Eigen::Vector3d& leftElbowPos);
  void updateRightConstraintList(const Eigen::Vector3d& rightHandPos,
                                 const Eigen::Quaterniond& rightHandQuat,
                                 const Eigen::Vector3d& rightElbowPos);
  bool updateLeftHandChangingMode(const Eigen::Vector3d& leftTargetPos);
  bool updateRightHandChangingMode(const Eigen::Vector3d& rightTargetPos);

  // 发布函数
  void publishJointStates();
  // 用上一帧已发布位置的差分作为本帧速度，保证 /kuavo_arm_traj 的 q/v 运动学一致。
  Eigen::VectorXd velocityFromPublishedArmPosition(const Eigen::VectorXd& previousQ,
                                                   const Eigen::VectorXd& currentQ,
                                                   const ros::Time& now) const;
  void resetPublishedArmSmoother(const Eigen::VectorXd& q, const ros::Time& now);
  void seedPublishedArmSmoother(const Eigen::VectorXd& q, const Eigen::VectorXd& v);
  void smoothPublishedArmCommand(const Eigen::VectorXd& desiredQ, const ros::Time& now,
                                 Eigen::VectorXd& qOut, Eigen::VectorXd& vOut);
  void initializeArmJointRuckigFilter();
  void resetArmJointRuckig(const Eigen::VectorXd& q);
  void invalidateLastPublishedArmTraj();
  void publishSensorDataArmJoints();        // 发布传感器数据的手臂关节角
  void publishHandPosOptimizationPoints();  // 发布优化前后的手部位置点
  void publishHandPoseFromTransformer();    // 发布来自Transformer的手部pose

  void reset();                          // 重置所有运行时状态，确保进入系统时正常
  void forceDeactivateAllArmCtrlMode();  // 强制停用所有手臂控制模式
  void forceActivateAllArmCtrlMode();    // 强制激活所有手臂控制模式

  // SG100 heiman 手:只发布扳机并调用 /sg100/step_gesture,服务在手节点上
  HighlyDynamic::SG100VrInput makeSg100VrInput();

  ros::Publisher kuavoArmTrajCppPublisher_;  // 发布kuavo_arm_traj_cpp；launch中通过remap话题方式来接入当前系统
  ArmTrajWriter arm_traj_writer_;           // mode2 ↔ SHM，对称 WBC ArmTrajReceiver
  ros::Publisher sensorDataArmJointsPublisher_;      // 发布传感器数据的手臂关节角
  ros::Publisher leftHandPosePublisher_;             // 发布左手pose
  ros::Publisher rightHandPosePublisher_;            // 发布右手pose
  ros::Publisher leftHandRotationMatrixPublisher_;   // 发布左手旋转矩阵（9个浮点数数组）
  ros::Publisher rightHandRotationMatrixPublisher_;  // 发布右手旋转矩阵（9个浮点数数组）
  ros::Publisher leftAnchorQuatPublisher_;           // 发布左手anchor四元数
  ros::Publisher rightAnchorQuatPublisher_;          // 发布右手anchor四元数
  ros::Publisher leftHandDeltaQuatPublisher_;  // 发布左手delta四元数（人手相对旋转增量，世界坐标系）
  ros::Publisher rightHandDeltaQuatPublisher_;  // 发布右手delta四元数（人手相对旋转增量，世界坐标系）
  ros::Publisher leftEePosePublisher_;          // 发布左手末端执行器pose（基于IK结果的FK计算）
  ros::Publisher rightEePosePublisher_;         // 发布右手末端执行器pose（基于IK结果的FK计算）
  ros::Publisher leftEePoseFilterPublisher_;  // 发布左手末端执行器pose（基于滤波后关节角度的FK计算）
  ros::Publisher rightEePoseFilterPublisher_;  // 发布右手末端执行器pose（基于滤波后关节角度的FK计算）
  ros::Publisher leftLink6PosePublisher_;         // 发布左手link6 pose（基于IK结果的FK计算）
  ros::Publisher rightLink6PosePublisher_;        // 发布右手link6 pose（基于IK结果的FK计算）
  ros::Publisher leftLink6PoseFilterPublisher_;   // 发布左手link6 pose（基于滤波后关节角度的FK计算）
  ros::Publisher rightLink6PoseFilterPublisher_;  // 发布右手link6 pose（基于滤波后关节角度的FK计算）
  ros::Publisher leftLink6PoseMeasuredPublisher_;  // 发布左手link6 measured pose（基于传感器数据的FK计算）
  ros::Publisher rightLink6PoseMeasuredPublisher_;  // 发布右手link6 measured pose（基于传感器数据的FK计算）
  ros::Publisher leftEePoseMeasuredPublisher_;  // 发布左手末端执行器measured pose（基于传感器数据的FK计算）
  ros::Publisher rightEePoseMeasuredPublisher_;  // 发布右手末端执行器measured pose（基于传感器数据的FK计算）
  ros::Publisher leftHandPosBeforeOptPublisher_;          // 发布优化前的左手位置
  ros::Publisher leftHandPosAfterOptPublisher_;           // 发布优化后的左手位置
  ros::Publisher rightHandPosBeforeOptPublisher_;         // 发布优化前的右手位置
  ros::Publisher rightHandPosAfterOptPublisher_;          // 发布优化后的右手位置
  ros::Publisher leftHandPoseFromTransformerPublisher_;   // 发布来自Transformer的左手pose
  ros::Publisher rightHandPoseFromTransformerPublisher_;  // 发布来自Transformer的右手pose
  ros::Publisher ikSolvedEefPosePublisher_;  // 发布IK求解后的末端执行器位姿（与Python版/drake_ik/eef_pose一致）
  ros::Publisher ikInputPosPublisher_;  // 发布IK输入的目标位姿（与Python版/drake_ik/input_pos一致）

  // 跨线程延迟测量：VR数据处理层→人形增量IK节点通信延迟 + IK线程计算延迟
  ros::Publisher commLatencyPublisher_;   // /vr_incremental/comm_latency_ms，VR节点→IK节点通信延迟(ms)
  ros::Publisher armTrajLatencyPublisher_;  // /vr_incremental/arm_traj_latency_ms，骨骼接收→IK求解延迟(ms)
  std::mutex boneRecvTimeMutex_;            // 保护 boneRecvTime_ / boneDataSeq_ / boneVrTimestampMs_
  std::chrono::steady_clock::time_point boneRecvTime_;  // 骨骼数据到达回调的时刻
  uint64_t boneDataSeq_ = 0;                // 骨骼数据序列号，每次回调递增
  int64_t boneVrTimestampMs_ = 0;           // VR端时间戳（Unix毫秒），来自PoseInfoList.timestamp_ms
  // IK线程中捕获的骨骼接收时刻和序列号，随IK结果传播
  std::chrono::steady_clock::time_point ikResultBoneRecvTime_;
  uint64_t currentBoneSeq_ = 0;
  uint64_t lastProcessedBoneSeq_ = 0;        // 上一轮IK处理过的骨骼数据序列号

  std::thread ikSolveThread_;
  int armTrajPublishThreadPriority_ = DEFAULT_ARM_TRAJ_PUBLISH_THREAD_PRIORITY;
  int ikSolveThreadPriority_ = DEFAULT_IK_SOLVE_THREAD_PRIORITY;
  std::vector<int> vrIkThreadCpus_;
  std::mutex bonePoseHandElbowMutex_;
  std::mutex poseConstraintListMutex_;  // 保护 latestPoseConstraintList_ 的互斥锁
  std::mutex ikResultMutex_;
  std::mutex transformerMutex_;  // 【新增】专门保护 Transformer 的更新和读取，避免竞态条件

  int jointStateSize_;
  int waist_dof_;      // 腰部自由度数量（从JSON配置读取NUM_WAIST_JOINT）
  ArmIdx ctrlArmIdx_;  // 控制哪个手臂：LEFT, RIGHT, 或 BOTH

  std::unique_ptr<OneStageIKEndEffector> oneStageIkEndEffectorPtr_;
  std::unique_ptr<IncrementalControlModule> incrementalController_;
  std::unique_ptr<HandSmoother> leftHandSmoother_;
  std::unique_ptr<HandSmoother> rightHandSmoother_;

  std::unique_ptr<DrakeVelocityIKSolver> leftVelocityIkSolverPtr_;
  std::unique_ptr<DrakeVelocityIKSolver> rightVelocityIkSolverPtr_;
  DrakeVelocityIKWeightConfig drakeVelocityWeights_{"HandPriority", 0.5, 0.5, 500.0, 0.05, 0.001};

  // Drake diagram and context for plant
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<drake::systems::Context<double>> diagramContext_;

  // IK求解结果
  Eigen::VectorXd latestIkSolution_;
  bool hasValidIkSolution_ = false;

  // 姿态和位置偏置
  Eigen::Vector3d deltaScale_;  // delta_scale 参数（x, y, z三轴独立）

  // 机器人结构参数
  Eigen::Vector3d robotRightFixedShoulderPos_;  // 右肩绝对位置
  Eigen::Vector3d robotLeftFixedShoulderPos_;   // 左肩绝对位置
  double l1_;                                   // 第一段连杆长度 ||j2_j4||
  double l2_;                                   // 第二段连杆长度 ||j4_j6||

  // 关节状态
  Eigen::VectorXd q_;           // 滤波后的关节角度（弧度）
  Eigen::VectorXd dq_;          // 滤波后的关节角速度（弧度/秒）
  Eigen::VectorXd latest_q_;    // 最新的关节角度（弧度）
  Eigen::VectorXd latest_dq_;   // 最新的关节角速度（弧度/秒）
  Eigen::VectorXd lowpass_dq_;  // 低通滤波后的关节角速度（弧度/秒）
  ros::Time lastArmTrajPublishStamp_;
  bool hasLastArmTrajPublishStamp_ = false;
  Eigen::VectorXd lastPublishedArmPosition_;  // 上一帧真正发出去的 q，不受 fsmEnter 清零 latest_q_ 影响
  bool hasLastPublishedArmPosition_ = false;
  Eigen::VectorXd publishedArmQ_;
  Eigen::VectorXd publishedArmV_;
  bool hasPublishedArmSmoother_{false};
  std::atomic<bool> reseedPublishedArmSmoother_{false};
  bool enableArmTrajSmooth_{true};
  double armTrajSmoothWn_{40.0};
  double armTrajSmoothZeta_{1.0};
  double armTrajSmoothAccLimit_{60.0};
  Eigen::VectorXd jointMidValues_;  // TEST: 关节限制中间值（用于测试），存储每个关节的(limit_lower+limit_upper)/2

  // 传感器数据关节角（14维，rad）：用于保存 sensorData 对应的机器人双臂关节数据（指数均值滤波后）
  static constexpr int SENSOR_ARM_JOINT_DIM = 14;
  Eigen::VectorXd sensorArmJointQ_;  // 指数均值滤波后的关节角度（弧度，长度固定为 14）

  // 滤波参数
  double fhanRJoint_ = 900.0;      // 关节角度fhan滤波加速度约束参数
  double fhanKh0Joint_ = 6.0;      // 关节角度fhan滤波平滑系数
  double maxJointVelocity_ = 1.0;  // 关节最大角速度限制（弧度/秒），同时作为各关节上限的全局封顶
  Eigen::VectorXd armJointVelocityLimit_;  // 各手臂关节指令速度上限（弧度/秒）
  double lowpassDqAlpha_ = 0.9;    // lowpass_dq_低通滤波因子（历史值权重，新值权重为1-alpha）
  double jointSpaceAccLimit_ = 100.0;   // 与轮臂相同：关节 Ruckig 加速度约束
  double jointSpaceJerkLimit_ = 600.0;  // 与轮臂相同：关节 Ruckig 加加速度约束
  std::unique_ptr<ocs2::mobile_manipulator::KinemicLimitFilter> armJointRuckigFilterPtr_;

  // 手臂关节限位：软边 = scale * URDF [low, high]，再做边界速度阻尼
  bool wristJointLimitVelocityDamperEnabled_ = true;
  double armJointSoftLimitScale_ = 0.9;           // 软限位 = scale * URDF 上下限，0.9 ≈ 留约 10% 边
  double wristJointLimitSoftZone_ = 0.14;          // [rad] 距离软限位多远开始减速
  double wristJointLimitStopAcceleration_ = 80.0; // [rad/s^2] 动态制动距离使用的减速度
  double wristJointLimitMaxVelocity_ = 4.0;        // [rad/s] 阻尼层允许的最大速度
  double wristJointLimitMaxAcceleration_ = 80.0;  // [rad/s^2] 相邻周期最大速度变化
  double wristJointLimitSettleVelocity_ = 0.001;   // [rad/s] 软区内消除渐近爬行的阈值
  double wristJointLimitHardEpsilon_ = 0.0001;     // [rad] 软限位内侧数值安全余量

  // 手部位置约束参数
  double sphereRadiusLimit_ = 0.5;                                  // 手部位置约束球体半径
  double minReachableDistance_ = 0.20;                              // 最小可达距离
  Eigen::Vector3d boxMinBound_ = Eigen::Vector3d(0.25, -0.5, 0.1);  // 手部位置约束边界框最小值 [x, y, z]
  Eigen::Vector3d boxMaxBound_ = Eigen::Vector3d(1.0, 0.5, 1.0);    // 手部位置约束边界框最大值 [x, y, z]
  double chestOffsetY_ = 0.0;                                 // 胸部中线偏移量，用于防止左右手过中线
  Eigen::Vector3d leftCenter_ = Eigen::Vector3d(0, 0.02, 0);  // 左手圆柱体约束中心
  Eigen::Vector3d rightCenter_ = Eigen::Vector3d(0, -0.02, 0);  // 右手圆柱体约束中心
  double elbowMinDistance_ = 0.18;                              // 手到肘最小距离约束
  double elbowMaxDistance_ = 0.65;                              // 手到肘最大距离约束
  Eigen::Vector3d leftElbowFixedPoint_;                         // 左肘固定点（用于 updateLeftConstraintList）
  Eigen::Vector3d rightElbowFixedPoint_;                        // 右肘固定点（用于 updateRightConstraintList）
  // #4746: 与轮臂共用几何导引；连续跟踪 p1Ref/p1Fixed 跟重力自然肘（钉弯曲平面）。
  bool enableNaturalElbowGuide_ = true;
  WheelNaturalElbowGuideConfig naturalElbowGuideConfig_;
  std::unique_ptr<WheelNaturalElbowGuide> leftNaturalElbowGuide_;
  std::unique_ptr<WheelNaturalElbowGuide> rightNaturalElbowGuide_;

  Eigen::Vector3d defaultLeftHandPosOnExit_;                    // 退出时左手默认目标位置
  Eigen::Vector3d defaultRightHandPosOnExit_;                   // 退出时右手默认目标位置
  double handChangingModeThreshold_ = 0.055;                    // 手部模式切换时的阈值
  bool useIncrementalHandOrientation_ = true;                   // 是否使用增量式手部姿态

  // 保存 ArmJoint 为全零时的双手位姿（在 init 函数中计算，避免运行时频繁调用 FK）
  // Link6 位姿（用于 IK 约束）
  Eigen::Vector3d initZeroLeftLink6Position_;   // 全零关节角度时左手 link6 位置
  Eigen::Vector3d initZeroRightLink6Position_;  // 全零关节角度时右手 link6 位置
  // End Effector 位姿（用于可视化等）
  Eigen::Vector3d initZeroLeftEndEffectorPosition_;   // 全零关节角度时左手 end_effector 位置
  Eigen::Vector3d initZeroRightEndEffectorPosition_;  // 全零关节角度时右手 end_effector 位置

  // 状态数据
  std::vector<PoseData> latestPoseConstraintList_;  // 保存最新的pose约束列表
  IncrementalPoseResult latestIncrementalResult_;

  // 保存 incrementalController_ 查询结果的手部和肘部位置
  Eigen::Vector3d latestHumanLeftElbowPos_ = Eigen::Vector3d::Zero();   // 建锚时由实测 FK 更新
  Eigen::Vector3d latestHumanRightElbowPos_ = Eigen::Vector3d::Zero();  // 建锚时由实测 FK 更新

  Eigen::Vector3d latestRobotLeftElbowPos_;
  Eigen::Vector3d latestRobotRightElbowPos_;

  // 保存优化前后的手部位置（用于可视化对比）
  Eigen::Vector3d latestLeftHandPosBeforeOpt_;   // 优化前的左手位置
  Eigen::Vector3d latestLeftHandPosAfterOpt_;    // 优化后的左手位置
  Eigen::Vector3d latestRightHandPosBeforeOpt_;  // 优化前的右手位置
  Eigen::Vector3d latestRightHandPosAfterOpt_;   // 优化后的右手位置

  Eigen::VectorXd mec_limit_lower_;
  Eigen::VectorXd mec_limit_upper_;

  // 与 /kuavo_arm_traj 14 维顺序一致：l1..l7, r1..r7，数值来自手臂 URDF
  struct ArmJointLimit {
    double lower{0.0};
    double upper{0.0};
    bool valid{false};
  };
  std::vector<ArmJointLimit> armJointLimits_;
  Eigen::Vector3d deltaScaleRPY_ = Eigen::Vector3d(1.0, 1.0, 1.0);

  // Grip 状态跟踪（用于检测上升沿并更新锚点，避免频繁切换 grip 时位置跳变）
  bool lastLeftGripPressed_ = false;
  bool armOnlyIk_ = false;
  bool armOnlyInitialUnlockPending_ = true;
  bool lastRightGripPressed_ = false;
  bool leftGripHoldActive_ = false;
  bool rightGripHoldActive_ = false;
  bool leftGripReleasePending_ = false;
  bool rightGripReleasePending_ = false;
  Eigen::VectorXd gripHoldPosition_;  // grip 释放时的最后发布位置（rad）

  // Grip 超时机制：当连续 grip 1 秒时，布尔值为 true
  static constexpr double GRIP_TIMEOUT_DURATION = 2.0;  // 超时时间：1秒
  ros::Time leftGripStartTime_;                         // 左手 grip 开始时间戳
  ros::Time rightGripStartTime_;                        // 右手 grip 开始时间戳
  std::mutex leftGripTimeMutex_;                        // 保护左手 grip 时间戳的互斥锁
  std::mutex rightGripTimeMutex_;                       // 保护右手 grip 时间戳的互斥锁
  std::atomic<bool> leftGripTimeoutReached_ = false;    // 左手连续 grip 1 秒标志
  std::atomic<bool> rightGripTimeoutReached_ = false;   // 右手连续 grip 1 秒标志

  // 激活所有手臂控制模式的计数器：确保在 fsmChange 结束后执行指定次数，增强鲁棒性
  static constexpr int ACTIVATE_ALL_ARM_CTRL_MODE_COUNT = 1;  // 激活模式执行次数
  int activateAllArmCtrlModeCounter_ = 0;                     // 当前执行计数

  // 退出 mode 2 的计数器：确保退出过渡逻辑执行指定次数，增强鲁棒性
  static constexpr int EXIT_MODE_2_EXECUTION_COUNT = 1;  // 退出模式执行次数
  int exitMode2Counter_ = 0;                             // 当前执行计数

  // 进入 mode 2 时重置位置的计数器：确保只重置有限次，避免每个循环都重置
  static constexpr int ENTER_MODE_2_RESET_COUNT = 1;  // 进入 mode 2 时重置位置的执行次数
  int enterMode2ResetCounter_ = 0;                    // 当前执行计数

  Eigen::Vector3d leftLink6Position_;
  Eigen::Vector3d rightLink6Position_;
  Eigen::Vector3d leftEndEffectorPosition_;
  Eigen::Vector3d rightEndEffectorPosition_;
  Eigen::Vector3d leftVirtualThumbPosition_;
  Eigen::Vector3d rightVirtualThumbPosition_;

  Eigen::Vector3d leftEE2Link6Offset_;
  Eigen::Vector3d rightEE2Link6Offset_;

  Eigen::Vector3d leftThumb2Link6Offset_;
  Eigen::Vector3d rightThumb2Link6Offset_;

  // 【3点跳变检测】只存储前两个点
  static constexpr double SPIKE_THRESHOLD = 0.50;  // 跳变阈值（50cm）
  static constexpr int SPIKE_RECOVERY_COUNT = 2;  // 连续跳变恢复阈值：连续N帧跳变后恢复（可能是快速正常运动）
  static constexpr double SPIKE_TIMEOUT_DURATION = 0.2;  // 超时恢复时间（秒）：如果跳变持续超过0.2秒，强制恢复
  // 左右手分别存储前两个点的位置
  Eigen::Vector3d leftHandPrev2_;      // 左手前两个点
  Eigen::Vector3d leftHandPrev1_;      // 左手前一个点
  Eigen::Vector3d rightHandPrev2_;     // 右手前两个点
  Eigen::Vector3d rightHandPrev1_;     // 右手前一个点
  int leftHandCount_ = 0;              // 左手数据计数
  int rightHandCount_ = 0;             // 右手数据计数
  int leftHandSpikeCount_ = 0;         // 左手连续跳变计数
  int rightHandSpikeCount_ = 0;        // 右手连续跳变计数
  ros::Time leftHandSpikeStartTime_;   // 左手跳变开始时间
  ros::Time rightHandSpikeStartTime_;  // 右手跳变开始时间

  // SG100 heiman 手:VR 扳机与切手势客户端(库和 /sg100/* 在手节点上)
  std::unique_ptr<HighlyDynamic::SG100VrGestureClient> sg100_vr_client_;
};

}  // namespace HighlyDynamic
