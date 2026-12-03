#pragma once

#include <iostream>
#include <atomic>
#include <set>
#include <unordered_map>
#include <map>
#include "kuavo_common/common/robot_state.h"
#include "kuavo_common/common/sensor_data.h"
#include "kuavo_common/common/kuavo_settings.h"
#include "kuavo_common/common/common.h"
#include "kuavo_common/common/json_config_reader.hpp"
#include "kuavo_common/kuavo_common.h"
#include "actuators_interface.h"
#include "kalman_estimate.h"
#include "imu_receiver.h"
#include "utils.h"
#include "ruiwo_actuator_base.h"
#include "lejuclaw_controller.h"
#include "claw_types.h"
#include "gesture_types.h"
#include "touch_hand_controller.h"
#include "revo2_hand_controller.h"
#include "hipnuc_imu_receiver.h"
#include "motor_status_manager.h"
#include "kuavo_solver/ankle/ankle_solver.h"
#include <set>
#include <mutex>

namespace HighlyDynamic
{
#define MOTOR_OFFSET_L (-15 * M_PI / 180)
#define MOTOR_OFFSET_S (-15 * M_PI / 180)
//  0：CST, 1: CSV, 2:CSP
#define CST 0
#define CSV 1
#define CSP 2
  
inline std::vector<double> eigenToStdVector(const Eigen::VectorXd& vec) {
    return std::vector<double>(vec.data(), vec.data() + vec.size());
}

inline bool isLunbiModule(const std::string& robot_module) {
    return robot_module == "LUNBI" || robot_module == "LUNBI_V62";
}

struct HardwareParam {
    bool cali_leg{false};
    std::vector<double> default_joint_pos;
    RobotVersion robot_version{4, 2};
    bool cali{false}; 
    bool cali_arm{false};
    int build_cppad_state{0};
    bool only_half_up_body{false};
    int teach_pendant_{0};
    std::string kuavo_assets_path{""};
    // 启动期 EC 驱动器固件与参数校验（load_kuavo_real.launch 启动硬件层后执行）
    bool check_firmware_param_{true};  // 是否执行校验
    bool allow_mismatch_{false};        // true=有 mismatch 仅告警不阻断启动
};

enum ImuType
{
IMU_TYPE_NONE = 0,
IMU_TYPE_HIPNUC = 1,
IMU_TYPE_XSENS = 2,
};

struct MotorParam {
    // this struct is not `JointParam_t`/`MotorParam_t`.
    uint16_t id;
    double Kp;
    double Kd;
};
class HardwarePlant
{
    struct RuiWoJointData
    {
      std::vector<double> pos;
      std::vector<double> vel;
      std::vector<double> torque;
      std::vector<double> kp;
      std::vector<double> kd;
    };

  public:
    HardwarePlant(double dt = 1e-3, HardwareParam hardware_param = HardwareParam(), const std::string & hardware_abs_path = "", uint8_t control_mode = MOTOR_CONTROL_MODE_TORQUE,
                 uint16_t num_actuated = 0,
                 uint16_t nq_f = 7, uint16_t nv_f = 6);
    virtual ~HardwarePlant(){if (!is_deinitialized_) HWPlantDeInit();}
    void Update(RobotState_t state_des, Eigen::VectorXd actuation);
    void joint2motor(const RobotState_t &state_des_, const Eigen::VectorXd &actuation, Eigen::VectorXd &cmd_out);
    void motor2joint(SensorData_t sensor_data_motor, SensorData_t &sensor_data_joint);
    void GetC2Tcoeff(double *ret_c2t_coeff, size_t size);
    Eigen::VectorXd GetC2Tcoeff(Eigen::VectorXd &ret_c2t_coeff);
    Eigen::VectorXd GetC2Tcoeff_Torque(Eigen::VectorXd &joint_torque);
    void cmds2Cmdr(const Eigen::VectorXd &cmd_s, uint32_t na_src, Eigen::VectorXd &cmd_r, uint32_t na_r);
    bool readSensor(SensorData_t &sensor_data);
    inline bool readHardwareState(SensorData_t &sensor_data) { return readSensor(sensor_data); }
    void readHardwareJointState(SensorData_t &sensor_data);
    void setState(SensorData_t &sensor_data_motor, SensorData_t &sensor_data_joint);
    void getState(SensorData_t &sensor_data_motor, SensorData_t &sensor_data_joint);
    bool HWPlantCheck();
    void genArmSwingTrajectory(Eigen::VectorXd &cmd);
    void initRobotModule();
    size_t get_num_actuated() const;

    HardwareSettings get_motor_info() const
    {
      return motor_info;
    };
    int8_t HWPlantInit();
    /** 在 HWPlantInit() 之前由 hardware_node 根据 /use_sit_init 设置 */
    void setSkipBootMoveToZero(bool skip) { skip_boot_move_to_zero_ = skip; }
    /** 在 HWPlantInit() 之前设置。非空且长度等于手臂自由度时，启动 moveToZero 去该位置而不是 0。单位 rad，顺序左臂再右臂。 */
    void setBootArmTargetRad(const std::vector<double>& arm_q) { boot_arm_target_rad_ = arm_q; }
    /** 坐姿 prep jointMoveTo：仅前 12 个 EC 腿关节使用 seat_boot 刚度（由 hardware_node 从 ROS param 注入） */
    void setPrepEcLegGains(const std::vector<double>& kp, const std::vector<double>& kd);
    void clearPrepEcLegGains();
    /**
     * 立刻以当前编码器位置做一次 CSP 锁位（prep/默认 kp kd）。
     * 用于座椅 CSP hold → jointMoveTo 交接，避免 mute 后轨迹启动前的无控空窗。
     */
    void latchCurrentJointsCsp();
    SensorData_t sensorsInitHW();
    bool sensorsCheck();
    void HWPlantDeInit();
    bool jointMoveTo(std::vector<double> goal_pos, double speed, double dt = 1e-3, double current_limit=-1, bool startup_return_zero=false);

    void qv_joint_to_motor(Eigen::VectorXd &no_arm_state, Eigen::VectorXd &with_arm_state, uint32_t nq_with_arm, uint32_t nq_no_arm);
    int8_t PDInitialize(Eigen::VectorXd &q0);
    void writeCommand(Eigen::VectorXd cmd_r, uint32_t na_r, std::vector<int> control_modes, Eigen::VectorXd &joint_kp, Eigen::VectorXd &joint_kd);
    inline void writeHardwareCommand(Eigen::VectorXd cmd_r, uint32_t na_r, std::vector<int> control_modes, Eigen::VectorXd &joint_kp, Eigen::VectorXd &joint_kd) { writeCommand(cmd_r, na_r, control_modes, joint_kp, joint_kd); };
    void writeHardwareJointCommand(Eigen::VectorXd cmd_r, uint32_t na_r, std::vector<int> control_modes, Eigen::VectorXd &joint_kp, Eigen::VectorXd &joint_kd);
    void endEffectorCommand(std::vector<EndEffectorData> &end_effector_cmd);
    bool checkJointPos(JointParam_t *joint_data, std::vector<uint8_t> ids, std::string *msg);
    bool checkJointSafety(const std::vector<JointParam_t> &joint_data, std::vector<uint8_t> ids, std::string &msg);
    void jointFiltering(std::vector<JointParam_t> &joint_data, double dt);
    void setDefaultJointPos(std::vector<double> default_joint_pos);

    // 修改接口，支持reason参数，默认值为"Joint protection triggered"
    bool disableMotor(int motorIndex, const std::string& reason = "Joint protection triggered");
    void setEcmasterDriverType(std::string type = "elmo");// "elmo" or "youda" or "leju"
    static void signalHandler(int sig);
    bool setCurrentPositionAsOffset();
    void performJointSymmetryCheck();

    
    inline void SetMotorVelocity(const std::vector<uint8_t> &joint_ids, std::vector<MotorParam_t> &motor_data);
    inline void SetMotorTorque(const std::vector<uint8_t> &joint_ids, std::vector<MotorParam_t> &motor_data);
    inline void SetMotorPosition(const std::vector<uint8_t> &joint_ids, std::vector<MotorParam_t> &motor_data);
    inline void GetMotorData(const std::vector<uint8_t> &joint_ids, std::vector<MotorParam_t> &motor_data);
    // 辅助函数：为所有电机（EC_MASTER 和 RUIWO）设置默认的 kp/kd（用于 CSP 模式）
    inline void setDefaultKpKd(std::vector<MotorParam_t> &motor_data, const std::vector<uint8_t> &joint_ids);
    bool calibrateMotor(int motor_id, int direction, bool save_offset = false);
    void calibrateBipedLoop();
    void calibrateWheelLoop();
    void calibrateArmJoints();
    bool calibrateArmJointsAtLimit(bool auto_mode = true, bool calibrate_head = true, bool head_only = false, 
                                   bool calibrate_leg = false, bool leg_only = false);
    void initEndEffector();

    bool changeMotorParam(const std::vector<MotorParam> &motor_params, std::string &err_msg);
    bool getMotorParam(std::vector<MotorParam> &motor_params, std::string &err_msg);
    bool changeRuiwoMotorParam(const std::string &param_name, std::string &err_msg);
    
    // RuiWoActuator相关方法的封装
    void adjustZeroPosition(int motor_index, double offset);
    std::vector<double> getMotorZeroPoints();

    // 0扭矩控制腿部EC电机接口（双足模式：1-12号关节，轮臂模式：1-4号关节）
    bool setZeroTorqueForLegECMotors();

    // 退出0扭矩模式，恢复正常控制
    bool exitZeroTorqueMode();

    // 内部复用实现：对给定 EC 关节 id 列表下发 0 扭矩 / 恢复位置控制
    void setZeroTorqueForJoints(const std::vector<uint8_t>& ec_ids);
    void exitZeroTorqueForJoints(const std::vector<uint8_t>& ec_ids);

    // 单关节手动限位标定（用于腰部电机）：0扭矩 -> 人工摆正 -> 按x锁定（当前位设为零点并保存）
    bool setZeroTorqueForSingleLegJoint(int joint_idx);
    bool exitZeroTorqueForSingleLegJoint(int joint_idx);
    bool setCurrentPositionAsOffsetForJoint(int joint_idx);
    bool manualCalibrateSingleLegJoint(int joint_idx);

    // 电机状态管理器接口
    void setMotorStatusHardwareSettings();  // 设置硬件配置到电机状态管理器
    
    // 电机状态管理器接口 - 仅更新状态记录，不控制硬件
    void markJointAsDisabled(int joint_id, const std::string& reason = "");
    bool isJointMarkedAsDisabled(int joint_id) const;
    std::map<int, MotorStatus> getAllJointsStatus() const;

    bool checkLejuClawInitialized();
    void setLejuClawDebugCallback(eef_controller::LejuClawDebugCallback callback);
    void setLejuClawTargetCallback(eef_controller::LejuClawTargetCallback callback);
    bool controlLejuClaw(eef_controller::ControlClawRequest& req, eef_controller::ControlClawResponse& res, bool is_high_freq);
    bool controlLejuClaw(eef_controller::lejuClawCommand& command, bool is_high_freq);
    bool recoverLejuClaw(const std::string& direction, float current, int duration_ms, int repeat, std::string& message);
    eef_controller::ClawState getLejuClawState();

    void setHardwareParam(const HardwareParam& param) { hardware_param_ = param; }
    HardwareParam& getHardwareParam() { return hardware_param_; }
    eef_controller::FingerStatusArray getHandControllerStatus();

    bool th_running_ = false;
    bool hardware_ready_ = false;
    bool redundant_imu_ = false; // 冗余imu
    uint32_t num_joint = 0;
    uint32_t num_arm_joints = 0;
    uint32_t num_head_joints = 2;
    uint32_t num_waist_joints = 0;
    char initial_input_cmd_ = '\0';
    std::string end_effector_type_;

    double peakTimeWin_{0.0};
    double lockRotorTimeWin_{0.0};
    double speedTimeWin_{0.0};
    std::vector<double_t> joint_velocity_limits_;
    std::vector<double_t> joint_peak_velocity_limits_;
    std::vector<double_t> joint_lock_rotor_limits_;
    std::vector<double_t> joint_peak_torque_limits_;
    std::vector<double_t> min_joint_position_limits;
    std::vector<double_t> max_joint_position_limits;

    std::unique_ptr<eef_controller::DexhandController> dexhand_actuator;
    std::unique_ptr<eef_controller::Revo2HandController> revo2_actuator;
    std::string gesture_filepath_;
    eef_controller::LejuClawDebugCallback leju_claw_debug_callback_;
    eef_controller::LejuClawTargetCallback leju_claw_target_callback_;
    
    // 电机状态管理器
    std::unique_ptr<MotorStatusManager> motor_status_manager_;
    int hardware_status_ = -1; // 0: 等待， -1： cali模式， 1： 准备好了

    // 添加访问器方法来获取私有成员
public:
    uint32_t getCountECMasters() const { return countECMasters; }
    bool returnZeroCheckFailed() const { return return_zero_check_failed_.load(); }
    bool hardwareZeroRequested() const { return ((rb_version_.version_number() == 57 && ecmaster_type_ == "leju") || (rb_version_.version_number() == 58 && ecmaster_type_ == "youda")) && hardware_param_.cali_leg; }
    
    // 访问静态ruiwo_actuator指针的方法
    static RuiwoActuatorBase* getRuiwoActuator();

    // 是否进入到手臂展开的零点校准姿态
    bool is_cali_set_zero_{false};
    int cali_set_zero_status = 0; // 0：未到达正确的调整零点姿态，1：到达可以调整零点的姿态

    // 新增：禁用电机相关成员和方法
    std::mutex disable_motor_mtx_;
    std::set<int> disableMotor_;
    inline int getDisableMotorId()
    {
        std::lock_guard<std::mutex> lk(disable_motor_mtx_);
        if (disableMotor_.empty())
        {
            return -1;
        }
        auto first_id = *disableMotor_.begin();
        disableMotor_.erase(first_id);
        return first_id;
    }

    // 禁用电机ID管理接口
    bool addDisableMotorId(int id) 
    {
        std::lock_guard<std::mutex> lk(disable_motor_mtx_);
        auto result = disableMotor_.insert(id);
        return result.second; // true: 新插入，false: 已存在
    }

    size_t getDisableMotorSize() 
    {
        std::lock_guard<std::mutex> lk(disable_motor_mtx_);
        return disableMotor_.size();
    }

    std::string getRobotModule() const { return robot_module_; }

    // 析构标志位
    bool is_deinitialized_ = false;


private:
    std::atomic<bool> return_zero_check_failed_{false};

    // 将电机原始反馈按当前机型的分段 c2t 配置换算为关节力矩
    double motorFeedbackToJointTorqueNm(size_t joint_idx, double motor_feedback) const;

    // 根据当前机器人配置计算标定堵转保护的力矩阈值
    double getCalibrationStallTorqueThreshold(size_t joint_idx) const;

    // 标定堵转保护独立使用的峰值力矩倍率
    double calibration_stall_torque_ratio_{0.3};

    // 标定失败时停止所有手臂关节
    bool stopArmForCalibrationFailure();

    SensorData_t sensor_data_motor_last;
    SensorData_t sensor_data_joint_last;
    std::mutex motor_joint_data_mtx_;
    SensorData_t sensor_data_joint;

    bool skip_boot_move_to_zero_{false};
    std::vector<double> boot_arm_target_rad_;
    std::vector<double> prep_ec_leg_kp_;
    std::vector<double> prep_ec_leg_kd_;
    double dt_ = 1e-3;
    uint8_t control_mode_ = MOTOR_CONTROL_MODE_TORQUE;
    uint16_t num_actuated_ = 0;
    uint16_t nq_f_ = 7;
    uint16_t nv_f_ = 6;
    int32_t na_foot_;
    int32_t nq_;
    int32_t nv_;
    std::vector<std::string> end_frames_name_;
    std::unique_ptr<KalmanEstimate> filter;
    bool Uncalibration_IMU = true;

    SensorData_t sensor_data_;
    Eigen::Vector3d free_acc_;
    Decoupled_states decoup_states;
    bool ori_init_flag;
    bool is_cali_{false};
    double ruiwo_motor_velocity_factor_{0.005};
    std::vector<std::string> ruiwo_2_joint_name_;
    std::map<std::string, std::vector<double>> ruiwo_velocity_limit_map_;


    RobotState_t state_est_, prev_state_est_;
    RobotState_t state_des_, prev_state_des_;
    Eigen::Vector3d p_landing_;

    RobotState_t raw_state_est_, raw_prev_state_est_;
    Eigen::Vector3d raw_p_landing_;
    Eigen::Vector4d ankle_motor_offset;
    Eigen::Vector4d arm_ankle_motor_offset_;
    Eigen::VectorXd qv_;
    std::vector<JointParam_t> joint_data;
    std::vector<JointParam_t> joint_data_old;
    std::vector<JointParam_t> joint_cmd;
    std::vector<JointParam_t> joint_cmd_old;
    std::vector<uint8_t> joint_ids;
    std::unordered_map<int, int> ec_index_map_; // 构建索引映射表

    std::vector<double> c2t_coeff;
    KuavoCommon *kuavo_common_ptr_;
    std::vector<std::vector<double>> motor_cul;
    std::vector<std::vector<double>> motor_coeff;
    KuavoSettings kuavo_settings_;
    HardwareSettings motor_info;
    bool has_end_effectors{false};
    double q_hip_pitch_prev_;
    RobotVersion rb_version_;
    std::string ecmaster_type_ = "elmo";
    HardwareParam hardware_param_;

    std::string robot_module_;

    int head_ruiwo_idx_start_ = -1;         // 头部电机在 ruiwo 数组中的起始索引

    // 实际EC电机数目
    uint32_t countECMasters = 0;
    
    /* only used in half-up body mode */
    std::unique_ptr<std::array<double, 12>> stance_leg_joint_pos_ = nullptr;

    // 辅助函数：从配置文件读取反转电机地址列表
    // 根据CAN总线模式选择配置文件：单/双CAN使用canbus_device_cofig.yaml，否则使用config.yaml
    std::set<int> loadNegativeMotorAddresses(HighlyDynamic::CanbusWiringType canbus_mode) const;

public:
    // Virtual methods for DDS functionality (implemented in derived classes)
    virtual void publishStateViaDDS(const SensorData_t& sensor_data, uint32_t timestamp_sec, uint32_t timestamp_nsec) {}
};

  void Invt_imudate(SensorData_t &sensor_data);
  Eigen::Vector3d removeGravity(const Eigen::Vector3d &rawAccel, const Eigen::Quaterniond &orientation);

} // namespace HighlyDynamic
