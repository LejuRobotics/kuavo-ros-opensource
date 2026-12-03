/*-----------------------------------------------------------------------------
 * EcDemoApp.cpp
 * Copyright                acontis technologies GmbH, Ravensburg, Germany
 * Response                 Holger Oelhaf
 * Description              EC-Master demo application
 *---------------------------------------------------------------------------*/

/*-INCLUDES------------------------------------------------------------------*/
#include "EcDemoApp.h"
#include <fstream>
#include <sstream>
#include <vector>
#include <thread>
#include <unistd.h>
#include <sys/types.h>
#include <pwd.h>
#include <cstdlib>
#include <sys/stat.h> 
#include <cstdio>
#include <cassert>
#include <mutex>
#include <atomic>
#include <cmath>
#include <cstring>
#include <chrono>
#include <cstddef>
/*-DEFINES-------------------------------------------------------------------*/
#include "ObjectDiction.h"

#define DCM_ENABLE_LOGFILE

#define ELMO_VENDOR_ID 0x0000009A
#define ELMO_PRODUCT_CODE 0x00030924

#define YD_VENDOR_ID 0x0000005A
#define YD_PRODUCT_CODE 0x00000003

#define SELFD_VENDOR_ID 0x00123456
#define SELFD_VENDOR_ID_LEGACY 0x0000000A
#define SELFD_PRODUCT_CODE 0x26483062

#define PERF_myAppWorkpd 0
#define PERF_DCM_Logfile 1
#define MAX_JOB_NUM 2

#define NUM_SLAVE_MAX 30
#define NUM_SLAVE_ELMO_MAX 14
#define NUM_SLAVE_SELFD_MAX 13
#define NUM_SLAVE_YD_MAX (NUM_SLAVE_MAX - NUM_SLAVE_ELMO_MAX)

#define BIT_17 (1 << 17)
#define BIT_17_8 (BIT_17 * 8)
#define BIT_17_9 (BIT_17 * 9)
#define BIT_17_10 (BIT_17 * 10)
#define BIT_17_18 (BIT_17 * 18)
#define BIT_17_25 (BIT_17 * 25)
#define BIT_17_36 (BIT_17 * 36)
#define BIT_17_120 (BIT_17 * 120)

#define MAX_TORQUE (31.2)
#define TO_DEGREE (180.0 / M_PI)
#define TO_RADIAN (M_PI / 180.0)

#define SENSOR_FEEDBACK_ERROR 0x2311 // 编码器反馈错误
#define FEEDBACK_ERROR 0x7300        // 反馈错误
#define SPEED_TRACKING_ERROR 0x8480  // 速度跟踪超限
#define SPEED_LIMIT_EXCEEDED 0x8481
#define POSITION_TRACKING_ERROR 0x8611 // 位置跟踪超限
#define FAILED_TO_START_MOTOR 0XFF10   // 电机启动错误

#define ANTHROPOMORPHIC_GAIT 1 //是否开启拟人步态
/* 优达对象词典索引*/
#define INDEX_POSITION_ACTUAL_VALUE 0x6064
#define INDEX_MOTOR_RATED_CURRENT 0x6075 //额定电流

#define INDEX_PRODUCT_CODE 0x1026 //厂商识别码，未确定
#define TORQUE_MODE_VELOCITY_LIMIT 0x3401  //力矩模式速度限制
#define DRIVER_RATING_COUNT 0x6075  //关节额定电流值
#define DRIVER_WORK_MODE 0x3507  //驱动器工作模式
#define JOINT_CSP_KP 0X3500   //位置环P增益
#define JOINT_CSV_KP 0x3504   //速度环P增益
#define JOINT_CSV_KI 0x3505   //速度环积分增益
#define JOINT_CSP_OFFSET 0x3502  //位置环前馈
#define JOINT_CSP_COMMAND_FILTER 0x3520  //位置指令滤波
#define ENCODER_FEEDBACK_MODE 0x381C  //编码器工作模式
#define MOTOR_PARAMETER_CODE 0x3E01 //电机参数代码
#define DRIVER_SAVE_SETTING_PARAMETER 0x313D  //驱动器保存参数
#define INDEX_TEMPERATURE_LIMIT 0x3F0D  //驱动器温度限幅值（单位：℃，YD驱动器）
/*-LOCAL VARIABLES-----------------------------------------------------------*/
static EC_T_PERF_MEAS_INFO_PARMS S_aPerfMeasInfos[MAX_JOB_NUM] =
    {
        {"myAppWorkPd                    ", 0},
        {"Write DCM logfile              ", 0}};

static double pos_offset[NUM_SLAVE_MAX] = {0}; // 注意这个是保留值，只能被setoffset和csvRead 刷新

static uint32_t rated_current[NUM_SLAVE_MAX] = {0};

/**
 * @brief 编码器系数
 * @details PA100,PA81,PA100,PA100,AK70,AK70
 * PA100,PA81,PA100,PA100,AK70,AK70
 * AK10,AK70,AK70,AK70
 * AK10,AK70,AK70,AK70
 */

logger_callback_stdvector g_ecmaster_vector_logger_=nullptr;
void set_EClogger_callback(logger_callback_stdvector callback){
	g_ecmaster_vector_logger_=callback;
  std::cout << "set_EClogger_callback\n" << "g_ecmaster_vector_logger_ "<< std::to_string( g_ecmaster_vector_logger_==nullptr);
}
void log_vector(const std::string& name, const std::vector<double>& vec)
{
	if (g_ecmaster_vector_logger_!=nullptr)
	{
		g_ecmaster_vector_logger_(name, vec);
	}
}

static uint32_t encoder_range[NUM_SLAVE_MAX] = {
    BIT_17_18, BIT_17_10, BIT_17_10, BIT_17_18, BIT_17_36, BIT_17_36,
    BIT_17_18, BIT_17_10, BIT_17_10, BIT_17_18, BIT_17_36, BIT_17_36,
    BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36,
    BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36, BIT_17_36};

static uint16_t ids[NUM_SLAVE_MAX] = {
    1, 2, 3, 4, 5, 6,
    7, 8, 9, 10, 11, 12,
    13, 14, 15, 16, 17, 18,
    19, 20, 21, 22, 23, 24,
    25, 26, 27, 28, 29, 30};

//通过枚举来辨别不同类型驱动器，用数组确定不同位置所用的驱动器    
enum EcMasterType driver_type[NUM_SLAVE_MAX] = {
    YD  , YD  , YD  , YD  , YD  , YD  ,
    YD  , YD  , YD  , YD  , YD  , YD  ,
    YD  , YD  , ELMO, ELMO, ELMO, ELMO,
    ELMO, ELMO, ELMO, ELMO, ELMO, ELMO,
    ELMO, ELMO, ELMO, ELMO, ELMO, ELMO} ;

typedef struct
{
  double target_position;
  double target_velocity;
  double target_torque;
  double kp = 0.0;
  double kd = 0.0;
} TorqueFeedbackTarget_t;

static MotorId_t g_motor_id[NUM_SLAVE_MAX] = {0};

// 新增变量，用于表示当前的机器人模型，并且可以被赋值
RobotModel Robot_module = KUAVO; // 默认为KUAVO，可根据需要赋值为ROBAN2

// 机器人关节映射，Motor-1 -> Joint-1
static uint8_t physical2logical_[ROBOT_MODEL_NUM][NUM_SLAVE_MAX] = {
  // KUAVO
  {0, 1, 2, 3, 4, 5,                  //左腿
   6, 7, 8, 9, 10, 11,                //右腿
   12,                                //左肩
   13,                                //右肩
   14, 15, 16, 17, 18, 19,            //冗余
   20, 21, 22, 23, 24, 25,    
   26, 27, 28, 29},
  // ROBAN2
  {12,                                //腰
    0,  1,  2,  3,  4,  5,            //左腿
   11, 10, 9,  8,  7,  6,             //右腿
   13, 14, 15, 16, 17, 18,            //冗余
   19, 20, 21, 22, 23, 24,
   25, 26, 27, 28, 29},
   // kuavo5
  {0, 1, 2, 3, 4, 5,                  //左腿
   6, 7, 8, 9, 10, 11,                //右腿
   12,                                //腰
   13,                                //左肩（53版本变为冗余，不再作为肩膀使用）
   14,                                //右肩（53版本变为冗余，不再作为肩膀使用）
   15, 16, 17, 18, 19, 20,            //冗余
   21, 22, 23, 24, 25, 26,
   27, 28, 29},
   // LunBi
   {4,                                // 左肩 
    5,                                // 右肩
    3, 2, 1, 0,                       // 下肢
    6, 7, 8, 9, 10, 11,               // 冗余
    12, 13, 14, 15, 16, 17,
    18, 19, 20, 21, 22, 23,
    24, 25, 26, 27, 28, 29},
    // LunBi_V62
   {3, 2, 1, 0,                       // 下肢
    4, 5, 6, 7, 8, 9, 10, 11,         // 冗余
    12, 13, 14, 15, 16, 17,
    18, 19, 20, 21, 22, 23,
    24, 25, 26, 27, 28, 29}
};

uint8_t physicalToLogical(uint8_t physical)
{
  return physical2logical_[Robot_module][physical];
}

/**
 * @brief 给定 physical2logical_[model][x] 的值 value，查找 x 的下标
 * @param model 机器人模型（KUAVO/ROBAN2）
 * @param value 要查找的值
 * @return 如果找到，返回下标x；否则返回-1
 */
int find_physical_index_by_logical( uint8_t value)
{
    for (uint32_t x = 0; x < NUM_SLAVE_MAX; ++x)
    {
        if (physical2logical_[Robot_module][x] == value)
        {
            return x;
        }
    }
    return -1;
}

static YD_SlaveRead_t *yd_slave_input[NUM_SLAVE_YD_MAX];
static YD_SlaveWrite_t *yd_slave_output[NUM_SLAVE_YD_MAX];
static uint32_t num_yd_slave = 0;

static ELMO_SlaveRead_t *elmo_slave_input[NUM_SLAVE_ELMO_MAX];
static ELMO_SlaveWrite_t *elmo_slave_output[NUM_SLAVE_ELMO_MAX];
static uint32_t num_elmo_slave = 0;

static SELFD_SlaveRead_t *selfd_slave_input[NUM_SLAVE_SELFD_MAX];
static SELFD_SlaveWrite_t *selfd_slave_output[NUM_SLAVE_SELFD_MAX];
static uint32_t num_selfd_slave = 0;

// 创建两个缓冲区实例
static SlaveBuffersIn buffersAIn;
static SlaveBuffersIn buffersBIn;
static std::atomic<SlaveBuffersIn*> currentBuffersIn;

// 创建两个缓冲区实例
static SlaveBuffersOut buffersAOut;
static SlaveBuffersOut buffersBOut;
static std::atomic<SlaveBuffersOut*> currentBuffersOut;


// Instantiate the new buffers
struct SlaveBuffersOut buffersCOut;
struct SlaveBuffersOut buffersDOut;
static std::atomic<SlaveBuffersOut*> currentPositionBuffersOut;

// Instantiate the new buffers
struct SlaveBuffersOut buffersEOut;
struct SlaveBuffersOut buffersFOut;
static std::atomic<SlaveBuffersOut*> currentTorqueBuffersOut;

//static TorqueFeedbackTarget_t torque_feedback_target[NUM_SLAVE_MAX];

// 双缓冲区定义
static TorqueFeedbackTarget_t torque_feedback_targetA[NUM_SLAVE_MAX];
static TorqueFeedbackTarget_t torque_feedback_targetB[NUM_SLAVE_MAX];

// 原子指针指向当前活跃的缓冲区
static std::atomic<TorqueFeedbackTarget_t*> currentTorqueFeedback;

static uint8_t motorStatusMapA[NUM_SLAVE_MAX] = {0};
static uint8_t motorStatusMapB[NUM_SLAVE_MAX] = {0};
static std::atomic<uint8_t*> currentMotorStatusMap;
// 状态更改请求标志数组 - 用于 myAppDiagnosis 请求状态更改
static std::atomic<bool> motorStatusChangeRequest[NUM_SLAVE_MAX] = {false};

static std::mutex mtx_io;
static uint32_t num_slave = 0;        //总的从站数目
static uint32_t num_motor_slave = 0;  //总的Ec电机数目
static bool motor_enabled = false;
static std::vector<uint16_t> startup_angle_check_ids;
static bool startup_check_youda = false;
static bool hardware_zero_requested = false;
static std::atomic<bool> hardware_zero_pending{false};
static std::atomic<uint16_t> hardware_zero_control_word{0};
static std::function<void()> startup_check_failure_callback;

void setStartupAngleCheckFailureCallback(const std::function<void()>& callback)
{
  startup_check_failure_callback = callback;
}

void setStartupAngleCheck(const std::vector<uint16_t>& ids, bool youda)
{
  startup_angle_check_ids = ids;
  startup_check_youda = youda;
  if (!ids.empty())
    motor_enabled = false;
}
static std::atomic<bool> ecMasterExit{false};

void setHardwareZero(bool enabled)
{
  hardware_zero_requested = enabled;
  hardware_zero_control_word.store(0, std::memory_order_release);
  hardware_zero_pending.store(enabled, std::memory_order_release);
}

static std::mutex mtx_j;
static uint16_t cm = 2;
static double motorAcceleration[NUM_SLAVE_MAX] = {0};

int restartCounter = 0;
bool restartMotorFlag = false;
//uint8_t motorStatusMap[NUM_SLAVE_MAX] = {0};
int motorErrorCodeMap[NUM_SLAVE_MAX] = {0};
clock_t last_restart_time[NUM_SLAVE_MAX] = {0};

static bool g_motor_disabled[NUM_SLAVE_MAX] = {false};  // 被 _disable 的电机Id
static bool use_anthropomorphic_gait = false;//拟人步态默认关闭

// LEJU kp/kd：上层传 YD 控制域寄存器语义，此处转为 REAL32 浮点增益并以 IEEE754 位型写入 PDO/SDO
namespace {
constexpr double kYdAmpKpToLejuFloatDiv = 10.0;   // Kp: gain = yd_kp / 10
constexpr double kYdVkpRegToLejuKdDiv = 1000.0;   // Kd: gain = yd_kd / 1000 * scale
// LEJU 速度环增益(对应上层 kd)相对 YD 的电流档比例系数
constexpr double kLejuKdScale40A = 0.468;
constexpr double kLejuKdScale80A = 0.936;

int32_t ieeeBitsFromFloatGain(float gain)
{
  int32_t bits = 0;
  static_assert(sizeof(float) == sizeof(int32_t));
  std::memcpy(&bits, &gain, sizeof(bits));
  return bits;
}

bool useLejuKdScale80A(int joint_id_1based)
{
  // 3/4/9/10：80A 腿关节用 0.936；1/7（髋 yaw）标定同样用 0.936（MPC/AMP 均生效）
  return joint_id_1based == 1 || joint_id_1based == 7 ||
         joint_id_1based == 3 || joint_id_1based == 4 ||
         joint_id_1based == 9 || joint_id_1based == 10;
}

double lejuKdScaleForJoint(int joint_id_1based)
{
  if (joint_id_1based >= 1 && joint_id_1based <= 12)
  {
    return useLejuKdScale80A(joint_id_1based) ? kLejuKdScale80A : kLejuKdScale40A;
  }
  return kLejuKdScale40A;
}

int32_t lejuPdoKpFromControlReg(double yd_kp_reg, int joint_id_1based)
{
  (void)joint_id_1based;
  const float gain = static_cast<float>(yd_kp_reg / kYdAmpKpToLejuFloatDiv);
  return ieeeBitsFromFloatGain(gain);
}

int32_t lejuPdoKdFromControlReg(double yd_kd_reg, int joint_id_1based)
{
  // gain = yd_kd / 1000 * scale
  const double scale = lejuKdScaleForJoint(joint_id_1based);
  const float gain = static_cast<float>(yd_kd_reg / kYdVkpRegToLejuKdDiv * scale);
  return ieeeBitsFromFloatGain(gain);
}
}  // namespace
static std::vector<int32_t> joint_kp_write_vec;
static std::vector<int32_t> joint_kd_write_vec;

std::mutex mtx_joint_kp_read_vec;
std::mutex mtx_joint_kd_read_vec;
static std::vector<int32_t> joint_kp_read_vec;
static std::vector<int32_t> joint_kd_read_vec;

static double g_motor_position_kp[NUM_SLAVE_MAX] = {0.0};
static double g_motor_velocity_kp[NUM_SLAVE_MAX] = {0.0};


#define IS_MOTOR_DISABLED(id) (g_motor_disabled[id])

/*-FUNCTION DECLARATIONS-----------------------------------------------------*/
static EC_T_VOID EcMasterJobTask(EC_T_VOID *pvAppContext);
static EC_T_DWORD EcMasterNotifyCallback(EC_T_DWORD dwCode, EC_T_NOTIFYPARMS *pParms);
#if (defined INCLUDE_RAS_SERVER)
static EC_T_DWORD RasNotifyCallback(EC_T_DWORD dwCode, EC_T_NOTIFYPARMS *pParms);
#endif

/*-MYAPP---------------------------------------------------------------------*/
typedef struct _T_MY_APP_DESC
{
  EC_T_DWORD dwFlashPdBitSize; /* Size of process data memory */
  EC_T_DWORD dwFlashPdBitOffs; /* Process data offset of data */
  EC_T_DWORD dwFlashTimer;
  EC_T_DWORD dwFlashInterval;
  EC_T_BYTE byFlashVal;      /* flash pattern */
  EC_T_BYTE *pbyFlashBuf;    /* flash buffer */
  EC_T_DWORD dwFlashBufSize; /* flash buffer size */
} T_MY_APP_DESC;
static EC_T_DWORD myAppInit(T_EC_DEMO_APP_CONTEXT *pAppContext);
static EC_T_DWORD myAppPrepare(T_EC_DEMO_APP_CONTEXT *pAppContext);
static EC_T_DWORD myAppSetup(T_EC_DEMO_APP_CONTEXT *pAppContext);
static EC_T_DWORD myAppWorkpd(T_EC_DEMO_APP_CONTEXT *pAppContext);
static EC_T_DWORD myAppDiagnosis(T_EC_DEMO_APP_CONTEXT *pAppContext);
static EC_T_DWORD myAppNotify(EC_T_DWORD dwCode, EC_T_NOTIFYPARMS *pParms);

/*-FUNCTION DEFINITIONS------------------------------------------------------*/

#define STATUSWORD_READY_TO_SWITCH_ON_BIT 0
#define STATUSWORD_SWITCHED_ON_BIT 1
#define STATUSWORD_OPERATION_ENABLE_BIT 2
#define STATUSWORD_FAULT_BIT 3

#define MODE_CSP (8)
#define MODE_CSV (9)
#define MODE_CST (10)
#define MODE_NONE (-1)
static std::atomic<int> currentMode[NUM_SLAVE_MAX];

static uint16_t sw2cw(const uint16_t state_word) // state to control
{
  if (!(state_word & (1 << STATUSWORD_OPERATION_ENABLE_BIT)))
  {
    if (!(state_word & (1 << STATUSWORD_SWITCHED_ON_BIT)))
    {
      if (!(state_word & (1 << STATUSWORD_READY_TO_SWITCH_ON_BIT)))
      {
        if ((state_word & (1 << STATUSWORD_FAULT_BIT)))
        {
          return 0x80; // fault reset
        }
        else
        {
          return 0x06; // shutdown
        }
      }
      else
      {
        return 0x07; // switch on
      }
    }
    else
    {
      return 0x0F; // switch on
    }
  }
  else
  {
    return 0x0F; // switch on
  }

  return 0;
}

/**
 * @brief double value conver to char* string
 *
 * @param value
 * @return char* snprint char malloc
 * @details EcLogMsg() can't log float, snprint float ot chars
 */
static char *floatToChar(double value)
{
  int preLen = snprintf(0, 0, "%.8lf", value);
  char *logTempFloat = (char *)malloc(preLen);
  if (logTempFloat == NULL)
  {
    free(logTempFloat);
    char *strNull = (char *)malloc(5);
    strcpy(strNull, "NULL");
    return strNull;
  }
  snprintf(logTempFloat, preLen, "%.8lf", value);
  return logTempFloat;
}

//////////////////////////////////////////////////////////////////////////////
// 打印 `EcMasterType` 的字符串表示
const char* getEcMasterTypeString(EcMasterType type) {
  switch(type) {
    case ELMO:    return "ELMO";
    case YD:      return "YD";
    case LEJU:    return "LEJU";
    default:      return "UNKNOWN";
  }
}

// 将多关节数据转换成多个字节的数据，按小端字节序排列
static void toLittleEndian32(int32_t value, uint8_t *buf)
{
  buf[0] = static_cast<uint8_t>(value & 0xFF); // 获取最低位
  buf[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
  buf[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
  buf[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}
// 将相对路径转为绝对路径并输出
static void printAbsolutePath(const char *relativePath)
{
  char resolvedPath[PATH_MAX]; // 存放绝对路径
  if (realpath(relativePath, resolvedPath) != nullptr)
  {
    std::cout << "Absolute path: " << resolvedPath << std::endl;
  }
  else
  {
    std::cerr << "Error resolving path: " << strerror(errno) << std::endl;
  }
}

/// @brief 单次sdo写入
/// @param SlaveId 驱动器id
/// @param ObIndex 对象索引
/// @param SubIndex 子索引
/// @param in_data 数据指针
/// @return
bool ReadSingleSdo(const uint8_t SlaveId, const uint16_t ObIndex, const uint16_t SubIndex, int32_t &read_data)
{
  EC_T_DWORD dwRes = EC_E_NOERROR;
  uint8_t buf[4];
  uint32_t outdata_len;
  dwRes = emCoeSdoUpload(0, SlaveId, ObIndex, SubIndex, buf, 4, &outdata_len, 100, 0);
  if (dwRes != 0)
  {
    return false;
  }

  // 将读取到的数据转换为 int32_t 类型
  read_data = (buf[3] << 24) | (buf[2] << 16) | (buf[1] << 8) | buf[0];
  return true;
}

/// @brief 单次sdo写入
/// @param SlaveId 驱动器id
/// @param ObIndex 对象索引
/// @param SubIndex 子索引
/// @param in_data 数据指针
/// @param save 本次写入是否需要断电后能保存？true:保存，false:不保存
/// @return
bool writeSingleSdo(const uint8_t SlaveId, const uint16_t ObIndex, const uint16_t SubIndex, int32_t *write_data, bool save)
{
  EC_T_DWORD dwRes = EC_E_NOERROR;
  uint8_t buf[4];
  int32_t value;
  toLittleEndian32(*write_data, buf);

  dwRes = emCoeSdoDownload(0, SlaveId, ObIndex, SubIndex, buf, 4, 100, 0);
  if (EC_E_NOERROR != dwRes)
  {
    return false;
  }
  // 需要保存的修改配置进行写入保存,目前只有优达支持
  if (save == true)
  {
    dwRes = emCoeSdoDownload(0, SlaveId, DRIVER_SAVE_SETTING_PARAMETER, 0, buf, 4, 100, 0);
    if (EC_E_NOERROR != dwRes)
    {
      return false;
    }
  }
  return true;
}

// 记录输入缓冲区的数据
void log_buffers_in_real() {
    // 获取当前生效的输入缓冲区
    SlaveBuffersIn* currentBuffer = currentBuffersIn.load(std::memory_order_acquire);
    //const char* currentBufferName = (currentBuffer == &buffersAIn) ? "buffersAIn" : "buffersBIn";
    const std::string currentBufferName = "buffersC_In";
    // 处理 ELMO_SlaveRead_t 结构体的各字段
    std::vector<double> position_actual_values;
    std::vector<double> torque_actual_values;
    std::vector<double> status_words;
    std::vector<double> mode_of_opration_displays;
    std::vector<double> position_demand_raws;
    std::vector<double> velocity_demand_raws;
    std::vector<double> velocity_actual_values;
    std::vector<double> torque_demand_raws;
    std::vector<double> error_codes;

    // 预分配内存以提高性能
    position_actual_values.reserve(num_elmo_slave);
    torque_actual_values.reserve(num_elmo_slave);
    status_words.reserve(num_elmo_slave);
    mode_of_opration_displays.reserve(num_elmo_slave);
    position_demand_raws.reserve(num_elmo_slave);
    velocity_demand_raws.reserve(num_elmo_slave);
    velocity_actual_values.reserve(num_elmo_slave);
    torque_demand_raws.reserve(num_elmo_slave);
    error_codes.reserve(num_elmo_slave);

    // 遍历当前缓冲区中的所有 ELMO 从设备
    for (uint32_t i = 0; i < num_elmo_slave; ++i) {
        position_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].position_actual_value));
        torque_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].torque_actual_value));
        // status_words.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].status_word));
        // mode_of_opration_displays.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].mode_of_opration_display));
        // position_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].position_demand_raw));
        // velocity_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].velocity_demand_raw));
        // velocity_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].velocity_actual_value));
        // torque_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].torque_demand_raw));
        // error_codes.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].error_code));
    }

    // 记录 ELMO 的各字段数据
    log_vector("/sensor_data/joint_data/" + currentBufferName + "_Elmo_position_actual_value_Real", position_actual_values);
    log_vector("/sensor_data/joint_data/" + currentBufferName + "_Elmo_torque_actual_value_Real", torque_actual_values);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_status_word_Real", status_words);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_mode_of_opration_display_Real", mode_of_opration_displays);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_position_demand_raw_Real", position_demand_raws);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_demand_raw_Real", velocity_demand_raws);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_actual_value_Real", velocity_actual_values);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_torque_demand_raw_Real", torque_demand_raws);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_error_code_Real", error_codes);

    // // 处理 YD_SlaveRead_t 结构体的各字段
    // std::vector<double> yd_status_words;
    // std::vector<double> yd_position_actual_values;
    // std::vector<double> yd_velocity_actual_values;
    // std::vector<double> yd_torque_actual_values;
    // std::vector<double> yd_mode_of_opration_displays;
    // std::vector<double> yd_error_codes;
    // std::vector<double> yd_torque_demand_raws;
    // std::vector<double> yd_velocity_demand_raws;

    // yd_status_words.reserve(num_yd_slave);
    // yd_position_actual_values.reserve(num_yd_slave);
    // yd_velocity_actual_values.reserve(num_yd_slave);
    // yd_torque_actual_values.reserve(num_yd_slave);
    // yd_mode_of_opration_displays.reserve(num_yd_slave);
    // yd_error_codes.reserve(num_yd_slave);
    // yd_torque_demand_raws.reserve(num_yd_slave);
    // yd_velocity_demand_raws.reserve(num_yd_slave);

    // // 遍历当前缓冲区中的所有 YD 从设备
    // for (uint32_t i = 0; i < num_yd_slave; ++i) {
    //     yd_status_words.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].status_word));
    //     yd_position_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].position_actual_value));
    //     yd_velocity_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].velocity_actual_value));
    //     yd_torque_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].torque_actual_value));
    //     yd_mode_of_opration_displays.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].mode_of_opration_display));
    //     yd_error_codes.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].error_code));
    //     yd_torque_demand_raws.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].torque_demand_raw));
    //     yd_velocity_demand_raws.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].velocity_demand_raw));
    // }

    // // 记录 YD 的各字段数据
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_status_word", yd_status_words);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_position_actual_value", yd_position_actual_values);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_actual_value", yd_velocity_actual_values);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_actual_value", yd_torque_actual_values);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_mode_of_opration_display", yd_mode_of_opration_displays);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_error_code", yd_error_codes);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_demand_raw", yd_torque_demand_raws);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_demand_raw", yd_velocity_demand_raws);
}
// 记录输入缓冲区的数据
// 记录输出缓冲区的数据
void log_buffers_out_real() {
    // 获取当前生效的输出缓冲区
    SlaveBuffersOut* currentBuffer = currentBuffersOut.load(std::memory_order_acquire);
    //const char* currentBufferName = (currentBuffer == &buffersAOut) ? "buffersAOut" : "buffersBOut";
    const std::string currentBufferName = "buffersC_Out";
    // 处理 ELMO_SlaveWrite_t 结构体的各字段
    std::vector<double> target_positions;
    std::vector<double> target_velocities;
    std::vector<double> target_torques;
    std::vector<double> max_torques;
    std::vector<double> control_words;
    std::vector<double> mode_of_oprations;
    std::vector<double> position_offsets;
    std::vector<double> velocity_offsets;
    std::vector<double> torque_offsets;

    // 预分配内存以提高性能
    target_positions.reserve(num_elmo_slave);
    target_velocities.reserve(num_elmo_slave);
    target_torques.reserve(num_elmo_slave);
    max_torques.reserve(num_elmo_slave);
    control_words.reserve(num_elmo_slave);
    mode_of_oprations.reserve(num_elmo_slave);
    position_offsets.reserve(num_elmo_slave);
    velocity_offsets.reserve(num_elmo_slave);
    torque_offsets.reserve(num_elmo_slave);

    // 遍历当前缓冲区中的所有 ELMO 从设备
    for (uint32_t i = 0; i < num_elmo_slave; ++i) {
        target_positions.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_position));
        // target_velocities.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_velocity));
        target_torques.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_torque));
        // max_torques.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].max_torque));
        // control_words.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].control_word));
        // mode_of_oprations.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].mode_of_opration));
        //position_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].position_offset));
        // velocity_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].velocit_offset));
        // torque_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].torque_offset));
    }

    // 记录 ELMO 的各字段数据
    log_vector("/sensor_data/joint_data/" + currentBufferName + "_Elmo_target_position_Real", target_positions);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_target_velocity", target_velocities);
    log_vector("/sensor_data/joint_data/" + currentBufferName + "_Elmo_target_torque", target_torques);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_max_torque", max_torques);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_control_word", control_words);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_mode_of_opration", mode_of_oprations);
    //log_vector("/sensor_data/joint_data/" + currentBufferName + "_Elmo_position_offset_Real", position_offsets);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_offset", velocity_offsets);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_torque_offset", torque_offsets);

    // // 处理 YD_SlaveWrite_t 结构体的各字段
    // std::vector<double> yd_control_words;
    // std::vector<double> yd_target_positions;
    // std::vector<double> yd_target_velocities;
    // std::vector<double> yd_target_torques;
    // std::vector<double> yd_velocity_offsets;
    // std::vector<double> yd_torque_offsets;
    // std::vector<double> yd_mode_of_oprations;

    // yd_control_words.reserve(num_yd_slave);
    // yd_target_positions.reserve(num_yd_slave);
    // yd_target_velocities.reserve(num_yd_slave);
    // yd_target_torques.reserve(num_yd_slave);
    // yd_velocity_offsets.reserve(num_yd_slave);
    // yd_torque_offsets.reserve(num_yd_slave);
    // yd_mode_of_oprations.reserve(num_yd_slave);

    // // 遍历当前缓冲区中的所有 YD 从设备
    // for (uint32_t i = 0; i < num_yd_slave; ++i) {
    //     yd_control_words.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].control_word));
    //     yd_target_positions.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_position));
    //     yd_target_velocities.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_velocity));
    //     yd_target_torques.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_torque));
    //     yd_velocity_offsets.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].velocity_offset));
    //     yd_torque_offsets.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].torque_offset));
    //     yd_mode_of_oprations.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].mode_of_opration));
    // }

    // // 记录 YD 的各字段数据
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_control_word", yd_control_words);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_position", yd_target_positions);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_velocity", yd_target_velocities);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_torque", yd_target_torques);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_offset", yd_velocity_offsets);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_offset", yd_torque_offsets);
    // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_mode_of_opration", yd_mode_of_oprations);
}
void log_buffers_in() {
    // 定义缓冲区列表和名称
    SlaveBuffersIn* buffersList[2] = { &buffersAIn, &buffersBIn };
    const char* bufferNames[2] = { "buffersAIn", "buffersBIn" };

    for (int buf = 0; buf < 2; ++buf) {
        SlaveBuffersIn* currentBuffer = buffersList[buf];
        const char* currentBufferName = bufferNames[buf];

        // 处理 ELMO_SlaveRead_t 结构体的各字段
        std::vector<double> position_actual_values;
        std::vector<double> torque_actual_values;
        std::vector<double> status_words;
        std::vector<double> mode_of_opration_displays;
        std::vector<double> position_demand_raws;
        std::vector<double> velocity_demand_raws;
        std::vector<double> velocity_actual_values;
        std::vector<double> torque_demand_raws;
        std::vector<double> error_codes;

        for (uint32_t i = 0; i < num_elmo_slave; ++i) {
            position_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].position_actual_value));
            torque_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].torque_actual_value));
            // status_words.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].status_word));
            // mode_of_opration_displays.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].mode_of_opration_display));
            //position_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].position_demand_raw));
            // velocity_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].velocity_demand_raw));
            // velocity_actual_values.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].velocity_actual_value));
            // torque_demand_raws.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].torque_demand_raw));
            // error_codes.push_back(static_cast<double>(currentBuffer->elmo_slave_input[i].error_code));
        }

        // 记录 ELMO 的各字段数据
        log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_position_actual_value", position_actual_values);
        log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_torque_actual_value", torque_actual_values);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_status_word", status_words);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_mode_of_opration_display", mode_of_opration_displays);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_position_demand_raw", position_demand_raws);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_demand_raw", velocity_demand_raws);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_actual_value", velocity_actual_values);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_torque_demand_raw", torque_demand_raws);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_error_code", error_codes);

        // // 处理 YD_SlaveRead_t 结构体的各字段
        // std::vector<double> yd_status_words;
        // std::vector<double> yd_position_actual_values;
        // std::vector<double> yd_velocity_actual_values;
        // std::vector<double> yd_torque_actual_values;
        // std::vector<double> yd_mode_of_opration_displays;
        // std::vector<double> yd_error_codes;
        // std::vector<double> yd_torque_demand_raws;
        // std::vector<double> yd_velocity_demand_raws;

        // for (uint32_t i = 0; i < num_yd_slave; ++i) {
        //     yd_status_words.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].status_word));
        //     yd_position_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].position_actual_value));
        //     yd_velocity_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].velocity_actual_value));
        //     yd_torque_actual_values.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].torque_actual_value));
        //     yd_mode_of_opration_displays.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].mode_of_opration_display));
        //     yd_error_codes.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].error_code));
        //     yd_torque_demand_raws.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].torque_demand_raw));
        //     yd_velocity_demand_raws.push_back(static_cast<double>(currentBuffer->yd_slave_input[i].velocity_demand_raw));
        // }

        // // 记录 YD 的各字段数据
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_status_word", yd_status_words);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_position_actual_value", yd_position_actual_values);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_actual_value", yd_velocity_actual_values);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_actual_value", yd_torque_actual_values);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_mode_of_opration_display", yd_mode_of_opration_displays);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_error_code", yd_error_codes);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_demand_raw", yd_torque_demand_raws);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_demand_raw", yd_velocity_demand_raws);
    }
 }

// 记录输出缓冲区的数据
void log_buffers_out() {
    // 定义缓冲区列表和名称
    SlaveBuffersOut* buffersList[2] = { &buffersAOut, &buffersBOut };
    const char* bufferNames[2] = { "buffersAOut", "buffersBOut" };

    for (int buf = 0; buf < 2; ++buf) {
        SlaveBuffersOut* currentBuffer = buffersList[buf];
        const char* currentBufferName = bufferNames[buf];

        // 处理 ELMO_SlaveWrite_t 结构体的各字段
        std::vector<double> target_positions;
        std::vector<double> target_velocities;
        std::vector<double> target_torques;
        std::vector<double> max_torques;
        std::vector<double> control_words;
        std::vector<double> mode_of_oprations;
        std::vector<double> position_offsets;
        std::vector<double> velocity_offsets;
        std::vector<double> torque_offsets;

        for (uint32_t i = 0; i < num_elmo_slave; ++i) {
            target_positions.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_position));
            // target_velocities.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_velocity));
            target_torques.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].target_torque));
            // max_torques.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].max_torque));
            // control_words.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].control_word));
            // mode_of_oprations.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].mode_of_opration));
            // position_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].position_offset));
            // velocity_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].velocit_offset));
            // torque_offsets.push_back(static_cast<double>(currentBuffer->elmo_slave_output[i].torque_offset));
        }

        // 记录 ELMO 的各字段数据
        log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_target_position", target_positions);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_target_velocity", target_velocities);
        log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_target_torque", target_torques);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_max_torque", max_torques);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_control_word", control_words);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_mode_of_opration", mode_of_oprations);
       // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_position_offset", position_offsets);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_velocity_offset", velocity_offsets);
        //log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_Elmo_torque_offset", torque_offsets);

        // // 处理 YD_SlaveWrite_t 结构体的各字段
        // std::vector<double> yd_control_words;
        // std::vector<double> yd_target_positions;
        // std::vector<double> yd_target_velocities;
        // std::vector<double> yd_target_torques;
        // std::vector<double> yd_velocity_offsets;
        // std::vector<double> yd_torque_offsets;
        // std::vector<double> yd_mode_of_oprations;

        // for (uint32_t i = 0; i < num_yd_slave; ++i) {
        //     yd_control_words.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].control_word));
        //     yd_target_positions.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_position));
        //     yd_target_velocities.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_velocity));
        //     yd_target_torques.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].target_torque));
        //     yd_velocity_offsets.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].velocity_offset));
        //     yd_torque_offsets.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].torque_offset));
        //     yd_mode_of_oprations.push_back(static_cast<double>(currentBuffer->yd_slave_output[i].mode_of_opration));
        // }

        // // 记录 YD 的各字段数据
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_control_word", yd_control_words);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_position", yd_target_positions);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_velocity", yd_target_velocities);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_target_torque", yd_target_torques);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_velocity_offset", yd_velocity_offsets);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_torque_offset", yd_torque_offsets);
        // log_vector("/sensor_data/joint_data/" + std::string(currentBufferName) + "_YD_mode_of_opration", yd_mode_of_oprations);
    }
}

/**
 * @brief return motor status from status map
 *
 * @param id
 * @return uint8_t
 */
uint8_t motorStatus(const uint16_t id)
{
    // 获取当前 motorStatusMap 缓冲区
    uint8_t* currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  return currentMotorStatus[id - 1];
}

/**
 * @brief 获取驱动某些值配置并打印
 *
 * @param pAppContext ec_master
 * @return true
 * @return false
 * @details 获取地址和格式参照驱动板的xml文件，不需要出现在 PDO map 中
 */
#define INDEX_POSITION_ACTUAL_VALUE 0x6064
#define INDEX_MOTOR_RATED_CURRENT 0x6075

/// @brief 单次sdo读取
/// @param SlaveId 驱动器id
/// @param ObIndex 对象索引
/// @param SubIndex 子索引
/// @param out_data 数据指针
/// @return 
bool readSingleSdo(const uint8_t SlaveId,const uint16_t ObIndex,const uint16_t SubIndex,int32_t* read_data) 
{
  EC_T_DWORD dwRes = EC_E_NOERROR;
  uint8_t buf[4];
  int32_t value;
  uint32_t outdata_len;

  dwRes = emCoeSdoUpload(0, SlaveId, ObIndex, SubIndex, buf, 4, &outdata_len, 100, 0);
  if (EC_E_NOERROR != dwRes)
  {
    // EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed ot emCoeSdoUpload, Slave %d, Err (0x%lx)\n", SlaveId, dwRes));
    return false;
  }
  if (outdata_len == 2) 
  {
  // 读取的是16位数据
    *read_data = (buf[1] << 8) | buf[0];
  }
  else if (outdata_len == 4) 
  {
    *read_data = (buf[3] << 24) | (buf[2] << 16) | (buf[1] << 8) | buf[0];//对读出来的值进行转换拼接
  }
  return true;
}

static bool motorGetConfig(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  EC_T_DWORD dwRes = EC_E_NOERROR;
  bool kd_write_status;
  bool kp_write_status;
  int32_t value;
  uint8_t buf[4];
  uint32_t outdata_len;
  int32_t read_data;

  //转向
  // int32_t write_data[13]= {
  //   1,1,1,0,0,1,0,
  //   1,1,0,1,0,1
  // };

  for (uint32_t i = 0; i < num_motor_slave; i++)
  {
    dwRes = emCoeSdoUpload(0, g_motor_id[i].slave_id-1, INDEX_POSITION_ACTUAL_VALUE, 0, buf, 4, &outdata_len, 100, 0);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to emCoeSdoUpload, Joint %d, Slave %d, Err (0x%lx)\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, dwRes));
      return false;
    }
    value = (buf[3] << 24) | (buf[2] << 16) | (buf[1] << 8) | buf[0];

    char *tempfloat = floatToChar(value * 360.0 / encoder_range[g_motor_id[i].logical_id]);
    char *tempEncoder = floatToChar(value);
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Joint %d, Slave %d actual position %s,Encoder %s\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, tempfloat, tempEncoder));
    free(tempfloat);
    free(tempEncoder);

    dwRes = emCoeSdoUpload(0, g_motor_id[i].slave_id-1, INDEX_MOTOR_RATED_CURRENT, 0, buf, 4, &outdata_len, 100, 0);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to emCoeSdoUpload, Joint %d, Slave %d, Err (0x%lx)\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, dwRes));
      return false;
    }
    value = (buf[3] << 24) | (buf[2] << 16) | (buf[1] << 8) | buf[0];
    rated_current[g_motor_id[i].logical_id] = value;

    char *tempfloat1 = floatToChar(value / 1000.0);
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Rated current %s\n", tempfloat1));
    free(tempfloat1);


    // writeSingleSdo(id_physical,0x3104,0,&write_data[i],true);

    readSingleSdo(g_motor_id[i].slave_id-1,0x3828,0,&read_data);
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Joint %d, Slave %d 转向= %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id,read_data));
    if (g_motor_id[i].driver_type == YD)
    {
      int32_t joint_kd = joint_kd_write_vec[g_motor_id[i].logical_id];
      int32_t joint_kp = joint_kp_write_vec[g_motor_id[i].logical_id];

      int32_t init_kd, init_kp, act_kp, act_kd;
      auto kp_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSP_KP, 0, init_kp);
      if (!kp_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read init kp, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      auto kd_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSV_KP, 0, init_kd);
      if (!kd_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read init kd, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kd_write_status = writeSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSV_KP, 0, &joint_kd, false);
      if (!kd_write_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change joint kd, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }
      kp_write_status = writeSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSP_KP, 0, &joint_kp, false);
      if (!kp_write_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change joint kp, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kp_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSP_KP, 0, act_kp);
      if (!kp_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read kp after write, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kd_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, JOINT_CSV_KP, 0, act_kd);
      if (!kd_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read kd after write, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Read Joint %d, Slave %d init kp value %d, and set kp value %d successfully\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, init_kp, act_kp));
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Read Joint %d, Slave %d init kd value %d, and set kd value %d successfully\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, init_kd, act_kd));
      
      g_motor_position_kp[g_motor_id[i].logical_id] = static_cast<double>(init_kp);
      g_motor_velocity_kp[g_motor_id[i].logical_id] = static_cast<double>(init_kd);

      // //判断是否开启拟人步态，如果是的话在本次运行阶段将膝关节速度P增益调小，否则写为原来的值,这里的写入没有开启断电保存
      // if(use_anthropomorphic_gait == true && (i == 3||i == 9))
      // {
      //   write_status = writeSingleSdo(i,JOINT_CSV_KP,0,&use_pd_gain_value,false);
      //   printf("***use_anthropomorphic_gait == true ***\n");
      //   if ( write_status == false)
      //   {
      //     EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change knee joint gain, Slave %d\n", i));
      //     return false;
      //   }
      // }
      // else if(use_anthropomorphic_gait == false && (i == 3||i == 9))
      // {
      //   write_status = writeSingleSdo(i,JOINT_CSV_KP,0,&no_pd_gain_value,false);
      //   if ( write_status == false)
      //   {
      //     EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change knee joint gain, Slave %d\n", i));
      //     return false;
      //   }
      // }
    }
    else if (g_motor_id[i].driver_type == LEJU)
    {
      const int joint_id = g_motor_id[i].logical_id + 1;
      const int32_t joint_kd_reg = joint_kd_write_vec[g_motor_id[i].logical_id];
      const int32_t joint_kp_reg = joint_kp_write_vec[g_motor_id[i].logical_id];
      int32_t joint_kp = lejuPdoKpFromControlReg(static_cast<double>(joint_kp_reg), joint_id);
      int32_t joint_kd = lejuPdoKdFromControlReg(static_cast<double>(joint_kd_reg), joint_id);

      int32_t init_kd, init_kp, act_kp, act_kd;
      auto kp_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSP_KP, 0, init_kp);
      if (!kp_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read init kp, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      auto kd_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSV_KP, 0, init_kd);
      if (!kd_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read init kd, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kp_write_status = writeSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSP_KP, 0, &joint_kp, false);
      if (!kp_write_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change joint kp, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kd_write_status = writeSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSV_KP, 0, &joint_kd, false);
      if (!kd_write_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change joint kd, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      int32_t joint_ki = 0;
      auto ki_write_status = writeSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSV_KI, 0, &joint_ki, false);
      if (!ki_write_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to change joint ki, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kp_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSP_KP, 0, act_kp);
      if (!kp_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read kp after write, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      kd_read_status = ReadSingleSdo(g_motor_id[i].slave_id-1, LEJU_JOINT_CSV_KP, 0, act_kd);
      if (!kd_read_status)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to read kd after write, Joint %d, Slave %d\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id));
        return false;
      }

      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Read Joint %d, Slave %d init kp value %d, and set kp value %d successfully\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, init_kp, act_kp));
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Read Joint %d, Slave %d init kd value %d, and set kd value %d successfully\n", g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, init_kd, act_kd));

      g_motor_position_kp[g_motor_id[i].logical_id] = static_cast<double>(joint_kp_reg);
      g_motor_velocity_kp[g_motor_id[i].logical_id] = static_cast<double>(joint_kd_reg);
    }
  }
  return true;
}

static int motorReadJointKp(const std::vector<uint16_t> &ids, EcMasterType driver_type, std::vector<int32_t> &joint_kp)
{
  uint16_t sdo_index = 0;
  if(driver_type == EcMasterType::YD) {
    sdo_index = JOINT_CSP_KP;
  } else if(driver_type == EcMasterType::LEJU) {
    sdo_index = LEJU_JOINT_CSP_KP;
  } else {
    std::cout << "[EcMaster] Invalid driver type, expected YD or LEJU\n";
    return 1;
  }

  joint_kp.resize(ids.size(), 0);

  for (uint32_t i = 0; i < ids.size(); i++)
  {
    int32_t kp;
    if (!ReadSingleSdo(g_motor_id[ids[i]-1].slave_id-1, sdo_index, 0, kp))
    {
      printf("[EcMaster] Failed to read joint kp, Joint %d, Slave %d\n", ids[i], g_motor_id[ids[i]-1].slave_id);
      return 2;
    }
    joint_kp[i] = kp;
  }

  return 0;
}

static int motorReadJointKd(const std::vector<uint16_t> &ids, EcMasterType driver_type, std::vector<int32_t> &joint_kd)
{
  uint16_t sdo_index = 0;
  if(driver_type == EcMasterType::YD) {
    sdo_index = JOINT_CSV_KP;
  } else if(driver_type == EcMasterType::LEJU) {
    sdo_index = LEJU_JOINT_CSV_KP;
  } else {
    std::cout << "[EcMaster] Invalid driver type, expected YD or LEJU\n";
    return 1;
  }

  joint_kd.resize(ids.size(), 0);
  for (uint32_t i = 0; i < ids.size(); i++)
  {
      int32_t kd;
      if (!ReadSingleSdo(g_motor_id[ids[i]-1].slave_id-1, sdo_index, 0, kd))
      {
        printf("[EcMaster] Failed to read joint kd, Joint %d, Slave %d\n", ids[i], g_motor_id[ids[i]-1].slave_id);
        return 2;
      }
      joint_kd[i] = kd;
  }

  return 0;
}

static int motorWriteJointKp(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &joint_kp)
{
  uint16_t sdo_index = 0;
  if(driver_type == EcMasterType::YD) {
    sdo_index = JOINT_CSP_KP;
  } else if(driver_type == EcMasterType::LEJU) {
    sdo_index = LEJU_JOINT_CSP_KP;
  } else {
    std::cout << "[EcMaster] Invalid driver type, expected YD or LEJU\n";
    return 1;
  }

  if(joint_kp.size() != ids.size())
  {
    std::cout << "[EcMaster] Invalid joint kp size, expected " << ids.size() << ", got " << joint_kp.size() << std::endl;
    return 3; // 3 表示joint kp size不匹配
  }
  
  for(uint32_t i = 0; i < ids.size(); i++) 
  {
    int32_t kp = joint_kp[i];
    if (driver_type == EcMasterType::LEJU)
    {
      const int joint_id = g_motor_id[ids[i] - 1].logical_id + 1;
      kp = lejuPdoKpFromControlReg(static_cast<double>(joint_kp[i]), joint_id);
    }
    bool write_status = writeSingleSdo(g_motor_id[ids[i]-1].slave_id-1, sdo_index, 0, &kp, false);
    if(!write_status)
    {
      printf("[EcMaster] Failed to write joint kp, Joint %d, Slave %d\n", ids[i], g_motor_id[ids[i]-1].slave_id);
      return 2; // 2 表示写入失败
    }
  }
  
  return 0;
}

static int motorWriteJointKd(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &joint_kd)
{
  uint16_t sdo_index = 0;
  if(driver_type == EcMasterType::YD) {
    sdo_index = JOINT_CSV_KP;
  } else if(driver_type == EcMasterType::LEJU) {
    sdo_index = LEJU_JOINT_CSV_KP;
  } else {
    std::cout << "[EcMaster] Invalid driver type, expected YD or LEJU\n";
    return 1;
  }

  if(joint_kd.size() != ids.size())
  {
    std::cout << "[EcMaster] Invalid joint kd size, expected " << ids.size() << ", got "<< joint_kd.size() << std::endl;
    return 3; // 3 表示joint kd size不匹配
  }

  for(uint32_t i = 0; i < ids.size(); i++)
  {
      int32_t kd = joint_kd[i];
      if (driver_type == EcMasterType::LEJU)
      {
        const int joint_id = g_motor_id[ids[i] - 1].logical_id + 1;
        kd = lejuPdoKdFromControlReg(static_cast<double>(joint_kd[i]), joint_id);
      }
      bool write_status = writeSingleSdo(g_motor_id[ids[i]-1].slave_id-1, sdo_index, 0, &kd, false);
      if(!write_status)
      {
        printf("[EcMaster] Failed to write joint kd, Joint %d, Slave %d\n", ids[i], g_motor_id[ids[i]-1].slave_id);
        return 2; // 2 表示写入失败
      }
  }

  return 0;
}

/**
 * @brief 向YD驱动器写入温度限幅值（对象索引0x3F0D）
 * @param ids EC从站ID列表（1-based）
 * @param driver_type 驱动器类型，必须为YD
 * @param temp_limits 温度限幅值列表（单位：℃）
 * @return int 0表示成功，1表示驱动类型不支持，2表示写入失败，3表示参数尺寸不匹配
 */
static int motorWriteTemperatureLimitImpl(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &temp_limits)
{
  if(driver_type != EcMasterType::YD) {
    std::cout << "[EcMaster] Invalid driver type, expected YD\n";
    return 1;
  }

  if(temp_limits.size() != ids.size())
  {
    std::cout << "[EcMaster] Invalid temperature limit size, expected " << ids.size() << ", got " << temp_limits.size() << std::endl;
    return 3;
  }

  for(uint32_t i = 0; i < ids.size(); i++)
  {
    int32_t temp_limit = temp_limits[i];
    // 写入温度限幅值到0x3F0D，子索引0；不启用断电保存，避免每次上电写flash损耗
    bool write_status = writeSingleSdo(g_motor_id[ids[i]-1].slave_id-1, INDEX_TEMPERATURE_LIMIT, 0, &temp_limit, false);
    if(!write_status)
    {
      printf("[EcMaster] Failed to write temperature limit, Joint %d, Slave %d, Value %d\n",
             ids[i], g_motor_id[ids[i]-1].slave_id, temp_limit);
      return 2;
    }
    printf("[EcMaster] Write temperature limit success, Joint %d, Slave %d, Value %d\n",
           ids[i], g_motor_id[ids[i]-1].slave_id, temp_limit);
  }

  return 0;
}

/**
 * @brief 向所有YD驱动器写入统一的温度限幅值（对象索引0x3F0D）
 * @param driver_type 驱动器类型，必须为YD
 * @param temp_limit 温度限幅值（单位：℃）
 * @return int 0表示成功，1表示驱动类型不支持，2表示有写入失败
 */
static int motorWriteTemperatureLimitAllImpl(EcMasterType driver_type, int32_t temp_limit)
{
  if(driver_type != EcMasterType::YD) {
    std::cout << "[EcMaster] Invalid driver type, expected YD\n";
    return 1;
  }

  int32_t value = temp_limit;
  int success_count = 0;
  int fail_count = 0;

  for(uint32_t i = 0; i < num_motor_slave; i++)
  {
    if(g_motor_id[i].driver_type != YD) {
      continue;
    }

    bool write_status = writeSingleSdo(g_motor_id[i].slave_id-1, INDEX_TEMPERATURE_LIMIT, 0, &value, false);
    if(!write_status)
    {
      printf("[EcMaster] Failed to write temperature limit, Joint %d, Slave %d, Value %d\n",
             g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, temp_limit);
      fail_count++;
    }
    else
    {
      printf("[EcMaster] Write temperature limit success, Joint %d, Slave %d, Value %d\n",
             g_motor_id[i].logical_id+1, g_motor_id[i].slave_id, temp_limit);
      success_count++;
    }
  }

  printf("[EcMaster] Temperature limit write done: success=%d, fail=%d\n", success_count, fail_count);
  if(fail_count > 0) {
    return 2;
  }
  return 0;
}



// void motorGetCurrent(double *current_actual)
// {
//   mtx_io.lock();
//   for (uint32_t i = 0; i < num_motor_slave; i++)
//   {
//     current_actual[i] = elmo_slave_input[i]->current_actual_value / 100.0;
//   }
//   mtx_io.unlock();
// }

bool motorIsEnable(const uint16_t id)
{
  if (id < 1)
  {
    return false;
  }
  uint16_t index = id - 1;
  mtx_io.lock();
  uint16_t sw = elmo_slave_input[g_motor_id[index].pdo_id]->status_word & 0x6f;
  mtx_io.unlock();
  if (sw == 0x27)
  {
    return true;
  }
  return false;
}


static const char* startupLogTag()
{
  return startup_check_youda ? "[Gowin][Youda58]" : "[Gowin][Leju57]";
}

static bool readHardwareZeroObject(uint16_t ec_id, uint16_t index, uint32_t expected_width, uint32_t& value)
{
  uint8_t buffer[4] = {};
  uint32_t actual_width = 0;
  const auto result = emCoeSdoUpload(0, g_motor_id[ec_id - 1].slave_id - 1,
      index, 0, buffer, sizeof(buffer), &actual_width, 100, 0);
  if (result != EC_E_NOERROR || isEcMasterExit() ||
      (expected_width != 0 ? actual_width != expected_width : (actual_width != 2 && actual_width != 4))) {
    std::cerr << startupLogTag() << " Hardware-zero read FAILED: ec_id=" << ec_id
              << " index=0x" << std::hex << index << std::dec
              << " sdo_result=" << result << " width=" << actual_width << std::endl;
    return false;
  }
  value = 0;
  for (uint32_t byte = 0; byte < actual_width; ++byte)
    value |= static_cast<uint32_t>(buffer[byte]) << (8 * byte);
  return true;
}

static bool writeHardwareZeroObject(uint16_t ec_id, uint16_t index, uint32_t value, uint32_t width)
{
  if (isEcMasterExit() || (width != 2 && width != 4)) return false;
  uint8_t buffer[4] = {};
  for (uint32_t byte = 0; byte < width; ++byte)
    buffer[byte] = static_cast<uint8_t>((value >> (8 * byte)) & 0xff);
  const auto result = emCoeSdoDownload(0, g_motor_id[ec_id - 1].slave_id - 1,
      index, 0, buffer, width, 100, 0);
  if (result != EC_E_NOERROR || isEcMasterExit()) {
    std::cerr << startupLogTag() << " Hardware-zero write FAILED: ec_id=" << ec_id
              << " index=0x" << std::hex << index << std::dec
              << " value=" << value << " sdo_result=" << result << std::endl;
    return false;
  }
  return true;
}

static bool calibrateHardwareZero()
{
  if (startup_angle_check_ids.size() != 3 || isEcMasterExit()) return false;
  const int joint_ids[3] = {2, 8, 13};
  const int64_t counts_per_revolution = 131072;
  const int64_t phase_tolerance_counts = 1;
  const int64_t zero_tolerance_counts = 10;
  const auto expected_driver = startup_check_youda ? YD : LEJU;
  int32_t before_counts[3] = {};
  for (size_t slot = 0; slot < startup_angle_check_ids.size(); ++slot) {
    const auto ec_id = startup_angle_check_ids[slot];
    for (size_t previous = 0; previous < slot; ++previous)
      if (startup_angle_check_ids[previous] == ec_id) return false;
    if (ec_id == 0 || ec_id > num_motor_slave || g_motor_id[ec_id - 1].driver_type != expected_driver ||
        encoder_range[ec_id - 1] == 0) return false;
    uint32_t status = 0, position = 0;
    if (!readHardwareZeroObject(ec_id, 0x6041, 2, status) ||
        !readHardwareZeroObject(ec_id, 0x6064, 4, position)) return false;
    if (!startup_check_youda)
      std::memcpy(&before_counts[slot], &position, sizeof(position));
    const auto state = status & 0x006f;
    if (state != 0x40 && state != 0x21 && state != 0x08) {
      std::cerr << startupLogTag() << " Hardware-zero precheck FAILED: joint=" << joint_ids[slot]
                << " status6041=" << status << " raw6064=" << position << std::endl;
      return false;
    }
  }
  if (startup_check_youda) {
    for (size_t slot = 0; slot < startup_angle_check_ids.size(); ++slot) {
      const auto ec_id = startup_angle_check_ids[slot];
      if (!writeHardwareZeroObject(ec_id, 0x3801, 7, 4)) return false;
    }
    std::cout << startupLogTag() << " 硬标零指令已下发：关节2/8/13设置Pr8.01=7将反馈位置清零；等待0x6064进入0±10 counts后清错验收，期间禁止EC使能。" << std::endl;
  } else {
    for (const auto ec_id : startup_angle_check_ids)
      if (!writeHardwareZeroObject(ec_id, 0x3a85, 1, 2)) return false;
    std::cout << startupLogTag() << " 硬标零指令已下发：关节2/8/13，等待3秒后清错复位，期间禁止EC使能。" << std::endl;
  }
  for (int waited_ms = 0; waited_ms < 3000; waited_ms += 100) {
    if (isEcMasterExit()) return false;
    OsSleep(100);
  }
  if (!startup_check_youda) {
    for (const auto ec_id : startup_angle_check_ids)
      if (!writeHardwareZeroObject(ec_id, 0x3a81, 1, 2)) return false;
  }
  hardware_zero_control_word.store(0, std::memory_order_release);
  OsSleep(50);
  if (isEcMasterExit()) return false;
  hardware_zero_control_word.store(0x0080, std::memory_order_release);
  OsSleep(50);
  hardware_zero_control_word.store(0, std::memory_order_release);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  int consecutive_valid = 0;
  bool reported_invalid[3] = {};
  while (!isEcMasterExit() && std::chrono::steady_clock::now() < deadline) {
    bool all_valid = true;
    for (size_t slot = 0; slot < startup_angle_check_ids.size(); ++slot) {
      const auto ec_id = startup_angle_check_ids[slot];
      uint32_t status = 0, error = 0, internal_error = 0, position = 0;
      bool read_ok = readHardwareZeroObject(ec_id, 0x6041, 2, status) &&
          readHardwareZeroObject(ec_id, 0x603f, 2, error);
      if (!startup_check_youda)
        read_ok = readHardwareZeroObject(ec_id, 0x3a3f, 0, internal_error) && read_ok;
      read_ok = readHardwareZeroObject(ec_id, 0x6064, 4, position) && read_ok;
      const auto state = status & 0x006f;
      int32_t counts = 0;
      std::memcpy(&counts, &position, sizeof(counts));
      int64_t phase_error = 0;
      if (!startup_check_youda) {
        const int64_t position_delta = static_cast<int64_t>(counts) - before_counts[slot];
        phase_error = position_delta % counts_per_revolution;
        if (phase_error < 0) phase_error = -phase_error;
        phase_error = std::min(phase_error, counts_per_revolution - phase_error);
      }
      const bool position_valid = read_ok && (startup_check_youda
          ? (static_cast<int64_t>(counts) >= -zero_tolerance_counts &&
             static_cast<int64_t>(counts) <= zero_tolerance_counts)
          : (static_cast<int64_t>(counts) > -counts_per_revolution &&
             static_cast<int64_t>(counts) < counts_per_revolution &&
             phase_error <= phase_tolerance_counts));
      const bool qualified = read_ok && (state == 0x40 || state == 0x21) &&
          error == 0 && internal_error == 0 && position_valid;
      if (!qualified && !reported_invalid[slot]) {
        std::cerr << startupLogTag() << " Hardware-zero verify pending: joint=" << joint_ids[slot]
                  << " read_ok=" << read_ok << " status6041=" << status
                  << " error603f=" << error << " driver_error=" << internal_error;
        if (!startup_check_youda)
          std::cerr << " before_count=" << before_counts[slot];
        std::cerr << " count=" << counts;
        if (!startup_check_youda)
          std::cerr << " phase_error=" << phase_error;
        std::cerr << " position_valid=" << position_valid << std::endl;
        reported_invalid[slot] = true;
      }
      all_valid = all_valid && qualified;
    }
    consecutive_valid = all_valid ? consecutive_valid + 1 : 0;
    if (consecutive_valid >= 3 && !isEcMasterExit() && std::chrono::steady_clock::now() < deadline) {
      hardware_zero_pending.store(false, std::memory_order_release);
      if (startup_check_youda)
        std::cout << startupLogTag() << " 硬标零流程验收通过：2、8、13号关节0x6064反馈均在0±10 counts内，状态及错误字连续3次合格；继续原使能和软标零。" << std::endl;
      else
        std::cout << startupLogTag() << " 硬标零流程验收通过：2、8、13号关节单圈范围/相位、状态及错误字连续3次合格；继续原使能和软标零。" << std::endl;
      return true;
    }
    OsSleep(100);
  }
  std::cerr << startupLogTag() << " Hardware-zero verify FAILED: "
            << (isEcMasterExit() ? "exit requested" : "5 s timeout; EC enable blocked") << std::endl;
  return false;
}

bool checkReturnZeroAngles()
{
  if (startup_angle_check_ids.empty()) return true;
  if (startup_angle_check_ids.size() != 3) return false;
  bool all_in_range = true;
  const int joint_ids[3] = {2, 8, 13};
  const auto expected_driver = startup_check_youda ? YD : LEJU;
  for (size_t slot = 0; slot < startup_angle_check_ids.size(); ++slot) {
    if (isEcMasterExit()) {
      all_in_range = false;
      break;
    }
    const uint16_t ec_id = startup_angle_check_ids[slot];
    if (ec_id == 0 || ec_id > num_motor_slave || g_motor_id[ec_id - 1].driver_type != expected_driver ||
        encoder_range[ec_id - 1] == 0) {
      std::cerr << startupLogTag() << " Return-zero angle: joint=" << joint_ids[slot]
                << " result=FAILED reason=invalid_configuration" << std::endl;
      all_in_range = false;
      continue;
    }
    uint8_t buffer[4] = {};
    uint32_t actual_width = 0;
    const auto result = emCoeSdoUpload(0, g_motor_id[ec_id - 1].slave_id - 1,
        0x6064, 0, buffer, sizeof(buffer), &actual_width, 100, 0);
    if (result != EC_E_NOERROR || actual_width != sizeof(buffer)) {
      std::cerr << startupLogTag() << " Return-zero angle: joint=" << joint_ids[slot]
                << " result=FAILED reason=6064_read_failed sdo_result=" << result << std::endl;
      all_in_range = false;
      continue;
    }
    uint32_t raw = 0;
    for (uint32_t byte = 0; byte < sizeof(buffer); ++byte)
      raw |= static_cast<uint32_t>(buffer[byte]) << (8 * byte);
    int32_t counts = 0;
    std::memcpy(&counts, &raw, sizeof(counts));
    const double angle_deg = static_cast<double>(counts) * 360.0 / encoder_range[ec_id - 1] - pos_offset[ec_id - 1];
    const bool in_range = std::isfinite(angle_deg) && angle_deg >= -170.0 && angle_deg <= 170.0;
    std::cout << startupLogTag() << " Return-zero angle: joint=" << joint_ids[slot]
              << " slave=" << static_cast<unsigned int>(g_motor_id[ec_id - 1].slave_id)
              << " count=" << counts << " offset_deg=" << pos_offset[ec_id - 1]
              << " angle_deg=" << angle_deg << " range=[-170,170] in_range=" << in_range << std::endl;
    all_in_range = all_in_range && in_range;
  }
  all_in_range = all_in_range && !isEcMasterExit();
  std::cout << startupLogTag() << " Return-zero angle check " << (all_in_range ? "PASSED" : "FAILED")
            << ": joints=2/8/13 range=[-170,170] deg; "
            << (all_in_range ? "continuing return-zero motion" : "return-zero motion rejected") << std::endl;
  if (!all_in_range && !isEcMasterExit() && startup_check_failure_callback) {
    try {
      startup_check_failure_callback();
    } catch (const std::exception& error) {
      std::cerr << startupLogTag() << " Startup angle announcement failed: " << error.what() << std::endl;
    } catch (...) {
      std::cerr << startupLogTag() << " Startup angle announcement failed" << std::endl;
    }
  }
  return all_in_range;
}

static bool motorEnable(const uint16_t id_logical)
{
  if (!startup_angle_check_ids.empty() && isEcMasterExit()) return false;
  if (id_logical < 0 || id_logical >= num_motor_slave){
    return false;
  }
  uint16_t sw;
  
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *nextOut = (currentOut == &buffersAOut) ? &buffersBOut : &buffersAOut;

  if(g_motor_id[id_logical].driver_type == ELMO) {
    sw = currentIn->elmo_slave_input[g_motor_id[id_logical].pdo_id].status_word & 0x6f;
  }
  else if(g_motor_id[id_logical].driver_type == YD) {
    sw = currentIn->yd_slave_input[g_motor_id[id_logical].pdo_id].status_word & 0x6f;
  }
  else if(g_motor_id[id_logical].driver_type == LEJU) {
    sw = currentIn->selfd_slave_input[g_motor_id[id_logical].pdo_id].status_word & 0x6f;
  }
  //mtx_io.unlock();
  if (sw == 0x27) {
    return true;
  }

  //mtx_io.lock();
  if(g_motor_id[id_logical].driver_type == ELMO) {
    if(!IS_MOTOR_DISABLED(id_logical)) {
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].target_position = currentIn->elmo_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].position_offset = 0;  
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].velocit_offset = 0;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].torque_offset  = 0;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].max_torque  = 1000;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CSP;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      torque_feedback_targetA[id_logical].target_position = currentIn->elmo_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      torque_feedback_targetB[id_logical].target_position = currentIn->elmo_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      currentMode[id_logical].store(MODE_CSP, std::memory_order_release);
    } else {
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].target_torque = 0;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].torque_offset = 0;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].max_torque = 10; // safety
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CST;
      nextOut->elmo_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      currentMode[id_logical].store(MODE_CST, std::memory_order_release);
    }
  }
  else if(g_motor_id[id_logical].driver_type == YD) { 
    if(!IS_MOTOR_DISABLED(id_logical)) {
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].target_position = currentIn->yd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].velocity_offset = 0;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].torque_offset = 0;

      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].position_kp = static_cast<uint16_t>(g_motor_position_kp[id_logical]);
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].velocity_kp = static_cast<uint16_t>(g_motor_velocity_kp[id_logical]);
      
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CSP;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      torque_feedback_targetA[id_logical].target_position = currentIn->yd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      torque_feedback_targetB[id_logical].target_position = currentIn->yd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      currentMode[id_logical].store(MODE_CSP, std::memory_order_release);
    } else {
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].target_torque = 0;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].torque_offset = 0;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CST;
      nextOut->yd_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      currentMode[id_logical].store(MODE_CST, std::memory_order_release);
    }
  }
  else if(g_motor_id[id_logical].driver_type == LEJU) { 
    if(!IS_MOTOR_DISABLED(id_logical)) {
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].target_position = currentIn->selfd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].velocity_offset = 0;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].torque_offset = 0;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].position_kp =
          lejuPdoKpFromControlReg(g_motor_position_kp[id_logical], id_logical + 1);
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].velocity_kp =
          lejuPdoKdFromControlReg(g_motor_velocity_kp[id_logical], id_logical + 1);
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CSP;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      torque_feedback_targetA[id_logical].target_position = currentIn->selfd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      torque_feedback_targetB[id_logical].target_position = currentIn->selfd_slave_input[g_motor_id[id_logical].pdo_id].position_actual_value * (360.0 / encoder_range[id_logical]);
      currentMode[id_logical].store(MODE_CSP, std::memory_order_release);
    } else {
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].target_torque = 0;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].torque_offset = 0;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].mode_of_opration = MODE_CST;
      nextOut->selfd_slave_output[g_motor_id[id_logical].pdo_id].control_word = sw2cw(sw);
      currentMode[id_logical].store(MODE_CST, std::memory_order_release);
    }
  }
  
  torque_feedback_targetA[id_logical].target_velocity = 0;
  torque_feedback_targetA[id_logical].target_torque = 0;
  torque_feedback_targetA[id_logical].kp = 0;
  torque_feedback_targetA[id_logical].kd = 0;

  torque_feedback_targetB[id_logical].target_velocity = 0;
  torque_feedback_targetB[id_logical].target_torque = 0;
  torque_feedback_targetB[id_logical].kp = 0;
  torque_feedback_targetB[id_logical].kd = 0;
  currentBuffersOut.store(nextOut, std::memory_order_release);
  //mtx_io.unlock();
  return false;
}

void motorGetData(const uint16_t *ids, const EcMasterType* driver, uint32_t num,
                  MotorParam_t *data)
{
  uint16_t index = 0;

  static uint8_t get_change_mode_old = 0;
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //printf("current ----------InbufferREAD address: %p\n", (void*)currentIn);
  // 获取当前 motorStatusMap 缓冲区
  uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  //mtx_io.lock();
  for (uint32_t i = 0; i < num; i++)
  {
    index = ids[i] - 1;

   if(driver[index] == ELMO)
    {  
      data[index].position = (currentIn->elmo_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index])  - pos_offset[index]) ;
      data[index].velocity = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].velocity_actual_value * (360.0 / encoder_range[index]);
      data[index].torque = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].torque_actual_value * (rated_current[index] / 1000.0) / 1000.0 ;
      data[index].acceleration = motorAcceleration[index] * (360.0 / encoder_range[index]);
      data[index].status = currentMotorStatus[index];

      // 驱动器控制环路底层数据
      data[index].error_code = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].error_code;
      data[index].status_word = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word;
      data[index].torque_demand_trans = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].torque_demand_raw * (rated_current[index] / 1000.0) / 1000.0;
    }
    else if(driver[index] == YD)
    { 
      data[index].position = (currentIn->yd_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index]) - pos_offset[index]);
      data[index].velocity = currentIn->yd_slave_input[g_motor_id[index].pdo_id].velocity_actual_value * (360.0 / encoder_range[index]) ;
      data[index].torque = currentIn->yd_slave_input[g_motor_id[index].pdo_id].torque_actual_value * (rated_current[index] / 1000.0) / 1000.0 * 1.414;
      data[index].acceleration = motorAcceleration[index] * (360.0 / encoder_range[index]);
      data[index].status = currentMotorStatus[index];
      
      // 驱动器控制环路底层数据
      data[index].error_code = currentIn->yd_slave_input[g_motor_id[index].pdo_id].error_code;
      data[index].status_word = currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word;
      data[index].torque_demand_trans = currentIn->yd_slave_input[g_motor_id[index].pdo_id].torque_demand_raw * (rated_current[index] / 1000.0) / 1000.0 * 1.414;
      data[index].velocity_demand_raw = currentIn->yd_slave_input[g_motor_id[index].pdo_id].velocity_demand_raw;
      data[index].igbt_temperature = currentIn->yd_slave_input[g_motor_id[index].pdo_id].igbt_temperature;

      data[index].ntc_temperature =
          currentIn->yd_slave_input[g_motor_id[index].pdo_id].ntc_temperature;

    }
    else if(driver[index] == LEJU)
    { 
      data[index].position = (currentIn->selfd_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index]) - pos_offset[index]);
      data[index].velocity = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].velocity_actual_value * (360.0 / encoder_range[index]) ;
      data[index].torque = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].torque_actual_value * (rated_current[index] / 1000.0) / 1000.0;
      data[index].acceleration = motorAcceleration[index] * (360.0 / encoder_range[index]);
      data[index].status = currentMotorStatus[index];
      
      // 驱动器控制环路底层数据
      data[index].error_code = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].error_code;
      data[index].status_word = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word;
      data[index].torque_demand_trans = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].torque_demand_raw * (rated_current[index] / 1000.0) / 1000.0;
    }
  }
}

static void motorGetStatus(const uint16_t *ids, EcMasterType* driver, uint32_t num, uint16_t *status_word, uint16_t *error_code)
{
  // 从原子指针获取当前生效的缓冲区
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  uint16_t index = 0;
  //mtx_io.lock();
  for (u_int16_t i = 0; i < num; i++)
  {
    index = ids[i] - 1;

    if(driver[index] == ELMO)
    {
      status_word[index] = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word;
      error_code[index] =  currentIn->elmo_slave_input[g_motor_id[index].pdo_id].error_code;
    }
    else if(driver[index] == YD)
    {
      status_word[index] = currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word;
      error_code[index] = currentIn->yd_slave_input[g_motor_id[index].pdo_id].error_code;
    }
    else if(driver[index] == LEJU)
    {
      status_word[index] = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word;
      error_code[index] = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].error_code;
    }
  }
  //mtx_io.unlock();
}

void setMotorPositionOffset(const std::vector<double>& offsets)
{
    std::lock_guard<std::mutex> lock(mtx_io); 
    for (size_t i = 0; i < offsets.size() && i < NUM_SLAVE_MAX; i++)
    {
        pos_offset[i] = offsets[i]; 
    }
}

void getMotorPositionOffset(std::vector<double>& output)
{
    std::lock_guard<std::mutex> lock(mtx_io); 
    output.resize(NUM_SLAVE_MAX); 
    for (size_t i = 0; i < NUM_SLAVE_MAX; i++)
    {
        output[i] = pos_offset[i];
    }
}

// 根据Robot_module的属性，来改变传参
void setRobotMoudle(const int robot_module)
{
  switch (robot_module){
    case KUAVO:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is Kuavo             ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = KUAVO;
      std::cout << "Robot_module: " << Robot_module << std::endl;
      break;
    }
    case ROBAN2:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is Roban2            ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = ROBAN2;
      std::cout << "Robot_module: " << Robot_module << std::endl;
      break;
    }
    case KUAVO5:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is KUAVO5            ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = KUAVO5;
      std::cout << "Robot_module: " << Robot_module << std::endl;
      break;
    }
    case LUNBI:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is Lunbi              ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = LUNBI;
      std::cout << "Robot_module: " << Robot_module << std::endl;
      break;
    }
    case LUNBI_V62:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is Lunbi_V62          ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = LUNBI_V62;
      std::cout << "Robot_module: " << Robot_module << std::endl;
      break;
    }
    default:
    {
      std::cout << "********************************************************" << std::endl;
      std::cout << "||              Get Robot Module is Unknown            ||" << std::endl;
      std::cout << "||              Set Robot Module is Kuavo              ||" << std::endl;
      std::cout << "********************************************************" << std::endl;
      Robot_module = KUAVO;
      std::cout << "Robot_module: " << Robot_module << std::endl;
    }
  }
}

void motorSetPosition(const uint16_t *ids, const EcMasterType* driver, uint32_t num, MotorParam_t *params)
{
  uint16_t index = 0;
  // mtx_io.lock();
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentPositionBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *nextOut = (currentOut == &buffersCOut) ? &buffersDOut : &buffersCOut;
  // 获取当前 motorStatusMap 缓冲区
  uint8_t* currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);

  for (uint32_t i = 0; i < num; i++)
  {
    index = ids[i] - 1;
    if (currentMotorStatus[index])
      continue;
      
    if(driver[index] == ELMO)
    {
      if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_position = (params[i].position + pos_offset[index]) * (encoder_range[index] / 360.0) ;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].position_offset = params[i].positionOffset * (encoder_range[index] / 360.0)  ;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].velocit_offset = params[i].velocityOffset * (encoder_range[index] / 360.0)  ;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000  ;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSP;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSP, std::memory_order_release);
      }
      else {
        // Ignore this Id, skip it.
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    } 
    else if(driver[index] == YD)
    {
      if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_position = (params[i].position+ pos_offset[index]) * (encoder_range[index] / 360.0);
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].velocity_offset = params[i].velocityOffset * (encoder_range[index] / 360.0)  ;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = (params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000.0 )  / 1.414;

        nextOut->yd_slave_output[g_motor_id[index].pdo_id].position_kp = static_cast<uint16_t>(params[i].kp);
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].velocity_kp = static_cast<uint16_t>(params[i].kd);
        
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSP;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSP, std::memory_order_release);
      }
      else {
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    }
    else if (driver[index] == LEJU)
    {
      if (!IS_MOTOR_DISABLED(index))
      { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_position = (params[i].position + pos_offset[index]) * (encoder_range[index] / 360.0);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].position_offset = params[i].positionOffset * (encoder_range[index] / 360.0);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].velocity_offset = params[i].velocityOffset * (encoder_range[index] / 360.0);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].position_kp =
            lejuPdoKpFromControlReg(params[i].kp, g_motor_id[index].logical_id + 1);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].velocity_kp =
            lejuPdoKdFromControlReg(params[i].kd, g_motor_id[index].logical_id + 1);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSP;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSP, std::memory_order_release);
      }
      else
      {
        // Ignore this Id, skip it.
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    }
  }
  currentPositionBuffersOut.store(nextOut, std::memory_order_release);
  //mtx_io.unlock();
}

void motorSetVelocity(const uint16_t *ids, const EcMasterType* driver, uint32_t num, MotorParam_t *params)
{
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *nextOut = (currentOut == &buffersAOut) ? &buffersBOut : &buffersAOut;
  // 获取当前 motorStatusMap 缓冲区
  uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  uint16_t index = 0;
  //mtx_io.lock();
  for (uint32_t i = 0; i < num; i++)
  {
    
    index = ids[i] - 1;
    if (currentMotorStatus[index])
      continue;

    if(driver[index] == ELMO)
    {
      if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_velocity = params[i].velocity * (encoder_range[index] / 360.0);
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].velocit_offset = params[i].velocityOffset * (encoder_range[index] / 360.0);
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSV;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSV, std::memory_order_release);
      }
      else {
        // Ignore this Id, skip it.
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    }
    else if(driver[index] == YD)
    {
      if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_velocity = params[i].velocity * (encoder_range[index] / 360.0);
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].velocity_offset = params[i].velocityOffset * (encoder_range[index] / 360.0);
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000 / 1.414;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSV;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSV, std::memory_order_release);
      }
      else {
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    }
    else if(driver[index] == LEJU)
    {
      if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_velocity = params[i].velocity * (encoder_range[index] / 360.0);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].velocity_offset = params[i].velocityOffset * (encoder_range[index] / 360.0);
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CSV;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CSV, std::memory_order_release);
      }
      else {
        // Ignore this Id, skip it.
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
        nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
        currentMode[index].store(MODE_CST, std::memory_order_release);
      }
    }
  }
  currentBuffersOut.store(nextOut, std::memory_order_release);
  //mtx_io.unlock();
}

void motorSetTorqueWithFeedback(const uint16_t *ids, const EcMasterType* driver, uint32_t num, MotorParam_t *params)
{
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentTorqueBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *nextOut = (currentOut == &buffersEOut) ? &buffersFOut : &buffersEOut;
  
  TorqueFeedbackTarget_t* currentTorqueFeedbackPtr = currentTorqueFeedback.load(std::memory_order_acquire);
  TorqueFeedbackTarget_t* nextTorqueFeedbackPtr = (currentTorqueFeedbackPtr == torque_feedback_targetA) ? torque_feedback_targetB : torque_feedback_targetA;
  // 获取当前 motorStatusMap 缓冲区
  uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  uint16_t index = 0;
  static uint8_t change_mode_old = 0;
  static uint64_t cnt_number;
  std::vector<double> target_tau_vec, target_tau_vecaa, feedback_torque_vec,error_vec;
  target_tau_vec.resize(num_motor_slave);
  target_tau_vecaa.resize(num_motor_slave);
  feedback_torque_vec.resize(num_motor_slave);
  error_vec.resize(num_motor_slave);
  for (auto i = 0; i < num_motor_slave; i++)
  {
    error_vec[i] = currentMotorStatus[i];
  }
  log_vector("/sensor_data/joint_data/error_vec", error_vec);

  //mtx_io.lock();
  for (uint32_t i = 0; i < num; i++)
  {
    
    index = ids[i] - 1;
    if (currentMotorStatus[index])
      continue;

    // for feedback
    auto &target = nextTorqueFeedbackPtr[index];
    if(!IS_MOTOR_DISABLED(index)) {
      target.target_position = (params[i].position + pos_offset[index]);
      target.target_velocity = params[i].velocityOffset;
      target.target_torque = params[i].torque;
      target.kp = params[i].kp;
      target.kd = params[i].kd;
      feedback_torque_vec[index] = params[i].torque;
    }
    else { // Disabled
      target.target_position = 0;
      target.target_velocity = 0;
      target.target_torque = 0;
      target.kp = 0;
      target.kd = 0;
    }


    double current_position,current_velocity;
    if(driver[index] == ELMO)
    {
      current_position = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index]);
      current_velocity = currentIn->elmo_slave_input[g_motor_id[index].pdo_id].velocity_actual_value * (360.0 / encoder_range[index]);
    }
    else if(driver[index] == YD)
    {
      current_position = currentIn->yd_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index]);
      current_velocity = currentIn->yd_slave_input[g_motor_id[index].pdo_id].velocity_actual_value* (360.0 / encoder_range[index]);
    }
    else if(driver[index] == LEJU)
    {
      current_position = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].position_actual_value * (360.0 / encoder_range[index]);
      current_velocity = currentIn->selfd_slave_input[g_motor_id[index].pdo_id].velocity_actual_value* (360.0 / encoder_range[index]);
    }
    //
    uint16_t max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
    int16_t target_tau = (target.target_torque + (target.target_position - current_position)* TO_RADIAN * params[i].kp + (target.target_velocity - current_velocity) * TO_RADIAN * params[i].kd) * (1000.0 / rated_current[index]) * 1000;
    int32_t max_torque_32 = static_cast<int32_t>(max_torque);
    int32_t target_tau_32 = static_cast<int32_t>(target_tau);
    if (target_tau_32 > max_torque_32)
    {
      target_tau = static_cast<int16_t>(max_torque);
    }else if (target_tau_32 < -max_torque_32)
    {
      target_tau = static_cast<int16_t>(-max_torque);
    }
    target_tau_vecaa[index] = target_tau;
    if(driver[index] == ELMO)
    {
      // FIX-QA: https://www.lejuhub.com/highlydynamic/kuavodevlab/-/issues/825
        if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = target_tau;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = max_torque;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else { // Motor Disabled.
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
    else if(driver[index] == YD)
    {
        if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = target_tau / 1.414;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = (params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000) / 1.414;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          target_tau_vec[index] = currentOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque;
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else {
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
    else if(driver[index] == LEJU)
    {
      // FIX-QA: https://www.lejuhub.com/highlydynamic/kuavodevlab/-/issues/825
        if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = target_tau;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = max_torque;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else { // Motor Disabled.
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
  }
  currentTorqueBuffersOut.store(nextOut, std::memory_order_release);
  currentTorqueFeedback.store(nextTorqueFeedbackPtr, std::memory_order_release);
  //mtx_io.unlock();
  // log_vector("/sensor_data/joint_data/set_feedback_torqueint16", target_tau_vecaa);
  // log_vector("/sensor_data/joint_data/feedback_torque_vec", feedback_torque_vec);
  // log_vector("/sensor_data/joint_data/set_feedback_torque", target_tau_vec);
}
void motorSetTorque(const uint16_t *ids, const EcMasterType* driver, uint32_t num, MotorParam_t *params)
{
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *nextOut = (currentOut == &buffersAOut) ? &buffersBOut : &buffersAOut;
  // 获取当前 motorStatusMap 缓冲区
  uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  // 得到另一块缓冲区
  //SlaveBuffers *next = (current == &buffersA) ? &buffersB : &buffersA;
  uint16_t index = 0;
  //mtx_io.lock();
  for (uint32_t i = 0; i < num; i++)
  {
    index = ids[i] - 1;
    if (currentMotorStatus[index])
      continue;
    if (driver[index] == ELMO)
    {
        if(!IS_MOTOR_DISABLED(index)) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = params[i].torque * (1000.0 / rated_current[index]) * 1000;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else { // Motor Disabled.
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->elmo_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->elmo_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
    else if(driver[index] == YD)
    {
        if(!IS_MOTOR_DISABLED(ids[i])) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = params[i].torque * (1000.0 / rated_current[index]) * 1000 / 1.414;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000 / 1.414;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->yd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else {
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->yd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
    else if (driver[index] == LEJU)
    {
        if(!IS_MOTOR_DISABLED(ids[i])) { // NOTES: This motor is not disabled, configure from kuavo.json.
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = params[i].torque * (1000.0 / rated_current[index]) * 1000;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = params[i].torqueOffset * (1000.0 / rated_current[index]) * 1000;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = params[i].maxTorque * (1000.0 / rated_current[index]) * 1000;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
        else { // Motor Disabled.
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].target_torque = 0;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].torque_offset = 0;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].max_torque = 10;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].mode_of_opration = MODE_CST;
          nextOut->selfd_slave_output[g_motor_id[index].pdo_id].control_word = sw2cw(currentIn->selfd_slave_input[g_motor_id[index].pdo_id].status_word & 0x6f);
          currentMode[index].store(MODE_CST, std::memory_order_release);
        }
    }
  }
  currentBuffersOut.store(nextOut, std::memory_order_release);
  // printf("elmo %d \n",elmo_Number);
    // printf("command motor mode5 = %d,mode6 = %d \n", yd_slave_output[4]->mode_of_opration, yd_slave_output[5]->mode_of_opration);
  //mtx_io.unlock();

}

void motorSetkp(const std::vector<int32_t> &joint_kp)
{
  for (int i = 0; i < joint_kp.size(); i++)
  {
    joint_kp_write_vec.push_back(joint_kp[i]);
  }
}

void motorSetkd(const std::vector<int32_t> &joint_kd)
{
  for (int i = 0; i < joint_kd.size(); i++)
  {
    joint_kd_write_vec.push_back(joint_kd[i]);
  }
}

int motorReadKp(const std::vector<uint16_t> &ids, EcMasterType driver_type, std::vector<int32_t> &joint_kp)
{
  return motorReadJointKp(ids, driver_type, joint_kp);
}

int motorReadKd(const std::vector<uint16_t> &ids, EcMasterType driver_type, std::vector<int32_t> &joint_kd)
{
  return motorReadJointKd(ids, driver_type, joint_kd);
}

int motorWriteKp(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &joint_kp)
{
  return motorWriteJointKp(ids, driver_type, joint_kp);
}

int motorWriteKd(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &joint_kd)
{
  return motorWriteJointKd(ids, driver_type, joint_kd);
}

int motorWriteTemperatureLimit(const std::vector<uint16_t> &ids, EcMasterType driver_type, const std::vector<int32_t> &temp_limits)
{
  return motorWriteTemperatureLimitImpl(ids, driver_type, temp_limits);
}

int motorWriteTemperatureLimitAll(EcMasterType driver_type, int32_t temp_limit)
{
  return motorWriteTemperatureLimitAllImpl(driver_type, temp_limit);
}

bool isMotorEnable(void)
{
  return motor_enabled;
}

uint32_t getNumMotorSlave(void)
{
  return num_motor_slave;
}

uint8_t getMotorSlaveId(uint32_t index)
{
  if (index >= num_motor_slave)
  {
    return 0;
  }
  return g_motor_id[index].slave_id;
}

void setEcEncoderRange(uint32_t *encoder_range_set, uint16_t num)
{
  mtx_io.lock();
  num > NUM_SLAVE_MAX ? num = NUM_SLAVE_MAX : num = num;
  for (uint32_t i = 0; i < num; i++)
  {
    encoder_range[i] = encoder_range_set[i];
  }
  mtx_io.unlock();
}

/**
 * @brief coe emergency request 错误处理
 *
 * @param slaveAddr 从站地址
 * @param errorCode 错误码
 * @param errorReg 错误寄存器
 * @return true
 * @return false
 */
void fixEmergencyRequest(const int motorId, const int errorCode)
{
  if (!startup_angle_check_ids.empty() && isEcMasterExit()) return;
  // 获取当前 motorStatusMap 缓冲区
  uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
  if (errorCode == SENSOR_FEEDBACK_ERROR)
  {
    setEcMasterExit();
    ecatDeinitMaster();
    return;
  }
  else if (errorCode == FAILED_TO_START_MOTOR)
  {
    setEcMasterExit();
    ecatDeinitMaster();
    return;
  }
  else if (errorCode == FEEDBACK_ERROR || errorCode == POSITION_TRACKING_ERROR || errorCode == SPEED_TRACKING_ERROR)
  {
    /* 重启性能测试计算 */

    // std::clock_t start;
    // double duration;
    // start = std::clock();
    while (true)
    {
      if (!startup_angle_check_ids.empty() && isEcMasterExit()) return;
      if (motorEnable(motorId-1))
      {
        break;
      }
      OsSleep(1);
    }
    // duration = (std::clock() - start) / (double)CLOCKS_PER_SEC;
    currentMotorStatus[motorId - 1] = MOTOR_STATUS_NO_ERROR;
    restartMotorFlag = false;
    // OsPrintf("restart %d motor use time %lf\n", motorId, duration);
  }
}

static double calcCos(double start, double stop, double T, double t)
{
  double A = (stop - start) / 2.0;
  return A * -cos(M_PI / T * t) + start + A;
}

void motorToPosition(T_EC_DEMO_APP_CONTEXT *pAppContext, const uint16_t *ids, uint32_t num_id, const double *q_d, double speed, double dt)
{
  double q0[num_id];
  double T[num_id];

  char *q0str;
  char *qdstr;

  MotorParam_t initMotorParam[NUM_SLAVE_MAX];

  motorGetData(ids, driver_type, num_id, initMotorParam);

  for (uint32_t i = 0; i < num_id; i++)
  {
    q0[i] = initMotorParam[i].position;
    T[i] = fabs(q_d[i] - q0[i]) / speed;
    q0str = floatToChar(q0[i]);
    qdstr = floatToChar(q_d[i]);
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO,
                                 "Motor %d from %s to %s\n", i + 1, q0str, qdstr));
  }
  free(q0str);
  free(qdstr);

  double max_T = T[0];
  for (uint32_t i = 1; i < num_id; i++)
  {
    if (max_T < T[i])
    {
      max_T = T[i];
    }
  }
  if (max_T < 0.5)
  {
    max_T = 0.5;
  }
  char *tempfloat = floatToChar(max_T);
  EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Duration %s\n", tempfloat));
  free(tempfloat);
  double t = 0;
  struct timespec next_time;
  clock_gettime(CLOCK_MONOTONIC, &next_time);
  while (1)
  {
    for (uint32_t i = 0; i < num_id; i++)
    {
      initMotorParam[i].position = calcCos(q0[i], q_d[i], max_T, t);
      initMotorParam[i].velocity = 0;
      initMotorParam[i].torque = 0;
      initMotorParam[i].maxTorque = MAX_TORQUE;
    }
    motorSetPosition(ids, driver_type, num_id, initMotorParam);

    t += dt;
    if (t > max_T)
    {
      break;
    }

    next_time.tv_sec += (next_time.tv_nsec + dt * 1e9) / 1e9;
    next_time.tv_nsec = (int)(next_time.tv_nsec + dt * 1e9) % (int)1e9;
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, NULL);
  }
}

void motorToPosition(const uint16_t *ids, uint32_t num_id, const double *q_d, double speed, double dt)
{
  double q0[num_id];
  double T[num_id];

  MotorParam_t initMotorParam[NUM_SLAVE_MAX];

  motorGetData(ids, driver_type, num_id, initMotorParam);

  for (uint32_t i = 0; i < num_id; i++)
  {
    q0[i] = initMotorParam[i].position;
    T[i] = fabs(q_d[i] - q0[i]) / speed;
  }

  double max_T = T[0];
  for (uint32_t i = 1; i < num_id; i++)
  {
    if (max_T < T[i])
    {
      max_T = T[i];
    }
  }
  if (max_T < 0.5)
  {
    max_T = 0.5;
  }
  char *tempfloat = floatToChar(max_T);
  double t = 0;
  struct timespec next_time;
  clock_gettime(CLOCK_MONOTONIC, &next_time);
  while (1)
  {
    for (uint32_t i = 0; i < num_id; i++)
    {
      initMotorParam[i].position = calcCos(q0[i], q_d[i], max_T, t);
      initMotorParam[i].velocity = 0;
      initMotorParam[i].torque = 0;
      initMotorParam[i].maxTorque = MAX_TORQUE;
    }
    motorSetPosition(ids, driver_type, num_id, initMotorParam);

    t += dt;
    if (t > max_T)
    {
      break;
    }

    next_time.tv_sec += (next_time.tv_nsec + dt * 1e9) / 1e9;
    next_time.tv_nsec = (int)(next_time.tv_nsec + dt * 1e9) % (int)1e9;
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, NULL);
  }
}

bool csvRead(const char *file_name, bool skip_header, std::vector<std::vector<double>> &data)
{
  std::ifstream inFile(file_name);
  if (!inFile.is_open())
  {
    return false;
  }

  std::string line;
  if (skip_header)
  {
    std::getline(inFile, line);
  }

  while (std::getline(inFile, line))
  {
    std::vector<double> line_vec;
    std::string number;
    std::istringstream readstr(line);
    while (std::getline(readstr, number, ','))
    {
      line_vec.push_back(atof(number.c_str()));
    }
    data.push_back(line_vec);
  }
  return true;
}

/********************************************************************************/
/** \brief EC-Master demo application.
 *
 * This is an EC-Master demo application.
 *
 * \return  Status value.
 */
EC_T_DWORD EcDemoApp(T_EC_DEMO_APP_CONTEXT *pAppContext)
{

  std::vector<double> real_tau= {0,0,0,0,0,0};
  log_vector("/sensor_data/joint_data/real_tau",real_tau);
  log_vector("/sensor_data/joint_data/set_feedback_torque", real_tau);
  log_vector("/sensor_data/joint_data/set_feedback_torqueint16", real_tau);
  log_vector("/sensor_data/joint_data/feedback_torque_vec", real_tau);
  log_vector("/sensor_data/joint_data/error_vec", real_tau);
  log_vector("/sensor_data/joint_data/error_code",real_tau);

  // log_vector("/sensor_data/joint_data/real_mode",real_tau);



  EC_T_DWORD dwRetVal = EC_E_NOERROR;
  EC_T_DWORD dwRes = EC_E_NOERROR;

  T_EC_DEMO_APP_PARMS *pAppParms = &pAppContext->AppParms;

  EC_T_VOID *pvJobTaskHandle = EC_NULL;

  EC_T_REGISTERRESULTS RegisterClientResults;
  OsMemset(&RegisterClientResults, 0, sizeof(EC_T_REGISTERRESULTS));

  CEcTimer oAppDuration;
  EC_T_BOOL bFirstDcmStatus = EC_TRUE;
  CEcTimer oDcmStatusTimer;

#if (defined INCLUDE_RAS_SERVER)
  EC_T_VOID *pvRasServerHandle = EC_NULL;
#endif

#if (defined INCLUDE_PCAP_RECORDER)
  CPcapRecorder *pPcapRecorder = EC_NULL;
#endif

  /* check link layer parameter */
  if (EC_NULL == pAppParms->apLinkParms[0])
  {
    dwRetVal = EC_E_INVALIDPARM;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Missing link layer parameter\n"));
    goto Exit;
  }

  /* check if polling mode is selected */
  if (pAppParms->apLinkParms[0]->eLinkMode != EcLinkMode_POLLING)
  {
    dwRetVal = EC_E_INVALIDPARM;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Link layer in 'interrupt' mode is not supported by %s. Please select 'polling' mode.\n", EC_DEMO_APP_NAME));
    goto Exit;
  }

  pAppContext->pNotificationHandler = EC_NEW(CEmNotification(pAppContext));
  if (EC_NULL == pAppContext->pNotificationHandler)
  {
    dwRetVal = EC_E_NOMEMORY;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot create notification handler\n"));
    goto Exit;
  }

  pAppContext->pMyAppDesc = (T_MY_APP_DESC *)OsMalloc(sizeof(T_MY_APP_DESC));
  if (EC_NULL == pAppContext->pMyAppDesc)
  {
    dwRetVal = EC_E_NOMEMORY;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot create myApp descriptor\n"));
    goto Exit;
  }
  OsMemset(pAppContext->pMyAppDesc, 0, sizeof(T_MY_APP_DESC));
  
  dwRes = myAppInit(pAppContext);
  if (EC_E_NOERROR != dwRes)
  {
    dwRetVal = dwRes;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: myAppInit failed: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    goto Exit;
  }

#ifdef INCLUDE_RAS_SERVER
  /* start RAS server if enabled */
  if (pAppParms->bStartRasServer)
  {
    ATEMRAS_T_SRVPARMS oRemoteApiConfig;

    OsMemset(&oRemoteApiConfig, 0, sizeof(ATEMRAS_T_SRVPARMS));
    oRemoteApiConfig.dwSignature = ATEMRASSRV_SIGNATURE;
    oRemoteApiConfig.dwSize = sizeof(ATEMRAS_T_SRVPARMS);
    oRemoteApiConfig.oAddr.dwAddr = 0; /* INADDR_ANY */
    oRemoteApiConfig.wPort = pAppParms->wRasServerPort;
    oRemoteApiConfig.dwCycleTime = ATEMRAS_CYCLE_TIME;
    oRemoteApiConfig.dwCommunicationTimeout = ATEMRAS_MAX_WATCHDOG_TIMEOUT;
    oRemoteApiConfig.oAcceptorThreadCpuAffinityMask = pAppParms->CpuSet;
    oRemoteApiConfig.dwAcceptorThreadPrio = MAIN_THREAD_PRIO;
    oRemoteApiConfig.dwAcceptorThreadStackSize = JOBS_THREAD_STACKSIZE;
    oRemoteApiConfig.oClientWorkerThreadCpuAffinityMask = pAppParms->CpuSet;
    oRemoteApiConfig.dwClientWorkerThreadPrio = MAIN_THREAD_PRIO;
    oRemoteApiConfig.dwClientWorkerThreadStackSize = JOBS_THREAD_STACKSIZE;
    oRemoteApiConfig.pfnRasNotify = RasNotifyCallback;                    /* RAS notification callback function */
    oRemoteApiConfig.pvRasNotifyCtxt = pAppContext->pNotificationHandler; /* RAS notification callback function context */
    oRemoteApiConfig.dwMaxQueuedNotificationCnt = 100;                    /* pre-allocation */
    oRemoteApiConfig.dwMaxParallelMbxTferCnt = 50;                        /* pre-allocation */
    oRemoteApiConfig.dwCycErrInterval = 500;                              /* span between to consecutive cyclic notifications of same type */

    if (1 <= pAppParms->nVerbose)
    {
      OsMemcpy(&oRemoteApiConfig.LogParms, &pAppContext->LogParms, sizeof(EC_T_LOG_PARMS));
      oRemoteApiConfig.LogParms.dwLogLevel = EC_LOG_LEVEL_ERROR;
    }
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Start Remote API Server now\n"));
    dwRes = emRasSrvStart(&oRemoteApiConfig, &pvRasServerHandle);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot spawn Remote API Server\n"));
    }
  }
#endif

  /* initialize EtherCAT master */
  {
    EC_T_INIT_MASTER_PARMS oInitParms;

    OsMemset(&oInitParms, 0, sizeof(EC_T_INIT_MASTER_PARMS));
    oInitParms.dwSignature = ATECAT_SIGNATURE;
    oInitParms.dwSize = sizeof(EC_T_INIT_MASTER_PARMS);
    oInitParms.pOsParms = &pAppParms->Os;
    oInitParms.pLinkParms = pAppParms->apLinkParms[0];
    oInitParms.pLinkParmsRed = pAppParms->apLinkParms[1];
    oInitParms.dwBusCycleTimeUsec = pAppParms->dwBusCycleTimeUsec;
    oInitParms.dwMaxBusSlaves = MASTER_CFG_ECAT_MAX_BUS_SLAVES;
    oInitParms.dwMaxAcycFramesQueued = MASTER_CFG_MAX_ACYC_FRAMES_QUEUED;
    if (oInitParms.dwBusCycleTimeUsec >= 1000)
    {
      oInitParms.dwMaxAcycBytesPerCycle = MASTER_CFG_MAX_ACYC_BYTES_PER_CYC;
    }
    else
    {
      oInitParms.dwMaxAcycBytesPerCycle = 1500;
      oInitParms.dwMaxAcycFramesPerCycle = 1;
      oInitParms.dwMaxAcycCmdsPerCycle = 20;
    }
    oInitParms.dwEcatCmdMaxRetries = MASTER_CFG_MAX_ACYC_CMD_RETRIES;

    OsMemcpy(&oInitParms.LogParms, &pAppContext->LogParms, sizeof(EC_T_LOG_PARMS));
    oInitParms.LogParms.dwLogLevel = pAppParms->dwMasterLogLevel;

    if (pAppParms->dwPerfMeasLevel > 0)
    {
      oInitParms.PerfMeasInternalParms.bEnabled = EC_TRUE;

      if (pAppParms->dwPerfMeasLevel > 1)
      {
        oInitParms.PerfMeasInternalParms.HistogramParms.dwBinCount = 200;
      }
    }
    else
    {
      oInitParms.PerfMeasInternalParms.bEnabled = EC_FALSE;
    }

    dwRes = ecatInitMaster(&oInitParms);
    if (dwRes != EC_E_NOERROR)
    {
      dwRetVal = dwRes;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot initialize EtherCAT-Master: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      goto Exit;
    }
    if (0 != OsStrlen(pAppParms->szLicenseKey))
    {
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Try to verify EtherCAT license!\n"));
      dwRes = ecatSetLicenseKey(pAppParms->szLicenseKey);
      if (dwRes != EC_E_NOERROR)
      {
        dwRetVal = dwRes;
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot set license key: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
        goto Exit;
      }
      else
      {
        EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "EtherCAT license is verified!\n"));
      }
    }
  }

  /* initalize performance measurement */
  if (pAppParms->dwPerfMeasLevel > 0)
  {
    EC_T_PERF_MEAS_APP_PARMS oPerfMeasAppParms;
    OsMemset(&oPerfMeasAppParms, 0, sizeof(EC_T_PERF_MEAS_APP_PARMS));
    oPerfMeasAppParms.dwNumMeas = MAX_JOB_NUM;
    oPerfMeasAppParms.aPerfMeasInfos = S_aPerfMeasInfos;

    dwRes = ecatPerfMeasAppCreate(&oPerfMeasAppParms, &pAppContext->pvPerfMeas);
    if (dwRes != EC_E_NOERROR)
    {
      dwRetVal = dwRes;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot initialize app performance measurement: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      goto Exit;
    }
    pAppContext->dwPerfMeasLevel = pAppParms->dwPerfMeasLevel;
  }

  /* print MAC address */
  {
    ETHERNET_ADDRESS oSrcMacAddress;
    OsMemset(&oSrcMacAddress, 0, sizeof(ETHERNET_ADDRESS));

    dwRes = ecatGetSrcMacAddress(&oSrcMacAddress);
    if (dwRes != EC_E_NOERROR)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot get MAC address: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    }
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "EtherCAT network adapter MAC: %02X-%02X-%02X-%02X-%02X-%02X\n",
                                 oSrcMacAddress.b[0], oSrcMacAddress.b[1], oSrcMacAddress.b[2], oSrcMacAddress.b[3], oSrcMacAddress.b[4], oSrcMacAddress.b[5]));
  }

  /* EtherCAT traffic logging */
#if (defined INCLUDE_PCAP_RECORDER)
  if (pAppParms->bPcapRecorder)
  {
    pPcapRecorder = EC_NEW(CPcapRecorder());
    if (EC_NULL == pPcapRecorder)
    {
      dwRetVal = EC_E_NOMEMORY;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: %d: Creating PcapRecorder failed: %s (0x%lx)\n", pAppContext->dwInstanceId, ecatGetText(dwRetVal), dwRetVal));
      goto Exit;
    }
    dwRes = pPcapRecorder->InitInstance(pAppContext->dwInstanceId, pAppParms->dwPcapRecorderBufferFrameCnt, pAppParms->szPcapRecorderFileprefix);
    if (dwRes != EC_E_NOERROR)
    {
      dwRetVal = dwRes;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: %d: Initialize PcapRecorder failed: %s (0x%lx)\n", pAppContext->dwInstanceId, ecatGetText(dwRes), dwRes));
      goto Exit;
    }
  }
#endif /* INCLUDE_PCAP_RECORDER */

#if (defined INCLUDE_SLAVE_STATISTICS)
  /* Slave statistics polling for error diagnostic */
  {
    EC_T_DWORD dwPeriodMs = 1000;

    dwRes = ecatIoCtl(EC_IOCTL_SET_SLVSTAT_PERIOD, (EC_T_BYTE *)&dwPeriodMs, sizeof(EC_T_DWORD), EC_NULL, 0, EC_NULL);
    if (dwRes != EC_E_NOERROR)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ecatIoControl(EC_IOCTL_SET_SLVSTAT_PERIOD) returns with error=0x%x\n", dwRes));
      goto Exit;
    }
  }
#endif /* INCLUDE_SLAVE_STATISTICS */

  /* create cyclic task to trigger jobs */
  {
    CEcTimer oTimeout(2000);

    pAppContext->bJobTaskRunning = EC_FALSE;
    pAppContext->bJobTaskShutdown = EC_FALSE;
    pvJobTaskHandle = OsCreateThread((EC_T_CHAR *)"EcMasterJobTask", EcMasterJobTask, pAppParms->CpuSet,
                                     JOBS_THREAD_PRIO, JOBS_THREAD_STACKSIZE, (EC_T_VOID *)pAppContext);

    /* wait until thread is running */
    while (!oTimeout.IsElapsed() && !pAppContext->bJobTaskRunning)
    {
      OsSleep(10);
    }
    if (!pAppContext->bJobTaskRunning)
    {
      dwRetVal = EC_E_TIMEOUT;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Timeout starting JobTask\n"));
      goto Exit;
    }
  }

  /* set OEM key if available */
  if (0 != pAppParms->qwOemKey)
  {
    dwRes = ecatSetOemKey(pAppParms->qwOemKey);
    if (dwRes != EC_E_NOERROR)
    {
      dwRetVal = dwRes;
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot set OEM key at master: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      goto Exit;
    }
  }

  /* configure master */
  dwRes = ecatConfigureMaster(pAppParms->eCnfType, pAppParms->pbyCnfData, pAppParms->dwCnfDataLen);
  if (dwRes != EC_E_NOERROR)
  {
    dwRetVal = dwRes;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot configure EtherCAT-Master: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    goto Exit;
  }

  /* register client */
  dwRes = ecatRegisterClient(EcMasterNotifyCallback, pAppContext, &RegisterClientResults);
  if (dwRes != EC_E_NOERROR)
  {
    dwRetVal = dwRes;
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot register client: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    goto Exit;
  }
  pAppContext->pNotificationHandler->SetClientID(RegisterClientResults.dwClntId);

  /* configure DC/DCM master is started with ENI */
  if (EC_NULL != pAppParms->pbyCnfData)
  {
    /* configure DC */
    {
      EC_T_DC_CONFIGURE oDcConfigure;

      OsMemset(&oDcConfigure, 0, sizeof(EC_T_DC_CONFIGURE));
      oDcConfigure.dwTimeout = ETHERCAT_DC_TIMEOUT;
      oDcConfigure.dwDevLimit = ETHERCAT_DC_DEV_LIMIT;
      oDcConfigure.dwSettleTime = ETHERCAT_DC_SETTLE_TIME;
      if (eDcmMode_MasterRefClock == pAppParms->eDcmMode)
      {
        oDcConfigure.dwTotalBurstLength = 10000;
        oDcConfigure.dwBurstBulk = 1;
      }
      else
      {
        oDcConfigure.dwTotalBurstLength = ETHERCAT_DC_ARMW_BURSTCYCLES;
        if (pAppParms->dwBusCycleTimeUsec < 1000)
        {
          /* if the cycle time is below 1000 usec, we have to reduce the number of frames sent within one cycle */
          oDcConfigure.dwBurstBulk = ETHERCAT_DC_ARMW_BURSTSPP / 2;
        }
        else
        {
          oDcConfigure.dwBurstBulk = ETHERCAT_DC_ARMW_BURSTSPP;
        }
      }
#if (defined INCLUDE_DCX)
      if (eDcmMode_Dcx == pAppParms->eDcmMode)
      {
        oDcConfigure.bAcycDistributionDisabled = EC_FALSE; /* Enable acyclic distribution if cycle time is above 1000 usec to get DCX in sync */
      }
      else
      {
        oDcConfigure.bAcycDistributionDisabled = EC_TRUE;
      }
#else
      oDcConfigure.bAcycDistributionDisabled = EC_TRUE;
#endif

      dwRes = ecatDcConfigure(&oDcConfigure);
      if (dwRes != EC_E_NOERROR)
      {
        dwRetVal = dwRes;
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot configure DC! (Result = 0x%x)\n", dwRes));
        goto Exit;
      }
    }
    /* configure DCM */
    if (pAppParms->bDcmLogEnabled && !pAppParms->bDcmConfigure)
    {
      EC_T_BOOL bBusShiftConfiguredByEni = EC_FALSE;
      dwRes = ecatDcmGetBusShiftConfigured(&bBusShiftConfiguredByEni);
      if (dwRes != EC_E_NOERROR)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot check if BusShift is configured  (Result = 0x%x)\n", dwRes));
      }
      if (bBusShiftConfiguredByEni)
      {
        pAppParms->bDcmConfigure = EC_TRUE;
        pAppParms->eDcmMode = eDcmMode_BusShift;
      }
    }
    if (pAppParms->bDcmConfigure)
    {
      EC_T_DWORD dwCycleTimeNsec = pAppParms->dwBusCycleTimeUsec * 1000; /* cycle time in nsec */
      EC_T_INT nCtlSetValNsec = dwCycleTimeNsec * 2 / 3 /* 66% */;       /* distance between cyclic frame send time and DC base on bus */
      EC_T_DWORD dwInSyncLimitNsec = dwCycleTimeNsec / 5 /* 20% */;      /* limit for DCM InSync monitoring */

      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "cycle time: %d nsec  \n", dwCycleTimeNsec));
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "distance between cyclic frame: %d nsec  \n", nCtlSetValNsec));
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "sync limit time: %d nsec  \n", dwInSyncLimitNsec));

      EC_T_DCM_CONFIG oDcmConfig;
      OsMemset(&oDcmConfig, 0, sizeof(EC_T_DCM_CONFIG));

      switch (pAppParms->eDcmMode)
      {
      case eDcmMode_Off:
        oDcmConfig.eMode = eDcmMode_Off;
        break;
      case eDcmMode_BusShift:
        oDcmConfig.eMode = eDcmMode_BusShift;
        oDcmConfig.u.BusShift.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.BusShift.dwInSyncLimit = dwInSyncLimitNsec;
        oDcmConfig.u.BusShift.bLogEnabled = pAppParms->bDcmLogEnabled;
        if (pAppParms->bDcmControlLoopDisabled)
        {
          EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM control loop disabled for diagnosis!\n"));
          oDcmConfig.u.BusShift.bCtlOff = EC_TRUE;
        }
        break;
      case eDcmMode_MasterShift:
        oDcmConfig.eMode = eDcmMode_MasterShift;
        oDcmConfig.u.MasterShift.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.MasterShift.dwInSyncLimit = dwInSyncLimitNsec;
        oDcmConfig.u.MasterShift.bLogEnabled = pAppParms->bDcmLogEnabled;
        if (pAppParms->bDcmControlLoopDisabled)
        {
          EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM control loop disabled for diagnosis!\n"));
          oDcmConfig.u.MasterShift.bCtlOff = EC_TRUE;
        }
        break;
      case eDcmMode_MasterRefClock:
        oDcmConfig.eMode = eDcmMode_MasterRefClock;
        oDcmConfig.u.MasterRefClock.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.MasterRefClock.bLogEnabled = pAppParms->bDcmLogEnabled;
        break;
      case eDcmMode_LinkLayerRefClock:
        oDcmConfig.eMode = eDcmMode_LinkLayerRefClock;
        oDcmConfig.u.LinkLayerRefClock.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.LinkLayerRefClock.bLogEnabled = pAppParms->bDcmLogEnabled;
        break;
#if (defined INCLUDE_DCX)
      case eDcmMode_Dcx:
        oDcmConfig.eMode = eDcmMode_Dcx;
        /* Mastershift */
        oDcmConfig.u.Dcx.MasterShift.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.Dcx.MasterShift.dwInSyncLimit = dwInSyncLimitNsec;
        oDcmConfig.u.Dcx.MasterShift.bLogEnabled = pAppParms->bDcmLogEnabled;
        /* Dcx Busshift */
        oDcmConfig.u.Dcx.nCtlSetVal = nCtlSetValNsec;
        oDcmConfig.u.Dcx.dwInSyncLimit = dwInSyncLimitNsec;
        oDcmConfig.u.Dcx.bLogEnabled = pAppParms->bDcmLogEnabled;
        oDcmConfig.u.Dcx.dwExtClockTimeout = 1000;
        oDcmConfig.u.Dcx.wExtClockFixedAddr = 0; /* 0 only when clock adjustment in external mode configured by EcEngineer */
        if (pAppParms->bDcmControlLoopDisabled)
        {
          EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM control loop disabled for diagnosis!\n"));

          oDcmConfig.u.Dcx.MasterShift.bCtlOff = EC_TRUE;
          oDcmConfig.u.Dcx.bCtlOff = EC_TRUE;
        }
        break;
#endif
      default:
        dwRetVal = EC_E_NOTSUPPORTED;
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "DCM mode is not supported!\n"));
        goto Exit;
      }
      dwRes = ecatDcmConfigure(&oDcmConfig, 0);
      switch (dwRes)
      {
      case EC_E_NOERROR:
        break;
      case EC_E_FEATURE_DISABLED:
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot configure DCM mode!\n"));
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Start with -dcmmode off to run the DC demo without DCM, or prepare the ENI file to support the requested DCM mode\n"));
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "In ET9000 for example, select under "
                                                                         "Advanced settings\\Distributed clocks"
                                                                         " "
                                                                         "DC in use"
                                                                         " and "
                                                                         "Slave Mode"
                                                                         "\n"));
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "to support BusShift and MasterRefClock modes.\n"));
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Please refer to the class A manual for further information\n"));
        dwRetVal = dwRes;
        goto Exit;
      default:
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot configure DCM mode! %s (Result = 0x%x)\n", ecatGetText(dwRes), dwRes));
        dwRetVal = dwRes;
        goto Exit;
      }
    }
  }

  /* print found slaves */
  if (pAppParms->dwAppLogLevel >= EC_LOG_LEVEL_VERBOSE)
  {
    dwRes = ecatScanBus(ETHERCAT_SCANBUS_TIMEOUT);
    pAppContext->pNotificationHandler->ProcessNotificationJobs();
    switch (dwRes)
    {
    case EC_E_NOERROR:
    case EC_E_BUSCONFIG_MISMATCH:
    case EC_E_LINE_CROSSED:
      PrintSlaveInfos(pAppContext);
      break;
    default:
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot scan bus: %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
      break;
    }
    if (dwRes != EC_E_NOERROR)
    {
      dwRetVal = dwRes;
      goto Exit;
    }
  }

  /* set master to INIT */
  dwRes = ecatSetMasterState(ETHERCAT_STATE_CHANGE_TIMEOUT, eEcatState_INIT);
  pAppContext->pNotificationHandler->ProcessNotificationJobs();
  if (dwRes != EC_E_NOERROR)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot start set master state to INIT: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    dwRetVal = dwRes;
    goto Exit;
  }

  dwRes = myAppPrepare(pAppContext);
  if (EC_E_NOERROR != dwRes)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: myAppPrepare failed: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    dwRetVal = dwRes;
    goto Exit;
  }

  /* set master to PREOP */
  dwRes = ecatSetMasterState(ETHERCAT_STATE_CHANGE_TIMEOUT, eEcatState_PREOP);
  pAppContext->pNotificationHandler->ProcessNotificationJobs();
  if (dwRes != EC_E_NOERROR)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot start set master state to PREOP: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    dwRetVal = dwRes;
    goto Exit;
  }

  /* skip this step if demo started without ENI */
  if (EC_NULL != pAppParms->pbyCnfData)
  {
    dwRes = myAppSetup(pAppContext);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "myAppSetup failed: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      dwRetVal = dwRes;
      goto Exit;
    }

    /* set master to SAFEOP */
    dwRes = ecatSetMasterState(ETHERCAT_STATE_CHANGE_TIMEOUT, eEcatState_SAFEOP);
    pAppContext->pNotificationHandler->ProcessNotificationJobs();
    if (dwRes != EC_E_NOERROR)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot start set master state to SAFEOP: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));

      /* most of the time SAFEOP is not reachable due to DCM */
      if ((eDcmMode_Off != pAppParms->eDcmMode) && (eDcmMode_LinkLayerRefClock != pAppParms->eDcmMode))
      {
        EC_T_DWORD dwStatus = 0;
        EC_T_INT nDiffCur = 0, nDiffAvg = 0, nDiffMax = 0;

        dwRes = ecatDcmGetStatus(&dwStatus, &nDiffCur, &nDiffAvg, &nDiffMax);
        if (dwRes == EC_E_NOERROR)
        {
          if (dwStatus != EC_E_NOERROR)
          {
            EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "DCM Status: %s (0x%08X)\n", ecatGetText(dwStatus), dwStatus));
          }
        }
        else
        {
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot get DCM status! %s (0x%08X)\n", ecatGetText(dwRes), dwRes));
        }
      }
      dwRetVal = dwRes;
      goto Exit;
    }

    /* set master to OP */
    dwRes = ecatSetMasterState(ETHERCAT_STATE_CHANGE_TIMEOUT, eEcatState_OP);
    pAppContext->pNotificationHandler->ProcessNotificationJobs();
    if (dwRes != EC_E_NOERROR)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot start set master state to OP: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      dwRetVal = dwRes;
      goto Exit;
    }
  }
  else
  {
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "No ENI file provided. EC-Master started with generated ENI file.\n"));
  }

  {
    bRun = EC_TRUE;
    uint32_t i = 0, count = 0;
   
    if (hardware_zero_requested && !calibrateHardwareZero()) {
      hardware_zero_control_word.store(0, std::memory_order_release);
      std::cerr << startupLogTag() << " Hardware-zero FAILED: EC enable and software calibration blocked" << std::endl;
      setEcMasterExit();
      dwRetVal = EC_E_ERROR;
      goto Exit;
    }
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Wait for %d motors to enable\n", num_motor_slave));
    OsSleep(10);
    while (bRun)
    {
      if (!startup_angle_check_ids.empty() && isEcMasterExit()) {
        dwRetVal = EC_E_ERROR;
        goto Exit;
      }
      if (motorEnable(i))
      {
        EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Joint %d, Slave: %d enabled successfully\n", i + 1, g_motor_id[i].slave_id));
        i++;
        if (i >= num_motor_slave)
        {
          break;
        }
        count = 0;
      }
      OsSleep(1); // 1000 usec
      count++;
      if (count >= 5000)
      {
        SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Failed to enable Joint %d, Slave: %d\n", i + 1, g_motor_id[i].slave_id));
        if(g_motor_id[i].driver_type == ELMO)
        {
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "elmo_Status word 0x%x\n", currentIn->elmo_slave_input[g_motor_id[i].pdo_id].status_word));
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "elmo_Error code 0x%x\n", currentIn->elmo_slave_input[g_motor_id[i].pdo_id].error_code));
        }
        else if (g_motor_id[i].driver_type == YD)
        {
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "yd_Status word 0x%x\n", currentIn->yd_slave_input[g_motor_id[i].pdo_id].status_word));
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "yd_Error code 0x%x\n", currentIn->yd_slave_input[g_motor_id[i].pdo_id].error_code));
        }
        else if (g_motor_id[i].driver_type == LEJU)
        {
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "selfd_Status word 0x%x\n", currentIn->selfd_slave_input[g_motor_id[i].pdo_id].status_word));
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "selfd_Error code 0x%x\n",currentIn-> selfd_slave_input[g_motor_id[i].pdo_id].error_code));
        }
        goto Exit;
      }
    }

    // 启动回到0位置，有死区 编码器不会回到0.0
    // motorToPosition(pAppContext, ids, num_motor_slave, pos_offset, 90, 1e-3);

    motor_enabled = true;
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "motor enabled\n"));
  }
  OsSleep(10);

  if (pAppContext->dwPerfMeasLevel > 0)
  {
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "\nJob times during startup <INIT> to <%s>:\n", ecatStateToStr(ecatGetMasterState())));
    PRINT_PERF_MEAS();
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "\n"));
    /* clear job times of startup phase */
    ecatPerfMeasAppReset(pAppContext->pvPerfMeas, EC_PERF_MEAS_ALL);
    ecatPerfMeasInternalReset(EC_PERF_MEAS_ALL);
  }

#if (defined DEBUG) && (defined EC_VERSION_XENOMAI)
  /* Enabling mode switch warnings for shadowed task (mallocs before may have switched mode) */
  dwRes = rt_task_set_mode(0, T_WARNSW, NULL);
  if (0 != dwRes)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "EnableRealtimeEnvironment: rt_task_set_mode returned error 0x%lx\n", dwRes));
    OsDbgAssert(EC_FALSE);
  }
#endif

  /* run the demo */
  if (pAppParms->dwDemoDuration != 0)
  {
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "%s will stop in %ds...\n", EC_DEMO_APP_NAME, pAppParms->dwDemoDuration / 1000));
    oAppDuration.Start(pAppParms->dwDemoDuration);
  }
  bRun = EC_TRUE;
  {
    CEcTimer oPerfMeasPrintTimer;

    if (pAppParms->bPerfMeasShowCyclic)
    {
      oPerfMeasPrintTimer.Start(2000);
    }

    while (bRun)
    {
      if (oPerfMeasPrintTimer.IsElapsed())
      {
        PRINT_PERF_MEAS();
        oPerfMeasPrintTimer.Restart();
        ecatPerfMeasAppReset(pAppContext->pvPerfMeas,EC_PERF_MEAS_ALL);
        ecatPerfMeasInternalReset(EC_PERF_MEAS_ALL);
      }

      /* check if demo shall terminate */
      bRun = !(OsTerminateAppRequest() || oAppDuration.IsElapsed() ||
               (!startup_angle_check_ids.empty() && isEcMasterExit()));
      myAppDiagnosis(pAppContext);

      if (EC_NULL != pAppParms->pbyCnfData)
      {
        if ((eDcmMode_Off != pAppParms->eDcmMode) && (eDcmMode_LinkLayerRefClock != pAppParms->eDcmMode))
        {
          EC_T_DWORD dwStatus = 0;
          EC_T_BOOL bWriteDiffLog = EC_FALSE;
          EC_T_INT nDiffCur = 0, nDiffAvg = 0, nDiffMax = 0;

          if (!oDcmStatusTimer.IsStarted() || oDcmStatusTimer.IsElapsed())
          {
            bWriteDiffLog = EC_TRUE;
            oDcmStatusTimer.Start(5000);
          }

          dwRes = ecatDcmGetStatus(&dwStatus, &nDiffCur, &nDiffAvg, &nDiffMax);
          if (dwRes == EC_E_NOERROR)
          {
            if (bFirstDcmStatus)
            {
              EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM during startup (<INIT> to <%s>)\n", ecatStateToStr(ecatGetMasterState())));
            }
            if ((dwStatus != EC_E_NOTREADY) && (dwStatus != EC_E_BUSY) && (dwStatus != EC_E_NOERROR))
            {
              EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM Status: %s (0x%08X)\n", ecatGetText(dwStatus), dwStatus));
            }
            if (bWriteDiffLog && pAppParms->bDcmLogEnabled)
            {
              EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCM Diff (cur/avg/max) [nsec]: %7d/ %7d/ %7d\n", nDiffCur, nDiffAvg, nDiffMax));
            }
          }
          else
          {
            if ((eEcatState_OP == ecatGetMasterState()) || (eEcatState_SAFEOP == ecatGetMasterState()))
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot get DCM status! %s (0x%08X)\n", ecatGetText(dwRes), dwRes));
            }
          }
#if (defined INCLUDE_DCX)
          if (eDcmMode_Dcx == pAppParms->eDcmMode && EC_E_NOERROR == dwRes)
          {
            EC_T_INT64 nTimeStampDiff = 0;
            dwRes = ecatDcxGetStatus(&dwStatus, &nDiffCur, &nDiffAvg, &nDiffMax, &nTimeStampDiff);
            if (EC_E_NOERROR == dwRes)
            {
              if (bFirstDcmStatus)
              {
                EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCX during startup (<INIT> to <%s>)\n", ecatStateToStr(ecatGetMasterState())));
              }
              if ((dwStatus != EC_E_NOTREADY) && (dwStatus != EC_E_BUSY) && (dwStatus != EC_E_NOERROR))
              {
                EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCX Status: %s (0x%08X)\n", ecatGetText(dwStatus), dwStatus));
              }
              if (bWriteDiffLog && pAppParms->bDcmLogEnabled)
              {
                EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "DCX Diff(ns): Cur=%7d, Avg=%7d, Max=%7d, TimeStamp=%7d\n", nDiffCur, nDiffAvg, nDiffMax, nTimeStampDiff));
              }
            }
            else
            {
              if ((eEcatState_OP == ecatGetMasterState()) || (eEcatState_SAFEOP == ecatGetMasterState()))
              {
                EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot get DCX status! %s (0x%08X)\n", ecatGetText(dwRes), dwRes));
              }
            }
          }
#endif
          if (bFirstDcmStatus && (EC_E_NOERROR == dwRes))
          {
            bFirstDcmStatus = EC_FALSE;
            ecatDcmResetStatus();
          }
        }
      }
      /* process notification jobs */
      pAppContext->pNotificationHandler->ProcessNotificationJobs();

      OsSleep(5);
    }
  }

  if (pAppParms->dwAppLogLevel >= EC_LOG_LEVEL_VERBOSE)
  {
    EC_T_DWORD dwCurrentUsage = 0;
    EC_T_DWORD dwMaxUsage = 0;
    dwRes = ecatGetMemoryUsage(&dwCurrentUsage, &dwMaxUsage);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot read memory usage of master: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
      goto Exit;
    }
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Memory Usage Master     (cur/max) [bytes]: %u/%u\n", dwCurrentUsage, dwMaxUsage));

#if (defined INCLUDE_RAS_SERVER)
    if (EC_NULL != pvRasServerHandle)
    {
      dwRes = emRasGetMemoryUsage(pvRasServerHandle, &dwCurrentUsage, &dwMaxUsage);
      if (EC_E_NOERROR != dwRes)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot read memory usage of RAS: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
        goto Exit;
      }
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Memory Usage RAS Server (cur/max) [bytes]: %u/%u\n", dwCurrentUsage, dwMaxUsage));
    }
#endif
  }

Exit:
  ecMasterExit = true;

  /* set master state to INIT */
  if (eEcatState_UNKNOWN != ecatGetMasterState())
  {
    if (pAppParms->dwPerfMeasLevel > 0)
    {
      EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "\nJob times before shutdown\n"));
      PRINT_PERF_MEAS();
    }
    if (pAppParms->dwPerfMeasLevel > 1)
    {
      PRINT_HISTOGRAM();
    }

    dwRes = ecatSetMasterState(ETHERCAT_STATE_CHANGE_TIMEOUT, eEcatState_INIT);
    pAppContext->pNotificationHandler->ProcessNotificationJobs();
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot stop EtherCAT-Master: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    }
  }

#if (defined INCLUDE_PCAP_RECORDER)
  SafeDelete(pPcapRecorder);
#endif /* INCLUDE_PCAP_RECORDER */

  /* unregister client */
  if (0 != RegisterClientResults.dwClntId)
  {
    dwRes = ecatUnregisterClient(RegisterClientResults.dwClntId);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Cannot unregister client: %s (0x%lx))\n", ecatGetText(dwRes), dwRes));
    }
  }
#if (defined DEBUG) && (defined EC_VERSION_XENOMAI)
  /* disable PRIMARY to SECONDARY MODE switch warning */
  dwRes = rt_task_set_mode(T_WARNSW, 0, NULL);
  if (dwRes != 0)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: rt_task_set_mode returned error %d\n", dwRes));
    OsDbgAssert(EC_FALSE);
  }
#endif

#if (defined INCLUDE_RAS_SERVER)
  /* stop RAS server */
  if (EC_NULL != pvRasServerHandle)
  {
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Stop Remote Api Server\n"));
    dwRes = emRasSrvStop(pvRasServerHandle, 2000);
    if (EC_E_NOERROR != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Remote API Server shutdown failed\n"));
    }
  }
#endif

  /* shutdown JobTask */
  {
    CEcTimer oTimeout(2000);
    pAppContext->bJobTaskShutdown = EC_TRUE;
    while (pAppContext->bJobTaskRunning && !oTimeout.IsElapsed())
    {
      OsSleep(10);
    }
    if (EC_NULL != pvJobTaskHandle)
    {
      OsDeleteThreadHandle(pvJobTaskHandle);
    }
  }

  /* deinitialize master */
  dwRes = ecatDeinitMaster();
  if (EC_E_NOERROR != dwRes)
  {
    EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: Cannot de-initialize EtherCAT-Master: %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
  }

  SafeDelete(pAppContext->pNotificationHandler);
  if (EC_NULL != pAppContext->pMyAppDesc)
  {
    SafeOsFree(pAppContext->pMyAppDesc->pbyFlashBuf);
    SafeOsFree(pAppContext->pMyAppDesc);
  }

  return dwRetVal;
}

bool isEcMasterExit()
{
  return ecMasterExit;
}
void setEcMasterExit()
{
  ecMasterExit = true;
}

/********************************************************************************/
/** \brief  Trigger jobs to drive master, and update process data.
 *
 * \return N/A
 */
static EC_T_VOID EcMasterJobTask(EC_T_VOID *pvAppContext)
{
  EC_T_DWORD dwRes = EC_E_ERROR;
  EC_T_INT nOverloadCounter = 0; /* counter to check if cycle time is to short */
  T_EC_DEMO_APP_CONTEXT *pAppContext = (T_EC_DEMO_APP_CONTEXT *)pvAppContext;
  T_EC_DEMO_APP_PARMS *pAppParms = &pAppContext->AppParms;

  EC_T_USER_JOB_PARMS oJobParms;
  EC_T_USER_JOB_PARMS oTaskJobParms;
  OsMemset(&oJobParms, 0, sizeof(EC_T_USER_JOB_PARMS));
  OsMemset(&oTaskJobParms, 0, sizeof(EC_T_USER_JOB_PARMS));

  // motorToPosition(pAppContext, ids, num_motor_slave, q_d, 90, 4);

  /* demo loop */
  pAppContext->bJobTaskRunning = EC_TRUE;
  do
  {
    /* wait for next cycle (event from scheduler task) */
    OsWaitForEvent(pAppContext->pvJobTaskEvent, EC_WAITINFINITE);

    /* start Task (required for enhanced performance measurement) */
    oTaskJobParms.StartTask.dwTaskId = 0;
    dwRes = ecatExecJob(eUsrJob_StartTask, &oTaskJobParms);
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes && EC_E_LINK_DISCONNECTED != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: ecatExecJob(eUsrJob_StartTask): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }

    /* process all received frames (read new input values) */
    //mtx_io.lock(); 
    dwRes = ecatExecJob(eUsrJob_ProcessAllRxFrames, &oJobParms);
    //log_buffers_in_real();
    //mtx_io.unlock();
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes && EC_E_LINK_DISCONNECTED != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: ecatExecJob( eUsrJob_ProcessAllRxFrames): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }

    if (EC_E_NOERROR == dwRes)
    {
      if (!oJobParms.bAllCycFramesProcessed)
      {
        /* it is not reasonable, that more than 5 continuous frames are lost */
        nOverloadCounter += 10;
        if (nOverloadCounter >= 50)
        {
          if ((pAppContext->dwPerfMeasLevel > 0) && (nOverloadCounter < 60))
          {
            PRINT_PERF_MEAS();
          }
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Error: System overload: Cycle time too short or huge jitter!\n"));
        }
        else
        {
          EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "eUsrJob_ProcessAllRxFrames - not all previously sent frames are received/processed (frame loss)!\n"));
        }
      }
      else
      {
        /* everything o.k.? If yes, decrement overload counter */
        if (nOverloadCounter > 0)
          nOverloadCounter--;
      }
    }
    /* Handle DCM logging */
#ifdef DCM_ENABLE_LOGFILE
    if (pAppParms->bDcmLogEnabled)
    {
      EC_T_CHAR *pszLog = EC_NULL;

      if (pAppContext->dwPerfMeasLevel > 0)
      {
        ecatPerfMeasAppStart(pAppContext->pvPerfMeas, PERF_DCM_Logfile);
      }
      ecatDcmGetLog(&pszLog);
      if ((EC_NULL != pszLog))
      {
        ((CAtEmLogging *)pEcLogContext)->LogDcm(pszLog);
      }
      if (pAppContext->dwPerfMeasLevel > 0)
      {
        ecatPerfMeasAppEnd(pAppContext->pvPerfMeas, PERF_DCM_Logfile);
      }
    }
#endif

      // 获取当前指针指向的缓冲区和另一个缓冲区
      SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
      SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;

      EC_T_STATE eMasterState = ecatGetMasterState();

      EC_T_BYTE* pbyPdIn = ecatGetProcessImageInputPtr();
      
      uint32_t elmo_rl = sizeof(ELMO_SlaveRead_t);
      uint32_t elmo_wl = sizeof(ELMO_SlaveWrite_t);
      uint32_t elmo_l = (elmo_rl >= elmo_wl ? elmo_rl : elmo_wl);

      uint32_t yd_rl = sizeof(YD_SlaveRead_t);
      uint32_t yd_wl = sizeof(YD_SlaveWrite_t);

      uint32_t selfd_rl = sizeof(SELFD_SlaveRead_t);
      uint32_t selfd_wl = sizeof(SELFD_SlaveWrite_t);

        // 拷贝数据到 IN 缓冲区中
      for (uint32_t i = 0; i < num_elmo_slave; i++)
      {
        memcpy(&nextIn->elmo_slave_input[i], pbyPdIn + elmo_l * i, sizeof(ELMO_SlaveRead_t));
      }
      for (uint32_t i = 0; i < num_yd_slave; i++)
      {
        memcpy(&nextIn->yd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * i, sizeof(YD_SlaveRead_t));
      }
      for (uint32_t i = 0; i < num_selfd_slave; i++)
      {
        memcpy(&nextIn->selfd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * num_yd_slave + selfd_rl * i, sizeof(SELFD_SlaveRead_t));
      }
      currentBuffersIn.store(nextIn, std::memory_order_release);
      
      {
        if (pAppContext->dwPerfMeasLevel > 0)
        {
          ecatPerfMeasAppStart(pAppContext->pvPerfMeas, PERF_myAppWorkpd);
        }
        if ((eEcatState_SAFEOP == eMasterState) || (eEcatState_OP == eMasterState))
        {
          myAppWorkpd(pAppContext);
        }
        if (pAppContext->dwPerfMeasLevel > 0)
        {
          ecatPerfMeasAppEnd(pAppContext->pvPerfMeas, PERF_myAppWorkpd);
        }
      }
    /* write output values of current cycle, by sending all cyclic frames */
    //mtx_io.lock();
    //log_buffers_out_real();
    SlaveBuffersOut *currentOut = currentBuffersOut.load(std::memory_order_acquire);
    EC_T_BYTE* pbyPdOut = ecatGetProcessImageOutputPtr();
    elmo_rl = sizeof(ELMO_SlaveRead_t);
    elmo_wl = sizeof(ELMO_SlaveWrite_t);
    elmo_l = (elmo_rl >= elmo_wl ? elmo_rl : elmo_wl);

    yd_rl = sizeof(YD_SlaveRead_t);
    yd_wl = sizeof(YD_SlaveWrite_t);
    selfd_rl = sizeof(SELFD_SlaveRead_t);
    selfd_wl = sizeof(SELFD_SlaveWrite_t);

    // 拷贝数据到 OUT 缓冲区中
    for (uint32_t i = 0; i < num_elmo_slave; i++)
    {
      memcpy(pbyPdOut + elmo_l * i, &currentOut->elmo_slave_output[i], sizeof(ELMO_SlaveWrite_t));
    }
    for (uint32_t i = 0; i < num_yd_slave; i++)
    {
      memcpy(pbyPdOut + elmo_l * num_elmo_slave + yd_wl * i, &currentOut->yd_slave_output[i], sizeof(YD_SlaveWrite_t));
      if (hardware_zero_pending.load(std::memory_order_acquire)) {
        for (const auto ec_id : startup_angle_check_ids) {
          if (ec_id > 0 && ec_id <= num_motor_slave && g_motor_id[ec_id - 1].driver_type == YD &&
              g_motor_id[ec_id - 1].pdo_id == i) {
            const uint16_t control_word = hardware_zero_control_word.load(std::memory_order_acquire);
            std::memcpy(pbyPdOut + elmo_l * num_elmo_slave + yd_wl * i +
                offsetof(YD_SlaveWrite_t, control_word), &control_word, sizeof(control_word));
          }
        }
      }
    }
    for (uint32_t i = 0; i < num_selfd_slave; i++)
    {
      memcpy(pbyPdOut + elmo_l * num_elmo_slave + yd_wl * num_yd_slave + selfd_wl * i, &currentOut->selfd_slave_output[i], sizeof(SELFD_SlaveWrite_t));
      if (hardware_zero_pending.load(std::memory_order_acquire)) {
        for (const auto ec_id : startup_angle_check_ids) {
          if (ec_id > 0 && ec_id <= num_motor_slave && g_motor_id[ec_id - 1].driver_type == LEJU &&
              g_motor_id[ec_id - 1].pdo_id == i) {
            const uint16_t control_word = hardware_zero_control_word.load(std::memory_order_acquire);
            std::memcpy(pbyPdOut + elmo_l * num_elmo_slave + yd_wl * num_yd_slave + selfd_wl * i +
                offsetof(SELFD_SlaveWrite_t, control_word), &control_word, sizeof(control_word));
          }
        }
      }
    }
    dwRes = ecatExecJob(eUsrJob_SendAllCycFrames, &oJobParms);
    //mtx_io.unlock();
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes && EC_E_LINK_DISCONNECTED != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ecatExecJob( eUsrJob_SendAllCycFrames,    EC_NULL ): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }

    /* remove this code when using licensed version */
    if (EC_E_EVAL_EXPIRED == dwRes)
    {
      bRun = EC_FALSE;
    }

    /* execute some administrative jobs. No bus traffic is performed by this function */
    dwRes = ecatExecJob(eUsrJob_MasterTimer, EC_NULL);
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ecatExecJob(eUsrJob_MasterTimer, EC_NULL): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }

    /* send queued acyclic EtherCAT frames */
    //mtx_io.lock();
    dwRes = ecatExecJob(eUsrJob_SendAcycFrames, EC_NULL);
    //mtx_io.unlock();
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes && EC_E_LINK_DISCONNECTED != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ecatExecJob(eUsrJob_SendAcycFrames, EC_NULL): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }
    /* stop Task (required for enhanced performance measurement) */
    oTaskJobParms.StopTask.dwTaskId = 0;
    dwRes = ecatExecJob(eUsrJob_StopTask, &oTaskJobParms);
    if (EC_E_NOERROR != dwRes && EC_E_INVALIDSTATE != dwRes && EC_E_LINK_DISCONNECTED != dwRes)
    {
      EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: ecatExecJob(eUsrJob_StopTask): %s (0x%lx)\n", ecatGetText(dwRes), dwRes));
    }
#if !(defined NO_OS)
  } while (!pAppContext->bJobTaskShutdown);

  pAppContext->bJobTaskRunning = EC_FALSE;
#else
    /* in case of NO_OS the job task function is called cyclically within the timer ISR */
  } while (EC_FALSE);
  pAppContext->bJobTaskRunning = !pAppContext->bJobTaskShutdown;
#endif

  return;
}

/********************************************************************************/
/** \brief  Handler for master notifications
 *
 * \return  Status value.
 */
static EC_T_DWORD EcMasterNotifyCallback(
    EC_T_DWORD dwCode,       /**< [in]   Notification code */
    EC_T_NOTIFYPARMS *pParms /**< [in]   Notification parameters */
)
{
  EC_T_DWORD dwRetVal = EC_E_NOERROR;
  CEmNotification *pNotificationHandler = EC_NULL;

  if ((EC_NULL == pParms) || (EC_NULL == pParms->pCallerData))
  {
    dwRetVal = EC_E_INVALIDPARM;
    goto Exit;
  }

  pNotificationHandler = ((T_EC_DEMO_APP_CONTEXT *)pParms->pCallerData)->pNotificationHandler;

  if ((dwCode >= EC_NOTIFY_APP) && (dwCode <= EC_NOTIFY_APP + EC_NOTIFY_APP_MAX_CODE))
  {
    /* notification for application */
    dwRetVal = myAppNotify(dwCode - EC_NOTIFY_APP, pParms);
  }
  else
  {
    /* default notification handler */
    dwRetVal = pNotificationHandler->ecatNotify(dwCode, pParms);
  }

Exit:
  return dwRetVal;
}

/********************************************************************************/
/** \brief  RAS notification handler
 *
 * \return EC_E_NOERROR or error code
 */
#ifdef INCLUDE_RAS_SERVER
static EC_T_DWORD RasNotifyCallback(
    EC_T_DWORD dwCode,
    EC_T_NOTIFYPARMS *pParms)
{
  EC_T_DWORD dwRetVal = EC_E_NOERROR;
  CEmNotification *pNotificationHandler = EC_NULL;

  if ((EC_NULL == pParms) || (EC_NULL == pParms->pCallerData))
  {
    dwRetVal = EC_E_INVALIDPARM;
    goto Exit;
  }

  pNotificationHandler = (CEmNotification *)pParms->pCallerData;
  dwRetVal = pNotificationHandler->emRasNotify(dwCode, pParms);

Exit:
  return dwRetVal;
}
#endif

/*-MYAPP---------------------------------------------------------------------*/

/***************************************************************************************************/
/**
\brief  Initialize Application

\return EC_E_NOERROR on success, error code otherwise.
*/

std::string getHomePath()
{
  uid_t uid;
  char *sudoUser = getenv("SUDO_USER");

  if (sudoUser != NULL)
  {
    struct passwd *pw = getpwnam(sudoUser);
    if (pw)
    {
      return std::string(pw->pw_dir);
    }
  }
  else
  {
    uid = getuid();
    struct passwd *pw = getpwuid(uid);
    if (pw)
    {
      return std::string(pw->pw_dir);
    }
  }
  return "";
}

std::string getOffsetFilePath()
{
  std::string homePath = getHomePath();
  if (!homePath.empty())
  {
    return homePath + "/.config/lejuconfig/offset.csv";
  }
  return "";
}


// 获取文件权限
mode_t getFilePermissions(const std::string& file_path) {
    struct stat file_stats;
    if (stat(file_path.c_str(), &file_stats) == 0) {
        return file_stats.st_mode;
    }
    return 0; // 如果获取权限失败，返回0
}

// 设置文件权限
void setFilePermissions(const std::string& file_path, mode_t permissions) {
    chmod(file_path.c_str(), permissions);
}


bool saveOffset()
{
    std::string file_path = getOffsetFilePath();
    std::string backup_path = file_path + ".bak";

    // 先备份文件
    std::ifstream src(file_path, std::ios::binary);
    std::ofstream dst(backup_path, std::ios::binary);
    
    if (src.is_open())
    {
        dst << src.rdbuf();
        src.close();
        dst.close();

        // 获取原文件权限并应用到备份文件
        mode_t original_permissions = getFilePermissions(file_path);
        setFilePermissions(backup_path, original_permissions);
    }
    else
    {
        std::cerr << "[ECmaster]: No existing file to backup: " << file_path << std::endl;
    }

    std::ofstream ofs(file_path);
    
    // 检查文件是否成功打开
    if (!ofs.is_open())
    {
        std::cerr << "[ECmaster]: Failed to open the file for writing: " << file_path << std::endl;
        mtx_io.unlock(); // 解锁互斥量
        return false;
    }

    // 写入数据，每行一个数据
    for (uint32_t i = 0; i < NUM_SLAVE_MAX; i++)
    {
        ofs << pos_offset[i] << std::endl;
    }

    ofs.close(); // 关闭文件
    return true;
}
bool loadOffset()
{
  std::vector<std::vector<double_t>> offset;
  std::string offset_file = getOffsetFilePath();
  if (offset_file.empty())
  {
    std::cerr << "[ECmaster]: Failed to get offset file path!\n" << offset_file << std::endl;
    return false;
  }
  if (!csvRead(offset_file.c_str(), false, offset))
  {
    std::cerr << "[ECmaster]: Failed to load offset file!\n" << offset_file << std::endl;
    return false;
  }
  uint32_t num_onelen_item = 1;
  uint32_t i, j;
  for (i = 0; i < offset.size(); i++)
  {
    for (j = 0; j < num_onelen_item; j++)
    {
      if (i * num_onelen_item + j < NUM_SLAVE_MAX)
      {
        mtx_io.lock();
        pos_offset[i * num_onelen_item + j] = offset[i][j];
        mtx_io.unlock();
      }
    }
  }
  return true;
}
static EC_T_DWORD myAppInit(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  // 初始化电机模式状态
  for (int i = 0; i < NUM_SLAVE_MAX; i++) {
    currentMode[i].store(MODE_NONE);
  }
  EC_UNREFPARM(pAppContext);

  EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "Enter my app Init\n"));

#ifdef ERROR_FIX
  EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "电机错误已启动!请在cmakefile 中开关此宏\n"));
#endif
  loadOffset();
  
  // 初始化 motorStatusChangeRequest 数组
  for (int i = 0; i < NUM_SLAVE_MAX; i++) {
    motorStatusChangeRequest[i].store(false);
  }

  return EC_E_NOERROR;
}

/***************************************************************************************************/
/**
\brief  Initialize Slave Instance.

Find slave parameters.
\return EC_E_NOERROR on success, error code otherwise.
*/
static EC_T_DWORD myAppPrepare(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  EC_T_DWORD dwRes = EC_E_NOERROR;
  T_MY_APP_DESC *pMyAppDesc = pAppContext->pMyAppDesc;
  EC_T_CFG_SLAVE_INFO oCfgSlaveInfo;
  OsMemset(&oCfgSlaveInfo, 0, sizeof(EC_T_CFG_SLAVE_INFO));

  // 根据参商id查找 设备, 并统计数目
  EC_T_DWORD dwSlaveIdx = 0;
  EC_T_DWORD dwNumConfiguredSlaves = emGetNumConfiguredSlaves(pAppContext->dwInstanceId);
  num_slave = dwNumConfiguredSlaves;//总的从站数目

  //初始化从站计数器
  num_elmo_slave = 0;
  num_yd_slave = 0; 
  num_selfd_slave = 0;

  uint8_t motor_count = 0;

  //识别从站并将个数统计到各自的num_slave
  for(dwSlaveIdx = 0; dwSlaveIdx < dwNumConfiguredSlaves; dwSlaveIdx++)
  {
     EC_T_WORD wAutoIncAddress = (EC_T_WORD)(0 - dwSlaveIdx);

    /* get config slave information */
#if (defined INCLUDE_EC_MASTER) || (defined INCLUDE_EC_MONITOR) 
    dwRes = emGetCfgSlaveInfo(pAppContext->dwInstanceId, EC_FALSE, wAutoIncAddress, &oCfgSlaveInfo);
#elif (defined INCLUDE_EC_SIMULATOR)
    dwRes = esGetCfgSlaveInfo(pAppContext->dwInstanceId, EC_FALSE, wAutoIncAddress, &oCfgSlaveInfo);
#endif
  //根据不同的厂商的id统计从站数目 （Vendor 厂商ID）
    if(oCfgSlaveInfo.dwVendorId == YD_VENDOR_ID)
    {
      g_motor_id[motor_count].physical_id = motor_count;
      g_motor_id[motor_count].slave_id = dwSlaveIdx+1;
      g_motor_id[motor_count].logical_id = physicalToLogical(motor_count);
      g_motor_id[motor_count].pdo_id = num_yd_slave;
      g_motor_id[motor_count].driver_type = YD;
      num_yd_slave++;
      motor_count++;
      // printf("num_yd_slave = %d\n",num_yd_slave);   
    }
    else if(oCfgSlaveInfo.dwVendorId == ELMO_VENDOR_ID)
    {      
      g_motor_id[motor_count].physical_id = motor_count;
      g_motor_id[motor_count].slave_id = dwSlaveIdx+1;
      g_motor_id[motor_count].logical_id = physicalToLogical(motor_count);
      g_motor_id[motor_count].pdo_id = num_elmo_slave;
      g_motor_id[motor_count].driver_type = ELMO;
      num_elmo_slave++;
      motor_count++;
      // printf("num_elmo_slave = %d\n",num_elmo_slave);
    }
    else if(oCfgSlaveInfo.dwVendorId == SELFD_VENDOR_ID || oCfgSlaveInfo.dwVendorId == SELFD_VENDOR_ID_LEGACY)
    {      
      g_motor_id[motor_count].physical_id = motor_count;
      g_motor_id[motor_count].slave_id = dwSlaveIdx+1;
      g_motor_id[motor_count].logical_id = physicalToLogical(motor_count);
      g_motor_id[motor_count].pdo_id = num_selfd_slave;
      g_motor_id[motor_count].driver_type = LEJU;
      num_selfd_slave++;
      motor_count++;
      // printf("num_selfd_slave = %d\n",num_selfd_slave);
    }
    // if(oCfgSlaveInfo.dwVendorId == YD_VENDOR_ID || 
    //    oCfgSlaveInfo.dwVendorId == ELMO_VENDOR_ID || 
    //    oCfgSlaveInfo.dwVendorId == SELFD_VENDOR_ID)
    // {
    //   printf("========== dwSlaveIdx:%d ==========\r\n",dwSlaveIdx);
    //   printf("[ECmaster]: g_motor_id[%d].slave_id = %d \r\n", motor_count-1,g_motor_id[motor_count-1].slave_id);
    //   printf("[ECmaster]: g_motor_id[%d].logical_id = %d \r\n", motor_count-1,g_motor_id[motor_count-1].logical_id);
    //   printf("[ECmaster]: g_motor_id[%d].pdo_id = %d \r\n", motor_count-1,g_motor_id[motor_count-1].pdo_id);
    //   printf("[ECmaster]: g_motor_id[%d].driver_type = %d \r\n", motor_count-1,g_motor_id[motor_count-1].driver_type);
    //   printf("[ECmaster]: g_motor_id[%d].physical_id = %d \r\n", motor_count-1,g_motor_id[motor_count-1].physical_id);
    // }
  }
  
  num_motor_slave = motor_count;
  printf("[ECmaster]: 开始按logical_id排序g_motor_id数组，共%d个电机:\n", motor_count);
  
  // 使用插入排序按logical_id排序
  for (uint32_t i = 1; i < motor_count; i++) {
    MotorId_t key = g_motor_id[i];
    uint32_t j = i;
    
    while (j > 0 && g_motor_id[j - 1].logical_id > key.logical_id) {
      g_motor_id[j] = g_motor_id[j - 1];
      j--;
    }
    g_motor_id[j] = key;
  }
  
  // for (uint32_t i = 0; i < motor_count; i++) {
  //   printf("[ECmaster]: g_motor_id[%d] -> slave_id=%d, logical_id=%d, pdo_id=%d, driver_type=%d, physical_id=%d\n", 
  //          i, g_motor_id[i].slave_id, g_motor_id[i].logical_id, g_motor_id[i].pdo_id, g_motor_id[i].driver_type, g_motor_id[i].physical_id);
  // }
  
  std::cout << "[ECmaster]: num_elmo_slave = " << num_elmo_slave << std::endl;
  std::cout << "[ECmaster]: num_yd_slave = " << num_yd_slave << std::endl;
  std::cout << "[ECmaster]: num_selfd_slave = " << num_selfd_slave << std::endl;

  // 获取 收发 image
  EC_T_BYTE *pbyPdIn = ecatGetProcessImageInputPtr();
  EC_T_BYTE *pbyPdOut = ecatGetProcessImageOutputPtr();
  
  uint32_t elmo_rl = sizeof(ELMO_SlaveRead_t);
  uint32_t elmo_wl = sizeof(ELMO_SlaveWrite_t);
  uint32_t elmo_l = elmo_rl >= elmo_wl ? elmo_rl : elmo_wl; // ELMO的需要对齐 ENI BitOffs
  
  uint32_t yd_rl = sizeof(YD_SlaveRead_t);
  uint32_t yd_wl = sizeof(YD_SlaveWrite_t);

  uint32_t selfd_rl = sizeof(SELFD_SlaveRead_t);
  uint32_t selfd_wl = sizeof(SELFD_SlaveWrite_t);

  // 分配内存给buffersA和buffersB
  buffersAIn.elmo_slave_input = (ELMO_SlaveRead_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveRead_t));
  buffersAIn.yd_slave_input = (YD_SlaveRead_t *)malloc(num_yd_slave * sizeof(YD_SlaveRead_t));
  buffersAIn.selfd_slave_input = (SELFD_SlaveRead_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveRead_t));
  buffersBIn.elmo_slave_input = (ELMO_SlaveRead_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveRead_t));
  buffersBIn.yd_slave_input = (YD_SlaveRead_t *)malloc(num_yd_slave * sizeof(YD_SlaveRead_t));
  buffersBIn.selfd_slave_input = (SELFD_SlaveRead_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveRead_t));
  

  buffersAOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersAOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersAOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));
  buffersBOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersBOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersBOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

  buffersCOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersCOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersCOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

  buffersDOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersDOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersDOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));


  buffersEOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersEOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersEOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

  buffersFOut.elmo_slave_output = (ELMO_SlaveWrite_t *)malloc(num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  buffersFOut.yd_slave_output = (YD_SlaveWrite_t *)malloc(num_yd_slave * sizeof(YD_SlaveWrite_t));
  buffersFOut.selfd_slave_output = (SELFD_SlaveWrite_t *)malloc(num_selfd_slave * sizeof(SELFD_SlaveWrite_t));



  // 清空初始数据
  memset(buffersAIn.elmo_slave_input, 0, num_elmo_slave * sizeof(ELMO_SlaveRead_t));
  memset(buffersAIn.yd_slave_input, 0, num_yd_slave * sizeof(YD_SlaveRead_t));
  memset(buffersAIn.selfd_slave_input, 0, num_selfd_slave * sizeof(SELFD_SlaveRead_t));
  memset(buffersBIn.elmo_slave_input, 0, num_elmo_slave * sizeof(ELMO_SlaveRead_t));
  memset(buffersBIn.yd_slave_input, 0, num_yd_slave * sizeof(YD_SlaveRead_t));
  memset(buffersBIn.selfd_slave_input, 0, num_selfd_slave * sizeof(SELFD_SlaveRead_t));

  memset(buffersAOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersAOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersAOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));
  memset(buffersBOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersBOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersBOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

  // Clear initial data
  memset(buffersCOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersCOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersCOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));
  memset(buffersDOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersDOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersDOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

    // Clear initial data
  memset(buffersEOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersEOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersEOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));
  memset(buffersFOut.elmo_slave_output, 0, num_elmo_slave * sizeof(ELMO_SlaveWrite_t));
  memset(buffersFOut.yd_slave_output, 0, num_yd_slave * sizeof(YD_SlaveWrite_t));
  memset(buffersFOut.selfd_slave_output, 0, num_selfd_slave * sizeof(SELFD_SlaveWrite_t));

  // 拷贝数据到 IN 缓冲区中
  for (uint32_t i = 0; i < num_elmo_slave; i++)
  {
    memcpy(&buffersAIn.elmo_slave_input[i], pbyPdIn + elmo_l * i, sizeof(ELMO_SlaveRead_t));
    memcpy(&buffersBIn.elmo_slave_input[i], pbyPdIn + elmo_l * i, sizeof(ELMO_SlaveRead_t));
  }

  for (uint32_t i = 0; i < num_yd_slave; i++)
  {
    memcpy(&buffersAIn.yd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * i, sizeof(YD_SlaveRead_t));
    memcpy(&buffersBIn.yd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * i, sizeof(YD_SlaveRead_t));
  }

  for (uint32_t i = 0; i < num_selfd_slave; i++)
  {
    memcpy(&buffersAIn.selfd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * num_yd_slave + selfd_rl * i, sizeof(SELFD_SlaveRead_t));
    memcpy(&buffersBIn.selfd_slave_input[i], pbyPdIn + elmo_l * num_elmo_slave + yd_rl * num_yd_slave + selfd_rl * i, sizeof(SELFD_SlaveRead_t));
  }
  // 初始化原子指针指向buffersA或buffersB中的一个，假设指向A作为初始可读数据
  currentBuffersIn.store(&buffersAIn, std::memory_order_release);
  currentBuffersOut.store(&buffersAOut, std::memory_order_release);
  currentPositionBuffersOut.store(&buffersCOut, std::memory_order_release);
  currentTorqueBuffersOut.store(&buffersEOut, std::memory_order_release);


  memset(motorStatusMapA, 0, sizeof(motorStatusMapA));
  memset(motorStatusMapB, 0, sizeof(motorStatusMapB));
  currentMotorStatusMap.store(motorStatusMapA, std::memory_order_release);
  // 初始化状态更改请求标志数组
  for (int i = 0; i < NUM_SLAVE_MAX; i++)
  {
    motorStatusChangeRequest[i].store(false, std::memory_order_release);
  }

  // 初始化 torque_feedback_target 双缓冲区
  memset(torque_feedback_targetA, 0, sizeof(torque_feedback_targetA));
  memset(torque_feedback_targetB, 0, sizeof(torque_feedback_targetB));
  currentTorqueFeedback.store(torque_feedback_targetA, std::memory_order_release);

  if (pAppContext->AppParms.bFlash)
  {
    EC_T_WORD wFlashSlaveAddr = pAppContext->AppParms.wFlashSlaveAddr;

    /* check if slave address is provided */
    if (wFlashSlaveAddr != INVALID_FIXED_ADDR)
    {
      /* get slave's process data offset and some other infos */
      dwRes = ecatGetCfgSlaveInfo(EC_TRUE, wFlashSlaveAddr, &oCfgSlaveInfo);
      if (dwRes != EC_E_NOERROR)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: myAppPrepare: ecatGetCfgSlaveInfo() returns with error=0x%x, slave address=%d\n", dwRes, wFlashSlaveAddr));
        goto Exit;
      }

      if (oCfgSlaveInfo.dwPdSizeOut != 0)
      {
        pMyAppDesc->dwFlashPdBitSize = oCfgSlaveInfo.dwPdSizeOut;
        pMyAppDesc->dwFlashPdBitOffs = oCfgSlaveInfo.dwPdOffsOut;
      }
      else
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: myAppPrepare: Slave address=%d has no outputs, therefore flashing not possible\n", wFlashSlaveAddr));
      }
    }
    else
    {
      /* get complete process data output size */
      EC_T_MEMREQ_DESC oPdMemorySize;
      OsMemset(&oPdMemorySize, 0, sizeof(EC_T_MEMREQ_DESC));

      dwRes = ecatIoCtl(EC_IOCTL_GET_PDMEMORYSIZE, EC_NULL, 0, &oPdMemorySize, sizeof(EC_T_MEMREQ_DESC), EC_NULL);
      if (dwRes != EC_E_NOERROR)
      {
        EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "ERROR: myAppPrepare: ecatIoControl(EC_IOCTL_GET_PDMEMORYSIZE) returns with error=0x%x\n", dwRes));
        goto Exit;
      }
      pMyAppDesc->dwFlashPdBitSize = oPdMemorySize.dwPDOutSize * 8;
    }
    if (pMyAppDesc->dwFlashPdBitSize > 0)
    {
      pMyAppDesc->dwFlashInterval = 20000; /* flash every 20 msec */
      pMyAppDesc->dwFlashBufSize = BIT2BYTE(pMyAppDesc->dwFlashPdBitSize);
      pMyAppDesc->pbyFlashBuf = (EC_T_BYTE *)OsMalloc(pMyAppDesc->dwFlashBufSize);
      OsMemset(pMyAppDesc->pbyFlashBuf, 0, pMyAppDesc->dwFlashBufSize);
    }
  }

  EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "App prepare down!\n"));

Exit:
  return EC_E_NOERROR;
}

/***************************************************************************************************/
/**
\brief  Setup slave parameters (normally done in PREOP state)

  - SDO up- and Downloads
  - Read Object Dictionary

\return EC_E_NOERROR on success, error code otherwise.
*/
static EC_T_DWORD myAppSetup(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  EC_UNREFPARM(pAppContext);

  motorGetConfig(pAppContext);

  EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "App setup down!\n"));

  return EC_E_NOERROR;
}

/***************************************************************************************************/
/**
\brief  demo application working process data function.

  This function is called in every cycle after the the master stack is started.

*/
static EC_T_DWORD myAppWorkpd(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  T_MY_APP_DESC *pMyAppDesc = pAppContext->pMyAppDesc;
  EC_T_BYTE *pbyPdOut = ecatGetProcessImageOutputPtr();
  SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
  //SlaveBuffersIn *nextIn = (currentIn == &buffersAIn) ? &buffersBIn : &buffersAIn;
  SlaveBuffersOut *currentOut = currentBuffersOut.load(std::memory_order_acquire);
  TorqueFeedbackTarget_t* currentTorqueFeedbackPtr = currentTorqueFeedback.load(std::memory_order_acquire);
  
  struct timespec t0;
  static double prev_v[NUM_SLAVE_MAX] = {0};
  double v[NUM_SLAVE_MAX] = {0};
  double vd[NUM_SLAVE_MAX] = {0};

  MotorParam_t motorData[NUM_SLAVE_MAX];
  // ****************** add pos vel feedback to torque ************************
  std::vector<double> real_tau;
  // std::vector<double> real_mode;
  real_tau.resize(num_motor_slave);
  // real_mode.resize(num_motor_slave);
  //mtx_io.lock();
  SlaveBuffersOut *currentPositionOut = currentPositionBuffersOut.load(std::memory_order_acquire);
  SlaveBuffersOut *currentTorqueOut = currentTorqueBuffersOut.load(std::memory_order_acquire);
  if (motor_enabled)
  {
    for (uint32_t i = 0; i < num_motor_slave; i++)
    {
      // real_mode[i] =yd_slave_output[yd_number]->mode_of_opration;
      int mode = currentMode[i].load(std::memory_order_acquire);

      if (g_motor_id[i].driver_type == ELMO)
      {
        if (mode == MODE_CST && currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CST) {
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].target_torque = currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].target_torque;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].torque_offset = currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].torque_offset;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].max_torque = currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].max_torque;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].control_word = currentTorqueOut->elmo_slave_output[g_motor_id[i].pdo_id].control_word;
          ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
          double current_position = currentIn->elmo_slave_input[g_motor_id[i].pdo_id].position_actual_value * (360.0 / encoder_range[i]);
          double current_velocity = currentIn->elmo_slave_input[g_motor_id[i].pdo_id].velocity_actual_value * (360.0 / encoder_range[i]);
          TorqueFeedbackTarget_t &target = currentTorqueFeedbackPtr[i];

          uint16_t max_torque = currentOut->elmo_slave_output[g_motor_id[i].pdo_id].max_torque;
          int16_t target_tau = (target.target_torque + (target.target_position - current_position) * TO_RADIAN * target.kp + (target.target_velocity - current_velocity) * TO_RADIAN * target.kd) * (1000.0 / rated_current[i]) * 1000;
          int32_t max_torque_32 = static_cast<int32_t>(max_torque);
          int32_t target_tau_32 = static_cast<int32_t>(target_tau);
          if (target_tau_32 > max_torque_32)
          {
            target_tau = static_cast<int16_t>(max_torque);
          }
          else if (target_tau_32 < -max_torque_32)
          {
            target_tau = static_cast<int16_t>(-max_torque);
          }
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].target_torque = target_tau;
        }
        else if (mode == MODE_CSP && currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CSP) {
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].target_position = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].target_position;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].position_offset = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].position_offset;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].velocit_offset = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].velocit_offset;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].torque_offset = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].torque_offset;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].max_torque = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].max_torque;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->elmo_slave_output[g_motor_id[i].pdo_id].control_word = currentPositionOut->elmo_slave_output[g_motor_id[i].pdo_id].control_word;
        }

        real_tau[i] = currentOut->elmo_slave_output[g_motor_id[i].pdo_id].target_torque;
      }
      else if (g_motor_id[i].driver_type == YD)
      {
        if (mode == MODE_CST && currentTorqueOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CST) {
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].target_torque = currentTorqueOut->yd_slave_output[g_motor_id[i].pdo_id].target_torque;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].torque_offset = currentTorqueOut->yd_slave_output[g_motor_id[i].pdo_id].torque_offset;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentTorqueOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].control_word = currentTorqueOut->yd_slave_output[g_motor_id[i].pdo_id].control_word;
          /////////////////////////////////////////////////////////////////////////////////////////////////
          double current_position = currentIn->yd_slave_input[g_motor_id[i].pdo_id].position_actual_value * (360.0 / encoder_range[i]);
          double current_velocity = currentIn->yd_slave_input[g_motor_id[i].pdo_id].velocity_actual_value * (360.0 / encoder_range[i]);
          TorqueFeedbackTarget_t &target = currentTorqueFeedbackPtr[i];

          int16_t target_tau = (target.target_torque + (target.target_position - current_position) * TO_RADIAN * target.kp + (target.target_velocity - current_velocity) * TO_RADIAN * target.kd) * (1000.0 / rated_current[i]) * 1000;

          currentOut->yd_slave_output[g_motor_id[i].pdo_id].target_torque = target_tau / 1.414;
        }
        else if (mode == MODE_CSP && currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CSP) {
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].target_position = currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].target_position;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].velocity_offset = currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].velocity_offset;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].torque_offset = currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].torque_offset;

          currentOut->yd_slave_output[g_motor_id[i].pdo_id].position_kp =
              currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id]
                  .position_kp;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].velocity_kp =
              currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id]
                  .velocity_kp;

          currentOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->yd_slave_output[g_motor_id[i].pdo_id].control_word = currentPositionOut->yd_slave_output[g_motor_id[i].pdo_id].control_word;
        }

        real_tau[i] = currentOut->yd_slave_output[g_motor_id[i].pdo_id].target_torque;
      }
      else if (g_motor_id[i].driver_type == LEJU)
      {
        if (mode == MODE_CST && currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CST)
        {
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].target_torque = currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].target_torque;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].torque_offset = currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].torque_offset;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].max_torque = currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].max_torque;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].control_word = currentTorqueOut->selfd_slave_output[g_motor_id[i].pdo_id].control_word;
          ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
          double current_position = currentIn->selfd_slave_input[g_motor_id[i].pdo_id].position_actual_value * (360.0 / encoder_range[i]);
          double current_velocity = currentIn->selfd_slave_input[g_motor_id[i].pdo_id].velocity_actual_value * (360.0 / encoder_range[i]);
          TorqueFeedbackTarget_t &target = currentTorqueFeedbackPtr[i];

          uint16_t max_torque = currentOut->selfd_slave_output[g_motor_id[i].pdo_id].max_torque;
          int16_t target_tau = (target.target_torque + (target.target_position - current_position) * TO_RADIAN * target.kp + (target.target_velocity - current_velocity) * TO_RADIAN * target.kd) * (1000.0 / rated_current[i]) * 1000;
          int32_t max_torque_32 = static_cast<int32_t>(max_torque);
          int32_t target_tau_32 = static_cast<int32_t>(target_tau);
          if (target_tau_32 > max_torque_32)
          {
            target_tau = static_cast<int16_t>(max_torque);
          }
          else if (target_tau_32 < -max_torque_32)
          {
            target_tau = static_cast<int16_t>(-max_torque);
          }
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].target_torque = target_tau;
        }
        else if (mode == MODE_CSP && currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration == MODE_CSP)
        {
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].target_position = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].target_position;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].position_offset = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].position_offset;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].velocity_offset = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].velocity_offset;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].torque_offset = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].torque_offset;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].max_torque = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].max_torque;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].position_kp =
              currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].position_kp;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].velocity_kp =
              currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].velocity_kp;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].mode_of_opration;
          currentOut->selfd_slave_output[g_motor_id[i].pdo_id].control_word = currentPositionOut->selfd_slave_output[g_motor_id[i].pdo_id].control_word;
        }

        real_tau[i] = currentOut->selfd_slave_output[g_motor_id[i].pdo_id].target_torque;
      }
      else
      {
        real_tau[i] = -1;
      }
    }
  }
    // mtx_io.unlock();
    //  log_vector("/sensor_data/joint_data/real_tau",real_tau);
    //  log_vector("/sensor_data/joint_data/real_mode",real_mode);
    if (motor_enabled)
    {
      // if (restartMotorFlag == false)
      {
        // 获取当前 motorStatusMap 缓冲区指针
        uint8_t *currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
        // 确定下一个motorStatusMap缓冲区
        uint8_t *nextMotorStatus = (currentMotorStatus == motorStatusMapA) ? motorStatusMapB : motorStatusMapA;
        uint8_t yd_number_status = 0, elmo_number_status = 0, selfd_number_status = 0;
        for (uint8_t i = 0; i < num_motor_slave; i++)
        {
          // if motor status_word is fault
          // mtx_io.lock();

          bool isFault;
          if (g_motor_id[i].driver_type == ELMO)
          {
            isFault = currentIn->elmo_slave_input[g_motor_id[i].pdo_id].status_word & 1 << 3;
            elmo_number_status++;
          }
          else if (g_motor_id[i].driver_type == YD)
          {
            isFault = currentIn->yd_slave_input[g_motor_id[i].pdo_id].status_word & 1 << 3;
            yd_number_status++;
          }
          else if (g_motor_id[i].driver_type == LEJU)
          {
            isFault = currentIn->selfd_slave_input[g_motor_id[i].pdo_id].status_word & 1 << 3;
            selfd_number_status++;
          }
          // mtx_io.unlock();

          // 处理来自 myAppDiagnosis状态更改请求
          if (motorStatusChangeRequest[i].load(std::memory_order_acquire))
          {
            if (currentMotorStatus[i] == MOTOR_STATUS_ERROR)
            {
              nextMotorStatus[i] = MOTOR_STATUS_REINIT;
              motorStatusChangeRequest[i].store(false, std::memory_order_release);
            }
          }
          
          // 硬件故障检测和状态转换
          if (isFault && currentMotorStatus[i] == MOTOR_STATUS_NO_ERROR)
          {
            EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Motor %d (Joint %d) is fault!\n", g_motor_id[i].physical_id + 1, g_motor_id[i].logical_id + 1));
            restartMotorFlag = true;
            nextMotorStatus[i] = MOTOR_STATUS_ERROR;
          }
          else if (!isFault && currentMotorStatus[i] != MOTOR_STATUS_NO_ERROR)
          {
            EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Motor %d (Joint %d) has been fixed!\n", g_motor_id[i].physical_id + 1, g_motor_id[i].logical_id +1 ));
            nextMotorStatus[i] = MOTOR_STATUS_NO_ERROR;
          }
          else
          {
            // 保持当前状态
            nextMotorStatus[i] = currentMotorStatus[i];
          }
        }
        // 在这里切换 currentMotorStatusMap 指针，让 nextMotorStatus 成为新生效的数据
        currentMotorStatusMap.store(nextMotorStatus, std::memory_order_release);
      }
      // mtx_j.lock();
      for (uint32_t i = 0; i < num_motor_slave; i++)
      {
        prev_v[i] = v[i];
      }
      motorGetData(ids, driver_type, num_motor_slave, motorData);
      for (uint32_t i = 0; i < num_motor_slave; i++)
      {
        v[i] = motorData[i].velocity;
        vd[i] = (v[i] - prev_v[i]) / (pAppContext->AppParms.dwBusCycleTimeUsec / 1e6);
        motorAcceleration[i] = vd[i];
      }
      // mtx_j.unlock();
    }
    // log_buffers_in();
    // log_buffers_out();
  /* demo code flashing */
  if (pMyAppDesc->dwFlashPdBitSize != 0)
  {
    pMyAppDesc->dwFlashTimer += pAppContext->AppParms.dwBusCycleTimeUsec;
    if (pMyAppDesc->dwFlashTimer >= pMyAppDesc->dwFlashInterval)
    {
      pMyAppDesc->dwFlashTimer = 0;

      /* flash with pattern */
      pMyAppDesc->byFlashVal++;
      OsMemset(pMyAppDesc->pbyFlashBuf, pMyAppDesc->byFlashVal, pMyAppDesc->dwFlashBufSize);

      /* update PdOut */
      EC_COPYBITS(pbyPdOut, pMyAppDesc->dwFlashPdBitOffs, pMyAppDesc->pbyFlashBuf, 0, pMyAppDesc->dwFlashPdBitSize);
    }
  }
  return EC_E_NOERROR;
}

/***************************************************************************************************/
/**
\brief  demo application doing some diagnostic tasks

  This function is called in sometimes from the main demo task
*/
static EC_T_DWORD myAppDiagnosis(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  EC_UNREFPARM(pAppContext);

  if (ecMasterExit)
  {
    motor_enabled = false;
  }

  // if (restartMotorFlag)
  {
    SlaveBuffersIn *currentIn = currentBuffersIn.load(std::memory_order_acquire);
    bool has_error = false;
    std::vector<double> error_code_vec;
    // 获取当前 motorStatusMap 缓冲区
    uint8_t* currentMotorStatus = currentMotorStatusMap.load(std::memory_order_acquire);
    for (uint8_t i = 0; i < num_motor_slave; i++)
    {
      if (currentMotorStatus[i] == MOTOR_STATUS_ERROR)
      {
        has_error = true;
        if(g_motor_id[i].driver_type == ELMO)
        {
          motorErrorCodeMap[i] = currentIn->elmo_slave_input[g_motor_id[i].pdo_id].error_code;
        }
        else if(g_motor_id[i].driver_type == YD)
        {
          motorErrorCodeMap[i] = currentIn->yd_slave_input[g_motor_id[i].pdo_id].error_code;
        }
        else if(g_motor_id[i].driver_type == LEJU)
        {
          motorErrorCodeMap[i] = currentIn->selfd_slave_input[g_motor_id[i].pdo_id].error_code;
        }
        // 错误的同时不一定会读到错误码
        if (motorErrorCodeMap[i])
        {
          if (std::clock() - last_restart_time[i] < 3e+5)
          {
            continue;
          }
          last_restart_time[i] = std::clock();
          // currentMotorStatus[i] = MOTOR_STATUS_REINIT;
          // 请求状态更改到 REINIT (不直接修改缓冲区)
          motorStatusChangeRequest[i].store(true, std::memory_order_release);
// #ifdef ERROR_FIX // 是否需要修复错误
//           std::thread restartThread(fixEmergencyRequest, ids[i], motorErrorCodeMap[i]);
//           restartThread.detach();
//           EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Motor %d fix error %x!\n", ids[i], motorErrorCodeMap[i]));
// #else
          restartMotorFlag = false;
          int errorCode = motorErrorCodeMap[i];
          if(g_motor_id[i].driver_type == ELMO)
          {
            if (errorCode == SENSOR_FEEDBACK_ERROR)
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 传感器错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
            }
            else if (errorCode == FAILED_TO_START_MOTOR)
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 传感器错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
            }
            else if (errorCode == FEEDBACK_ERROR || errorCode == POSITION_TRACKING_ERROR)
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置跟踪错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
            }
            else if (errorCode == SPEED_TRACKING_ERROR)
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 速度跟踪错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
            }
            else
            {
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! \n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
            }
          }
          else if(g_motor_id[i].driver_type == YD)
          {
            switch (errorCode)
            {
            case 0x001:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 检测到功率器件的短路保护\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x004:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! EPROM存储异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x006:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! AD 采样故障\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x007:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 编码器断线\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x008:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 编码器CRC校验错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x009:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 编码器内部计数错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x00A:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 供电电压过低,低于15V\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x00B:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 供电电压过高,超过72V\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x00C:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机三相线异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x00D:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机长时间过载\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x00E:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 驱动器长时间过载\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x010:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 驱动器过热停机\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x012:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机转速超过驱动器速度上限\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x013:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置跟踪误差过大\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x019:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 多圈编码器电池电压过低\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x01A:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 多圈编码器电池断联,请按Pr8.01 = 2复位\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x025:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x!  PDO 通信设置同步时间超范围\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x026:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x!  PDO 通信数据超范围\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x027:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x!  长时间未接收到 PDO 通信\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x028:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 看门狗周期寄存器时间为零\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x029:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置指令对应得速度指令超过额定转速 2倍\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE01:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机过热警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE02:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 驱动器温度过高警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE03:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机过载警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE04:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 驱动器过载警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE05:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置偏差过大警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE06:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 制动过载警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE07:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 正向超程警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0xE08:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 反向超程警告\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            default:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! \n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            }
          }
          else if (g_motor_id[i].driver_type == LEJU)
          {
            switch (errorCode)
            {
            case 0x3220:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 母线欠压\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x3210:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 母线过压\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x4210:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 设备过温\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x5530:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! EEPROM存储异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x7200:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! ADC采样异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x7305:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 编码器通信异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x7300:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 编码器自检状态异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x6320:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 校准失败\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x2310:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 输出过流\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x2350:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 负载输出状态故障\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x8400:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 电机超速\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x8611:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置、速度跟踪异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x7320:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 位置超限\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x7500:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 初始化异常\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            case 0x8C00:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! DC同步超时\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            default:
              EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Joint %d, Slave: %d, err %x! 未知错误\n", g_motor_id[i].logical_id + 1, g_motor_id[i].slave_id, motorErrorCodeMap[i]));
              break;
            }
            // motorStatusMap[i] = MOTOR_STATUS_NO_ERROR;
            // #endif
          }
        error_code_vec.push_back(static_cast<double>(motorErrorCodeMap[i]));
      }else
      {
        error_code_vec.push_back(0.0);
      }
    }
    if (has_error)
    {
      log_vector("/sensor_data/joint_data/error_code",error_code_vec);
    }
  }

  return EC_E_NOERROR;
  }
}

/********************************************************************************/
/** \brief  Handler for application notifications
 *
 *  !!! No blocking API shall be called within this function!!!
 *  !!! Function is called by cylic task                    !!!
 *
 * \return  Status value.
 */
static EC_T_DWORD myAppNotify(
    EC_T_DWORD dwCode,       /* [in] Application notification code */
    EC_T_NOTIFYPARMS *pParms /* [in] Notification parameters */
)
{
  EC_T_DWORD dwRetVal = EC_E_ERROR;
  T_EC_DEMO_APP_CONTEXT *pAppContext = (T_EC_DEMO_APP_CONTEXT *)pParms->pCallerData;

  /* dispatch notification code */
  switch (dwCode)
  {
  case 1:
    EcLogMsg(EC_LOG_LEVEL_INFO, (pEcLogContext, EC_LOG_LEVEL_INFO, "myAppNotify: Notification code=0x%lx received\n", dwCode));
    /* dwRetVal = EC_E_NOERROR; */
    break;
  case 2:
    break;
  default:
    break;
  }

  return dwRetVal;
}

EC_T_VOID ShowSyntaxAppUsage(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  const EC_T_CHAR *szAppUsage = "<LinkLayer> [-f ENI-FileName] [-t time] [-b cycle time] [-a affinity] [-v lvl] [-perf [level]] [-log prefix [msg cnt]] [-lic key] [-oem key]  [-flash address]"
#if (defined INCLUDE_RAS_SERVER)
                                " [-sp [port]]"
#endif
#if (defined AUXCLOCK_SUPPORTED)
                                " [-auxclk period]"
#endif
                                " [-dcmmode mode] [-ctloff]"
#if (defined INCLUDE_PCAP_RECORDER)
                                " [-rec [prefix [frame cnt]]]"
#endif
      ;
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "%s V%s for %s %s\n", EC_DEMO_APP_NAME, ATECAT_FILEVERSIONSTR, ATECAT_PLATFORMSTR, ATECAT_COPYRIGHT));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "Syntax:\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "%s %s", EC_DEMO_APP_NAME, szAppUsage));
}

EC_T_VOID ShowSyntaxApp(T_EC_DEMO_APP_CONTEXT *pAppContext)
{
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "   -flash            Flash outputs\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     address         0=all, >0 = slave station address\n"));
#if (defined AUXCLOCK_SUPPORTED)
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "   -auxclk           use auxiliary clock\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     period          clock period in usec\n"));
#endif
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "   -dcmmode          Set DCM mode\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     off                Off\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     busshift           BusShift mode (default)\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     mastershift        MasterShift mode\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     masterrefclock     MasterRefClock mode\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     linklayerrefclock  LinkLayerRefClock mode\n"));
#if (defined INCLUDE_DCX)
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "     dcx                External synchronization mode\n"));
#endif
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "   -ctloff           Disable DCM control loop for diagnosis\n"));
#if (defined INCLUDE_PCAP_RECORDER)
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "   -rec              Record network traffic to pcap file\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "    [prefix          pcap file name prefix\n"));
  EcLogMsg(EC_LOG_LEVEL_ERROR, (pEcLogContext, EC_LOG_LEVEL_ERROR, "    [frame cnt]      Frame count for log buffer allocation (default = %d, with %d bytes per message)]\n", PCAP_RECORDER_BUF_FRAME_CNT, ETHERNET_MAX_FRAMEBUF_LEN));
#endif
}

void disableMotor(const uint16_t *ids, uint32_t num_id)
{
  
  for (uint32_t i = 0; i < num_id; i++)
  {
    auto id = ids[i];
    assert(id < NUM_SLAVE_MAX && id >= 0);
    g_motor_disabled[id] = true;
  }

  // Print!
  std::cout << ">>>>>>>>>>>>>>>>> EcMaster Disabled Id: [";
  for(int i = 0; i < NUM_SLAVE_MAX; i++) {
    if(g_motor_disabled[i]) {
      std::cout << i << " ";
    }
  }
  std::cout << "]" << std::endl;
}
/*-END OF SOURCE FILE--------------------------------------------------------*/
