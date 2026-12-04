from utils.vr_hand_handover import VrHandHandover
import subprocess
import rospy
import os
from rich import console
from humanoid_plan_arm_trajectory.srv import planArmTrajectoryBezierCurve, planArmTrajectoryBezierCurveRequest
from humanoid_plan_arm_trajectory.msg import jointBezierTrajectory, bezierCurveCubicPoint
from kuavo_msgs.srv import changeArmCtrlMode, switchToNextController, getControllerList, switchController, SetString, SetStringRequest
from utils.utils import get_start_end_frame_time, frames_to_custom_action_data_ocs2
from utils.h12_log_serial import get_h12_log_channel_error
from utils.h12_vr_launch_config import (
    H12VrLaunchConfigError,
    apply_ik_backend_controller_launch,
    resolve_vr_remote_launch_command,
)
from utils.vr_connect_gate import (
    DEFAULT_LAUNCH_VR_REMOTE_CONTROL_CMD,
    QUEST3_CONNECTED_PARAM,
    VR_QUEST_CONNECT_TIMEOUT_SEC,
    capture_tmux_pane_tail,
    describe_quest_connect_timeout,
    reset_quest3_connected_for_new_session,
    resolve_launch_vr_cmd,
    wait_for_quest3_connected,
)

# 导入RobotVersion，兼容不同环境
try:
    from robot_version import RobotVersion, is_wheel_arm_version
except ImportError:
    import rospkg
    rospack = rospkg.RosPack()
    import sys
    sys.path.insert(0, os.path.join(rospack.get_path('kuavo_common'), 'python'))
    from robot_version import RobotVersion, is_wheel_arm_version

import time
import signal
import datetime
import json
from std_msgs.msg import String, Int8
from std_srvs.srv import Trigger, TriggerRequest

import threading
try:
    import serial
except ImportError:
    import subprocess
    import sys
    print("pyserial 库未安装，正在尝试安装...")
    subprocess.check_call([sys.executable, "-m", "pip", "install", "pyserial"])
    import serial
from kuavo_msgs.srv import playmusic, playmusicRequest, playmusicResponse
from h12pro_controller_node.srv import ExecuteArmAction, ExecuteArmActionRequest, ExecuteArmActionResponse
from h12pro_controller_node.msg import RobotActionState
from kuavo_msgs.msg import ControllerSwitchEvent
import os
# import netifaces
import json
import hashlib
import math
import re
import numpy as np
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

console = console.Console()

def encode_wifi_name_base64(name):
    """将 WiFi 名称编码为 base64，避免 JSON 特殊字符问题
    :param name: 原始 WiFi 名称
    :return: base64 编码后的字符串，如果输入为 None 则返回 None
    """
    if name is None:
        return None

    try:
        import base64
        # 确保是字符串类型
        if isinstance(name, bytes):
            name_bytes = name
        else:
            name_bytes = name.encode('utf-8')

        # 编码为 base64
        return base64.b64encode(name_bytes).decode('ascii')
    except Exception as e:
        print(f"WiFi 名称 base64 编码失败: {e}")
        return None

def get_wifi_password(ssid):
    """获取指定 WiFi 的密码
    :param ssid: WiFi 名称（原始名称，非 base64）
    :return: base64 编码的密码，如果获取失败返回 None
    """
    if ssid is None:
        return None

    try:
        import base64
        # 使用 nmcli 获取已保存的 WiFi 密码（需要 root 权限）
        result = subprocess.run(
            ["nmcli", "-s", "-g", "802-11-wireless-security.psk", "connection", "show", ssid],
            capture_output=True,
            text=True,
            timeout=5
        )
        if result.returncode == 0 and result.stdout.strip():
            password = result.stdout.strip()
            # 使用 base64 编码
            return base64.b64encode(password.encode('utf-8')).decode('ascii')
    except Exception as e:
        print(f"获取 WiFi 密码失败: {e}")

    return None

def get_wifi_info():
    """获取当前 WiFi 连接信息（SSID、IP 地址和密码）
    :return: dict, 包含 wifi_name、robot_ip 和 wifi_password 的字典
    """
    wifi_info = {"wifi_name": None, "robot_ip": None, "wifi_password": None}
    wifi_interface = None
    raw_ssid = None  # 保存原始 SSID 用于获取密码

    # 获取 WiFi 接口名称和 SSID
    try:
        # 优先使用 iwgetid 获取 SSID（更可靠，不会有分隔符问题）
        result = subprocess.run(
            ["iwgetid", "-r"],
            capture_output=True,
            text=True,
            timeout=5
        )
        if result.returncode == 0 and result.stdout.strip():
            raw_ssid = result.stdout.strip()
            wifi_info["wifi_name"] = encode_wifi_name_base64(raw_ssid)
            # 获取无线接口名
            iface_result = subprocess.run(
                ["iwgetid"],
                capture_output=True,
                text=True,
                timeout=5
            )
            if iface_result.returncode == 0 and iface_result.stdout:
                wifi_interface = iface_result.stdout.split()[0]
    except Exception as e:
        print(f"使用 iwgetid 获取 WiFi SSID 失败: {e}")

    # 如果 iwgetid 失败，回退到 nmcli
    if wifi_info["wifi_name"] is None:
        try:
            # 使用 nmcli 获取当前活动的 WiFi 连接信息
            # 注意：nmcli -t 使用 : 作为分隔符，如果 SSID 包含 : 会导致分割错误
            # 所以使用 -e yes 来转义特殊字符
            result = subprocess.run(
                ["nmcli", "-t", "-e", "yes", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device"],
                capture_output=True,
                text=True,
                timeout=5
            )
            if result.returncode == 0:
                for line in result.stdout.strip().split('\n'):
                    # nmcli -e yes 会将 : 转义为 \:，所以需要先处理转义
                    # 使用正则表达式分割，忽略转义的冒号
                    import re
                    # 分割时忽略 \: （转义的冒号）
                    parts = re.split(r'(?<!\\):', line)
                    # 还原转义的冒号
                    parts = [p.replace('\\:', ':') for p in parts]
                    if len(parts) >= 4 and parts[1] == 'wifi' and parts[2] == 'connected':
                        wifi_interface = parts[0]
                        raw_ssid = parts[3]
                        wifi_info["wifi_name"] = encode_wifi_name_base64(raw_ssid)
                        break
        except Exception as e:
            print(f"使用 nmcli 获取 WiFi 信息失败: {e}")

    # 获取 WiFi 密码
    if raw_ssid:
        wifi_info["wifi_password"] = get_wifi_password(raw_ssid)

    # 获取 WiFi 接口的 IP 地址
    if wifi_interface:
        try:
            import re
            result = subprocess.run(
                ["ip", "-4", "addr", "show", wifi_interface],
                capture_output=True,
                text=True,
                timeout=5
            )
            if result.returncode == 0:
                match = re.search(r'inet (\d+\.\d+\.\d+\.\d+)', result.stdout)
                if match:
                    wifi_info["robot_ip"] = match.group(1)
        except Exception as e:
            print(f"获取接口 {wifi_interface} 的 IP 地址失败: {e}")

    # 如果没找到 WiFi 接口 IP，获取第一个非 lo 接口的 IP 作为备选
    if wifi_info["robot_ip"] is None:
        try:
            import re
            result = subprocess.run(
                ["hostname", "-I"],
                capture_output=True,
                text=True,
                timeout=5
            )
            if result.returncode == 0 and result.stdout.strip():
                # 取第一个 IP
                wifi_info["robot_ip"] = result.stdout.strip().split()[0]
        except Exception as e:
            print(f"获取 IP 地址失败: {e}")

    return wifi_info

def send_wifi_info_to_serial(serial_device="/dev/H12_log_channel", baudrate=57600):
    """将 WiFi 信息以 JSON 格式发送到串口（单次）
    :param serial_device: 串口设备路径
    :param baudrate: 波特率
    :return: bool, 发送是否成功
    """
    h12_log_error = get_h12_log_channel_error(serial_device)
    if h12_log_error:
        print("拒绝打开 H12 日志串口：{}".format(h12_log_error))
        return False

    try:
        wifi_info = get_wifi_info()
        # 构造指定格式的数据
        data = {
            "cmd": "rc/send_robot_info",
            "data": {
                "wifi_name": wifi_info["wifi_name"],
                "robot_ip": wifi_info["robot_ip"]
            }
        }
        json_data = json.dumps(data, ensure_ascii=False) + "\r\n"

        with serial.Serial(serial_device, baudrate, timeout=1) as ser:
            ser.write(json_data.encode('utf-8'))
            ser.flush()

        print(f"已发送 WiFi 信息到串口: {json_data.strip()}")
        return True
    except Exception as e:
        print(f"发送 WiFi 信息到串口失败: {e}")
        return False

# WiFi 信息上报线程控制
_wifi_report_thread = None
_wifi_report_stop_event = threading.Event()

def _wifi_report_loop(serial_device, baudrate, interval=1.0):
    """WiFi 信息上报循环（在后台线程中运行）
    :param serial_device: 串口设备路径
    :param baudrate: 波特率
    :param interval: 上报间隔（秒）
    """
    global _wifi_report_stop_event
    h12_log_error = get_h12_log_channel_error(serial_device)
    if h12_log_error:
        print("拒绝启动 H12 WiFi 上报：{}".format(h12_log_error))
        return

    ser = None
    try:
        ser = serial.Serial(serial_device, baudrate, timeout=1)
        print(f"WiFi 信息上报线程已启动，设备: {serial_device}, 间隔: {interval}秒")

        while not _wifi_report_stop_event.is_set():
            try:
                wifi_info = get_wifi_info()
                data = {
                    "cmd": "rc/send_robot_info",
                    "data": {
                        "wifi_name": wifi_info["wifi_name"],
                        "robot_ip": wifi_info["robot_ip"],
                        "wifi_password": wifi_info["wifi_password"]
                    }
                }
                json_data = json.dumps(data, ensure_ascii=False) + "\r\n"
                ser.write(json_data.encode('utf-8'))
                ser.flush()
            except Exception as e:
                print(f"WiFi 信息上报失败: {e}")

            # 等待间隔时间，同时检查停止事件
            _wifi_report_stop_event.wait(timeout=interval)
    except Exception as e:
        print(f"WiFi 信息上报线程异常: {e}")
    finally:
        if ser and ser.is_open:
            ser.close()
        print("WiFi 信息上报线程已停止")

def start_wifi_info_report(serial_device="/dev/H12_log_channel", baudrate=57600, interval=1.0):
    """启动 WiFi 信息持续上报线程
    :param serial_device: 串口设备路径
    :param baudrate: 波特率
    :param interval: 上报间隔（秒）
    """
    global _wifi_report_thread, _wifi_report_stop_event

    # 如果已有线程在运行，先停止
    stop_wifi_info_report()

    _wifi_report_stop_event.clear()
    _wifi_report_thread = threading.Thread(
        target=_wifi_report_loop,
        args=(serial_device, baudrate, interval),
        daemon=True
    )
    _wifi_report_thread.start()

def stop_wifi_info_report():
    """停止 WiFi 信息上报线程"""
    global _wifi_report_thread, _wifi_report_stop_event

    if _wifi_report_thread and _wifi_report_thread.is_alive():
        _wifi_report_stop_event.set()
        _wifi_report_thread.join(timeout=2.0)
        _wifi_report_thread = None

# switch_controller 冷却期机制
_switch_controller_lock = threading.Lock()
_switch_controller_cooling_until = 0.0  # 冷却期结束时间戳
SWITCH_CONTROLLER_COOLDOWN = 3.0  # 冷却期时长（秒）
# 可与 mpc 互相切换的 amp 侧控制器（switch_controller_callback 使用）
# 当前控制器只要在此列表内即可切到 mpc；从 mpc 切回时固定切到 amp_controller
AMP_FAMILY_CONTROLLER = "amp_assemble_controller"
SWITCHABLE_AMP_CONTROLLERS = (
    "amp_controller", "amp_wild_controller", "amp_run_controller",
    "amp_wild_imp_controller", AMP_FAMILY_CONTROLLER,
)
_depth_loco_restore_controller_name = None  # 进入 depth_loco_controller 前的控制器名
current_dir = os.path.dirname(os.path.abspath(__file__))
config_dir = os.path.join(os.path.dirname(current_dir), "config")
ACTION_FILE_FOLDER = "~/.config/lejuconfig/action_files"
ROS_BAG_LOG_SAVE_PATH = "~/.log/vr_remote_control/rosbag"
HUMANOID_ROBOT_SESSION_NAME = "humanoid_robot"
VR_REMOTE_CONTROL_SESSION_NAME = "vr_remote_control"
LAUNCH_HUMANOID_ROBOT_SIM_CMD = "roslaunch humanoid_controllers load_kuavo_mujoco_sim.launch joystick_type:=h12 start_way:=auto run_mujoco_camera:=true"
# LAUNCH_HUMANOID_ROBOT_SIM_CMD = "roslaunch humanoid_controllers load_kuavo_mujoco_sim.launch joystick_type:=h12"
LAUNCH_HUMANOID_ROBOT_REAL_CMD = "roslaunch humanoid_controllers load_kuavo_real.launch joystick_type:=h12 start_way:=auto"
LAUNCH_HUMANOID_ROBOT_REAL_WHEEL_CMD = "roslaunch humanoid_controllers load_kuavo_real_wheel.launch joystick_type:=h12 start_way:=auto"

# ===== G11 屏幕选型(joy_node 进程内共享, 模块级变量) =====
#   ""         = 未选择(首页直接实体H启动) -> launch_humanoid_robot 走 kuavo.json 推断
#   "humanoid" = 屏幕选了人型二级菜单 -> 双校验后强制 load_kuavo_real.launch
#   "wheel"    = 屏幕选了轮臂二级菜单 -> 双校验后强制 load_kuavo_real_wheel.launch
_g11_robot_kind = ""

def set_g11_robot_kind(kind: str) -> None:
    """由 joy_node(ocs2_h12pro_node.py) 在 G11 屏幕页面变化时调用: 绑定/清除选型。"""
    global _g11_robot_kind
    kind = (kind or "").lower()
    if kind not in ("", "humanoid", "wheel"):
        raise ValueError(f"invalid g11 robot kind: {kind}")
    _g11_robot_kind = kind

def get_g11_robot_kind() -> str:
    return _g11_robot_kind

# ===== G11 CH14 单 bit 状态(屏幕遥控设置, 持续保持上报) =====
# CH14 四档组合: 1162(都关)/1170(force)/1178(claw)/1186(都开)
#   force = 启动前必须选择机器人类型(首页未选按H拒绝启动)
_g11_boot_force = False

def set_g11_boot_force(force: bool) -> None:
    """由 joy_node(ocs2_h12pro_node.py) 读取屏幕 CH14 force 位后调用。"""
    global _g11_boot_force
    _g11_boot_force = bool(force)

def get_g11_boot_force() -> bool:
    return _g11_boot_force

_LAUNCH_VR_ENV = os.getenv("LAUNCH_VR_REMOTE_CONTROL_CMD")
LAUNCH_VR_REMOTE_CONTROL_CMD, LAUNCH_VR_USED_DEFAULT = resolve_launch_vr_cmd(_LAUNCH_VR_ENV)
ROS_MASTER_URI = os.getenv("ROS_MASTER_URI")
ROS_IP = os.getenv("ROS_IP")
ROS_HOSTNAME = os.getenv("ROS_HOSTNAME")
KUAVO_CONTROL_SCHEME = os.getenv("KUAVO_CONTROL_SCHEME", "multi")
kuavo_ros_control_ws_path = os.getenv("KUAVO_ROS_CONTROL_WS_PATH")
# 录制话题的格式
record_topics_path = os.path.join(config_dir, "record_topics.json")
with open(record_topics_path, "r") as f:
    record_topics = json.load(f)["record_topics"]
record_vr_rosbag_pid = None
# 自定义动作json文件
customize_config_path = os.path.join(config_dir, "customize_config.json")
# 定义质心规划类动作/步态切换类动作json文件
comGaitSwitch_config_path = os.path.join(config_dir, "com_gait_switch.json")

with open(customize_config_path, "r") as f:
    customize_config_data = json.load(f)

with open(comGaitSwitch_config_path, "r") as f:
    comGaitSwitch_config_data = json.load(f)

# 更新遥控器按键配置文件
def update_h12_customize_config():
    global customize_config_data
    try:
        with open(customize_config_path, "r") as f:
            customize_config_data = json.load(f)
        rospy.loginfo(f" ---------- customize_config_data ---------- : {customize_config_data}")
    except Exception as e:
        rospy.logerr(f"Error: Could not find {customize_config_path}")
        raise Exception(f"Error: Could not find {customize_config_path}")

# 手臂状态定义
ROBOT_ACTION_STATUS = 0 # 手臂完成状态 | 0 没开始 | 1 执行中 |  2 完成
robot_action_executing = False  # 用于检测动作是否正在执行（手臂模式切换完成）
def robot_action_state_callback(msg):
    global ROBOT_ACTION_STATUS
    global robot_action_executing
    ROBOT_ACTION_STATUS = msg.state
    # state: 0=失败/未执行, 1=执行中, 2=完成
    # 当state为1时，表示有动作正在执行（手臂模式切换完成）
    robot_action_executing = (msg.state == 1)
    # rospy.loginfo(f" ---------- ROBOT_ACTION_STATUS ---------- : {ROBOT_ACTION_STATUS}")
rospy.Subscriber('/robot_action_state', RobotActionState, robot_action_state_callback)

# 保留原有两份缓存，仅在机器人启停边界同时清理。
_action_state_reset_callback = None

def reset_robot_action_state():
    global ROBOT_ACTION_STATUS, robot_action_executing
    ROBOT_ACTION_STATUS = 0
    robot_action_executing = False
    if _action_state_reset_callback is not None:
        _action_state_reset_callback()


# 全局话题发布
joy_pub = rospy.Publisher('/joy', Joy, queue_size=10)
com_pose_pub = rospy.Publisher('/cmd_pose', Twist, queue_size=10)
nav_switch_pub = rospy.Publisher('/humanoid_controller/nav_switch_rl_controller_by_name', String, queue_size=10)
# 控制拨杆
BUTTON_A = 0
BUTTON_B = 1
BUTTON_X = 2
BUTTON_Y = 3
BUTTON_LB = 4
BUTTON_RB = 5
BUTTON_BACK = 6
BUTTON_START = 7

COM_SQUAT_DATA = -0.25 # 下蹲的高度
COM_STAND_DATA = 0.0   # 站立的默认高度 

COM_PITCH_DATA = 0.4   # 质心pitch角度为0.4
COM_PITCH_ZERO = 0.0   # 质心站立高度为0.0

def call_robot_control_mode_action(action_name):
    """
        按键控制让机器人进去 原地踏步 / stance 站立模式
    """
    global joy_pub
    joy_msg = Joy()
    joy_msg.axes = [0.0] * 8  # Initialize 8 axes
    joy_msg.buttons = [0] * 11  # Initialize 11 buttons
    
    # 步态切换接口模式
    if action_name == "start_marching":
        joy_msg.buttons[BUTTON_B] = 1  # trot模式
    elif action_name == "end_marching":
        joy_msg.buttons[BUTTON_A] = 1  # stance模式
    # 发布话题
    try:
        joy_pub.publish(joy_msg)
        rospy.loginfo(f" 步态控制模式 :{action_name}")
        return True
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call to 步态控制模式/踏步 failed: {e}")
        return False

def call_robot_mpc_target_action(action_name):
    """
        质心发布器，控制机器人质心上下 以及前后左右走
    """
    global com_pose_pub
    global COM_SQUAT_DATA 
    global COM_STAND_DATA 
    global COM_PITCH_DATA
    global COM_PITCH_ZERO
    com_msg = Twist()
    if action_name == "squatting": # 下蹲
        data = COM_SQUAT_DATA
        pitch = COM_PITCH_DATA
    elif action_name == "stand_up": # 站起来
        data = COM_STAND_DATA
        pitch = COM_PITCH_ZERO
    com_msg.linear.x = 0.0
    com_msg.linear.y = 0.0
    com_msg.linear.z = float(data)

    com_msg.angular.x = 0.0
    com_msg.angular.y = float(pitch)
    com_msg.angular.z = 0.0
    # 发布话题
    try:
        com_pose_pub.publish(com_msg)
        rospy.loginfo(f" 质心控制模式 :{action_name} | 高度为 {data}")
        return True
    
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call to 质心控制模式/蹲下 failed: {e}")
        return False

def call_execute_arm_action(action_name):
    """Call the /execute_arm_action service
    :param action_name 动作名字
    :return: bool， 服务调用结果
    """
    try:
        _execute_arm_action_client = rospy.ServiceProxy('/execute_arm_action', ExecuteArmAction)
        request = ExecuteArmActionRequest()
        request.action_name = action_name

        response = _execute_arm_action_client(request)
        rospy.loginfo(f"ExecuteArmAction service response:\nsuccess: {response.success}\nmessage: {response.message}")
        return response.success, response.message
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call to '/execute_arm_action' failed: {e}")
        return False, f"Service exception: {e}"

def call_exec_vmp_action(action_name):
    """Call the /humanoid_controllers/vmp_controller/trajectory/execute service
    :param action_name 动作名字
    :return: bool， 服务调用结果
    """
    service_name = "/humanoid_controllers/vmp_controller/trajectory/execute"
    try:
        # 确保 action_name 是字符串类型
        if not isinstance(action_name, str):
            action_name = str(action_name)
        
        # 确保是 ASCII 字符串（ROS 字符串字段要求）
        if isinstance(action_name, bytes):
            action_name = action_name.decode('utf-8')
        
        rospy.wait_for_service(service_name, timeout=1.0)
        _exec_vmp_action_client = rospy.ServiceProxy(service_name, SetString)
        
        # 使用关键字参数方式调用服务（更简单且正确）
        response = _exec_vmp_action_client(data=action_name)
        
        rospy.loginfo(f"VMP trajectory execute service response:\nsuccess: {response.success}\nmessage: {response.message}")
        return response.success, response.message
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call to '{service_name}' failed: {e}")
        return False, f"Service exception: {e}"
    except Exception as e:
        rospy.logerr(f"Error calling '{service_name}': {e}")
        import traceback
        rospy.logerr(traceback.format_exc())
        return False, f"Exception: {e}"

def set_robot_play_music(music_file_name:str, music_volume:int)->bool:
    """机器人播放指定文件的音乐
    :param music_file_name, 音乐文件名字
    :param music_volume, 音乐音量
    :return: bool, 服务调用结果 
    """
    try:
        _robot_music_play_client = rospy.ServiceProxy("/play_music", playmusic)
        request = playmusicRequest()
        request.music_number = music_file_name
        request.volume = music_volume
        # 客户端接收
        response = _robot_music_play_client(request)
        rospy.loginfo(f"Service call /play_music call: {response.success_flag}")
        return response.success_flag
    except Exception as e:
        print(f"An error occurred: {e}")
        rospy.loginfo("Service /play_music call: fail!...please check again!")
        return False

def call_change_arm_ctrl_mode_service(arm_ctrl_mode):
    result = True
    service_name = "humanoid_change_arm_ctrl_mode"
    try:
        rospy.wait_for_service(service_name, timeout=0.5)
        change_arm_ctrl_mode = rospy.ServiceProxy(
            "humanoid_change_arm_ctrl_mode", changeArmCtrlMode
        )
        change_arm_ctrl_mode(control_mode=arm_ctrl_mode)
        rospy.loginfo("Change arm ctrl mode Service call successful")
    except rospy.ServiceException as e:
        rospy.loginfo("Service call failed: %s", e)
        result = False
    except rospy.ROSException:
        rospy.logerr(f"Service {service_name} not available")
        result = False
    finally:
        return result

def create_bezier_request(action_data, start_frame_time, end_frame_time):
    req = planArmTrajectoryBezierCurveRequest()
    for key, value in action_data.items():
        msg = jointBezierTrajectory()
        for frame in value:
            point = bezierCurveCubicPoint()
            point.end_point, point.left_control_point, point.right_control_point = frame
            msg.bezier_curve_points.append(point)
        req.multi_joint_bezier_trajectory.append(msg)
    req.start_frame_time = start_frame_time
    req.end_frame_time = end_frame_time
    req.joint_names = [
        "l_arm_pitch", 
        "l_arm_roll", 
        "l_arm_yaw", 
        "l_forearm_pitch", 
        "l_hand_yaw", 
        "l_hand_pitch", 
        "l_hand_roll", 
        "r_arm_pitch", 
        "r_arm_roll", 
        "r_arm_yaw", 
        "r_forearm_pitch", 
        "r_hand_yaw", 
        "r_hand_pitch", 
        "r_hand_roll",
        "thumb1",
        "thumb2",
        "index1",
        "middle1",
        "ring1",
        "pinky1",
        "head_yaw",
        "head_pitch",
    ]
    return req

def plan_arm_trajectory_bezier_curve_client(req):
    service_name = '/bezier/plan_arm_trajectory'
    rospy.wait_for_service(service_name)
    try:
        plan_service = rospy.ServiceProxy(service_name, planArmTrajectoryBezierCurve)
        res = plan_service(req)
        return res.success
    except rospy.ServiceException as e:
        rospy.logerr(f"PlService call failed: {e}")
        return False

def call_real_initialize_srv():
    client = rospy.ServiceProxy('/humanoid_controller/real_initial_start', Trigger)
    req = TriggerRequest()

    try:
        # Call the service
        if client.call(req):
            rospy.loginfo("[JoyControl] Service call successful")
        else:
            rospy.logerr("Failed to callRealInitializeSrv service")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {e}")

def is_real_launch_in_ready_stance(event):
    """
    状态机条件判断函数：查询real_launch_status服务，确认是否是ready_stance或launched状态
    返回True允许状态切换，返回False阻止切换
    """ 
    client = rospy.ServiceProxy('/humanoid_controller/real_launch_status', Trigger)
    req = TriggerRequest()
    try:
        resp = client.call(req)
        if resp.success and resp.message in ["ready_stance", "launched"]:
            rospy.loginfo(f"[Condition] real_launch_status is {resp.message}, allow switch to stance")
            return True
        else:
            rospy.logwarn(f"[Condition] real_launch_status is {resp.message}, not ready_stance or launched, block switch to stance")
            return False
    except rospy.ServiceException as e:
        rospy.logerr(f"[Condition] Failed to call real_launch_status service: {e}, block switch")
        return False

def is_not_wheel_robot(event):
    """
    状态机条件判断函数：判断是否不是轮臂机器人
    轮臂机器人版本号以6开头（60-69），禁止切换walk/trot步态
    返回True允许状态切换，返回False阻止切换
    """
    # 轮臂: major=6，以及 410062/410063（编码后 major 不再是 6）
    robot_version = os.environ.get('ROBOT_VERSION', '0')
    is_wheel = False
    try:
        is_wheel = is_wheel_arm_version(robot_version)
    except (ValueError, TypeError):
        rospy.logerr(f"ROBOT_VERSION环境变量格式错误: {robot_version}，默认不为轮臂")

    if is_wheel:
        rospy.logerr(f"[Condition] 当前为轮臂机器人（version={robot_version}），禁止切换walk/trot步态。")
        return False
    rospy.loginfo(f"[Condition] 当前为非轮臂机器人（version={robot_version}），允许切换walk/trot步态。")
    return True

# 机型归类: 优先按 ROBOT_VERSION 的 major 判定(人型 50-59 / 轮臂 60-69);
# major 判不出来时(如 4x/7x 等型号)再回退按 kuavo.json 的 ROBOT_MODULE 推断 ——
# 与下方 launch 选择同一真源。否则屏幕端「启动前必须选类型」默认开启时,
# 4x/7x 机型一选类型就会被判"无法识别"而拒绝启动(屏幕无回读, 表现为点启动没反应)。
_ROBOT_MODULE_KIND = {
    "KUAVO": "humanoid",
    "KUAVO5": "humanoid",
    "ROBAN2": "humanoid",
    "LUNBI": "wheel",
    "LUNBI_V62": "wheel",
}

def _robot_module_of_version(robot_version: str) -> str:
    """读 kuavo_v<version>/kuavo.json 的 ROBOT_MODULE; 读取失败返回 ''。"""
    try:
        kuavo_json = os.path.join(
            kuavo_ros_control_ws_path, "src", "kuavo_assets", "config",
            f"kuavo_v{robot_version}", "kuavo.json")
        with open(kuavo_json, "r") as f:
            return str(json.load(f).get("ROBOT_MODULE", ""))
    except Exception:
        return ""

def _robot_kind_from_version(robot_version: str) -> str:
    try:
        rv = RobotVersion.create(int(robot_version))
    except (ValueError, TypeError):
        rv = None
    if rv is not None:
        if rv.start_with(major=5):   # 50-59 人型
            return "humanoid"
        if is_wheel_arm_version(rv):  # 60-69，以及 410062/410063
            return "wheel"
    # major 判不出来: 回退 ROBOT_MODULE(与 launch 选择同一真源)
    module = _robot_module_of_version(robot_version).strip().upper()
    return _ROBOT_MODULE_KIND.get(module)

def print_state_transition(trigger, source, target) -> None:
    console.print(
        f"Trigger: [bold blue]{trigger}[/bold blue] From [bold green]{source}[/bold green] to [bold green]{target}[/bold green]"
    )


def print_mode_transition(source, target, title="模式切换", details=None) -> None:
    print(f"========== {title} ==========", flush=True)
    if details:
        for label, value in details:
            print(f"{label}: {value}", flush=True)
    print(f"上一个模式: {source}", flush=True)
    print(f"当前模式: {target}", flush=True)
    print("==================================", flush=True)


def launch_humanoid_robot(real_robot=True,calibrate=False,use_sit_init=False):
    
    robot_version = os.getenv('ROBOT_VERSION')
    print(f"current robot version: {robot_version}")

    # ===== G11 屏幕选型优先(双校验): 屏幕二级菜单选了人型/轮臂时, 以此为准 =====
    # 未选择(首页直接实体H启动) -> robot_kind 为空, 走下方 kuavo.json 推断(旧逻辑)
    g11_robot_kind = get_g11_robot_kind()

    # ===== G11 强制先选类型闸门(屏幕 CH14): 开启时未选类型(首页按H)拒绝启动 =====
    # 关闭(默认) 则维持旧用法: 未选类型也能按原推断启动, 不干扰 H12/G12 与老部署
    if get_g11_boot_force() and g11_robot_kind not in ("humanoid", "wheel"):
        print(f"[G11Boot] 强制开关开启且未选择机器人类型, 拒绝启动: "
              f"请在屏幕人型/轮臂二级菜单选对类型后再启动")
        raise Exception(
            "启动被强制开关拦截: 未选择机器人类型。请在遥控器屏幕进入对应 "
            "『人型』或『轮臂』二级菜单后再启动(或关闭该开关以兼容旧用法)。")

    if g11_robot_kind in ("humanoid", "wheel"):
        # 双校验: 屏幕选型必须与硬件 ROBOT_VERSION 匹配
        #   机型只有两种: 人型 50-59 (major=5) / 轮臂 60-69 (major=6)
        hw_kind = _robot_kind_from_version(robot_version)
        if hw_kind is None:
            print(f"[G11Boot] 无法识别的 ROBOT_VERSION={robot_version} "
                  f"(仅支持 人型50-59 / 轮臂60-69), 拒绝启动")
            raise Exception(
                f"机器人类型无法识别: ROBOT_VERSION={robot_version} 不在 "
                f"人型(50-59)/轮臂(60-69)范围内。")
        if hw_kind != g11_robot_kind:
            hw_kind_name = "轮臂" if hw_kind == "wheel" else "人型"
            print_mode_transition(
                f"屏幕选择 {g11_robot_kind}",
                "拒绝启动",
                "G11启动校验失败",
                [("硬件类型", f"{hw_kind_name} (ROBOT_VERSION={robot_version})"),
                 ("失败原因", "屏幕选型与硬件机器人类型不匹配")],
            )
            print(f"[G11Boot] 屏幕选型 {g11_robot_kind} 与硬件 ROBOT_VERSION={robot_version} "
                  f"({'轮臂' if hw_kind == 'wheel' else '人型'}) 不匹配, 拒绝启动")
            raise Exception(
                f"机器人类型不匹配: 屏幕选择 {g11_robot_kind}, 但硬件为 "
                f"{'轮臂' if hw_kind == 'wheel' else '人型'}(ROBOT_VERSION={robot_version})。"
                f"请返回首页重新选择正确的机器人类型。")
        print(f"[G11Boot] 屏幕选型 {g11_robot_kind} 与硬件匹配, 使用 "
              f"{'load_kuavo_real_wheel.launch' if hw_kind == 'wheel' else 'load_kuavo_real.launch'}")

    subprocess.run(["tmux", "kill-session", "-t", HUMANOID_ROBOT_SESSION_NAME], 
                    stderr=subprocess.DEVNULL) 
    reset_robot_action_state()
    
    # 通过读取kuavo.json文件，获取ROBOT_MODULE和only_half_up_body参数
    kuavo_json = os.path.join(kuavo_ros_control_ws_path, "src", "kuavo_assets", "config", f"kuavo_v{robot_version}", "kuavo.json")
    if not os.path.exists(kuavo_json):
        print(f"Error: Could not find {kuavo_json}")
        raise Exception(f"Error: Could not find {kuavo_json}")
    with open(kuavo_json, "r") as f:    
        kuavo_json_data = json.load(f)
    
    # 获取机器人模块类型
    robot_module = kuavo_json_data.get("ROBOT_MODULE", "")
    only_half_up_body = kuavo_json_data["only_half_up_body"]
    
    # 根据机器人模块类型选择启动命令(无屏幕选型时按 kuavo.json 推断)
    if real_robot:
        # G11 屏幕选型优先: 已通过双校验, 选对应 launch
        if g11_robot_kind == "humanoid":
            launch_cmd = LAUNCH_HUMANOID_ROBOT_REAL_CMD
        elif g11_robot_kind == "wheel":
            launch_cmd = LAUNCH_HUMANOID_ROBOT_REAL_WHEEL_CMD
        # 未选型(旧逻辑): 按 ROBOT_MODULE 推断
        elif robot_module == "LUNBI" or robot_module == "LUNBI_V62":
            launch_cmd = LAUNCH_HUMANOID_ROBOT_REAL_WHEEL_CMD
        else:
            launch_cmd = LAUNCH_HUMANOID_ROBOT_REAL_CMD
    else:
        launch_cmd = LAUNCH_HUMANOID_ROBOT_SIM_CMD

    try:
        launch_cmd = apply_ik_backend_controller_launch(
            launch_cmd,
            real_robot=real_robot,
            ws_path=kuavo_ros_control_ws_path,
        )
    except H12VrLaunchConfigError as e:
        print(f"[h12_vr_launch] {e}")
        raise

    if calibrate:
        # LUNBI_V62 只执行 cali:=true，不执行 cali_arm
        if robot_module == "LUNBI_V62":
            launch_cmd += " cali:=true"
        else:
            launch_cmd += " cali:=true cali_arm:=true"
    
    # 通过读取kuavo.json文件，获取only_half_up_body参数，在launch_cmd中添加only_half_up_body:=true
    kuavo_json = os.path.join(kuavo_ros_control_ws_path, "src", "kuavo_assets", "config", f"kuavo_v{robot_version}", "kuavo.json")
    if not os.path.exists(kuavo_json):
        print(f"Error: Could not find {kuavo_json}")
        raise Exception(f"Error: Could not find {kuavo_json}")
    with open(kuavo_json, "r") as f:    
        kuavo_json_data = json.load(f)
    only_half_up_body = kuavo_json_data["only_half_up_body"]
    if only_half_up_body:
        launch_cmd += " only_half_up_body:=true"

    if use_sit_init:
        if "load_kuavo_real_velocity_ik.launch" in launch_cmd:
            print("[h12_vr_launch] 全身速度 IK 控制器没有 use_sit_init，已忽略")
        else:
            launch_cmd += " use_sit_init:=true"

    if rospy.has_param("h12_log_channel"):
        log_channel_status = rospy.get_param("h12_log_channel")
        if log_channel_status is True:
            h12_log_error = get_h12_log_channel_error()
            if not h12_log_error:
                # 启动 WiFi 信息持续上报（1秒间隔）
                start_wifi_info_report("/dev/H12_log_channel", baudrate=57600, interval=1.0)

                log_channel_cmd_start = "stdbuf -oL -eL"
                log_channel_cmd_end = "2>&1 | sed -u -e 's/\\x1b\\[[0-9;]*[mK]//g' -e 's/$/\\r/' | stdbuf -oL tee /dev/H12_log_channel"
                launch_cmd = f"{log_channel_cmd_start} {launch_cmd} {log_channel_cmd_end}"
            else:
                rospy.logerr("H12 日志串口校验失败：%s", h12_log_error)

    print(f"launch_cmd: {launch_cmd}")
    print("If you want to check the session, please run 'tmux attach -t humanoid_robot'")
    tmux_cmd = [
        "sudo", "tmux", "new-session",
        "-s", HUMANOID_ROBOT_SESSION_NAME, 
        "-d",  
        f"source ~/.bashrc && \
            source {kuavo_ros_control_ws_path}/devel/setup.bash && \
            export ROS_MASTER_URI={ROS_MASTER_URI} && \
            export ROS_IP={ROS_IP} && \
            export ROS_HOSTNAME={ROS_HOSTNAME} &&\
            export ROBOT_VERSION={robot_version} && \
            {launch_cmd}; exec bash"
    ]
    
    process = subprocess.Popen(
        tmux_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE
    )
    
    rospy.sleep(5.0)
    
    result = subprocess.run(["tmux", "has-session", "-t", HUMANOID_ROBOT_SESSION_NAME], 
                            capture_output=True)
    if result.returncode == 0:
        print(f"Started humanoid_robot in tmux session: {HUMANOID_ROBOT_SESSION_NAME}")
    else:
        print("Failed to start humanoid_robot")
        raise Exception("Failed to start humanoid_robot")
        

_vr_hand_handover = VrHandHandover()


def _cleanup_vr_hand_process():
    subprocess.run(["tmux", "kill-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME],
                   stderr=subprocess.DEVNULL)


@_vr_hand_handover.guard_start(_cleanup_vr_hand_process)
def start_vr_remote_control_callback(event):
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    # 读取 h12_vr_launch.yaml 的 ik_backend：
    #   drake    — 环境变量里的 launch_quest3_ik，并附上增量/控腰参数
    #   velocity — quest_velocity_ik.launch（不传 use_cpp_incremental_ik）
    # 配置非法时输出异常日志并终止启动，不回退默认。
    # #4673：仅当 /quest3/connected 为 True 才提交切到 vr_remote_control（否则会 mute H12）。
    used_default_launch = LAUNCH_VR_USED_DEFAULT
    try:
        launch_cmd = resolve_vr_remote_launch_command(
            LAUNCH_VR_REMOTE_CONTROL_CMD,
            kuavo_ros_control_ws_path,
        )
    except H12VrLaunchConfigError as e:
        print(f"[h12_vr_launch] yaml 配置校验失败，已终止 VR 启动: {e}")
        raise
    if used_default_launch and "quest_velocity_ik.launch" not in launch_cmd:
        print(
            f"[vr_connect_gate] LAUNCH_VR_REMOTE_CONTROL_CMD 未设置，"
            f"使用默认: {DEFAULT_LAUNCH_VR_REMOTE_CONTROL_CMD}"
        )
    launch_cmd = _vr_hand_handover.prepare(launch_cmd)
    robot_version = os.getenv("ROBOT_VERSION", "")
    print(f"`launch_cmd`: {launch_cmd}")
    tmux_cmd = [
        "tmux", "new-session",
        "-s", VR_REMOTE_CONTROL_SESSION_NAME,
        "-d",
        f"bash -c -i 'source ~/.bashrc && \
          source {kuavo_ros_control_ws_path}/devel/setup.bash && \
          export ROS_MASTER_URI={ROS_MASTER_URI} && \
          export ROS_IP={ROS_IP} && \
          export ROS_HOSTNAME={ROS_HOSTNAME} &&\
          export ROBOT_VERSION={robot_version} && \
          {launch_cmd}; exec bash'"
    ]
    subprocess.run(["tmux", "kill-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME],
                  stderr=subprocess.DEVNULL)
    # #4673/#review：旧实例残留的 /quest3/connected=True 不得绕过本次启动门禁
    try:
        reset_quest3_connected_for_new_session(set_param_fn=rospy.set_param)
        print(f"[vr_connect_gate] 已复位 {QUEST3_CONNECTED_PARAM}=False，等待本次 monitor 置 True")
    except Exception as e:
        print(f"[vr_connect_gate] 复位 {QUEST3_CONNECTED_PARAM} 失败: {e}")
        raise
    process = subprocess.Popen(
        tmux_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE
    )

    time.sleep(3)
    result = subprocess.run(["tmux", "has-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME],
                              capture_output=True)
    if result.returncode != 0:
        print("Failed to start vr_remote_control")
        raise Exception("Failed to create tmux session")

    print(f"Started vr_remote_control in tmux session: {VR_REMOTE_CONTROL_SESSION_NAME}")
    print(
        f"[vr_connect_gate] 等待 {QUEST3_CONNECTED_PARAM}=True "
        f"（超时 {VR_QUEST_CONNECT_TIMEOUT_SEC:.0f}s）后再进入 VR 模式…"
    )
    # 复位已在启动前完成：勿再要求轮询内重复看到 False，否则首次轮询前
    # 已握手写 True 时会被误判超时（fandes !4262 / note_1725913）。
    connected = wait_for_quest3_connected(
        timeout_sec=VR_QUEST_CONNECT_TIMEOUT_SEC,
        has_param_fn=rospy.has_param,
        get_param_fn=rospy.get_param,
        sleep_fn=time.sleep,
        is_shutdown_fn=rospy.is_shutdown,
        require_false_before_true=False,
    )
    if connected:
        _vr_hand_handover.activate()
        print(f"[vr_connect_gate] {QUEST3_CONNECTED_PARAM}=True，进入 vr_remote_control")
        print_state_transition(trigger, source, "vr_remote_control")
        return

    pane = capture_tmux_pane_tail(VR_REMOTE_CONTROL_SESSION_NAME, subprocess.run)
    has_param = None
    connected_value = None
    try:
        has_param = rospy.has_param(QUEST3_CONNECTED_PARAM)
        if has_param:
            connected_value = bool(rospy.get_param(QUEST3_CONNECTED_PARAM, False))
    except Exception as e:
        print(f"[vr_connect_gate] 读取 {QUEST3_CONNECTED_PARAM} 失败: {e}")
    msg = describe_quest_connect_timeout(
        timeout_sec=VR_QUEST_CONNECT_TIMEOUT_SEC,
        used_default_launch=used_default_launch,
        launch_cmd=launch_cmd,
        has_param=has_param,
        connected_value=connected_value,
        tmux_pane_tail=pane,
    )
    print(msg)
    try:
        rospy.logerr(msg)
    except Exception:
        pass
    subprocess.run(["tmux", "kill-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME],
                  stderr=subprocess.DEVNULL)
    raise Exception(
        f"Quest 未在 {VR_QUEST_CONNECT_TIMEOUT_SEC:.0f}s 内连通，已取消进入 VR 并保持 stance"
    )
    

@_vr_hand_handover.guard_stop(_cleanup_vr_hand_process)
def stop_vr_remote_control_callback(event):
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    subprocess.run(["tmux", "kill-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME], 
                  stderr=subprocess.DEVNULL) 
    print(f"Stopped {VR_REMOTE_CONTROL_SESSION_NAME} in tmux session")
    kill_record_vr_rosbag()
    time.sleep(3)
    print_state_transition(trigger, source, "stance")

def initial_pre_callback(event):
    source = event.kwargs.get("source")
    print_state_transition("initial_pre", source, "ready_stance")
    launch_humanoid_robot(event.kwargs.get("real_robot"))
    
def calibrate_callback(event):
    source = event.kwargs.get("source")
    print_state_transition("calibrate", source, "calibrate")
    launch_humanoid_robot(event.kwargs.get("real_robot"), calibrate=True)
    
def ready_stance_callback(event):
    source = event.kwargs.get("source")
    call_real_initialize_srv()
    print_state_transition("ready_stance", source, "stance")

def cali_to_ready_stance_callback(event):
    source = event.kwargs.get("source")
    call_real_initialize_srv()
    print_state_transition("cali_to_ready_stance", source, "ready_stance")

def stance_callback(event):
    source = event.kwargs.get("source")
    call_change_arm_ctrl_mode_service(1)
    print_state_transition("stance", source, "stance")

def walk_callback(event):
    source = event.kwargs.get("source")
    call_change_arm_ctrl_mode_service(1)
    print_state_transition("walk", source, "walk")

def trot_callback(event):
    source = event.kwargs.get("source")
    call_change_arm_ctrl_mode_service(1)
    print_state_transition("trot", source, "trot")

def stop_callback(event):
    source = event.kwargs.get("source")
    # 普通 stop 与急停共用标志; 若急停外层已置位, 由外层负责清除。
    stopping_param = "/joy_node/stopping"
    already_stopping = rospy.get_param(stopping_param, False)
    if not already_stopping:
        rospy.set_param(stopping_param, True)
    try:
        _stop_callback_body(source)
    finally:
        if not already_stopping:
            rospy.set_param(stopping_param, False)


def _stop_callback_body(source):
    print_state_transition("stop", source, "initial")
    # 停止 WiFi 信息上报
    stop_wifi_info_report()
    # kill humanoid_robot and vr_remote_control
    subprocess.run(["tmux", "kill-session", "-t", HUMANOID_ROBOT_SESSION_NAME],
                  stderr=subprocess.DEVNULL)
    subprocess.run(["tmux", "kill-session", "-t", VR_REMOTE_CONTROL_SESSION_NAME],
                  stderr=subprocess.DEVNULL)
    kill_record_vr_rosbag()

    # 急停时清理 /hardware_prep_* 参数残留，避免硬件节点重新启动时
    # 读到蹲姿关节角导致站姿启动变蹲姿（与 ocs2_h12pro_node.py 的
    # _handle_emergency_stop 和 launch 文件的清零构成三层防护）。
    _STOP_CLEANUP_KEYS = (
        "/use_sit_init",
        "/hardware_sit_prep_ready",
        "/hardware_prep_joint_pos_deg",
        "/hardware_prep_joint_pos_offset_deg",
        "/hardware_prep_joint_pos_leg_first_deg",
        "/hardware_prep_joint_pos_arm_clear_deg",
        "/hardware_prep_moves",
        "/hardware_prep_two_phase",
        "/hardware_prep_reverse_leg_first",
        "/hardware_prep_reverse_arm_clear",
    )
    for key in _STOP_CLEANUP_KEYS:
        try:
            rospy.delete_param(key)
        except KeyError:
            pass

    manual_h12_init_state = rospy.get_param("manual_h12_init_state", "none")
    if "none" != manual_h12_init_state:
        # 此if分支为命令行启动机器人: joystick_type=h12，遥控器使用和服务启动相同的逻辑。
        # manual_h12_init_state为初始状态，其值为none表示当前是用服务启动的机器人。
        # manual_h12_init_state不是none表示是命令行启动的机器人，此时启动机器人程序没有使用tmux，需要额外关闭

        subprocess.run(["rosnode", "kill", "/nodelet_manager"],
                    stderr=subprocess.DEVNULL)

    reset_robot_action_state()

def arm_pose_callback(event):
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    current_arm_joint_state = event.kwargs.get("current_arm_joint_state")
    print_state_transition(trigger, source, "stance")
    try:
        call_change_arm_ctrl_mode_service(2)
        action_file_path = os.path.expanduser(f"{ACTION_FILE_FOLDER}/{trigger}.tact")
        start_frame_time, end_frame_time = get_start_end_frame_time(action_file_path)
        action_frames = frames_to_custom_action_data_ocs2(action_file_path, start_frame_time, current_arm_joint_state)
        req = create_bezier_request(action_frames, start_frame_time, end_frame_time+1)
        if plan_arm_trajectory_bezier_curve_client(req):
            rospy.loginfo("Plan arm trajectory bezier curve client call successful")
    except Exception as e:
        rospy.logerr(f"Error in arm_pose_callback: {e}")
    pass

# 等待动作完成的函数，增加超时机制
def wait_for_action_completion(timeout=10.0):
    """
    等待动作完成，直到 ROBOT_ACTION_STATUS 为 2 或超时。
    
    :param timeout: 超时时间（秒）
    """
    global ROBOT_ACTION_STATUS
    start_time = time.time()  # 记录开始时间
    while ROBOT_ACTION_STATUS != 2:
        if time.time() - start_time > timeout:  # 检查是否超时
            rospy.logwarn("等待动作完成超时，自动退出等待循环")
            break
        rospy.sleep(0.1)  # 等待0.1秒后再检查状态

# 执行动作的线程函数
def execute_arm_poses(arm_pose_names, mode_switch_event=None):
    global robot_action_executing
    for arm_pose in arm_pose_names:
        if arm_pose:  # 检查动作名称不为空
            rospy.loginfo(f"Executing arm pose: {arm_pose}")
            try:
                success, message = call_execute_arm_action(arm_pose)
                if success:
                    # 等待手臂模式切换完成（检测到动作开始执行）
                    rospy.loginfo(f"Waiting for arm mode switch to complete for action: {arm_pose}")
                    start_wait_time = time.time()
                    timeout = 5.0  # 5秒超时
                    
                    while not robot_action_executing and not rospy.is_shutdown():
                        if time.time() - start_wait_time > timeout:
                            rospy.logwarn(f"Timeout waiting for arm mode switch to complete for action: {arm_pose}")
                            # 超时未检测到模式切换完成，不通知音乐线程，音乐将不播放
                            return
                        rospy.sleep(0.01)
                    
                    if robot_action_executing:
                        rospy.loginfo(f"Arm mode switch completed for action: {arm_pose}, action is now executing")
                        # 只有在动作成功执行且模式切换完成后，才通知音乐线程可以开始播放
                        if mode_switch_event and not mode_switch_event.is_set():
                            mode_switch_event.set()
                    else:
                        rospy.logwarn(f"Arm mode switch not detected for action: {arm_pose}, music will not play")
                        # 未检测到模式切换完成，不通知音乐线程，音乐将不播放
                        return
                    
                    wait_for_action_completion(timeout=10.0)  # 等待动作完成
                else:
                    rospy.logwarn(f"Failed to execute arm pose {arm_pose}: {message}")
                    # 动作执行失败，不通知音乐线程，音乐将不播放
                    return
            except Exception as e:
                rospy.logerr(f"Failed to execute arm pose {arm_pose}: {e}")
                # 发生异常，不通知音乐线程，音乐将不播放
                return

# 播放音乐的线程函数
def play_music(music_names, mode_switch_event=None):
    # 如果有模式切换事件，等待模式切换完成后再播放音乐
    if mode_switch_event:
        rospy.loginfo("Waiting for arm mode switch to complete before playing music...")
        if not mode_switch_event.wait(timeout=10.0):  # 最多等待10秒
            rospy.logwarn("Timeout waiting for arm mode switch, action may have failed. Music will not play.")
            # 动作执行失败或超时，不播放音乐
            return
    
    # 只有在动作成功执行且模式切换完成后，才播放音乐
    for music in music_names:
        if music:  # 检查音乐名称不为空
            rospy.loginfo(f"Playing music: {music}")
            try:
                set_robot_play_music(music, 100)
            except Exception as e:
                rospy.logerr(f"Failed to play music {music}: {e}")

def customize_action_callback(event):
    global customize_config_data
    global comGaitSwitch_config_data

    # 打印动作类型
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "stance")
    action_index = {
        "customize_action_RR_A": 1,
        "customize_action_RR_B": 2,
        "customize_action_RR_C": 3,
        "customize_action_RR_D": 4,
        "customize_action_LL_A": 5,
        "customize_action_LL_B": 6,
        "customize_action_LL_C": 7,
        "customize_action_LL_D": 8,
    }.get(trigger)
    if action_index is not None:
        print_mode_transition(source, "stance", f"调用自定义动作{action_index}")
    try:
        # 根据 trigger 查找对应的配置
        if trigger in customize_config_data:
            action_config = customize_config_data[trigger]
            action_type = action_config.get("type", "action")  # 默认类型为action
            
            rospy.loginfo(f"Trigger: {trigger}")
            rospy.loginfo(f"Action Type: {action_type}")
            
            if action_type == "action":
                # 处理常规动作类型
                arm_pose_names = action_config.get("arm_pose_name", [])
                music_names = action_config.get("music_name", [])
                
                # 打印匹配到的动作和音乐信息
                rospy.loginfo(f"Received Arm Pose Names: {arm_pose_names}")
                rospy.loginfo(f"Received Music Names: {music_names}") 

                # 检查是否需要切换到质心规划模式或步态控制模式
                gait_control_interfaces = set(comGaitSwitch_config_data.get("gait_control_interface", []))
                com_control_interfaces = set(comGaitSwitch_config_data.get("com_control_interface", []))

                # 判断是否有匹配的接口
                matched_gait_interfaces = gait_control_interfaces.intersection(arm_pose_names)
                matched_com_interfaces = com_control_interfaces.intersection(arm_pose_names)

                # arm_pose_names移除接口
                arm_pose_names = [pose for pose in arm_pose_names if pose not in matched_gait_interfaces and pose not in matched_com_interfaces]
                rospy.loginfo(f"real Execute Arm Pose Names: {arm_pose_names}")

                if matched_gait_interfaces:
                    rospy.loginfo(f"Matched Gait Control Interfaces: {matched_gait_interfaces}")
                    # 在这里切换到步态控制模式的逻辑
                    for action_name in matched_gait_interfaces:
                        call_robot_control_mode_action(action_name)
                if matched_com_interfaces:
                    rospy.loginfo(f"Matched COM Control Interfaces: {matched_com_interfaces}")
                    # 在这里切换到质心规划模式的逻辑
                    for action_name in matched_com_interfaces:
                        call_robot_mpc_target_action(action_name)

                # 创建模式切换事件（用于同步动作执行和音乐播放）
                mode_switch_event = None
                if arm_pose_names and music_names:
                    mode_switch_event = threading.Event()

                # 创建线程执行动作和音乐
                if arm_pose_names:
                    arm_pose_thread = threading.Thread(target=execute_arm_poses, args=(arm_pose_names, mode_switch_event))
                    arm_pose_thread.start()

                if music_names:
                    music_thread = threading.Thread(target=play_music, args=(music_names, mode_switch_event))
                    music_thread.start()

                # 等待线程完成
                if arm_pose_names:
                    arm_pose_thread.join()
                if music_names:
                    music_thread.join()
                    
            elif action_type == "shell":
                # 处理shell命令类型
                command = action_config.get("command", "")
                if command:
                    rospy.loginfo(f"Executing shell command: {command}")
                    try:
                        process = subprocess.Popen(
                            command,
                            shell=True,
                            stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE,
                            text=True
                        )
                        stdout, stderr = process.communicate()
                        if process.returncode == 0:
                            rospy.loginfo(f"Command executed successfully. Output: {stdout}")
                        else:
                            rospy.logerr(f"Command failed with error: {stderr}")
                    except Exception as e:
                        rospy.logerr(f"Failed to execute shell command: {e}")
                else:
                    rospy.logwarn("No command specified for shell action type")
            else:
                rospy.logwarn(f"Unsupported action type: {action_type}")
        else:
            rospy.logwarn(f"No configuration found for trigger: {trigger}")
    except Exception as e:
        rospy.logerr(f"Error in customize_action_callback: {e}")

def record_vr_rosbag_callback(event):
    global record_vr_rosbag_pid
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "vr_remote_control")
    try:
        base_dir = os.path.expanduser(ROS_BAG_LOG_SAVE_PATH)
        current_date = datetime.datetime.now().strftime("%Y-%m-%d")
        date_folder = os.path.join(base_dir, current_date)
        if not os.path.exists(date_folder):
            os.makedirs(date_folder)
        
        base_filename = "vr_record"
        bag_file_base = os.path.join(date_folder, base_filename)
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d-%H-%M-%S")
        actual_bag_file = f"{bag_file_base}_{timestamp}.bag"  # 实际会被创建的文件路径
        
        command = [
            "rosbag",
            "record",
            "-o",
            bag_file_base
        ]

        for topic in record_topics:
            command.append(topic)

        process = subprocess.Popen(
            command,
            start_new_session=True,
        )
        record_vr_rosbag_pid = process.pid
    except Exception as e:
        rospy.logerr(f"Error in record_vr_rosbag_callback: {e}")


def kill_record_vr_rosbag():
    global record_vr_rosbag_pid
    if record_vr_rosbag_pid:
        os.kill(record_vr_rosbag_pid, signal.SIGINT)
        record_vr_rosbag_pid = None

def stop_record_vr_rosbag_callback(event):
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "vr_remote_control")
    kill_record_vr_rosbag()

def call_switch_controller_service(controller_name):
    """调用切换到指定控制器的服务
    注意：此服务不支持 vmp_controller，vmp_controller 需要使用 call_switch_to_vmp_controller_service()
    """
    service_name = "/humanoid_controller/switch_controller"
    try:
        current_controller_before = get_current_controller_name()
        rospy.loginfo(
            f"[ControllerSwitch] Request switch via '{service_name}': "
            f"from '{current_controller_before}' to '{controller_name}'"
        )
        rospy.wait_for_service(service_name, timeout=1.0)
        switch_client = rospy.ServiceProxy(service_name, switchController)
        response = switch_client(controller_name)
        if response.success:
            current_controller_after = get_current_controller_name()
            rospy.loginfo(
                f"[ControllerSwitch] Switch success: {response.message}. "
                f"Current controller is now '{current_controller_after}'"
            )
            print_mode_transition(current_controller_before, current_controller_after)
        else:
            current_controller_after = get_current_controller_name()
            rospy.logwarn(
                f"[ControllerSwitch] Switch failed: {response.message}. "
                f"Current controller remains '{current_controller_after}'"
            )
        return response.success
    except rospy.ServiceException as e:
        rospy.logerr(f"[ControllerSwitch] Service call to '{service_name}' failed: {e}")
        return False
    except rospy.ROSException as e:
        rospy.logerr(f"[ControllerSwitch] Service '{service_name}' not available: {e}")
        return False

def call_switch_to_vmp_controller_service():
    """调用切换到VMP控制器的专用服务
    使用新的服务接口：/humanoid_controller/switch_to_vmp_controller (std_srvs/Trigger)
    
    :return: bool, 服务调用结果
    """
    service_name = "/humanoid_controller/switch_to_vmp_controller"
    try:
        current_controller_before = get_current_controller_name()
        rospy.loginfo(
            f"[ControllerSwitch] Request switch via '{service_name}': "
            f"from '{current_controller_before}' to 'vmp_controller'"
        )
        rospy.wait_for_service(service_name, timeout=1.0)
        switch_client = rospy.ServiceProxy(service_name, Trigger)
        response = switch_client()
        if response.success:
            current_controller_after = get_current_controller_name()
            rospy.loginfo(
                f"[ControllerSwitch] VMP switch success: {response.message}. "
                f"Current controller is now '{current_controller_after}'"
            )
        else:
            current_controller_after = get_current_controller_name()
            rospy.logwarn(
                f"[ControllerSwitch] VMP switch failed: {response.message}. "
                f"Current controller remains '{current_controller_after}'"
            )
        return response.success
    except rospy.ServiceException as e:
        rospy.logerr(f"[ControllerSwitch] Service call to '{service_name}' failed: {e}")
        return False
    except rospy.ROSException as e:
        rospy.logerr(f"[ControllerSwitch] Service '{service_name}' not available: {e}")
        return False

def call_switch_to_dance_controller_service(dance_data=""):
    """调用切换到 Dance 控制器的专用服务
    使用 /humanoid_controller/switch_to_dance_controller (kuavo_msgs/SetString)，
    与 RLControllerManager.switchDanceControllerByStringCallback 一致：
    空字符串=舞蹈列表首项，"#0"/"#1"=下标，否则为控制器名称。

    :param dance_data: 请求 data 字段，默认 "" 为第一个舞蹈
    :return: bool, 服务调用结果
    """
    service_name = "/humanoid_controller/switch_to_dance_controller"
    try:
        current_controller_before = get_current_controller_name()
        rospy.loginfo(
            f"[ControllerSwitch] Request switch via '{service_name}': "
            f"from '{current_controller_before}' (data={repr(dance_data)})"
        )
        rospy.wait_for_service(service_name, timeout=1.0)
        switch_client = rospy.ServiceProxy(service_name, SetString)
        req = SetStringRequest()
        req.data = dance_data
        response = switch_client(req)
        if response.success:
            current_controller_after = get_current_controller_name()
            rospy.loginfo(
                f"[ControllerSwitch] Dance switch success: {response.message}. "
                f"Current controller is now '{current_controller_after}'"
            )
        else:
            current_controller_after = get_current_controller_name()
            rospy.logwarn(
                f"[ControllerSwitch] Dance switch failed: {response.message}. "
                f"Current controller remains '{current_controller_after}'"
            )
        return response.success
    except rospy.ServiceException as e:
        rospy.logerr(f"[ControllerSwitch] Service call to '{service_name}' failed: {e}")
        return False
    except rospy.ROSException as e:
        rospy.logerr(f"[ControllerSwitch] Service '{service_name}' not available: {e}")
        return False

def get_current_controller_name():
    """获取当前控制器名称
    :return: str, 当前控制器名称，如果获取失败返回 None
    """
    service_name = "/humanoid_controller/get_controller_list"
    try:
        rospy.wait_for_service(service_name, timeout=1.0)
        get_controller_client = rospy.ServiceProxy(service_name, getControllerList)
        response = get_controller_client()
        if response.success:
            current_controller = response.current_controller
            rospy.loginfo(f"Current controller: {current_controller} (index: {response.current_index})")
            return current_controller
        else:
            rospy.logwarn(f"Get controller list failed: {response.message}")
            return None
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call to '{service_name}' failed: {e}")
        return None
    except rospy.ROSException as e:
        rospy.logerr(f"Service '{service_name}' not available: {e}")
        return None

def get_active_amp_member_name(controller_name):
    """只有需要成员能力判定时读取成员状态，外层名称与循环索引保持不变。"""
    if controller_name != AMP_FAMILY_CONTROLLER:
        return controller_name
    try:
        return rospy.wait_for_message(
            "/humanoid_controller/amp_family/active_member", String, timeout=0.3
        ).data
    except rospy.ROSException as exc:
        rospy.logwarn(f"[AMPFamily] Active member is unavailable: {exc}")
        return None


def _set_depth_loco_restore_controller_name(controller_name):
    """记录进入 depth_loco_controller 之前的控制器名。"""
    global _depth_loco_restore_controller_name
    with _switch_controller_lock:
        _depth_loco_restore_controller_name = controller_name

def _get_depth_loco_restore_controller_name():
    """获取 depth_loco_controller 的恢复目标，不清空。"""
    global _depth_loco_restore_controller_name
    with _switch_controller_lock:
        return _depth_loco_restore_controller_name

def _clear_depth_loco_restore_controller_name():
    """清空 depth_loco_controller 的恢复目标。"""
    global _depth_loco_restore_controller_name
    with _switch_controller_lock:
        _depth_loco_restore_controller_name = None

def _release_switch_controller_cooldown():
    """释放 switch_controller 冷却期（在后台线程中调用）"""
    global _switch_controller_cooling_until
    time.sleep(SWITCH_CONTROLLER_COOLDOWN)
    with _switch_controller_lock:
        _switch_controller_cooling_until = 0.0
        rospy.loginfo("[SwitchController] Cooldown period ended. State transitions are now allowed.")

def is_switch_controller_in_cooldown():
    """检查 switch_controller 是否在冷却期内
    
    Returns:
        bool: True 表示在冷却期内，False 表示不在冷却期
    """
    global _switch_controller_cooling_until
    with _switch_controller_lock:
        current_time = time.time()
        if _switch_controller_cooling_until > current_time:
            return True
        return False

def clear_switch_controller_cooldown():
    """清除 switch_controller 的冷却期
    用于紧急停止等需要立即执行的状态转换
    """
    global _switch_controller_cooling_until
    with _switch_controller_lock:
        _switch_controller_cooling_until = 0.0
        rospy.loginfo("[SwitchController] Cooldown cleared by emergency stop or other critical operation.")

def switch_controller_callback(event):
    """切换控制器回调函数
    - 如果当前是 mpc，切换到 amp_controller
    - 如果当前是 amp_controller，切换回 mpc
    - 执行后设置冷却期，期间不允许其他状态转换
    """
    global _switch_controller_cooling_until
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "stance")
    try:
        current_controller = get_current_controller_name()
        
        if current_controller is None:
            rospy.logerr("[SwitchController] Failed to get current controller name. Cannot switch controller.")
            return
        
        current_controller_lower = current_controller.lower()
        
        success = False
        if current_controller_lower == "mpc":
            rospy.loginfo("[SwitchController] Current controller is MPC, switching to amp_controller")
            success = call_switch_controller_service("amp_controller")
            if not success:
                rospy.logwarn("[SwitchController] Failed to switch from MPC to amp_controller. Current controller remains MPC.")
        elif current_controller_lower in SWITCHABLE_AMP_CONTROLLERS:
            rospy.loginfo(f"[SwitchController] Current controller is {current_controller}, switching to MPC")
            success = call_switch_controller_service("mpc")
            if not success:
                rospy.logwarn(f"[SwitchController] Failed to switch from {current_controller} to MPC. Current controller remains {current_controller}.")
        else:
            rospy.logwarn(f"[SwitchController] Unknown controller type: {current_controller}. Cannot switch.")

        with _switch_controller_lock:
            _switch_controller_cooling_until = time.time() + SWITCH_CONTROLLER_COOLDOWN
            if success:
                rospy.loginfo(f"[SwitchController] Controller switched successfully. Cooldown period started. State transitions will be blocked for {SWITCH_CONTROLLER_COOLDOWN} seconds.")
            else:
                rospy.loginfo(f"[SwitchController] Cooldown period started (service call failed). State transitions will be blocked for {SWITCH_CONTROLLER_COOLDOWN} seconds.")
        
        # 在后台线程中等待冷却期结束
        cooldown_thread = threading.Thread(target=_release_switch_controller_cooldown, daemon=True)
        cooldown_thread.start()
        
    except Exception as e:
        rospy.logerr(f"Error in switch_controller_callback: {e}")

def _publish_and_wait_for_controller_switch(target_controller, timeout=3.0):
    """发布切换请求并等待 /humanoid_controller/controller_switch_event 确认

    先创建 subscriber 再 publish，避免 TOCTOU 竞态导致事件丢失。

    :param target_controller: 目标控制器名称
    :param timeout: 超时时间（秒）
    :return: bool, True 表示确认切换成功，False 表示超时
    """
    switch_event = threading.Event()
    request_time = time.time()

    def callback(msg):
        if (msg.to_controller.lower() == target_controller.lower() and
                msg.header.stamp.to_sec() >= request_time):
            switch_event.set()

    sub = rospy.Subscriber('/humanoid_controller/controller_switch_event',
                           ControllerSwitchEvent, callback)

    # 先建 subscriber，再 publish — 消除竞态窗口
    nav_switch_pub.publish(String(data=target_controller))
    rospy.loginfo(f"[DepthLocoSwitch] Published switch request to "
                  f"/humanoid_controller/nav_switch_rl_controller_by_name: {target_controller}")

    confirmed = switch_event.wait(timeout=timeout)
    sub.unregister()

    if confirmed:
        rospy.loginfo(f"[DepthLocoSwitch] Confirmed switch to '{target_controller}' via controller_switch_event")
    else:
        rospy.logwarn(f"[DepthLocoSwitch] Timeout ({timeout}s) waiting for switch to '{target_controller}'")

    return confirmed


def depth_loco_switch_callback(event):
    """切换走楼梯斜坡控制器回调函数
    - 如果当前是 RL 控制器（非 mpc），切换到 depth_loco_controller
    - 如果当前是 depth_loco_controller，切换回进入前的 RL 控制器
    - 通过话题 /humanoid_controller/nav_switch_rl_controller_by_name 发布切换请求
    - 订阅 /humanoid_controller/controller_switch_event 等待确认切换完成
    - 确认成功后设置冷却期；失败则清理 restore_record、不设冷却期允许重试
    """
    global _switch_controller_cooling_until
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "stance")

    # 不允许从 mpc 切换：depth_loco 是 RL 控制器，只能走 RL→RL 通道
    _FORBIDDEN_FROM_CONTROLLERS = {"mpc"}

    try:
        current_controller = get_current_controller_name()

        if current_controller is None:
            rospy.logerr("[DepthLocoSwitch] Failed to get current controller name. Cannot switch controller.")
            return

        current_controller_lower = current_controller.lower()

        target_controller = None
        is_entering_depth = False
        if current_controller_lower == "depth_loco_controller":
            # 退出 depth_loco：恢复到进入前记录的 RL 控制器
            restore_controller_name = _get_depth_loco_restore_controller_name()
            if restore_controller_name is None or restore_controller_name in _FORBIDDEN_FROM_CONTROLLERS:
                restore_controller_name = "amp_controller"
            target_controller = restore_controller_name
            rospy.loginfo(f"[DepthLocoSwitch] Switching back to {target_controller}")
        elif current_controller_lower in _FORBIDDEN_FROM_CONTROLLERS:
            rospy.logwarn(f"[DepthLocoSwitch] Current controller '{current_controller}' is not an RL controller."
                          f" Cannot switch to depth_loco_controller via navigation topic.")
            return
        else:
            # 任意 RL 控制器 → depth_loco_controller
            _set_depth_loco_restore_controller_name(current_controller_lower)
            target_controller = "depth_loco_controller"
            is_entering_depth = True
            rospy.loginfo(f"[DepthLocoSwitch] Switching from {current_controller_lower} to depth_loco_controller")

        if target_controller:
            confirmed = _publish_and_wait_for_controller_switch(target_controller, timeout=3.0)
            if confirmed:
                if not is_entering_depth:
                    _clear_depth_loco_restore_controller_name()
            else:
                if is_entering_depth:
                    _set_depth_loco_restore_controller_name(None)
                    rospy.logerr("[DepthLocoSwitch] Switch to depth_loco_controller not confirmed, restore record cleared")
                else:
                    rospy.logerr(f"[DepthLocoSwitch] Switch back to {target_controller} not confirmed, restore record kept")
                # 切换未确认，不设冷却期，允许用户立即重试
                return

        with _switch_controller_lock:
            _switch_controller_cooling_until = time.time() + SWITCH_CONTROLLER_COOLDOWN
            rospy.loginfo(f"[DepthLocoSwitch] Cooldown period started. State transitions will be blocked for {SWITCH_CONTROLLER_COOLDOWN} seconds.")

        cooldown_thread = threading.Thread(target=_release_switch_controller_cooldown, daemon=True)
        cooldown_thread.start()

    except Exception as e:
        rospy.logerr(f"Error in depth_loco_switch_callback: {e}")

def check_can_switch_to_vmp(event):
    """检查是否可以切换到VMP控制器
    条件：当前控制器或装配体的活动成员必须是 amp_controller
    :return: bool, True表示可以切换，False表示不能切换
    """
    try:
        current_controller = get_current_controller_name()
        
        if current_controller is None:
            rospy.logerr("[VMPController] Failed to get current controller name. Cannot switch to VMP controller mode.")
            return False
        
        current_controller_lower = current_controller.lower()
        
        if get_active_amp_member_name(current_controller_lower) != "amp_controller":
            rospy.logwarn(f"[VMPController] Cannot switch to VMP controller mode from '{current_controller}'. The active AMP member must be amp_controller.")
            return False
        
        return True
    except Exception as e:
        rospy.logerr(f"Error in check_can_switch_to_vmp: {e}")
        return False

def check_is_amp_controller(event):
    """检查当前控制器是否为 AMP 装配体或旧版平铺 AMP 控制器
    用于限制某些状态转换只能在 amp 控制器下执行（mpc 不支持）
    TODO：属于临时添加的回调函数，后续 mpc 支持 trot 之后删除此函数
    :return: bool, True表示当前是 amp 系列控制器，False表示不是
    """
    try:
        current_controller = get_current_controller_name()

        if current_controller is None:
            rospy.logwarn("[StanceTransition] Failed to get current controller name. Cannot switch to stance.")
            return False

        current_controller_lower = current_controller.lower()

        if current_controller_lower in SWITCHABLE_AMP_CONTROLLERS:
            return True
        else:
            rospy.logwarn(f"[StanceTransition] Cannot switch to stance from '{current_controller}'. An AMP controller is required.")
            return False
    except Exception as e:
        rospy.logerr(f"Error in check_is_amp_controller: {e}")
        return False

def vmp_controller_callback(event):
    """进入VMP控制模式回调函数
    从 amp_controller 切换到 vmp_controller
    使用新的服务接口：/humanoid_controller/switch_to_vmp_controller
    """
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    
    try:
        rospy.loginfo(f"[VMPController] Switching from amp_controller to vmp_controller")
        success = call_switch_to_vmp_controller_service()
        
        if not success:
            rospy.logerr("[VMPController] Failed to switch to vmp_controller")
            return
        
        rospy.loginfo("[VMPController] Successfully entered VMP controller mode")
        print_mode_transition("amp_controller", "vmp_controller")
        print_state_transition(trigger, source, "vmp_controller")
    except Exception as e:
        rospy.logerr(f"Error in vmp_controller_callback: {e}")
        return

def exit_vmp_controller_callback(event):
    """退出VMP控制模式回调函数
    从 vmp_controller 切换回 amp_controller
    """
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    
    try:
        rospy.loginfo("[VMPController] Exiting VMP controller mode, switching back to amp_controller")
        success = call_switch_controller_service("amp_controller")
        
        if not success:
            rospy.logerr("[VMPController] Failed to switch back to amp_controller.")
            return
        
        rospy.loginfo("[VMPController] Successfully switched back to amp_controller")
        print_mode_transition("vmp_controller", "amp_controller")
        print_state_transition(trigger, source, "stance")
    except Exception as e:
        rospy.logerr(f"Error in exit_vmp_controller_callback: {e}")
        return

def dance_controller_callback(event):
    """进入Dance控制模式：/humanoid_controller/switch_to_dance_controller (SetString, 默认首项舞蹈)"""
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")

    try:
        rospy.loginfo("[DanceController] Switching from amp_controller to dance_controller")
        success = call_switch_to_dance_controller_service()

        if not success:
            rospy.logerr("[DanceController] Failed to switch to dance_controller")
            return

        rospy.loginfo("[DanceController] Successfully entered Dance controller mode")
        print_mode_transition("amp_controller", "dance_controller")
        print_state_transition(trigger, source, "dance_controller")
    except Exception as e:
        rospy.logerr(f"Error in dance_controller_callback: {e}")
        return

def exit_dance_controller_callback(event):
    """退出Dance控制模式回调函数
    从 dance_controller 切换回 amp_controller
    """
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")

    try:
        rospy.loginfo("[DanceController] Exiting Dance controller mode, switching back to amp_controller")
        success = call_switch_controller_service("amp_controller")

        if not success:
            rospy.logerr("[DanceController] Failed to switch back to amp_controller.")
            return

        rospy.loginfo("[DanceController] Successfully switched back to amp_controller")
        print_mode_transition("dance_controller", "amp_controller")
        print_state_transition(trigger, source, "stance")
    except Exception as e:
        rospy.logerr(f"Error in exit_dance_controller_callback: {e}")
        return

def vmp_action_callback(event):
    """VMP动作回调函数（统一处理vmp_action_RL_A/B/C/D）
    从配置文件中读取action_name并发布到话题，同时支持音乐播放
    """
    global customize_config_data

    # 打印动作类型
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    print_state_transition(trigger, source, "vmp_controller")
    try:
        # 根据 trigger 查找对应的配置
        if trigger in customize_config_data:
            action_config = customize_config_data[trigger]
            
            # 获取action_name和music_name
            action_names = action_config.get("action_name", [])
            music_names = action_config.get("music_name", [])
            
            rospy.loginfo(f"VMP Received Action Names: {action_names}")
            rospy.loginfo(f"VMP Received Music Names: {music_names}") 

            # 调用服务执行VMP动作
            if action_names:
                for action_name in action_names:
                    if action_name and action_name.strip():  # 检查非空
                        rospy.loginfo(f"VMP Calling /humanoid_controllers/vmp_controller/trajectory/execute service with action name: {action_name}")
                        success, message = call_exec_vmp_action(action_name)
                        if success:
                            rospy.loginfo(f"VMP Action '{action_name}' executed successfully: {message}")
                        else:
                            rospy.logwarn(f"VMP Action '{action_name}' execution failed: {message}")
                        break

            # 播放音乐
            if music_names:
                music_thread = threading.Thread(target=play_music, args=(music_names,))
                music_thread.start()
        else:
            rospy.logwarn(f"VMP No configuration found for trigger: {trigger}")
    except Exception as e:
        rospy.logerr(f"Error in vmp_action_callback: {e}")


# ======================== G12 航空箱坐/站 ========================

SIT_STAND_ABORT_PARAM = "/sit_stand_abort"


def _is_sit_stand_aborted():
    """检查是否收到坐/站中断信号（CD 紧急停止触发）"""
    return rospy.get_param(SIT_STAND_ABORT_PARAM, False)


def _clear_sit_stand_abort():
    """清除坐/站中断信号"""
    try:
        rospy.delete_param(SIT_STAND_ABORT_PARAM)
    except KeyError:
        pass


class SitStandAbortedError(RuntimeError):
    """坐/站流程被急停中断或超时，用于阻止 transitions 库在 before 回调异常返回后修改状态。"""


# ── 坐/站进行中标志：阻断摇杆输入，FSM 尚未切换到 sit 时仍需屏蔽 ──

_sit_stand_in_progress = False
_sit_stand_lock = threading.Lock()


def is_sit_stand_in_progress():
    """坐/站回调执行中（含等待完成阶段），摇杆应被阻断"""
    with _sit_stand_lock:
        return _sit_stand_in_progress


def _set_sit_stand_in_progress():
    global _sit_stand_in_progress
    with _sit_stand_lock:
        _sit_stand_in_progress = True


def _clear_sit_stand_in_progress():
    global _sit_stand_in_progress
    with _sit_stand_lock:
        _sit_stand_in_progress = False


def _wait_for_topic_msg(topic, msg_type, timeout_sec, condition_fn=None):
    """订阅指定话题等待一条消息，支持中断检测。
    :param topic: 话题名
    :param msg_type: 消息类型
    :param timeout_sec: 超时秒数
    :param condition_fn: 可选，对消息的判断函数，返回 True 表示满足条件
    :return: (success, msg) — success=True 表示收到满足条件的消息
    """
    result = {"msg": None, "done": False}

    def _callback(msg):
        if condition_fn is None or condition_fn(msg):
            result["msg"] = msg
            result["done"] = True

    sub = rospy.Subscriber(topic, msg_type, _callback)
    start = time.time()
    while not result["done"] and not rospy.is_shutdown():
        if _is_sit_stand_aborted():
            rospy.logwarn("[SitStand] Aborted by emergency stop")
            sub.unregister()
            return False, None
        if time.time() - start > timeout_sec:
            rospy.logwarn("[SitStand] Timeout waiting for %s (%.1fs)", topic, timeout_sec)
            sub.unregister()
            return False, None
        rospy.sleep(0.5)
    sub.unregister()
    return result["done"], result["msg"]


def _wait_for_param_true(param_name, timeout_sec):
    """轮询 rosparam 直到值为 True，支持中断和超时"""
    start = time.time()
    while not rospy.is_shutdown():
        if _is_sit_stand_aborted():
            rospy.logwarn("[SitStand] Aborted by emergency stop")
            return False
        if rospy.get_param(param_name, False):
            return True
        if time.time() - start > timeout_sec:
            rospy.logwarn("[SitStand] Timeout waiting for param %s (%.1fs)", param_name, timeout_sec)
            return False
        rospy.sleep(0.5)
    return False


def _wait_for_service_response(service_name, timeout_sec):
    """轮询等待服务返回 ready_stance/launched，支持中断"""
    start = time.time()
    while not rospy.is_shutdown():
        if _is_sit_stand_aborted():
            rospy.logwarn("[SitStand] Aborted by emergency stop")
            return False
        try:
            client = rospy.ServiceProxy(service_name, Trigger)
            resp = client.call(TriggerRequest())
            if resp.success and resp.message in ["ready_stance", "launched"]:
                return True
        except (rospy.ServiceException, rospy.ROSException):
            pass
        if time.time() - start > timeout_sec:
            rospy.logwarn("[SitStand] Timeout waiting for %s (%.1fs)", service_name, timeout_sec)
            return False
        rospy.sleep(1.0)
    return False


# ── 条件函数 ──


def check_no_tact_action(event):
    """坐回条件：无 tact 动作在执行"""
    if robot_action_executing:
        rospy.logwarn("[SitStand] sit_down blocked: tact action is executing")
        return False
    return True


def check_is_mpc_controller(event):
    """坐回条件：当前控制器为 mpc"""
    current = get_current_controller_name()
    if current is None or current.lower() != "mpc":
        rospy.logwarn("[SitStand] sit_down blocked: current controller is '%s', not mpc", current)
        return False
    return True


def check_sit_sequence_complete(event):
    """起身条件：坐姿流程已完成"""
    complete = rospy.get_param("/seat_sit_sequence_complete", False)
    if not complete:
        rospy.logwarn("[SitStand] sit_to_stand blocked: sit sequence not complete")
        return False
    return True


# ── 回调函数 ──


def sit_down_callback(event):
    """stance → sit: 调 /humanoid/sit_down 服务，等完成"""
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    _clear_sit_stand_abort()
    _set_sit_stand_in_progress()
    try:
        try:
            rospy.wait_for_service("/humanoid/sit_down", timeout=3.0)
            client = rospy.ServiceProxy("/humanoid/sit_down", Trigger)
            resp = client.call(TriggerRequest())
            if not resp.success:
                rospy.logerr("[SitStand] sit_down service failed: %s", resp.message)
                raise SitStandAbortedError("sit_down service returned failure")
            rospy.loginfo("[SitStand] sit_down service called, waiting for sequence completion...")
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logerr("[SitStand] Failed to call /humanoid/sit_down: %s", e)
            raise SitStandAbortedError("sit_down service call failed") from e

        if not _wait_for_param_true("/seat_sit_sequence_complete", 60.0):
            raise SitStandAbortedError("Aborted during sit down wait")

        print_state_transition(trigger, source, "sit")
    finally:
        _clear_sit_stand_in_progress()


def sit_to_stand_callback(event):
    """起身：initial→stance（首次开机）或 sit→stance（坐姿起身）"""
    source = event.kwargs.get("source")
    trigger = event.kwargs.get("trigger")
    _clear_sit_stand_abort()
    _set_sit_stand_in_progress()

    try:
        if source == "initial":
            # 首次开机起身：use_sit_init 由 launch 文件 arg 权威设置，不在此预写
            rospy.loginfo("[SitStand] Launching robot with use_sit_init=true...")

            launch_humanoid_robot(event.kwargs.get("real_robot"), use_sit_init=True)

            rospy.loginfo("[SitStand] Waiting for hardware prep (real_launch_status)...")
            if not _wait_for_service_response("/humanoid_controller/real_launch_status", 120.0):
                raise SitStandAbortedError("Aborted during hardware prep wait")

            rospy.loginfo("[SitStand] Hardware prep done, calling real_initial_start...")
            call_real_initialize_srv()

            rospy.loginfo("[SitStand] Waiting for stand up complete (/bot_stand_up_complete)...")
            if not _wait_for_topic_msg("/bot_stand_up_complete", Int8, 120.0,
                                       condition_fn=lambda m: m.data == 1):
                raise SitStandAbortedError("Aborted during stand up wait")

            rospy.loginfo("[SitStand] Stand up complete!")
            print_state_transition(trigger, source, "stance")

        elif source == "sit":
            # 坐姿起身：调 /humanoid/stand_up → 等 /bot_stand_up_complete
            try:
                rospy.wait_for_service("/humanoid/stand_up", timeout=3.0)
                client = rospy.ServiceProxy("/humanoid/stand_up", Trigger)
                resp = client.call(TriggerRequest())
                if not resp.success:
                    rospy.logerr("[SitStand] stand_up service failed: %s", resp.message)
                    raise SitStandAbortedError("stand_up service returned failure")
                rospy.loginfo("[SitStand] stand_up service called, waiting for completion...")
            except (rospy.ServiceException, rospy.ROSException) as e:
                rospy.logerr("[SitStand] Failed to call /humanoid/stand_up: %s", e)
                raise SitStandAbortedError("stand_up service call failed") from e

            if not _wait_for_topic_msg("/bot_stand_up_complete", Int8, 60.0,
                                       condition_fn=lambda m: m.data == 1):
                raise SitStandAbortedError("Aborted during stand up from sit wait")

            rospy.loginfo("[SitStand] Stand up complete!")
            print_state_transition(trigger, source, "stance")

    finally:
        _clear_sit_stand_in_progress()
        # 无论成功/超时/abort，清理 use_sit_init 避免残留
        if source == "initial":
            try:
                rospy.delete_param("/use_sit_init")
            except KeyError:
                pass
        _clear_sit_stand_abort()
