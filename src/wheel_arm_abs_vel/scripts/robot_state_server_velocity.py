#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import legacy_dependencies

import os
import sys
import time
import json
import math
import queue
import rospy
import rospkg
import threading

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from kuavo_msgs.msg import sensorsData, lejuClawState

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../')))
import protos.robot_state_pb2 as robot_state_pb2

from udp_server_velocity import UDPServer
# voice_prompt_slot 在 noitom_hi5_hand_udp_python/scripts 下；本文件第 3 行的
# legacy_dependencies 已把该目录加入 sys.path（与 ik_ros_velocity.py:78 同一机制）。
# 两个包版本不一致（wheel_arm_abs_vel 更新而 noitom 未更新）时降级为关闭语音，
# 与下面 kuavo_msgs 的 try/except 保持同一策略，不让 ImportError 打挂整个节点。
try:
    from voice_prompt_slot import (  # type: ignore[import-not-found]
        VoicePromptSlot, mount_voice, voice_command_available)
    _VOICE_SLOT_ERROR = None
except Exception as _slot_exc:  # noqa: BLE001 - 混合版本部署的兜底
    VoicePromptSlot = None
    mount_voice = None
    voice_command_available = None
    _VOICE_SLOT_ERROR = _slot_exc

# 语音播报的生产入口消息。消息包未重建时降级为「voice 禁用」，绝不让 ImportError
# 冒泡到 monitor_quest3_velocity.py 的顶层 import —— 那会带走 10019 上行、控制转发
# 与 15170 三条链路。收窄到 (ImportError, AttributeError, TypeError) 是为了不吞编程错误。
_VOICE_IMPORT_ERROR = None
try:
    # 可选依赖：宿主无 ROS 时静态分析器无法解析，运行期由 except 降级。
    from kuavo_msgs.msg import VoicePromptEvent  # type: ignore
    _VOICE_MSG_AVAILABLE = True
except (ImportError, AttributeError, TypeError) as _voice_exc:
    VoicePromptEvent = None
    _VOICE_MSG_AVAILABLE = False
    _VOICE_IMPORT_ERROR = _voice_exc


def get_package_path(package_name):
    """获取 ROS 包的路径"""
    try:
        rospack = rospkg.RosPack()
        package_path = rospack.get_path(package_name)
        return package_path
    except rospkg.ResourceNotFound:
        return None


def get_end_effector_type():
    """
    获取末端执行器类型
    优先从 ROS 参数服务器获取，如果不存在则从 kuavo.json 配置文件读取
    """
    if rospy.has_param("/end_effector_type"):
        ee_type = rospy.get_param("/end_effector_type")
        print(f"\033[92mrobot_state_server: end_effector_type from rosparam: {ee_type}\033[0m")
        return ee_type

    # 从 kuavo.json 配置文件读取
    kuavo_assets_path = get_package_path("kuavo_assets")
    if kuavo_assets_path is None:
        print("\033[91mrobot_state_server: kuavo_assets package not found, using default ee_type: none\033[0m")
        return "none"

    robot_version = os.environ.get('ROBOT_VERSION', '40')
    config_file = os.path.join(kuavo_assets_path, f"config/kuavo_v{robot_version}/kuavo.json")

    try:
        with open(config_file, 'r') as f:
            config = json.load(f)
            ee_type = config.get("EndEffectorType", ["qiangnao", "qiangnao"])[0]
            print(f"\033[93mrobot_state_server: end_effector_type from kuavo.json: {ee_type}\033[0m")
            return ee_type
    except FileNotFoundError:
        print(f"\033[91mrobot_state_server: Config file not found: {config_file}, using default ee_type: none\033[0m")
        return "none"
    except (json.JSONDecodeError, KeyError, IndexError) as e:
        print(f"\033[91mrobot_state_server: Error reading config file: {e}, using default ee_type: none\033[0m")
        return "none"

class RobotSubscriber:
    """机器人数据订阅器类"""

    # 力反馈归一化常量
    MAX_FORCE_NEWTONS = 19.6  # 最大力值（牛顿），对应2kg重量
    VR_VIBRATION_MAX = 255    # VR振动强度最大值

    def __init__(self, ee_type="none", subscribe_sensor_data=False):
        self.ee_type = ee_type.lower()
        self.subscribe_sensor_data = subscribe_sensor_data

        # ROS callbacks only replace references; protobuf work belongs to the
        # consumer. This mailbox is exclusively for replaceable state, never RPCs.
        self._state_lock = threading.Lock()
        self._latest_state = {}

        # 设置订阅
        self._setup_subscription()

    def _setup_subscription(self):
        if self.subscribe_sensor_data:
            self.sensors_sub = rospy.Subscriber("/sensors_data_raw", sensorsData, self._sensors_callback)
            print(f"robot_state_server: Subscribed to /sensors_data_raw (sensor data)")

        # 根据末端执行器类型订阅对应话题
        if self.ee_type == "lejuclaw":
            self.ee_sub = rospy.Subscriber("/leju_claw_state", lejuClawState, self._lejuclaw_callback)
            print(f"robot_state_server: Subscribed to /leju_claw_state (leju claw) for ee_type: {self.ee_type}")
        elif self.ee_type in ["qiangnao", "qiangnao_touch", "revo2", "linker_hand"]:
            self.ee_sub = rospy.Subscriber("/dexhand/state", JointState, self._dexhand_callback)
            print(f"robot_state_server: Subscribed to /dexhand/state (dexhand) for ee_type: {self.ee_type}")
        else:
            print(f"robot_state_server: No end effector subscription for ee_type: {self.ee_type}")

        # 订阅手臂接触力反馈数据
        self.arm_force_sub = rospy.Subscriber("/state_estimate/arm_contact_force", Float64MultiArray, self._arm_force_callback)
        print(f"robot_state_server: Subscribed to /state_estimate/arm_contact_force (arm force feedback)")

    def _store_state(self, channel, msg):
        with self._state_lock:
            self._latest_state[channel] = msg

    def _take_state(self, channel):
        with self._state_lock:
            return self._latest_state.pop(channel, None)

    def _sensors_callback(self, msg):
        self._store_state("joint", msg)

    def _lejuclaw_callback(self, msg):
        self._store_state("ee", msg)

    def _dexhand_callback(self, msg):
        self._store_state("ee", msg)

    def _arm_force_callback(self, msg):
        self._store_state("force", msg)

    def _normalize_force(self, value):
        return min(self.VR_VIBRATION_MAX, max(
            0.0, value / self.MAX_FORCE_NEWTONS * self.VR_VIBRATION_MAX))

    def get_joint_state(self):
        msg = self._take_state("joint")
        if msg is None:
            return False, None
        state = robot_state_pb2.JointState()
        state.position[:] = msg.joint_data.joint_q
        state.velocity[:] = msg.joint_data.joint_v
        state.torque[:] = msg.joint_data.joint_torque
        return bool(state.position), state

    def get_ee_state(self):
        msg = self._take_state("ee")
        if msg is None:
            return False, None
        source = msg.data if self.ee_type == "lejuclaw" else msg
        count = 2 if self.ee_type == "lejuclaw" else 12
        state = robot_state_pb2.EndEffectorState()
        state.position[:] = source.position or [0.0] * count
        state.velocity[:] = source.velocity or [0.0] * count
        state.effort[:] = source.effort or [0.0] * count
        return bool(state.position), state

    def get_arm_force_feedback(self):
        msg = self._take_state("force")
        if msg is None or len(msg.data) < 9:
            return False, None
        # Preserve the existing left [0:3], right [6:9] wrench layout.
        state = robot_state_pb2.ArmForceFeedback()
        state.max_force.extend([
            self._normalize_force(max(abs(x) for x in msg.data[0:3])),
            self._normalize_force(max(abs(x) for x in msg.data[6:9]))])
        return True, state

class RobotStateServer:
    """机器人状态服务器主类"""

    def __init__(self, ee_type="none", host='0.0.0.0', udp_port=15170, publish_rate=20, subscribe_sensor_data=False, client_timeout=60):
        """初始化机器人状态服务器"""
        # 事件槽必须先构造：若它缺失，_get_robot_state() 里的 mount_voice 会抛
        # AttributeError，被外层 except 吞成 None，整条 15170 状态流全灭。
        # 这个顺序不可调换。
        self.voice_prompt = VoicePromptSlot() if VoicePromptSlot is not None else None
        self.voice_prompt_sub = None

        self.ee_type = ee_type.lower()
        self.host = host
        self.udp_port = udp_port
        self.publish_rate = float(rospy.get_param("~robot_state_publish_rate_hz", publish_rate))
        if self.publish_rate <= 0 or not math.isfinite(self.publish_rate):
            raise ValueError("robot_state_publish_rate_hz must be finite and positive")
        self.client_timeout = float(rospy.get_param("~robot_state_client_timeout_sec", client_timeout))
        if self.client_timeout <= 0 or not math.isfinite(self.client_timeout):
            raise ValueError("robot_state_client_timeout_sec must be finite and positive")
        self.running = False
        self.message_id = 0

        # 创建机器人订阅器
        self.robot_subscriber = RobotSubscriber(ee_type=self.ee_type, subscribe_sensor_data=subscribe_sensor_data)

        # 物品质量与力响应队列
        self.item_mass_force_response_queue = queue.Queue(maxsize=100)

    def _start_voice_prompt_subscriber(self):
        """订阅 /quest3/voice_prompt；失败只关 voice，不影响进程启动。"""
        if mount_voice is None:
            rospy.logwarn(
                "voice prompt 已禁用：noitom_hi5_hand_udp_python 的 "
                "voice_prompt_slot.py 不可用（多为两个包版本不一致）：%s",
                _VOICE_SLOT_ERROR,
            )
            return
        if not _VOICE_MSG_AVAILABLE:
            rospy.logwarn(
                "voice prompt 已禁用：无法导入 kuavo_msgs/VoicePromptEvent"
                "（多为消息包未重建，先 `catkin build kuavo_msgs` 并重源 devel）：%s",
                _VOICE_IMPORT_ERROR,
            )
            return
        try:
            self.voice_prompt_sub = rospy.Subscriber(
                '/quest3/voice_prompt', VoicePromptEvent,
                self._voice_prompt_callback, queue_size=10)
        except Exception as exc:
            self.voice_prompt_sub = None
            rospy.logwarn("voice prompt 订阅失败，已禁用（其余功能不受影响）：%s", exc)
            return

        # pb2 落后时事件会被静默丢弃（push 恒 False、snapshot 恒 None），
        # 只有这里能报警：否则现场只能看到「15170 正常但头显没声音」。
        if not voice_command_available():
            rospy.logwarn(
                "voice prompt 已订阅，但 protos/robot_state_pb2.py 缺少 "
                "VoicePromptCommand，事件会被丢弃（先重新生成 pb2）")
        else:
            rospy.loginfo("voice prompt 已启用：/quest3/voice_prompt -> RobotState.voice")

    def _voice_prompt_callback(self, msg):
        """ROS 回调：把事件投进事件槽（单槽、最后写入胜出）。"""
        if self.voice_prompt is None:  # 槽缺失时不订阅，这里只是兜底
            return
        # 字段由 ROS 消息类型保证已是 int/bool，不做多余转换（转换失败会打挂回调）。
        self.voice_prompt.push(
            msg.voice_code, msg.priority, msg.interrupt, msg.ttl_ms, msg.reason)

    def start(self):
        """启动服务器

        Returns:
            bool: 启动是否成功
        """
        try:
            print(f"\033[92mRobot State Server: {self.host}:{self.udp_port}, Rate {self.publish_rate}Hz, ee_type: {self.ee_type}\033[0m")

            # 语音入口必须置于 UDPServer 创建之前：端口占用时 start() 会直接
            # 早退，订阅分支就完全不走，降级验证的「恰好一条 warn」会变 0 条。
            self._start_voice_prompt_subscriber()

            # 创建UDP服务器
            self.udp_server = UDPServer(host=self.host, port=self.udp_port, client_timeout=self.client_timeout)

            # 启动UDP服务器
            if not self.udp_server.start():
                print(f"\033[91mFailed to start UDP server on port {self.udp_port}\033[0m")
                return False

            # 启动发布线程
            self.running = True
            self.publish_thread = threading.Thread(target=self._publish_loop, daemon=True)
            self.publish_thread.start()

            print("\033[92mRobot State Server started successfully!\033[0m")
            return True

        except Exception as e:
            print(f"Failed to start server: {e}")
            self.stop()
            return False

    def stop(self):
        """停止服务器"""
        if self.running:
            self.running = False
            print("\033[91mStopping Robot State Server...\033[0m")
            if hasattr(self, 'udp_server'):
                self.udp_server.stop()
                print("\033[92mRobot State Server stopped!\033[0m")
        print("\033[91mRobot State Server stopped!\033[0m")

    def add_item_mass_force_response(self, response):
        """添加物品质量与力响应到队列

        Args:
            response: hand_wrench_srv_pb2.ItemMassForceResponse 消息
        """
        try:
            if self.item_mass_force_response_queue.full():
                # 如果队列满了，移除最旧的响应
                try:
                    self.item_mass_force_response_queue.get_nowait()
                except queue.Empty:
                    pass
            self.item_mass_force_response_queue.put_nowait(response)
        except Exception as e:
            print(f"Error adding item mass force response: {e}")

    def _process_item_mass_force_response(self):
        """从队列中获取物品质量与力响应

        Returns:
            hand_wrench_srv_pb2.ItemMassForceResponse 或 None
        """
        try:
            return self.item_mass_force_response_queue.get_nowait()
        except queue.Empty:
            return None
    def _publish_loop(self):
        """发布循环"""
        # Also cover the publisher embedded in the Python Quest monitor. Only
        # this observation thread moves; the monitor's input threads do not.
        from tools.background_fence import apply_background_fence
        apply_background_fence()
        rate = rospy.Rate(self.publish_rate)

        while self.running and not rospy.is_shutdown():
            try:
                # 获取当前状态
                robot_state = self._get_robot_state()

                if robot_state:
                    # 通过UDP发送状态
                    self.udp_server.broadcast(robot_state)

                rate.sleep()

            except Exception as e:
                print(f"Error in publish loop: {e}")

    def _get_robot_state(self):
        """
        获取当前机器人状态并转换为protobuf格式

        Returns:
            robot_state_pb2.RobotState: 机器人状态protobuf消息
        """
        try:
            # 创建机器人状态消息
            robot_state = robot_state_pb2.RobotState()

            # 设置消息头
            self.message_id += 1
            robot_state.header.id = self.message_id
            robot_state.header.timestamp = int(time.time() * 1e9)  # 纳秒时间戳

            # 获取关节状态
            joint_valid, joint_state = self.robot_subscriber.get_joint_state()
            if joint_valid:
                robot_state.joint_state.CopyFrom(joint_state)

            ee_valid, ee_state = self.robot_subscriber.get_ee_state()
            if ee_valid and ee_state:
                robot_state.ee_state.CopyFrom(ee_state)

            # 获取物品质量与力响应
            item_mass_force_response = self._process_item_mass_force_response()
            if item_mass_force_response:
                robot_state.item_mass_force_response.CopyFrom(item_mass_force_response)

            # 获取手臂力反馈数据
            arm_force_valid, arm_force = self.robot_subscriber.get_arm_force_feedback()
            if arm_force_valid and arm_force:
                robot_state.arm_force_feedback.CopyFrom(arm_force)

            # 头显语音播报事件。mount_voice 内部独立兜底，失败只丢 voice 字段，
            # 关节/末端/力反馈照常下发；不要把这里改成内联 try。
            if mount_voice is not None and self.voice_prompt is not None:
                mount_voice(robot_state, self.voice_prompt)

            return robot_state

        except Exception as e:
            print(f"Error creating robot state: {e}")
            return None


def main():
    """主函数"""
    # 初始化ROS节点
    rospy.init_node('robot_state_server', anonymous=False)

    # 获取末端执行器类型（优先从 ROS 参数，否则从 kuavo.json 读取）
    ee_type = get_end_effector_type()

    # 创建并启动服务器
    subscribe_sensor_data = True  # 订阅 sensors_data_raw
    server = RobotStateServer(ee_type=ee_type, udp_port=15170, publish_rate=20, subscribe_sensor_data=subscribe_sensor_data)

    try:
        if server.start():
            rospy.spin()
        else:
            print(f"\033[91mFailed to start Robot State Server\033[0m")
            sys.exit(1)
    except KeyboardInterrupt:
        server.stop()
    except Exception as e:
        print(f"Server error: {e}")
        server.stop()
        sys.exit(1)


if __name__ == "__main__":
    main()
