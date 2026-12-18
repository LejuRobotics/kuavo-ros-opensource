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

import yaml
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String, UInt8MultiArray
from kuavo_msgs.msg import sensorsData, lejuClawState
import protos.hand_wrench_srv_pb2 as hand_wrench_srv_pb2
try:
    from wheel_arm_abs_vel.msg import VrHapticEvent, VrRigidTeleopFrame
except ImportError:
    VrHapticEvent = None
    VrRigidTeleopFrame = None

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../')))
import protos.robot_state_pb2 as robot_state_pb2

from udp_server_velocity import UDPServer
# voice_prompt_slot 在 noitom_hi5_hand_udp_python/scripts 下，已由 legacy_dependencies 加入 sys.path。
# 混合版本部署或缺少 kuavo_msgs/VoicePromptEvent 时降级关闭对应语音入口，绝不打挂 15170 状态流。
try:
    from voice_prompt_slot import (  # type: ignore[import-not-found]
        VoicePromptSlot, mount_voice, voice_command_available)
    _VOICE_SLOT_ERROR = None
except Exception as _slot_exc:  # noqa: BLE001 - 混合版本部署兜底
    VoicePromptSlot = None
    mount_voice = None
    voice_command_available = None
    _VOICE_SLOT_ERROR = _slot_exc

_VOICE_IMPORT_ERROR = None
try:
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
    if not os.path.exists(config_file) and robot_version.isdigit() and int(robot_version) >= 1000:
        legacy_version = int(robot_version) % 100
        legacy_file = os.path.join(kuavo_assets_path, f"config/kuavo_v{legacy_version}/kuavo.json")
        if os.path.exists(legacy_file):
            config_file = legacy_file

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
    VOICE_RESEND_WINDOW_S = 1.5     # 新语音事件在 1.5 s 内随 15170 周期包重发防丢包
    VOICE_DEFAULT_TTL_MS = 2000     # 默认播报有效期 (ms)
    VOICE_REJECT_THROTTLE_S = 3.0   # 201~205 同一 voice_code 3 秒防抖

    def __init__(self, ee_type="none", subscribe_sensor_data=False, voice_prompt=None):
        self.ee_type = ee_type.lower()
        self.subscribe_sensor_data = subscribe_sensor_data

        # ROS callbacks only replace references; protobuf work belongs to the
        # consumer. This mailbox is exclusively for replaceable state, never RPCs.
        self._state_lock = threading.Lock()
        self._latest_state = {}
        self._haptic_lock = threading.Lock()
        self._active_haptic = None
        self._trailing_zero_pending = False
        self._last_contact_force = None
        self.voice_prompt = (
            voice_prompt if voice_prompt is not None
            else (VoicePromptSlot() if VoicePromptSlot is not None else None)
        )
        self._voice_lock = threading.Lock()
        self._voice_burst_remaining = 0
        self._last_voice_code_ts = {}      # {voice_code: last_ev_monotonic_s} for 201~205
        self._on_haptic_wakeup = None
        self._on_vr_activity = None
        self._last_vr_activity_notify = 0.0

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

        # 订阅刚体遥操作震动与头显语音事件，复用 15170 端口 ArmForceFeedback(5) + VoicePromptCommand(6) 独立解耦下发
        if VrHapticEvent is not None:
            self.haptic_sub = rospy.Subscriber("/wheel_arm/vr_haptic_event", VrHapticEvent, self._haptic_callback, queue_size=16)
            print("robot_state_server: Subscribed to /wheel_arm/vr_haptic_event (Quest 15170 haptic + voice bridge)")
        if VrRigidTeleopFrame is not None:
            self.vr_frame_sub = rospy.Subscriber("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, self._vr_frame_callback, queue_size=1)

    def _store_state(self, channel, msg):
        now = time.monotonic()
        with self._state_lock:
            self._latest_state[channel] = (now, msg)

    def _peek_state(self, channel, max_age_s=None):
        now = time.monotonic()
        with self._state_lock:
            item = self._latest_state.get(channel)
        if item is None:
            return None
        if isinstance(item, tuple) and len(item) == 2:
            ts, msg = item
            if max_age_s is not None and (now - ts) > max_age_s:
                return None
            return msg
        return item

    def _take_state(self, channel):
        with self._state_lock:
            item = self._latest_state.pop(channel, None)
        if isinstance(item, tuple) and len(item) == 2:
            return item[1]
        return item

    def _sensors_callback(self, msg):
        self._store_state("joint", msg)

    def _lejuclaw_callback(self, msg):
        self._store_state("ee", msg)

    def _dexhand_callback(self, msg):
        self._store_state("ee", msg)

    def _arm_force_callback(self, msg):
        self._store_state("force", msg)

    def _vr_frame_callback(self, _msg):
        cb = self._on_vr_activity
        if cb is None:
            return
        now = time.monotonic()
        if (now - self._last_vr_activity_notify) >= 2.0:
            self._last_vr_activity_notify = now
            cb()

    def _haptic_callback(self, ev):
        now = time.monotonic()
        pattern = int(getattr(ev, "pattern", 0))
        pulse_ms = int(getattr(ev, "pulse_ms", 0))
        priority = int(getattr(ev, "priority", 0))
        voice_code = int(getattr(ev, "voice_code", 0))
        should_wakeup = False

        # 1. Haptic envelope (decoupled: pure voice events with pattern == 0 never trigger vibration).
        if pattern != 0 and pulse_ms > 0:
            count = max(1, int(getattr(ev, "pulse_count", 1)))
            gap_ms = max(0, int(getattr(ev, "gap_ms", 0))) if count > 1 else 0
            amp = max(0.0, min(1.0, float(getattr(ev, "amplitude", 0.0)))) * self.VR_VIBRATION_MAX
            hand_mask = int(getattr(ev, "hand_mask", 3))
            pulse_s = pulse_ms * 1e-3
            gap_s = gap_ms * 1e-3
            total_s = count * pulse_s + max(0, count - 1) * gap_s
            with self._haptic_lock:
                accept_haptic = True
                if self._active_haptic is not None:
                    prev_end, prev_prio = self._active_haptic[4], self._active_haptic[7]
                    if now < prev_end and priority < prev_prio:
                        accept_haptic = False
                if accept_haptic:
                    self._active_haptic = (now, pulse_s, gap_s, count, now + total_s, amp, hand_mask, priority)
                    self._trailing_zero_pending = True
                    should_wakeup = True

        # 2. Voice prompt (decoupled via VoicePromptSlot: voice_code == 0 or out-of-range never overwrites active voice).
        if voice_code > 0:
            ttl_ms = int(getattr(ev, "voice_ttl_ms", 0)) or self.VOICE_DEFAULT_TTL_MS
            interrupt = bool(getattr(ev, "voice_interrupt", False))
            reason = getattr(ev, "reason", "")
            gen_ns = int(getattr(ev, "generated_monotonic_ns", 0))
            ev_ts = gen_ns * 1e-9 if gen_ns > 0 else now
            if self.push_voice_prompt(
                voice_code, priority, interrupt, ttl_ms, reason,
                source_ts=ev_ts, throttle_rejects=True, notify_wakeup=False,
            ):
                should_wakeup = True

        wakeup = self._on_haptic_wakeup if should_wakeup else None
        if wakeup is not None:
            wakeup()

    def push_voice_prompt(self, voice_code, priority=0, interrupt=False, ttl_ms=2000,
                          reason="", source_ts=None, throttle_rejects=False, notify_wakeup=True):
        """统一语音事件入口（共享单调时钟 event_seq、区间校验、高优 2 帧保护与字段安全 clamp）。"""
        if self.voice_prompt is None:
            return False
        ev_ts = time.monotonic() if source_ts is None else float(source_ts)
        is_reject_code = (
            isinstance(voice_code, int)
            and not isinstance(voice_code, bool)
            and 201 <= voice_code <= 205
        )
        with self._voice_lock:
            if throttle_rejects and is_reject_code:
                if (ev_ts - self._last_voice_code_ts.get(voice_code, -1e9)) < self.VOICE_REJECT_THROTTLE_S:
                    return False
            if not self.voice_prompt.push(voice_code, priority, interrupt, ttl_ms, reason):
                return False
            if throttle_rejects and is_reject_code:
                self._last_voice_code_ts[voice_code] = ev_ts
            # 高优事件 (priority >= 2，如 301 停止) 立即安排 2 帧间隔 10ms 突发推送，
            # 既抗 Wi-Fi 短丢包又快速完成 VoicePromptSlot 的 2 帧首帧保护窗口。
            burst_add = 2 if (isinstance(priority, int) and not isinstance(priority, bool) and priority >= 2) else 1
            self._voice_burst_remaining = min(4, self._voice_burst_remaining + burst_add)
        if notify_wakeup and self._on_haptic_wakeup is not None:
            self._on_haptic_wakeup()
        return True

    def has_active_haptic(self):
        with self._haptic_lock:
            return self._active_haptic is not None or self._trailing_zero_pending

    def has_pending_voice_push(self):
        with self._voice_lock:
            return self._voice_burst_remaining > 0

    def consume_voice_burst_frame(self):
        with self._voice_lock:
            if self._voice_burst_remaining > 0:
                self._voice_burst_remaining -= 1
                return True
            return False

    def get_voice_prompt(self):
        if self.voice_prompt is None:
            return False, None
        cmd = self.voice_prompt.snapshot()
        return (cmd is not None), cmd

    def _sample_haptic_envelope(self, now=None):
        if now is None:
            now = time.monotonic()
        with self._haptic_lock:
            if self._active_haptic is None:
                if self._trailing_zero_pending:
                    self._trailing_zero_pending = False
                    return True, 0.0, 0.0
                return False, 0.0, 0.0
            start_ts, pulse_s, gap_s, count, end_ts, amp, hand_mask, _prio = self._active_haptic
            if now >= end_ts:
                self._active_haptic = None
                if self._trailing_zero_pending:
                    self._trailing_zero_pending = False
                    return True, 0.0, 0.0
                return False, 0.0, 0.0
            elapsed = max(0.0, now - start_ts)
            if count <= 1 or (pulse_s + gap_s) <= 0.0:
                in_pulse = elapsed < pulse_s
            else:
                cycle = pulse_s + gap_s
                idx = int(elapsed // cycle)
                in_pulse = (idx < count) and ((elapsed - idx * cycle) < pulse_s)
            val = amp if in_pulse else 0.0
            return True, (val if (hand_mask & 1) else 0.0), (val if (hand_mask & 2) else 0.0)

    def _normalize_force(self, value):
        return min(self.VR_VIBRATION_MAX, max(
            0.0, value / self.MAX_FORCE_NEWTONS * self.VR_VIBRATION_MAX))

    def get_joint_state(self):
        msg = self._peek_state("joint", max_age_s=5.0)
        state = robot_state_pb2.JointState()
        if msg is None:
            state.position.extend([0.0] * 28)
            state.velocity.extend([0.0] * 28)
            state.torque.extend([0.0] * 28)
            return True, state
        state.position[:] = msg.joint_data.joint_q
        state.velocity[:] = msg.joint_data.joint_v
        state.torque[:] = msg.joint_data.joint_torque
        return bool(state.position), state

    def get_ee_state(self):
        msg = self._peek_state("ee", max_age_s=15.0)
        count = 2 if self.ee_type == "lejuclaw" else 12
        state = robot_state_pb2.EndEffectorState()
        if msg is None:
            state.position.extend([0.0] * count)
            state.velocity.extend([0.0] * count)
            state.effort.extend([0.0] * count)
            return True, state
        source = msg.data if self.ee_type == "lejuclaw" else msg
        state.position[:] = source.position or [0.0] * count
        state.velocity[:] = source.velocity or [0.0] * count
        state.effort[:] = source.effort or [0.0] * count
        return bool(state.position), state

    def get_arm_force_feedback(self):
        msg = self._take_state("force")
        now = time.monotonic()
        force_valid = False
        f_left = 0.0
        f_right = 0.0
        if msg is not None and len(msg.data) >= 9:
            # Preserve the existing left [0:3], right [6:9] wrench layout.
            f_left = self._normalize_force(max(abs(x) for x in msg.data[0:3]))
            f_right = self._normalize_force(max(abs(x) for x in msg.data[6:9]))
            self._last_contact_force = (now, f_left, f_right)
            force_valid = True
        haptic_valid, h_left, h_right = self._sample_haptic_envelope(now)
        if not force_valid and not haptic_valid:
            return False, None
        if haptic_valid and not force_valid and self._last_contact_force is not None and (now - self._last_contact_force[0]) <= 0.15:
            f_left, f_right = self._last_contact_force[1], self._last_contact_force[2]
        state = robot_state_pb2.ArmForceFeedback()
        state.max_force.extend([max(f_left, h_left), max(f_right, h_right)])
        return True, state

class RobotStateServer:
    """机器人状态服务器主类"""

    def __init__(self, ee_type="none", host='0.0.0.0', udp_port=15170, publish_rate=20, subscribe_sensor_data=False, client_timeout=3600):
        """初始化机器人状态服务器"""
        # 事件槽必须先构造：避免 _get_robot_state() 访问 voice_prompt 时异常导致 15170 断流。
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
        self._haptic_wakeup = threading.Event()
        self.robot_subscriber = RobotSubscriber(
            ee_type=self.ee_type,
            subscribe_sensor_data=subscribe_sensor_data,
            voice_prompt=self.voice_prompt,
        )
        self.robot_subscriber._on_haptic_wakeup = self._haptic_wakeup.set

        # 物品质量与力响应队列及 10019->15170 请求桥接
        self.item_mass_force_response_queue = queue.Queue(maxsize=100)
        self._hand_wrench_cfg_pub = rospy.Publisher("/quest3/hand_wrench_config", Float64MultiArray, queue_size=4)
        self._hand_wrench_case_pub = rospy.Publisher("/quest3/set_hand_wrench_case", String, queue_size=4)
        self._item_mass_req_sub = rospy.Subscriber(
            "/quest3/item_mass_force_request_raw", UInt8MultiArray, self._on_item_mass_force_request_raw, queue_size=8)

    def _start_voice_prompt_subscriber(self):
        """订阅 /quest3/voice_prompt（与 /wheel_arm/vr_haptic_event 共用同一 VoicePromptSlot）。"""
        if mount_voice is None or self.voice_prompt is None:
            rospy.logwarn(
                "voice prompt 已禁用：noitom_hi5_hand_udp_python 的 "
                "voice_prompt_slot.py 不可用（多为两个包版本不一致）：%s",
                _VOICE_SLOT_ERROR,
            )
            return
        if not voice_command_available():
            rospy.logwarn(
                "voice prompt 不可用：protos/robot_state_pb2.py 缺少 "
                "VoicePromptCommand，事件会被丢弃（先重新生成 pb2）")
        if not _VOICE_MSG_AVAILABLE:
            rospy.logwarn(
                "/quest3/voice_prompt 入口已降级：无法导入 kuavo_msgs/VoicePromptEvent"
                "（未重编 kuavo_msgs 时不影响 /wheel_arm/vr_haptic_event 语音链路）：%s",
                _VOICE_IMPORT_ERROR,
            )
            return
        try:
            self.voice_prompt_sub = rospy.Subscriber(
                "/quest3/voice_prompt", VoicePromptEvent,
                self._voice_prompt_callback, queue_size=10)
        except Exception as exc:
            self.voice_prompt_sub = None
            rospy.logwarn("/quest3/voice_prompt 订阅失败，已降级（其余功能不受影响）：%s", exc)
            return
        if voice_command_available():
            rospy.loginfo("voice prompt 已启用：/quest3/voice_prompt & /wheel_arm/vr_haptic_event -> RobotState.voice")

    def _voice_prompt_callback(self, msg):
        """ROS 回调：把外部 /quest3/voice_prompt 事件投进统一 VoicePromptSlot 并唤醒立即下发。"""
        self.robot_subscriber.push_voice_prompt(
            msg.voice_code, msg.priority, msg.interrupt, msg.ttl_ms, msg.reason,
            throttle_rejects=False,
        )

    def start(self):
        """启动服务器

        Returns:
            bool: 启动是否成功
        """
        try:
            print(f"\033[92mRobot State Server: {self.host}:{self.udp_port}, Rate {self.publish_rate}Hz, ee_type: {self.ee_type}\033[0m")

            # 语音入口置于 UDPServer 之前，确保端口冲突早退时也能输出诊断告警。
            self._start_voice_prompt_subscriber()

            # 创建UDP服务器
            self.udp_server = UDPServer(host=self.host, port=self.udp_port, client_timeout=self.client_timeout)

            self.robot_subscriber._on_vr_activity = lambda: self.udp_server.refresh_active_leases()

            # 启动UDP服务器
            if not self.udp_server.start():
                print(f"\033[91mFailed to start UDP server on port {self.udp_port}\033[0m")
                return False

            # 启动发布线程
            self.running = True
            self.publish_thread = threading.Thread(target=self._publish_loop, daemon=True)
            self.publish_thread.start()
            self.haptic_burst_thread = threading.Thread(target=self._haptic_burst_loop, daemon=True)
            self.haptic_burst_thread.start()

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
            self._haptic_wakeup.set()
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

    def _load_hand_wrench_presets(self):
        pkg = get_package_path("noitom_hi5_hand_udp_python")
        if not pkg:
            return []
        cfg_file = os.path.join(pkg, "config", "vr_teleop.yaml")
        if not os.path.exists(cfg_file):
            return []
        try:
            with open(cfg_file, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            out = []
            for key, val in (data.get("hand_wrench_cases") or {}).items():
                if not isinstance(val, dict):
                    continue
                item = hand_wrench_srv_pb2.ItemMassForce(
                    case_name=str(key),
                    description=str(val.get("description", "")),
                    item_mass=float(val.get("item_mass", 0.0)),
                    lforce_x=float(val.get("lforce_x", 0.0)),
                    lforce_y=float(val.get("lforce_y", 0.0)),
                    lforce_z=float(val.get("lforce_z", 0.0)),
                )
                out.append(item)
            return out
        except Exception as exc:
            rospy.logwarn_throttle(5.0, f"robot_state_server: failed reading vr_teleop.yaml: {exc}")
            return []

    def _on_item_mass_force_request_raw(self, msg):
        if not msg or not msg.data:
            return
        try:
            req = hand_wrench_srv_pb2.ItemMassForceRequest()
            req.ParseFromString(bytes(msg.data))
            resp = hand_wrench_srv_pb2.ItemMassForceResponse()
            resp.operation = req.operation
            if req.operation == hand_wrench_srv_pb2.ItemMassForceOperation.GET:
                presets = self._load_hand_wrench_presets()
                resp.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.SUCCESS
                resp.description = f"Retrieved {len(presets)} configurations"
                resp.item_mass_forces.extend(presets)
            elif req.operation == hand_wrench_srv_pb2.ItemMassForceOperation.SET:
                d = req.data
                arr = Float64MultiArray()
                arr.data = [d.item_mass, d.lforce_x, d.lforce_y, d.lforce_z, d.lforce_x, -d.lforce_y, d.lforce_z]
                self._hand_wrench_cfg_pub.publish(arr)
                if d.case_name:
                    self._hand_wrench_case_pub.publish(String(data=d.case_name))
                resp.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.SUCCESS
                resp.description = "Applied hand wrench configuration"
            else:
                resp.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.INVALID_REQUEST
                resp.description = "Unsupported operation"
            try:
                self.item_mass_force_response_queue.put_nowait(resp)
            except queue.Full:
                pass
            self._haptic_wakeup.set()
        except Exception as exc:
            rospy.logwarn_throttle(2.0, f"robot_state_server: malformed ItemMassForceRequest: {exc}")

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

    def _haptic_burst_loop(self):
        """新语音事件立即异步推送；活跃脉冲震动以 100Hz 发送短时包络；空闲时完全休眠零开销"""
        from tools.background_fence import apply_background_fence
        apply_background_fence()
        while self.running and not rospy.is_shutdown():
            self._haptic_wakeup.wait(1.0)
            self._haptic_wakeup.clear()
            while self.running and not rospy.is_shutdown() and (
                self.robot_subscriber.has_pending_voice_push()
                or self.robot_subscriber.has_active_haptic()
            ):
                try:
                    if self.robot_subscriber.consume_voice_burst_frame():
                        if hasattr(self, "udp_server") and not self.udp_server.is_connected():
                            self.udp_server.ensure_cached_clients_loaded(refresh_if_only_cached=True)
                        robot_state = self._get_robot_state()
                        if robot_state:
                            self.udp_server.broadcast(robot_state)
                        if (self.robot_subscriber.has_pending_voice_push()
                                or self.robot_subscriber.has_active_haptic()):
                            time.sleep(0.01)
                        continue
                    robot_state = self._get_robot_state()
                    if robot_state:
                        self.udp_server.broadcast(robot_state)
                except Exception as e:
                    print(f"Error in haptic/voice burst loop: {e}")
                time.sleep(0.01)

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

            # 头显语音播报事件（mount_voice 独立兜底，失败只丢 voice 字段不影响其余状态）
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
