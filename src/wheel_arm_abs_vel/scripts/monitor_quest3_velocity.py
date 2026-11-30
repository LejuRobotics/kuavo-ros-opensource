#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import legacy_dependencies
import copy
import socket
import sys
import os
import json
import time
import signal
import rospy
import tf
import numpy as np
import math
import netifaces
from pprint import pprint
from kuavo_ros_interfaces.msg import robotHeadMotionData
from noitom_hi5_hand_udp_python.msg import PoseInfoList, PoseInfo
from kuavo_msgs.msg import JoySticks, headCtrlMode
from geometry_msgs.msg import Point, Quaternion, PoseStamped
import threading
import queue
from quest_input_buffer import LatestSample, SourceClockGate
from glove_quest_input import connect as connect_glove_input
from visualization_msgs.msg import Marker
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Float64MultiArray, String, Empty
from std_srvs.srv import Trigger
# Add the parent directory to the system path to allow relative imports
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../')))

# Import the hand_pose_pb2 module
import protos.hand_pose_pb2 as event_pb2
import protos.robot_info_pb2 as robot_info_pb2
import protos.hand_wrench_srv_pb2 as hand_wrench_srv_pb2

from robot_state_server_velocity import RobotStateServer
from quest_vr_config import Quest3VrConfig, HandWrenchConfig
from vr_head_control_manager import HeadControlManager, HeadControlMode
from kuavo_msgs.srv import SetHeadControlMode, SetHeadControlModeResponse

class Quest3BoneFramePublisher:
    def __init__(self):
        self.bone_names = [
            "LeftArmUpper", "LeftArmLower", "RightArmUpper", "RightArmLower",
            "LeftHandPalm", "RightHandPalm", "LeftHandThumbMetacarpal",
            "LeftHandThumbProximal", "LeftHandThumbDistal", "LeftHandThumbTip",
            "LeftHandIndexTip", "LeftHandMiddleTip", "LeftHandRingTip",
            "LeftHandLittleTip", "RightHandThumbMetacarpal", "RightHandThumbProximal",
            "RightHandThumbDistal", "RightHandThumbTip", "RightHandIndexTip",
            "RightHandMiddleTip", "RightHandRingTip", "RightHandLittleTip",
            "Root", "Chest", "Neck", "Head"
        ]

        self.exit_listen_thread_for_quest3_broadcast = False
        self.bone_name_to_index = {name: index for index, name in enumerate(self.bone_names)}
        self.index_to_bone_name = {index: name for index, name in enumerate(self.bone_names)}

        self.current_file_dir = os.path.dirname(os.path.abspath(__file__))
        self.CONFIG_FILE = os.path.join(legacy_dependencies.rospkg.RosPack().get_path("noitom_hi5_hand_udp_python"), "scripts", "config.json")
        self.calibrated_head_quat_matrix_inv = None
        self.head_motion_range = self.get_head_motion_range()
        self.chest_motion_range = self.get_chest_motion_range()
        self.chest_motion_range = self.get_chest_motion_range()

        self.sock = None
        self.server_address = None
        self.port = None

        self.listening_udp_ports_cnt = 0

        rospy.init_node('Quest3_bone_frame_publisher', anonymous=True)
        self.glove_input = None
        self.palm_offsets = {}
        if rospy.get_param("~qianshi_gestures", False):
            self.glove_input = connect_glove_input(rospy.get_param("~qianshi_gesture_timeout", 0.5))
        from controller_mount_calibration import checked_calibration, status_json
        calibration = checked_calibration(
            rospy.get_param("/quest3/controller_calibration", {}),
            rospy.get_param("~robot_version", os.environ.get("ROBOT_VERSION", "40"))
        ) if rospy.get_param("~qianshi_enabled", False) else None
        for side in ("Left", "Right"):
            configured = rospy.get_param("~" + side.lower() + "_palm_to_controller_offset", [])
            if configured == []:
                configured = (calibration[side.lower()]["palm_to_controller_offset"]
                              if calibration else [0.0] * 3)
            offset = np.asarray(configured, dtype=float)
            if offset.shape != (3,) or not np.isfinite(offset).all():
                raise ValueError(side + " palm-to-controller offset requires three finite metres")
            if np.any(offset):
                self.palm_offsets[side] = offset

        self.calibration_status_pub = rospy.Publisher(
            "/quest3/controller_calibration_status", String, queue_size=1, latch=True)
        self.calibration_status_pub.publish(
            String(data=status_json(calibration, "receiver", self.palm_offsets)))

        self.dagger_candidate_only = rospy.get_param("~dagger_candidate_only", False)
        self.publish_quest3_globals = bool(rospy.get_param('~publish_quest3_globals', True))
        self.start_state_server = bool(rospy.get_param('~start_state_server', True))
        self.connected_param = str(rospy.get_param('~connected_param', '') or '')
        self.reset_vr_torso_state = rospy.ServiceProxy('/quest3/reset_vr_torso_state', Trigger)
        self.vr_torso_state_reset = False
        rospy.on_shutdown(self.reset_vr_torso_state_on_shutdown)
        self.rate = rospy.Rate(100.0)

        self.br = tf.TransformBroadcaster()
        self.pose_pub = rospy.Publisher('/leju_quest_bone_poses', PoseInfoList, queue_size=2)
        self.raw_pose_pub = rospy.Publisher('/leju_quest_bone_poses_raw', PoseInfoList, queue_size=2)
        self._raw_pose_sample = None
        self.head_data_pub = rospy.Publisher('/robot_head_motion_data', robotHeadMotionData, queue_size=10)
        self.head_pose_pub = rospy.Publisher('/robot_head_pose', PoseStamped, queue_size=10)
        self.chest_data_pub = rospy.Publisher('/robot_chest_motion_data', Float64MultiArray, queue_size=10)
        self.chest_pose_pub = rospy.Publisher('/robot_chest_pose', PoseStamped, queue_size=10)
        self.joysticks_pub = rospy.Publisher('quest_joystick_data', JoySticks, queue_size=32, tcp_nodelay=True)

        # 末端力配置发布器
        self.hand_wrench_config_pub = rospy.Publisher('/quest3/hand_wrench_config', Float64MultiArray, queue_size=1)

        self.listener = tf.TransformListener()
        self.hand_finger_tf_pub = rospy.Publisher('/quest_hand_finger_tf', TFMessage, queue_size=10)
        # 批量发布所有骨骼TF的发布器
        self.bone_tf_pub = rospy.Publisher('/tf', TFMessage, queue_size=10)
        self.observation_tf_rate_hz = float(rospy.get_param("~observation_tf_rate_hz", 30.0))
        if not math.isfinite(self.observation_tf_rate_hz):
            raise ValueError("observation_tf_rate_hz must be finite")
        self._last_observation_tf = float("-inf")
        self.control_finger_tf_enabled = bool(rospy.get_param("~control_finger_tf_enabled", False))

        self.enable_head_control = rospy.get_param("~enable_head_control", True)
        self._standalone_head_active = False
        self._standalone_head_check_time = 0.0
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        signal.signal(signal.SIGHUP, self.signal_handler)
        self.broadcast_ips = []
        self.robot_info_sent_initial_broadcast = False
        self.robot_info_lock = threading.Lock()

        # RobotStateServer 引用，用于处理 hand wrench 请求
        self.robot_state_server = None

        # 配置管理器
        self.config_manager = Quest3VrConfig()

        # Serialize mode changes with head publication and smoothing state.
        self._head_control_lock = threading.RLock()
        # 头部控制管理器
        self.head_control_manager = HeadControlManager(self.config_manager)
        self._init_head_control_manager()

        # 创建头部控制模式设置服务
        self.head_control_mode_service = rospy.Service(
            '/quest3/set_head_control_mode',
            SetHeadControlMode,
            self._handle_set_head_control_mode
        )
        rospy.loginfo("Head control mode service started at /quest3/set_head_control_mode")

        # 创建头部控制模式发布节点
        self.head_ctrl_mode_pub = rospy.Publisher('/quest3/head_control_mode', headCtrlMode, queue_size=10)
        # 每次 set_head_control_mode 成功设为 fixed 时发布，供 QuestControlFSM 在手臂复位窗口内更新「解锁后恢复」快照（含重复 fixed）
        self._pub_head_fixed_user_intent = rospy.Publisher(
            '/quest3/head_fixed_forward_user_intent', Empty, queue_size=1, latch=False
        )

        rospy.loginfo("Head reset service started at /quest3/reset_head_pose")

        # 初始化VR连接状态参数
        self._set_connected(False)

    def _set_connected(self, connected):
        if self.connected_param:
            rospy.set_param(self.connected_param, connected)
        if self.publish_quest3_globals:
            rospy.set_param('/quest3/connected', connected)

    def set_robot_state_server(self, robot_state_server):
        """设置 RobotStateServer 引用

        Args:
            robot_state_server: RobotStateServer 实例
        """
        self.robot_state_server = robot_state_server
        rospy.loginfo("RobotStateServer reference set for hand wrench processing")

    def update_broadcast_ips(self, ips_list):
        """Updates the list of broadcast IPs."""
        if isinstance(ips_list, list):
            self.broadcast_ips = sorted(list(set(ips_list))) # Store unique sorted IPs
            rospy.loginfo(f"Updated broadcast IPs to: {self.broadcast_ips}")
        else:
            rospy.logwarn("Failed to update broadcast IPs: input is not a list.")

    def send_robot_info_on_broadcast_ips(self, robot_name, robot_version, start_port, end_port):
        """Sends RobotDescription protobuf message to all broadcast IPs within a port range."""
        if not self.broadcast_ips:
            rospy.logwarn("No broadcast IPs configured. Cannot send robot info.")
            return
        rospy.loginfo(f"Broadcasting robot info: Name='{robot_name}', Version={robot_version}, "
                      f"Ports={start_port}-{end_port} to IPs: {self.broadcast_ips}")
        robot_desc = robot_info_pb2.RobotDescription()
        robot_desc.robot_name = robot_name
        robot_desc.robot_version = robot_version
        serialized_message = robot_desc.SerializeToString()

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as send_sock:
            send_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            for ip in self.broadcast_ips:
                for port in range(start_port, end_port + 1):
                    try:
                        send_sock.sendto(serialized_message, (ip, port))
                        rospy.logdebug(f"Sent robot info to {ip}:{port}")
                    except Exception as e:
                        rospy.logerr(f"Error sending robot info to {ip}:{port}: {e}")

    def load_config(self):
        if os.path.exists(self.CONFIG_FILE):
            with open(self.CONFIG_FILE, 'r') as f:
                return json.load(f)
        return {}

    def save_config(self, config):
        with open(self.CONFIG_FILE, 'w') as f:
            json.dump(config, f, indent=4)

    def get_head_motion_range(self):
        config = self.load_config()
        return config.get("head_motion_range", None)

    def get_chest_motion_range(self):
        config = self.load_config()
        return config.get("chest_motion_range", None)

    def _init_head_control_manager(self):
        """初始化头部控制管理器"""
        config = self.load_config()

        # 读取头部控制配置（统一配置来源）
        head_control_config = config.get("head_control", {})

        # 设置关节限制（优先从head_control读取，如果没有则从head_motion_range读取，最后使用默认值）
        joint_limits = head_control_config.get("joint_limits", {})
        if joint_limits:
            yaw_limit = joint_limits.get("yaw", [-80, 80])
            pitch_limit = joint_limits.get("pitch", [-25, 25])
        elif self.head_motion_range:
            # 兼容旧配置：从head_motion_range读取
            yaw_limit = self.head_motion_range.get("yaw", [-80, 80])
            pitch_limit = self.head_motion_range.get("pitch", [-25, 25])
        else:
            # 默认值
            yaw_limit = [-80, 80]
            pitch_limit = [-25, 25]

        self.head_control_manager.set_joint_limits(yaw_limit, pitch_limit)

        # 初始化头部控制模式 （从config.json读取，默认vr_follow模式）
        mode_str = str(rospy.get_param("/absolute/head_control_mode", head_control_config.get("mode", "vr_follow")) or "vr_follow").strip().lower()
        mode = HeadControlMode.from_string(mode_str)
        if mode is None:
            legacy_mode_map = {
                "auto_track": HeadControlMode.AUTO_TRACK_ACTIVE,
                "fixed_main": HeadControlMode.FIXED_MAIN_HAND,
            }
            mode = legacy_mode_map.get(mode_str, HeadControlMode.VR_FOLLOW)
        fixed_hand = head_control_config.get("fixed_main_hand", "right")
        self.head_control_manager.set_mode(mode, fixed_hand)

        # 设置平滑滤波系数（从配置读取，默认0.15）
        smoothing_factor = head_control_config.get("smoothing_factor", 0.15)
        self.head_control_manager.set_smoothing_factor(smoothing_factor)

        # 设置主动手检测阈值（从配置读取，默认0.02）
        active_hand_threshold = head_control_config.get("active_hand_threshold", 0.02)
        self.head_control_manager.set_active_hand_threshold(active_hand_threshold)

        rospy.loginfo(f"Head control manager initialized: mode={mode_str}, fixed_hand={fixed_hand}, "
                     f"yaw_limit={yaw_limit}, pitch_limit={pitch_limit}")

    def signal_handler(self, sig, frame):
        print('Exiting gracefully...')
        self.exit_listen_thread_for_quest3_broadcast = True
        # 在 ROS 标记为 shutdown 前完成服务调用，保证仍可连接到常驻 Quest FSM
        self.reset_vr_torso_state_on_shutdown()
        rospy.signal_shutdown('Quest3 monitor received a termination signal')
        if self.sock:
            self.sock.close()
        sys.exit(0)

    def reset_vr_torso_state_on_shutdown(self):
        if self.dagger_candidate_only or not self.publish_quest3_globals or self.vr_torso_state_reset:
            return

        self.vr_torso_state_reset = True
        try:
            rospy.wait_for_service('/quest3/reset_vr_torso_state', timeout=1.0)
            response = self.reset_vr_torso_state()
            if response.success:
                rospy.loginfo('Quest VR torso state reset during monitor shutdown.')
            else:
                rospy.logwarn('Quest VR torso-state reset failed during shutdown: %s', response.message)
        except (rospy.ROSException, rospy.ServiceException) as error:
            rospy.logwarn('Could not reset Quest VR torso state during shutdown: %s', error)

    def setup_socket(self, server_address, port):
        if self.sock is not None:
            print("Socket is already established, skip creating a new one.")
        else:
            self.server_address = (server_address, port)
            self.port = port
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.settimeout(1)
        return (server_address, port)


    def send_initial_message(self):
        message = b'hi'
        max_retries = 200
        for attempt in range(max_retries):
            try:
                self.sock.sendto(message, self.server_address)
                self.sock.recvfrom(1024)
                print(f"\033[92mAcknowledgment From Quest3 received on attempt {attempt + 1}, start to receiving data...\033[0m")
                # 连接成功后设置参数服务器参数
                self._set_connected(True)
                rospy.loginfo("VR连接成功！已设置参数: /quest3/connected=True")
                return True
            except socket.timeout:
                print(f"\033[91mQuest3_timeout: Attempt {attempt + 1} timed out. Retrying...\033[0m")
            except KeyboardInterrupt:
                print("Force quit by Ctrl-c.")
                self.signal_handler(signal.SIGINT, None)
        print("Failed to send message after 200 attempts.")
        return False

    def convert_position_to_right_hand(self, left_hand_position):
        return {
            "x": 0 - left_hand_position["z"],
            "y": 0 - left_hand_position["x"],
            "z": left_hand_position["y"]
        }

    def convert_quaternion_to_right_hand(self, left_hand_quat):
        return (
            0 - left_hand_quat[2],
            0 - left_hand_quat[0],
            left_hand_quat[1],
            left_hand_quat[3]
        )

    def updateAFrame(self, frame_name, frame_position, frame_rotation_quat, time_now):
        self.br.sendTransform((frame_position["x"], frame_position["y"], frame_position["z"]),
                              frame_rotation_quat, time_now, frame_name, "torso")

    def update_quest_hand_finger_tf(self):
        tf_msg = TFMessage()
        for frame_name in [
                "LeftHandPalm", "RightHandPalm","LeftHandThumbMetacarpal",
                "LeftHandThumbProximal", "LeftHandThumbDistal", "LeftHandThumbTip",
                "LeftHandIndexTip", "LeftHandMiddleTip", "LeftHandRingTip",
                "LeftHandLittleTip", "RightHandThumbMetacarpal", "RightHandThumbProximal",
                "RightHandThumbDistal", "RightHandThumbTip", "RightHandIndexTip",
                "RightHandMiddleTip", "RightHandRingTip", "RightHandLittleTip"
            ]:
                try:
                    if "Left" in frame_name:
                        relative_position, relative_rotation = self.listener.lookupTransform("LeftHandPalm", frame_name, rospy.Time(0))
                    else:
                        relative_position, relative_rotation = self.listener.lookupTransform("RightHandPalm", frame_name, rospy.Time(0))
                    transform = TransformStamped()
                    transform.header.stamp = rospy.Time.now()
                    transform.header.frame_id = "LeftHandPalm" if "Left" in frame_name else "RightHandPalm"
                    transform.child_frame_id = frame_name
                    transform.transform.translation.x = relative_position[0]
                    transform.transform.translation.y = relative_position[1]
                    transform.transform.translation.z = relative_position[2]
                    transform.transform.rotation.x = relative_rotation[0]
                    transform.transform.rotation.y = relative_rotation[1]
                    transform.transform.rotation.z = relative_rotation[2]
                    transform.transform.rotation.w = relative_rotation[3]
                    tf_msg.transforms.append(transform)
                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
                    rospy.logerr(f"TF lookup failed: {e}")
                    return
        self.hand_finger_tf_pub.publish(tf_msg)

    def normalize_degree_in_180(self, degree):
        if degree > 180:
            degree -= 180
        elif degree < -180:
            degree += 180
        return degree

    def _standalone_head_track_active(self):
        """独立 head_track_hand 节点在跑时返回 True。最多每 0.5 秒查一次参数。"""
        now = time.monotonic()
        if now - self._standalone_head_check_time < 0.5:
            return self._standalone_head_active
        self._standalone_head_check_time = now
        try:
            # Reserve the selected owner before its node finishes starting.
            active = bool(rospy.get_param("/absolute/head_mode_service", "") ==
                          "/head_control_node/set_head_control_mode" or
                          rospy.get_param("/head_control_node/active", False) or
                          rospy.get_param("/head_track_hand/active", False))
        except Exception:
            active = False
        if active != self._standalone_head_active:
            rospy.loginfo(
                "Quest head command %s because /head_track_hand/active=%s",
                "paused" if active else "resumed",
                active,
            )
        self._standalone_head_active = active
        return active

    def pub_head_motion_data(self, cur_quat):
        """发布头部运动数据（根据控制模式）"""
        if not self.enable_head_control or self._standalone_head_track_active():
            return

        with self._head_control_lock:
            # VR随动模式：使用原有逻辑
            if self.head_control_manager.mode == HeadControlMode.VR_FOLLOW:
                try:
                    # Get the transform from Chest to Head using TF listener
                    (trans, rot) = self.listener.lookupTransform("Chest", "Head", rospy.Time(0))

                    # Convert quaternion to euler angles (roll, pitch, yaw)
                    rpy = tf.transformations.euler_from_quaternion(rot)
                    rpy_deg = [r * 180 / math.pi for r in rpy]

                    # Extract pitch (around X-axis) and yaw (around Y-axis)
                    pitch = max(min(self.normalize_degree_in_180(round(rpy_deg[0], 2)), self.head_motion_range["pitch"][1]), self.head_motion_range["pitch"][0])
                    yaw = max(min(self.normalize_degree_in_180(round(rpy_deg[1], 2)), self.head_motion_range["yaw"][1]), self.head_motion_range["yaw"][0])

                    msg = robotHeadMotionData()
                    msg.joint_data = [yaw, pitch]
                    self.head_data_pub.publish(msg)
                    self.head_control_manager.record_published_vr_head(yaw, pitch)

                    # Publish head pose (position set to zero)
                    head_pose_msg = PoseStamped()
                    head_pose_msg.header.stamp = rospy.Time.now()
                    head_pose_msg.header.frame_id = "Chest"
                    head_pose_msg.pose.position.x = 0.0
                    head_pose_msg.pose.position.y = 0.0
                    head_pose_msg.pose.position.z = 0.0
                    head_pose_msg.pose.orientation.x = rot[0]
                    head_pose_msg.pose.orientation.y = rot[1]
                    head_pose_msg.pose.orientation.z = rot[2]
                    head_pose_msg.pose.orientation.w = rot[3]
                    self.head_pose_pub.publish(head_pose_msg)

                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
                    rospy.logerr(f"TF lookup failed for Chest->Head transform: {e}")
                    return
            # 其他模式：由_update_head_control_from_hands()处理

    def pub_chest_motion_data(self, cur_quat):
        try:
            # Get the transform from torso to Chest using TF listener
            (trans, rot) = self.listener.lookupTransform("torso", "Chest", rospy.Time(0))

            # Convert quaternion to euler angles (roll, pitch, yaw)
            rpy = tf.transformations.euler_from_quaternion(rot)
            rpy_deg = [r * 180 / math.pi for r in rpy]

            # Extract pitch (around Y-axis) and yaw (around Z-axis)
            # Normalize first, then apply range limits if configured (similar to head motion)
            pitch = self.normalize_degree_in_180(round(rpy_deg[0], 2))
            yaw = self.normalize_degree_in_180(round(rpy_deg[1], 2))

            # Apply range limits if configured
            if self.chest_motion_range:
                if "pitch" in self.chest_motion_range:
                    pitch = max(min(pitch, self.chest_motion_range["pitch"][1]), self.chest_motion_range["pitch"][0])
                if "yaw" in self.chest_motion_range:
                    yaw = max(min(yaw, self.chest_motion_range["yaw"][1]), self.chest_motion_range["yaw"][0])

            # Extract position (x, y, z) from translation vector
            x = round(trans[0], 3)
            y = round(trans[1], 3)
            z = round(trans[2], 3)

            # Create 1x5 vector: [yaw, pitch, x, y, z]
            chest_data = [yaw, pitch, x, y, z]

            msg = Float64MultiArray()
            msg.data = chest_data
            self.chest_data_pub.publish(msg)

            # Publish chest pose (position set to zero)
            chest_pose_msg = PoseStamped()
            chest_pose_msg.header.stamp = rospy.Time.now()
            chest_pose_msg.header.frame_id = "torso"
            chest_pose_msg.pose.position.x = 0.0
            chest_pose_msg.pose.position.y = 0.0
            chest_pose_msg.pose.position.z = 0.0
            chest_pose_msg.pose.orientation.x = rot[0]
            chest_pose_msg.pose.orientation.y = rot[1]
            chest_pose_msg.pose.orientation.z = rot[2]
            chest_pose_msg.pose.orientation.w = rot[3]
            self.chest_pose_pub.publish(chest_pose_msg)

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logerr(f"TF lookup failed for torso->Chest transform: {e}")
            return

    def pub_chest_pose_in_torso_frame(self, chest_position, chest_quat, root_offset, time_now):
        chest_pose_msg = PoseStamped()
        chest_pose_msg.header.stamp = time_now
        chest_pose_msg.header.frame_id = "torso"
        chest_pose_msg.pose.position.x = chest_position["x"] - root_offset["x"]
        chest_pose_msg.pose.position.y = chest_position["y"] - root_offset["y"]
        chest_pose_msg.pose.position.z = chest_position["z"]
        chest_pose_msg.pose.orientation.x = chest_quat[0]
        chest_pose_msg.pose.orientation.y = chest_quat[1]
        chest_pose_msg.pose.orientation.z = chest_quat[2]
        chest_pose_msg.pose.orientation.w = chest_quat[3]
        self.chest_pose_pub.publish(chest_pose_msg)

    def _get_robot_hand_tcp_positions(self):
        """
        获取机器人本体左右手末端TCP位置（相对于base_link）

        Returns:
            (left_tcp_pos, right_tcp_pos): 左手和右手TCP位置 [x, y, z]，如果获取失败返回None
        """
        left_tcp_pos = None
        right_tcp_pos = None

        try:
            (trans, _) = self.listener.lookupTransform("base_link", "zarm_l7_end_effector", rospy.Time(0))
            left_tcp_pos = list(trans)  # [x, y, z]
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            # TF查询失败，不打印错误（可能手部还未发布）
            pass

        try:
            (trans, _) = self.listener.lookupTransform("base_link", "zarm_r7_end_effector", rospy.Time(0))
            right_tcp_pos = list(trans)  # [x, y, z]
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            # TF查询失败，不打印错误（可能手部还未发布）
            pass

        return left_tcp_pos, right_tcp_pos

    def _get_robot_head_pos_from_tf(self):
        """
        从TF树获取机器人本体头部位置（相对于base_link）

        Returns:
            head_pos: 头部位置 [x, y, z]，如果获取失败返回None
        """
        # 优先尝试获取camera_base，如果失败则尝试zhead_2_link
        try:
            (trans, _) = self.listener.lookupTransform("base_link", "camera_base", rospy.Time(0))
            return list(trans)  # [x, y, z] - 实时位置
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            try:
                (trans, _) = self.listener.lookupTransform("base_link", "zhead_2_link", rospy.Time(0))
                return list(trans)  # [x, y, z] - 实时位置
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                # TF查询失败，不打印错误（可能Head还未发布），返回None使用配置值
                return None

    def _update_head_control_from_hands(self):
        """从机器人本体手部末端TCP位置更新头部控制"""
        if self._standalone_head_track_active():
            return
        with self._head_control_lock:
            # The service may have changed mode since the auxiliary loop read it.
            if self.head_control_manager.mode == HeadControlMode.VR_FOLLOW:
                return
            # 获取机器人本体左右手末端TCP位置（相对于base_link）
            left_tcp_pos, right_tcp_pos = self._get_robot_hand_tcp_positions()

            # 从TF树获取机器人本体头部位置（相对于base_link）
            head_pos = self._get_robot_head_pos_from_tf()

            # 更新头部控制管理器
            self.head_control_manager.update(
                left_hand_tcp_pos=left_tcp_pos,
                right_hand_tcp_pos=right_tcp_pos,
                head_pos=head_pos  # 使用实时位置，如果为None则使用配置值
            )

            # 发布头部控制命令
            self.head_control_manager.publish_head_command(self.head_data_pub)

    def _handle_set_head_control_mode(self, req):
        """
        处理头部控制模式设置服务请求

        Args:
            req: SetHeadControlMode服务请求

        Returns:
            SetHeadControlModeResponse服务响应
        """
        response = SetHeadControlModeResponse()

        try:
            # 将字符串模式转换为枚举值
            mode = HeadControlMode.from_string(req.mode)

            if mode is None:
                response.success = False
                response.message = f"Invalid mode: {req.mode}. Valid modes are: fixed, auto_track_active, fixed_main_hand, vr_follow"
                response.current_mode = HeadControlMode.to_string(self.head_control_manager.mode)
                rospy.logwarn(f"Failed to set head control mode: {response.message}")
                return response

            # 处理fixed_hand参数（仅在fixed_main_hand模式时需要）
            if mode == HeadControlMode.FIXED_MAIN_HAND:
                # fixed_main_hand模式需要指定fixed_hand参数
                if not req.fixed_hand or req.fixed_hand.strip() == "":
                    response.success = False
                    response.message = f"For 'fixed_main_hand' mode, fixed_hand parameter is required. Must be 'left' or 'right'"
                    response.current_mode = HeadControlMode.to_string(self.head_control_manager.mode)
                    rospy.logwarn(f"Failed to set head control mode: {response.message}")
                    return response

                fixed_hand = req.fixed_hand.lower().strip()
                if fixed_hand not in ["left", "right"]:
                    response.success = False
                    response.message = f"Invalid fixed_hand: '{req.fixed_hand}'. Must be 'left' or 'right'"
                    response.current_mode = HeadControlMode.to_string(self.head_control_manager.mode)
                    rospy.logwarn(f"Failed to set head control mode: {response.message}")
                    return response
            else:
                # 其他模式不需要fixed_hand参数，使用默认值
                fixed_hand = "right"  # 默认值，不会被使用

            # 设置模式
            with self._head_control_lock:
                self.head_control_manager.set_mode(mode, fixed_hand)
                if mode == HeadControlMode.FIXED:
                    self._pub_head_fixed_user_intent.publish(Empty())

            response.success = True
            response.message = f"Head control mode set to: {req.mode}" + (f", fixed_hand: {fixed_hand}" if mode == HeadControlMode.FIXED_MAIN_HAND else "")
            response.current_mode = HeadControlMode.to_string(self.head_control_manager.mode)
            rospy.loginfo(f"Head control mode changed via service: {response.message}")

        except Exception as e:
            response.success = False
            response.message = f"Error setting head control mode: {str(e)}"
            response.current_mode = HeadControlMode.to_string(self.head_control_manager.mode)
            rospy.logerr(f"Exception in set_head_control_mode service: {e}")
            import traceback
            traceback.print_exc()

        return response

    def process_item_mass_force_request(self, request):
        """处理物品质量与力请求

        Args:
            request: hand_wrench_srv_pb2.ItemMassForceRequest 请求消息
        """
        if not self.robot_state_server:
            rospy.logwarn("RobotStateServer not set, cannot process item mass force request")
            return
        try:
            if request.operation == hand_wrench_srv_pb2.ItemMassForceOperation.GET:
                # GET 操作：返回所有配置
                rospy.loginfo("Received GET item mass force request")
                response = hand_wrench_srv_pb2.ItemMassForceResponse()
                response.operation = hand_wrench_srv_pb2.ItemMassForceOperation.GET

                # 获取所有配置
                success, errmsg, hand_wrench_cases = self.config_manager.get_all_hand_wrench_cases()
                print(f"hand_wrench_cases: {hand_wrench_cases}")
                print(f"success: {success}")
                print(f"errmsg: {errmsg}")
                if not success:
                    response.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.ERROR
                    response.description = errmsg
                else:
                    # 将所有配置添加到响应中
                    for case_name, config in hand_wrench_cases.items():
                        item_mass_force = response.item_mass_forces.add()
                        item_mass_force.case_name = case_name
                        item_mass_force.description = config.description
                        item_mass_force.item_mass = config.itemMass
                        item_mass_force.lforce_x = config.lforceX
                        item_mass_force.lforce_y = config.lforceY
                        item_mass_force.lforce_z = config.lforceZ

                    response.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.SUCCESS
                    response.description = f"Successfully retrieved {len(hand_wrench_cases)} configurations"
                    rospy.loginfo(f"Returning {len(hand_wrench_cases)} hand wrench configurations")

                self.robot_state_server.add_item_mass_force_response(response)

            elif request.operation == hand_wrench_srv_pb2.ItemMassForceOperation.SET:
                # SET 操作：设置物品质量与力
                rospy.loginfo(f"Received SET item mass force request: case_name={request.data.case_name}, "
                             f"mass={request.data.item_mass}kg, force=({request.data.lforce_x}, "
                             f"{request.data.lforce_y}, {request.data.lforce_z})N")

                # 创建配置对象
                hand_wrench_config = HandWrenchConfig(
                    default=False,
                    description=request.data.description,
                    itemMass=request.data.item_mass,
                    lforceX=request.data.lforce_x,
                    lforceY=request.data.lforce_y,
                    lforceZ=request.data.lforce_z
                )

                # 保存配置
                success = self.config_manager.set_hand_wrench_config(request.data.case_name, hand_wrench_config)

                # 创建响应
                response = hand_wrench_srv_pb2.ItemMassForceResponse()
                response.operation = hand_wrench_srv_pb2.ItemMassForceOperation.SET

                if success:
                    response.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.SUCCESS
                    response.description = f"Successfully set item mass force for case: {request.data.case_name}"
                    rospy.loginfo(f"✓ Configuration saved for case: {request.data.case_name}")

                    # 发布末端力配置到 QuestControlFSMNode
                    # 消息格式: [item_mass, lforce_x, lforce_y, lforce_z, rforce_x, rforce_y, rforce_z]
                    from std_msgs.msg import Float64MultiArray
                    config_msg = Float64MultiArray()
                    config_msg.data = [
                        request.data.item_mass,      # [0] 物品质量
                        request.data.lforce_x,       # [1] 左手 X 方向力
                        request.data.lforce_y,       # [2] 左手 Y 方向力
                        request.data.lforce_z,       # [3] 左手 Z 方向力
                        request.data.lforce_x,       # [4] 右手 X 方向力 (与左手相同)
                        -request.data.lforce_y,      # [5] 右手 Y 方向力 (取反)
                        request.data.lforce_z        # [6] 右手 Z 方向力 (与左手相同)
                    ]
                    self.hand_wrench_config_pub.publish(config_msg)
                    rospy.loginfo(f"✓ Published hand wrench config to /quest3/hand_wrench_config: "
                                 f"mass={request.data.item_mass:.2f}kg, "
                                 f"left_force=({request.data.lforce_x:.2f}, {request.data.lforce_y:.2f}, {request.data.lforce_z:.2f})N, "
                                 f"right_force=({request.data.lforce_x:.2f}, {-request.data.lforce_y:.2f}, {request.data.lforce_z:.2f})N")
                else:
                    response.status = hand_wrench_srv_pb2.ItemMassForceResponse.OperationStatus.ERROR
                    response.description = f"Failed to save configuration for case: {request.data.case_name}"
                    rospy.logerr(f"✗ Failed to save configuration for case: {request.data.case_name}")

                # 将响应添加到队列
                self.robot_state_server.add_item_mass_force_response(response)

            else:
                rospy.logerr(f"Unknown item mass force operation: {request.operation}")

        except Exception as e:
            rospy.logerr(f"Error processing item mass force request: {e}")
            import traceback
            traceback.print_exc()

    def _receive_packets(self):
        gate = SourceClockGate(self._input_max_age)
        count = 0
        require_button_release = False
        last_fresh = time.monotonic()
        while not rospy.is_shutdown():
            try:
                data, _ = self.sock.recvfrom(65535)
                received = time.monotonic()
                received_ros = rospy.Time.now()
                event = event_pb2.LejuHandPoseEvent()
                event.ParseFromString(data)
                # Configuration requests never block the pose receiver.
                if not self.dagger_candidate_only and event.HasField('item_mass_force_request'):
                    try:
                        self._control_requests.put_nowait(event.item_mass_force_request)
                    except queue.Full:
                        rospy.logwarn_throttle(1.0, "Quest configuration request queue full")
                if not event.poses:
                    continue
                if not gate.accept(event.timestamp, received):
                    # Do not replay an old enable edge from a delayed burst.
                    self.joysticks_pub.publish(JoySticks())
                    require_button_release = True
                    rospy.logwarn_throttle(
                        1.0, "Quest dropped old/reordered packet (relative age %.3f s)",
                        gate.relative_age)
                    if (gate.latest_source is not None
                            and event.timestamp * 0.001 < gate.latest_source
                            and received - last_fresh > 0.5):
                        # A continuous stream with a restarted device clock may
                        # never hit socket.timeout. Re-handshake before reset;
                        # do not accept an arbitrary reordered packet as fresh.
                        self._pose_mailbox.clear()
                        self._set_connected(False)
                        if rospy.is_shutdown() or not self.restart_socket():
                            return
                        gate.reset()
                        last_fresh = time.monotonic()
                    continue
                last_fresh = received
                count += 1
                joy = JoySticks()
                if require_button_release:
                    left, right = event.left_joystick, event.right_joystick
                    neutral = (
                        left.trigger < 0.1 and right.trigger < 0.1
                        and not left.firstButtonPressed and not right.firstButtonPressed
                        and not left.secondButtonPressed and not right.secondButtonPressed)
                    require_button_release = not neutral
                if not require_button_release:
                    # Publish every fresh button sample, separately from the
                    # overwriteable pose mailbox, preserving edges/duration.
                    self.process_joystick_data(event, joy, count, received)
                else:
                    self.joysticks_pub.publish(joy)
                self._pose_mailbox.put((
                    event, received_ros, received, gate.relative_age,
                    gate.rejected, gate.duplicates))
            except socket.timeout:
                self._pose_mailbox.clear()
                self.joysticks_pub.publish(JoySticks())
                require_button_release = True
                self._set_connected(False)
                if rospy.is_shutdown() or not self.restart_socket():
                    return
                gate.reset()
                last_fresh = time.monotonic()
            except Exception as error:
                if rospy.is_shutdown():
                    return
                rospy.logerr_throttle(1.0, "Quest receive error: %s", error)

    def _auxiliary_loop(self):
        while not rospy.is_shutdown():
            try:
                request = self._control_requests.get_nowait()
                self.process_item_mass_force_request(request)
            except queue.Empty:
                pass
            except Exception as error:
                rospy.logwarn_throttle(1.0, "Quest configuration processing: %s", error)
            sample = self._aux_mailbox.take(0.03)
            if sample is None:
                continue
            event, time_now = sample
            try:
                if len(event.poses) > 23:
                    root = event.poses[22].position
                    chest = event.poses[23]
                    root_position = self.convert_position_to_right_hand(
                        dict(x=root.x, y=root.y, z=root.z))
                    chest_position = self.convert_position_to_right_hand(
                        dict(x=chest.position.x, y=chest.position.y, z=chest.position.z))
                    chest_q = chest.quaternion
                    self.pub_chest_pose_in_torso_frame(
                        chest_position, self.convert_quaternion_to_right_hand(
                            (chest_q.x, chest_q.y, chest_q.z, chest_q.w)),
                        root_position, time_now)
                if self.enable_head_control and not self._standalone_head_track_active():
                    if self.head_control_manager.mode == HeadControlMode.VR_FOLLOW:
                        if len(event.poses) > 25:
                            head = event.poses[25].quaternion
                            self.pub_head_motion_data(self.convert_quaternion_to_right_hand(
                                (head.x, head.y, head.z, head.w)))
                    else:
                        # Pico may retain valid body input without a valid Head.
                        # Fixed/hand tracking use robot feedback, not Head TF.
                        self._update_head_control_from_hands()
                if not self._standalone_head_track_active():
                    self.head_control_manager.publish_head_control_mode(
                        self.head_ctrl_mode_pub, HeadControlMode.to_string(
                            self.head_control_manager.mode), self.head_control_manager.fixed_main_hand)
            except Exception as error:
                rospy.logwarn_throttle(1.0, "Quest auxiliary processing: %s", error)

    def run(self):
        self._input_max_age = float(rospy.get_param("~input_max_relative_age", 0.12))
        self._pose_mailbox = LatestSample()
        self._aux_mailbox = LatestSample()
        self._control_requests = queue.Queue(maxsize=32)
        timing_pub = rospy.Publisher('/quest3/input_timing', Float64MultiArray, queue_size=1)
        receiver = threading.Thread(target=self._receive_packets, daemon=True)
        receiver.start()
        if not self.dagger_candidate_only:
            threading.Thread(target=self._auxiliary_loop, daemon=True).start()
        while not rospy.is_shutdown() and receiver.is_alive():
            sample = self._pose_mailbox.take()
            if sample is None:
                continue
            event, received_ros, received, relative_age, rejected, duplicates = sample
            started = time.monotonic()
            if started - received + relative_age > self._input_max_age:
                continue
            try:
                pose_info_list = PoseInfoList()
                self.process_pose_data(event, pose_info_list, received_ros)
                finished = time.monotonic()
                if finished - received + relative_age > self._input_max_age:
                    continue
                pose_info_list.timestamp_ms = event.timestamp
                pose_info_list.is_high_confidence = event.IsDataHighConfidence
                pose_info_list.is_hand_tracking = event.IsHandTracking
                if pose_info_list.poses:
                    if self._raw_pose_sample is not None:
                        self.raw_pose_pub.publish(self._raw_pose_sample)
                    self.pose_pub.publish(pose_info_list)
                    self.publish_pose_tf(pose_info_list, received_ros, received, relative_age)
                    if not self.dagger_candidate_only:
                        self._aux_mailbox.put((event, received_ros))
                # [device_ms, receive_ros, receive_monotonic, processing_start,
                #  processing_end, relative_age, overwritten, rejected, duplicate]
                timing_pub.publish(Float64MultiArray(data=[
                    float(event.timestamp), received_ros.to_sec(), received, started,
                    finished, relative_age, float(self._pose_mailbox.overwritten),
                    float(rejected), float(duplicates)]))
            except Exception as error:
                rospy.logerr_throttle(1.0, "Quest pose conversion error: %s", error)

    def process_joystick_data(self, event, joysticks_msg, loop_count, received=None):
        joysticks_msg.left_x = event.left_joystick.x
        joysticks_msg.left_y = event.left_joystick.y
        joysticks_msg.left_trigger = event.left_joystick.trigger
        joysticks_msg.left_grip = event.left_joystick.grip
        joysticks_msg.left_first_button_pressed = event.left_joystick.firstButtonPressed
        joysticks_msg.left_second_button_pressed = event.left_joystick.secondButtonPressed
        joysticks_msg.left_first_button_touched = event.left_joystick.firstButtonTouched
        joysticks_msg.left_second_button_touched = event.left_joystick.secondButtonTouched
        joysticks_msg.right_x = event.right_joystick.x
        joysticks_msg.right_y = event.right_joystick.y
        joysticks_msg.right_trigger = event.right_joystick.trigger
        joysticks_msg.right_grip = event.right_joystick.grip
        joysticks_msg.right_first_button_pressed = event.right_joystick.firstButtonPressed
        joysticks_msg.right_second_button_pressed = event.right_joystick.secondButtonPressed
        joysticks_msg.right_first_button_touched = event.right_joystick.firstButtonTouched
        joysticks_msg.right_second_button_touched = event.right_joystick.secondButtonTouched
        # if loop_count % 20 == 0:
            # rospy.loginfo(joysticks_msg)
        if self.glove_input is not None and not event.IsHandTracking:
            self.glove_input.apply(joysticks_msg, time.monotonic() if received is None else received)
        self.joysticks_pub.publish(joysticks_msg)

    def add_transform_to_tf_message(self, tf_msg, time_now, bone_name, scaled_position, right_hand_quat):
        """
        创建TransformStamped并添加到TFMessage中

        Args:
            tf_msg: TFMessage对象，用于批量发布TF变换
            time_now: 时间戳
            bone_name: 骨骼名称
            scaled_position: 缩放后的位置字典，包含x, y, z
            right_hand_quat: 四元数，格式为(x, y, z, w)
        """
        transform = TransformStamped()
        transform.header.stamp = time_now
        transform.header.frame_id = "torso"
        transform.child_frame_id = bone_name
        transform.transform.translation.x = scaled_position["x"]
        transform.transform.translation.y = scaled_position["y"]
        transform.transform.translation.z = scaled_position["z"]
        transform.transform.rotation.x = right_hand_quat[0]
        transform.transform.rotation.y = right_hand_quat[1]
        transform.transform.rotation.z = right_hand_quat[2]
        transform.transform.rotation.w = right_hand_quat[3]
        tf_msg.transforms.append(transform)

    def process_pose_data(self, event, pose_info_list, time_now):
        # Control payload remains full rate and in exactly the source slot order.
        for pose in event.poses:
            position = self.convert_position_to_right_hand(
                dict(x=pose.position.x, y=pose.position.y, z=pose.position.z))
            q = self.convert_quaternion_to_right_hand(
                (pose.quaternion.x, pose.quaternion.y, pose.quaternion.z, pose.quaternion.w))
            info = PoseInfo()
            info.position = Point(x=position["x"], y=position["y"], z=position["z"])
            info.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
            pose_info_list.poses.append(info)

        # Record uncompensated data, even when an older calibration is active.
        # Publication stays behind the same freshness check as the control sample.
        self._raw_pose_sample = None
        raw_pub = getattr(self, "raw_pose_pub", None)
        if raw_pub is not None and raw_pub.get_num_connections():
            raw = copy.deepcopy(pose_info_list)
            raw.timestamp_ms = event.timestamp
            raw.is_high_confidence = event.IsDataHighConfidence
            raw.is_hand_tracking = event.IsHandTracking
            self._raw_pose_sample = raw

        # The stored vector is palm -> controller in the reported palm frame.
        # Apply it to all associated hand bones before torso conversion and IK.
        if not event.IsHandTracking:
            for side, offset in getattr(self, "palm_offsets", {}).items():
                index = self.bone_name_to_index[side + "HandPalm"]
                if index >= len(pose_info_list.poses):
                    continue
                palm = pose_info_list.poses[index].orientation
                rotation = tf.transformations.quaternion_matrix(
                    [palm.x, palm.y, palm.z, palm.w])[:3, :3]
                dx, dy, dz = rotation @ offset
                for name, bone_index in self.bone_name_to_index.items():
                    if name.startswith(side + "Hand") and bone_index < len(pose_info_list.poses):
                        position = pose_info_list.poses[bone_index].position
                        position.x -= dx
                        position.y -= dy
                        position.z -= dz

    def publish_pose_tf(self, poses, stamp, received, relative_age):
        now = time.monotonic()
        if now - received + relative_age > self._input_max_age:
            return
        full = (self.observation_tf_rate_hz <= 0 or
                now - self._last_observation_tf >= 1.0 / self.observation_tf_rate_hz)
        # Chest/Head are consumed by the existing head/torso TF lookups.
        # Keep their original scaled transforms at input frequency.
        critical = (23, 25)
        if self.control_finger_tf_enabled:
            # Optional gesture predictor uses palm-relative finger TF.
            critical += tuple(range(4, 22))
        indices = range(min(len(poses.poses), len(self.bone_names))) if full else critical
        tf_msg = TFMessage()
        for i in indices:
            if i >= len(poses.poses):
                continue
            pose = poses.poses[i]
            p, q = pose.position, pose.orientation
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
                continue
            if q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-12:
                continue
            self.add_transform_to_tf_message(
                tf_msg, stamp, self.bone_names[i],
                dict(x=3.0*p.x, y=3.0*p.y, z=3.0*p.z), (q.x, q.y, q.z, q.w))
        if tf_msg.transforms and time.monotonic() - received + relative_age <= self._input_max_age:
            self.bone_tf_pub.publish(tf_msg)
            if full:
                self._last_observation_tf = now

    def restart_socket(self):
        print("Restarting socket connection...")
        self.sock.close()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(1)
        if not self.send_initial_message():
            print("Failed to restart socket connection.")
            return False
        print("Socket connection restarted successfully.")
        # send_initial_message() 成功时已设置 /quest3/connected=True
        return True

    def _periodic_robot_info_broadcaster(self):
        """Periodically broadcasts robot info while waiting for Quest3."""
        rospy.loginfo("Starting periodic robot info broadcaster thread (kuavo, 0, ports 11050-11060).")
        robot_version = int(rospy.get_param('/robot_version', 45))
        while not self.exit_listen_thread_for_quest3_broadcast and not rospy.is_shutdown():
            if not self.broadcast_ips:
                rospy.logwarn_throttle(10, "_periodic_robot_info_broadcaster: broadcast_ips is empty. Robot info will not be sent until IPs are updated.")

            self.send_robot_info_on_broadcast_ips("kuavo", robot_version, 11050, 11060)
            # Sleep for 1 second, but check the exit condition more frequently
            # to allow faster shutdown if needed.
            for _ in range(10): # Check every 0.1 seconds
                if self.exit_listen_thread_for_quest3_broadcast or rospy.is_shutdown():
                    break
                time.sleep(0.1)
        rospy.loginfo("Stopping periodic robot info broadcaster thread.")

    def broadcast_robot_info_and_wait_for_quest3(self):
        """Broadcasts robot information and waits for a Quest3 device to connect."""
        start_port = 11000
        end_port = 11010
        threads = []

        # Start the periodic robot info broadcaster thread
        periodic_broadcaster_thread = threading.Thread(target=self._periodic_robot_info_broadcaster)
        periodic_broadcaster_thread.daemon = False # Ensure it completes before program exit if main threads finish
        periodic_broadcaster_thread.start()

        for port in range(start_port, end_port + 1):
            thread = threading.Thread(target=self.listen_for_quest3_broadcasts, args=(port,))
            thread.daemon = False  # Set as non-daemon thread to wait for threads to finish
            thread.start()
            threads.append(thread)

        import os

        if self.listening_udp_ports_cnt == 0:
            print("\033[91m" + "carlos_ All UDP broadcast ports are occupied. Please check using the command 'lsof -i :11000-11010' to see the process which occupy the ports." + "\033[0m")
            os._exit(1)

        for thread in threads:
            thread.join()

        # Wait for the periodic broadcaster thread to finish as well
        periodic_broadcaster_thread.join()

        if self.server_address and self.server_address[0]:
            print(f"\033[92mQuest3 device found at IP: {self.server_address[0]}\033[0m")
        print("\033[92m" + "Received Quest3 Broadcast, starting to connect." + "\033[0m")

    def listen_for_quest3_broadcasts(self, port):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(('', port))  # Listen on all interfaces
        except OSError as e:
            pass
            return
        sock.settimeout(1)  # Set timeout to 1 second
        self.listening_udp_ports_cnt += 1

        while not self.exit_listen_thread_for_quest3_broadcast:
            try:
                data, addr = sock.recvfrom(1024)
                self.exit_listen_thread_for_quest3_broadcast = True
                print(f"carlos_ Received message from Quest3: {data.decode()} from {addr[0]} on port {port} - Setting up socket connection")
                self.setup_socket(addr[0], 10019)
                break
            except socket.timeout:
                continue

def get_local_broadcast_ips():
    """
    Gets a list of local IPv4 broadcast IP addresses for all active interfaces.
    Requires the 'netifaces' library to be imported.
    """
    broadcast_ips = []
    excluded_prefixes = ("docker", "br-", "veth")
    try:
        for iface_name in netifaces.interfaces():
            if any(iface_name.startswith(prefix) for prefix in excluded_prefixes):
                continue
            if_addresses = netifaces.ifaddresses(iface_name)
            if netifaces.AF_INET in if_addresses:
                for link_addr in if_addresses[netifaces.AF_INET]:
                    # Ensure 'broadcast' key exists and its value is not None or empty
                    if 'broadcast' in link_addr and link_addr['broadcast']:
                        broadcast_ips.append(link_addr['broadcast'])
        # Return unique broadcast IPs, sorted for consistency
        return sorted(list(set(broadcast_ips)))
    except Exception as e: # Catch any error during netifaces operations
        rospy.logerr(f"Error getting broadcast IPs using 'netifaces': {e}. Ensure 'netifaces' is installed and network interfaces are configured correctly.")
        return []

if __name__ == "__main__":
    # Create a Quest3BoneFramePublisher instance
    publisher = Quest3BoneFramePublisher()
    #######################################################
    def get_package_path(package_name):
        try:
            import rospkg
            rospack = rospkg.RosPack()
            package_path = rospack.get_path(package_name)
            return package_path
        except rospkg.ResourceNotFound:
            return None

    # Start the robot state server
    if rospy.has_param("/end_effector_type"):
        ee_type = rospy.get_param("/end_effector_type")
        print(f"\033[92mend_effector_type from rosparm: {ee_type}\033[0m")
    else:
        kuavo_assests_path = get_package_path("kuavo_assets")
        robot_version = os.environ.get('ROBOT_VERSION', '40')
        config_file = kuavo_assests_path + f"/config/kuavo_v{robot_version}/kuavo.json"
        import json
        with open(config_file, 'r') as f:
            config = json.load(f)
            ee_type = config.get("EndEffectorType", ["qiangnao", "qiangnao"])[0]
        print("\033[91mend_effector_type not found in rosparm, using from kuavo.json\033[0m")
    # RobotStateServer to Vr App
    subscribe_sensor_data = True # 订阅sensors_data_raw
    robot_state_server = None
    if publisher.start_state_server:
        robot_state_server = RobotStateServer(ee_type=ee_type, udp_port=15170, publish_rate=20, subscribe_sensor_data=subscribe_sensor_data)
        if not robot_state_server.start():
            print("\033[91mRobotStateServer 启动失败\033[0m")
            sys.exit(1)

        # 设置 robot_state_server 引用到 publisher，用于处理 hand wrench 请求
        publisher.set_robot_state_server(robot_state_server)
    #######################################################

    broadcast_ips = get_local_broadcast_ips()
    print(f"Local broadcast IPs: {broadcast_ips}")

    publisher.update_broadcast_ips(broadcast_ips)
    if len(sys.argv) < 2 or "." not in sys.argv[1]:
        print("IP not specified. Waiting for Quest3 to connect. Please ensure Quest3 and the robot are on the same LAN and the router has broadcast mode enabled.\n未指定IP。正在等待 Quest3 主动连接。请确保 Quest3 和机器人在同一个局域网下，并且路由器已开启广播模式。")
        publisher.broadcast_robot_info_and_wait_for_quest3()
    else:
        try:

            if ':' in sys.argv[1]:
                server_address, port = sys.argv[1].split(':')
                port = int(port)
            else:
                server_address = sys.argv[1]
                port = 10019

        except ValueError:
            print("Argument must be in the format <server_address[:port]> and port must be an integer")
            sys.exit(1)


        publisher.setup_socket(server_address, port)

    if publisher.send_initial_message():
        publisher.run()
    else:
        print("Failed to establish initial connection.")

    # Close the socket
    if robot_state_server is not None:
        robot_state_server.stop()
