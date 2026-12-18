#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Self-contained wheel-arm head control node for wheel_arm_abs_vel.

Tracks the robot's own hands in the waist_yaw_link frame without requiring
external VR head pose streams (or beta's missing head_control_node module).
Supports:
  - head_control_mode: track_hand (default) / fixed / vr_follow
  - head_track_target (when mode=track_hand):
      both_hands_midpoint (default) / left_hand / right_hand / active_hand
  - Rear-target hysteresis guard (hold for dx <= 0, resume at dx >= 0.03 m)
  - Smooth startup/resume seeding from measured waist_yaw_link -> zhead_2_link TF
  - Soft-pause (/enable_control_state) & explicit rigid_head_follow arbitration
"""

import json
import math
import os
import threading
import time

try:
    import legacy_dependencies  # noqa: F401
except Exception:
    pass

import rospy
import tf
from kuavo_msgs.msg import headCtrlMode, robotHeadMotionData
from kuavo_msgs.srv import SetHeadControlMode, SetHeadControlModeResponse
from std_msgs.msg import Bool

from vr_head_control_manager import HeadControlManager, HeadControlMode

_MAX_HAND_SPEED_M_S = 2.0

MODE_TRACK_HAND = "track_hand"
MODE_FIXED = "fixed"
MODE_VR_FOLLOW = "vr_follow"

TRACK_BOTH_HANDS_MIDPOINT = "both_hands_midpoint"
TRACK_LEFT_HAND = "left_hand"
TRACK_RIGHT_HAND = "right_hand"
TRACK_ACTIVE_HAND = "active_hand"

_TRACK_TARGETS = {
    TRACK_BOTH_HANDS_MIDPOINT,
    TRACK_LEFT_HAND,
    TRACK_RIGHT_HAND,
    TRACK_ACTIVE_HAND,
}

_DEFAULT_CONFIG = {
    "joint_limits": {"yaw": [-85.0, 85.0], "pitch": [-25.0, 25.0]},
    "smoothing_factor": 0.5,
    "active_hand_threshold": 0.015,
    "switch_ratio": 1.5,
    "switch_confirm_sec": 0.15,
    "release_sec": 0.40,
    "max_yaw_rate_deg_s": 100.0,
    "max_pitch_rate_deg_s": 50.0,
    "fixed_main_hand": "right",
    "hand_bias": 0.5,
    "velocity_bias": 0.6,
    "velocity_bias_hold_sec": 0.8,
}


def _default_config_path():
    try:
        import rospkg

        pkg_path = rospkg.RosPack().get_path("noitom_hi5_hand_udp_python")
        return os.path.join(pkg_path, "scripts", "config.json")
    except Exception:
        return os.path.abspath(
            os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "..",
                "..",
                "manipulation_nodes",
                "noitom_hi5_hand_udp_python",
                "scripts",
                "config.json",
            )
        )


def _load_head_config(config_path):
    config = dict(_DEFAULT_CONFIG)
    config["joint_limits"] = {
        "yaw": list(_DEFAULT_CONFIG["joint_limits"]["yaw"]),
        "pitch": list(_DEFAULT_CONFIG["joint_limits"]["pitch"]),
    }
    if not config_path or not os.path.exists(config_path):
        rospy.logwarn(
            "Head control config not found at %s, using built-in defaults",
            config_path,
        )
        return config
    try:
        with open(config_path, "r") as config_file:
            loaded = json.load(config_file)
    except Exception as exc:
        rospy.logwarn(
            "Failed to read head control config at %s (%s), using built-in defaults",
            config_path,
            exc,
        )
        return config
    head_control = loaded.get("head_control", {})
    if isinstance(head_control, dict):
        for key, value in head_control.items():
            if key.startswith("_") or key == "mode":
                continue
            config[key] = value
    return config


def _sanitize_limits(limits, default_limits):
    try:
        lo, hi = float(limits[0]), float(limits[1])
        if math.isfinite(lo) and math.isfinite(hi) and lo < hi:
            return [lo, hi]
    except Exception:
        pass
    return list(default_limits)


def _normalize_degree_in_180(degree):
    while degree > 180.0:
        degree -= 360.0
    while degree < -180.0:
        degree += 360.0
    return degree


def _quat_to_head_yaw_pitch_deg(rot):
    """Extract (yaw_deg, pitch_deg) for R = Rz(yaw) * Ry(pitch)."""
    if rot is None or len(rot) != 4:
        return None
    x, y, z, w = (float(v) for v in rot)
    if not all(math.isfinite(v) for v in (x, y, z, w)):
        return None
    norm_sq = x * x + y * y + z * z + w * w
    if not math.isfinite(norm_sq) or norm_sq <= 1e-9 or abs(norm_sq - 1.0) > 1e-2:
        return None
    inv_norm = 1.0 / math.sqrt(norm_sq)
    x, y, z, w = x * inv_norm, y * inv_norm, z * inv_norm, w * inv_norm
    # For R = Rz(yaw) * Ry(pitch):
    #   R[0, 1] = -sin(yaw), R[1, 1] = cos(yaw)
    #   R[2, 0] = -sin(pitch), R[2, 2] = cos(pitch)
    r01 = 2.0 * (x * y - z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r20 = 2.0 * (x * z - y * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    yaw_deg = math.degrees(math.atan2(-r01, r11))
    pitch_deg = math.degrees(math.atan2(-r20, r22))
    return yaw_deg, pitch_deg


class _HandActivity:
    """一只手的时间归一化速度与活动量（m/s），抑制静止噪声。"""

    def __init__(self):
        self.last_pos = None
        self.last_t = None
        self.speed = 0.0
        self.activity = 0.0

    def update(self, pos, now, hold_sec):
        if pos is None:
            self.last_pos = None
            self.last_t = None
            self.speed = 0.0
            self.activity = 0.0
            return 0.0
        if self.last_pos is None or self.last_t is None:
            self.last_pos = list(pos)
            self.last_t = now
            return self.activity
        dt = now - self.last_t
        if dt <= 0.0:
            return self.activity
        if dt > 0.25:
            self.last_pos, self.last_t = list(pos), now
            self.speed = self.activity = 0.0
            return 0.0
        dist = math.sqrt(sum((a - b) * (a - b) for a, b in zip(pos, self.last_pos)))
        inst = dist / dt
        # Reject TF jumps rather than converting them into maximum activity.
        if not math.isfinite(inst) or inst > _MAX_HAND_SPEED_M_S:
            inst = 0.0
        # Ignore feedback jitter below 1 cm/s. Both filters use wall-time
        # constants so a 25/50/100 Hz tracker has the same activity units (m/s).
        inst = max(0.0, inst - 0.01)
        alpha = 1.0 - math.exp(-dt / 0.06)
        self.speed += alpha * (inst - self.speed)
        alpha = 1.0 - math.exp(-dt / hold_sec)
        self.activity += alpha * (self.speed - self.activity)
        self.last_pos = list(pos)
        self.last_t = now
        return self.activity


class HeadTrackHandNode:
    def __init__(self):
        rospy.init_node("head_control_node")

        config_path = rospy.get_param("~config_path", _default_config_path())
        config = _load_head_config(config_path)

        self.rate_hz = float(rospy.get_param("~rate", 50.0))
        if not math.isfinite(self.rate_hz) or self.rate_hz <= 0.0:
            self.rate_hz = 50.0
        self.base_frame = str(rospy.get_param("~base_frame", "waist_yaw_link"))
        self.left_hand_frame = str(rospy.get_param("~left_hand_frame", "zarm_l7_end_effector"))
        self.right_hand_frame = str(rospy.get_param("~right_hand_frame", "zarm_r7_end_effector"))
        self.head_joint_frame = str(rospy.get_param("~head_joint_frame", "zhead_2_link"))
        self.head_frames = list(
            rospy.get_param("~head_frames", ["zhead_2_link", "head_camera_base", "camera_base"])
        )
        self.rear_target_resume_x = max(
            0.0, float(rospy.get_param("~rear_target_resume_x", 0.03))
        )
        self.vr_follow_timeout_sec = max(
            0.1, float(rospy.get_param("~vr_follow_timeout_sec", 3.0))
        )

        self.manager = HeadControlManager()
        joint_limits = config.get("joint_limits", {})
        self.manager.set_joint_limits(
            _sanitize_limits(joint_limits.get("yaw"), [-85.0, 85.0]),
            _sanitize_limits(joint_limits.get("pitch"), [-25.0, 25.0]),
        )
        self.manager.set_smoothing_factor(float(config.get("smoothing_factor", 0.5)))
        self.manager.set_active_hand_threshold(float(config.get("active_hand_threshold", 0.015)))
        self.manager.set_switch_policy(
            float(config.get("switch_ratio", 1.5)),
            float(config.get("switch_confirm_sec", 0.15)),
            float(config.get("release_sec", 0.40)),
        )
        self.manager.set_slew_rates(
            float(config.get("max_yaw_rate_deg_s", 100.0)),
            float(config.get("max_pitch_rate_deg_s", 50.0)),
        )

        self.velocity_bias = float(
            rospy.get_param("~velocity_bias", config.get("velocity_bias", 0.6))
        )
        self.velocity_bias = max(0.0, min(1.0, self.velocity_bias))
        self.velocity_bias_hold_sec = float(
            rospy.get_param("~velocity_bias_hold_sec", config.get("velocity_bias_hold_sec", 0.8))
        )
        self.velocity_bias_hold_sec = max(0.05, self.velocity_bias_hold_sec)

        self.hand_bias = float(rospy.get_param("~hand_bias", config.get("hand_bias", 0.5)))
        if not math.isfinite(self.hand_bias) or not 0.0 <= self.hand_bias <= 1.0:
            raise ValueError("hand_bias must be finite and in [0, 1]")

        self._left_activity = _HandActivity()
        self._right_activity = _HandActivity()
        self._bias_right_weight = self.hand_bias
        self._bias_last_time = None
        self._bias_last_motion = None
        self._bias_motion_since = None

        self._lock = threading.RLock()
        self._rear_target_held = False
        self._head_seeded = False
        self._control_enabled = True
        self._yielded = False
        self._yield_check_time = None
        self._vr_follow_entered_mono = None
        self._last_vr_tf_mono = None
        self._missing_tf_logged = False

        self.control_mode = MODE_TRACK_HAND
        self.head_track_target = TRACK_BOTH_HANDS_MIDPOINT

        init_target = str(
            rospy.get_param("~head_track_target", rospy.get_param("~track_target", TRACK_BOTH_HANDS_MIDPOINT))
            or TRACK_BOTH_HANDS_MIDPOINT
        ).strip().lower()
        if init_target in _TRACK_TARGETS:
            self.head_track_target = init_target
        else:
            rospy.logwarn(
                "Invalid head_track_target '%s', falling back to %s",
                init_target,
                TRACK_BOTH_HANDS_MIDPOINT,
            )

        init_mode = str(
            rospy.get_param("~head_control_mode", rospy.get_param("~mode", MODE_TRACK_HAND))
            or MODE_TRACK_HAND
        ).strip().lower()
        ok, err, _ = self._resolve_and_apply_mode(init_mode, "")
        if not ok:
            rospy.logwarn(
                "Invalid head_control_mode '%s' (%s), falling back to %s",
                init_mode,
                err,
                MODE_TRACK_HAND,
            )
            self._resolve_and_apply_mode(MODE_TRACK_HAND, "")

        self.listener = tf.TransformListener()
        self.head_pub = rospy.Publisher("/robot_head_motion_data", robotHeadMotionData, queue_size=10)
        self.head_mode_pub = rospy.Publisher(
            "/quest3/head_control_mode", headCtrlMode, queue_size=1, latch=True
        )
        self._enable_sub = rospy.Subscriber(
            "/enable_control_state", Bool, self._on_enable_control_state, queue_size=1
        )
        self.mode_service = rospy.Service(
            "~set_head_control_mode",
            SetHeadControlMode,
            self._handle_set_mode,
        )

        self._owner_id = "%d:%d" % (os.getpid(), time.monotonic_ns())
        rospy.set_param("~owner_id", self._owner_id)
        rospy.set_param("~active", True)
        rospy.on_shutdown(self._on_shutdown)

        self._publish_mode_state()
        rospy.loginfo(
            "Absolute head control node started: mode=%s target=%s base_frame=%s "
            "head_frames=%s rate=%.1f Hz hand_bias=%.2f velocity_bias=%.2f hold=%.2fs",
            self.control_mode,
            self.head_track_target,
            self.base_frame,
            self.head_frames,
            self.rate_hz,
            self.hand_bias,
            self.velocity_bias,
            self.velocity_bias_hold_sec,
        )

    def _current_mode_name(self):
        if self.control_mode == MODE_TRACK_HAND:
            return self.head_track_target
        return self.control_mode

    def _publish_mode_state(self):
        mode_name = self._current_mode_name()
        try:
            rospy.set_param("/head_control_mode", mode_name)
            rospy.set_param("~head_control_mode", self.control_mode)
            rospy.set_param("~head_track_target", self.head_track_target)
        except Exception:
            pass
        if getattr(self, "head_mode_pub", None) is not None:
            msg = headCtrlMode()
            msg.mode = mode_name
            if mode_name == TRACK_LEFT_HAND:
                msg.fixed_main_hand = "left"
            elif mode_name == TRACK_RIGHT_HAND:
                msg.fixed_main_hand = "right"
            else:
                msg.fixed_main_hand = ""
            self.head_mode_pub.publish(msg)

    def _resolve_and_apply_mode(self, mode_raw, fixed_hand_raw):
        mode_name = str(mode_raw or "").strip().lower()
        fixed_hand = str(fixed_hand_raw or "").strip().lower()

        new_mode = None
        new_target = self.head_track_target

        if mode_name == MODE_FIXED:
            new_mode = MODE_FIXED
        elif mode_name == MODE_VR_FOLLOW:
            new_mode = MODE_VR_FOLLOW
        elif mode_name == MODE_TRACK_HAND:
            new_mode = MODE_TRACK_HAND
            if fixed_hand:
                if fixed_hand in _TRACK_TARGETS:
                    new_target = fixed_hand
                elif fixed_hand == "left":
                    new_target = TRACK_LEFT_HAND
                elif fixed_hand == "right":
                    new_target = TRACK_RIGHT_HAND
                else:
                    return (
                        False,
                        "Invalid track target '%s'. Valid targets: both_hands_midpoint, left_hand, right_hand, active_hand"
                        % fixed_hand_raw,
                        self._current_mode_name(),
                    )
        elif mode_name in _TRACK_TARGETS:
            new_mode = MODE_TRACK_HAND
            new_target = mode_name
        elif mode_name == "auto_track_active":
            new_mode = MODE_TRACK_HAND
            new_target = TRACK_ACTIVE_HAND
        elif mode_name == "fixed_left_hand":
            new_mode = MODE_TRACK_HAND
            new_target = TRACK_LEFT_HAND
        elif mode_name == "fixed_right_hand":
            new_mode = MODE_TRACK_HAND
            new_target = TRACK_RIGHT_HAND
        elif mode_name == "fixed_main_hand":
            if fixed_hand in ("", "right", TRACK_RIGHT_HAND):
                new_mode = MODE_TRACK_HAND
                new_target = TRACK_RIGHT_HAND
            elif fixed_hand in ("left", TRACK_LEFT_HAND):
                new_mode = MODE_TRACK_HAND
                new_target = TRACK_LEFT_HAND
            else:
                return (
                    False,
                    "For 'fixed_main_hand' mode, fixed_hand must be 'left' or 'right'",
                    self._current_mode_name(),
                )
        else:
            return (
                False,
                "Invalid mode '%s'. Valid modes: track_hand, fixed, vr_follow, "
                "both_hands_midpoint, left_hand, right_hand, active_hand"
                % mode_raw,
                self._current_mode_name(),
            )

        changed = (new_mode != self.control_mode) or (new_target != self.head_track_target)
        self.control_mode = new_mode
        self.head_track_target = new_target
        if changed:
            self._rear_target_held = False

        if new_mode == MODE_FIXED:
            self.manager.set_mode(HeadControlMode.FIXED)
        elif new_mode == MODE_VR_FOLLOW:
            self.manager.set_mode(HeadControlMode.VR_FOLLOW)
            now_mono = time.monotonic()
            self._vr_follow_entered_mono = now_mono
            self._last_vr_tf_mono = None
        else:
            if new_target == TRACK_LEFT_HAND:
                self.manager.set_mode(HeadControlMode.FIXED_MAIN_HAND, "left")
            elif new_target == TRACK_RIGHT_HAND:
                self.manager.set_mode(HeadControlMode.FIXED_MAIN_HAND, "right")
            else:
                self.manager.set_mode(HeadControlMode.AUTO_TRACK_ACTIVE)

        current = self._current_mode_name()
        return True, "Head control mode set to: %s" % current, current

    def _handle_set_mode(self, req):
        response = SetHeadControlModeResponse()
        with self._lock:
            ok, message, current = self._resolve_and_apply_mode(req.mode, req.fixed_hand)
            response.success = ok
            response.message = message
            response.current_mode = current
            if ok:
                self._publish_mode_state()
        return response

    def _on_enable_control_state(self, msg):
        with self._lock:
            enabled = bool(msg.data)
            if enabled != self._control_enabled:
                self._control_enabled = enabled
                if not enabled:
                    self._head_seeded = False
                    self._rear_target_held = False
                rospy.loginfo(
                    "head_control_node control enable state -> %s", enabled
                )

    def _should_yield(self, now_mono):
        if not self._control_enabled:
            return True
        if self._yield_check_time is None or (now_mono - self._yield_check_time) >= 0.2:
            self._yield_check_time = now_mono
            rigid_active = False
            service_owner = ""
            try:
                rigid_active = bool(rospy.get_param("/rigid_head_follow/active", False))
                service_owner = str(rospy.get_param("/absolute/head_mode_service", "") or "")
            except Exception:
                pass
            other_owner = bool(
                service_owner and service_owner != "/head_control_node/set_head_control_mode"
            )
            yielded = rigid_active or other_owner
            if yielded != self._yielded:
                rospy.loginfo(
                    "head_control_node %s publishing (rigid_head_follow/active=%s, head_mode_service=%s)",
                    "paused" if yielded else "resumed",
                    rigid_active,
                    service_owner,
                )
                self._yielded = yielded
                if yielded:
                    self._head_seeded = False
                    self._rear_target_held = False
        return self._yielded

    def _lookup_transform(self, parent_frame, child_frame):
        try:
            trans, rot = self.listener.lookupTransform(parent_frame, child_frame, rospy.Time(0))
            return list(trans), list(rot)
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return None, None

    def _lookup_xyz(self, frame):
        trans, _ = self._lookup_transform(self.base_frame, frame)
        if trans is None or len(trans) != 3 or not all(math.isfinite(v) for v in trans):
            return None
        return trans

    def _lookup_head(self):
        for frame in self.head_frames:
            position = self._lookup_xyz(frame)
            if position is not None:
                return position
        return None

    def _lookup_measured_head_angles_deg(self):
        _, rot = self._lookup_transform(self.base_frame, self.head_joint_frame)
        angles = _quat_to_head_yaw_pitch_deg(rot)
        if angles is None:
            return None
        yaw_deg, pitch_deg = angles
        yaw_deg = max(self.manager.yaw_limit[0], min(self.manager.yaw_limit[1], yaw_deg))
        pitch_deg = max(self.manager.pitch_limit[0], min(self.manager.pitch_limit[1], pitch_deg))
        return yaw_deg, pitch_deg

    def _ensure_seeded(self):
        if self._head_seeded:
            return
        measured = self._lookup_measured_head_angles_deg()
        if measured is not None:
            yaw_deg, pitch_deg = measured
        else:
            yaw_deg, pitch_deg = 0.0, 0.0
        self.manager.record_published_vr_head(yaw_deg, pitch_deg)
        self._head_seeded = True

    def _compute_target_angles(self, target_pos, head_pos):
        if target_pos is None or head_pos is None:
            return None, None
        if not all(math.isfinite(v) for v in (*target_pos, *head_pos)):
            return None, None

        dx = float(target_pos[0]) - float(head_pos[0])
        dy = float(target_pos[1]) - float(head_pos[1])
        dz = float(target_pos[2]) - float(head_pos[2])

        # Target behind head: freeze current head angles until back ahead by >= rear_target_resume_x.
        if self._rear_target_held:
            if dx < self.rear_target_resume_x:
                return self.manager.current_yaw, self.manager.current_pitch
            self._rear_target_held = False
        elif dx <= 0.0:
            self._rear_target_held = True
            return self.manager.current_yaw, self.manager.current_pitch

        distance_xy = math.hypot(dx, dy)
        if distance_xy < self.manager.min_track_distance_xy:
            return self.manager.current_yaw, self.manager.current_pitch

        yaw = math.degrees(math.atan2(dy, dx))
        pitch = -math.degrees(math.atan2(dz, distance_xy))
        yaw = max(self.manager.yaw_limit[0], min(self.manager.yaw_limit[1], yaw))
        pitch = max(self.manager.pitch_limit[0], min(self.manager.pitch_limit[1], pitch))
        return yaw, pitch

    def _velocity_biased_point(self, left_pos, right_pos):
        """中点按双手活动量偏移。活动量是平滑速度的泄漏积分，动得勤的手不会马上被忘掉。"""
        baseline = self.hand_bias
        midpoint = [(1.0 - baseline) * left + baseline * right
                    for left, right in zip(left_pos, right_pos)]
        if self.velocity_bias <= 0.0 or baseline in (0.0, 1.0):
            return midpoint
        now = rospy.Time.now().to_sec()
        left_activity = self._left_activity.update(left_pos, now, self.velocity_bias_hold_sec)
        right_activity = self._right_activity.update(right_pos, now, self.velocity_bias_hold_sec)
        total = left_activity + right_activity
        dt = 0.0 if self._bias_last_time is None else max(0.0, min(0.1, now - self._bias_last_time))
        self._bias_last_time = now
        moving = max(self._left_activity.speed, self._right_activity.speed) > 0.003
        if moving:
            if self._bias_motion_since is None:
                self._bias_motion_since = now
        else:
            self._bias_motion_since = None
        confirmed = self._bias_motion_since is not None and now - self._bias_motion_since >= 0.25
        if confirmed:
            self._bias_last_motion = now
        if confirmed and total > 1.0e-6:
            # Once sustained motion is confirmed, use relative activity rather
            # than attenuating slow movements by an absolute speed threshold.
            contrast = (right_activity - left_activity) / total
            contrast = math.copysign(max(0.0, abs(contrast) - 0.15) / 0.85, contrast)
            # Symmetric excursion around the configured baseline. Endpoint
            # settings remain fixed on one hand, even during opposite motion.
            desired = baseline + min(baseline, 1.0 - baseline) * self.velocity_bias * contrast
        elif self._bias_last_motion is not None and now - self._bias_last_motion < 1.5:
            desired = self._bias_right_weight
        else:
            desired = baseline
        alpha = 1.0 - math.exp(-dt / 0.2)
        self._bias_right_weight += alpha * (desired - self._bias_right_weight)
        w = self._bias_right_weight
        return [(1.0 - w) * left + w * right for left, right in zip(left_pos, right_pos)]

    def _step_vr_follow(self, now_mono):
        _, rot = self._lookup_transform("Chest", "Head")
        if rot is not None:
            rpy = tf.transformations.euler_from_quaternion(rot)
            pitch = _normalize_degree_in_180(math.degrees(rpy[0]))
            yaw = _normalize_degree_in_180(math.degrees(rpy[1]))
            yaw = max(self.manager.yaw_limit[0], min(self.manager.yaw_limit[1], yaw))
            pitch = max(self.manager.pitch_limit[0], min(self.manager.pitch_limit[1], pitch))
            self._ensure_seeded()
            self.manager.smooth_update(yaw, pitch)
            self._last_vr_tf_mono = now_mono
            return True

        anchor = self._last_vr_tf_mono if self._last_vr_tf_mono is not None else self._vr_follow_entered_mono
        if anchor is not None and (now_mono - anchor) >= self.vr_follow_timeout_sec:
            rospy.logwarn_throttle(
                2.0,
                "Chest->Head TF unavailable for %.1fs in vr_follow; falling back to fixed",
                self.vr_follow_timeout_sec,
            )
            self._resolve_and_apply_mode(MODE_FIXED, "")
            self._publish_mode_state()
        return False

    def _publish_head_command(self):
        msg = robotHeadMotionData()
        msg.joint_data = [float(self.manager.target_yaw), float(self.manager.target_pitch)]
        self.head_pub.publish(msg)

    def step_once(self, now_mono=None):
        """Execute one head-control tick. Returns True if a command was published."""
        if now_mono is None:
            now_mono = time.monotonic()
        with self._lock:
            if self._should_yield(now_mono):
                return False

            if self.control_mode == MODE_VR_FOLLOW:
                if self._step_vr_follow(now_mono):
                    self._publish_head_command()
                    return True
                return False

            if self.control_mode == MODE_FIXED:
                self._ensure_seeded()
                self.manager.smooth_update(0.0, 0.0)
                self._publish_head_command()
                return True

            # MODE_TRACK_HAND
            head_pos = self._lookup_head()
            left_pos = self._lookup_xyz(self.left_hand_frame)
            right_pos = self._lookup_xyz(self.right_hand_frame)
            if head_pos is None or (left_pos is None and right_pos is None):
                if not self._missing_tf_logged:
                    rospy.logwarn(
                        "Waiting for TF %s -> head %s and hands %s / %s",
                        self.base_frame,
                        self.head_frames,
                        self.left_hand_frame,
                        self.right_hand_frame,
                    )
                    self._missing_tf_logged = True
                return False

            if self._missing_tf_logged:
                rospy.loginfo("Head track TF is available")
                self._missing_tf_logged = False

            self._ensure_seeded()

            target_yaw = None
            target_pitch = None

            if self.head_track_target == TRACK_BOTH_HANDS_MIDPOINT:
                if left_pos is None or right_pos is None:
                    rospy.logwarn_throttle(
                        2.0,
                        "both_hands_midpoint needs both hand TFs, holding current head command",
                    )
                    return False
                gaze = self._velocity_biased_point(left_pos, right_pos)
                target_yaw, target_pitch = self._compute_target_angles(gaze, head_pos)
            elif self.head_track_target == TRACK_LEFT_HAND:
                target_yaw, target_pitch = self._compute_target_angles(left_pos, head_pos)
            elif self.head_track_target == TRACK_RIGHT_HAND:
                target_yaw, target_pitch = self._compute_target_angles(right_pos, head_pos)
            elif self.head_track_target == TRACK_ACTIVE_HAND:
                if left_pos is not None and right_pos is not None:
                    active_hand = self.manager.detect_active_hand(left_pos, right_pos)
                    if active_hand == "left":
                        target_yaw, target_pitch = self._compute_target_angles(left_pos, head_pos)
                    elif active_hand == "right":
                        target_yaw, target_pitch = self._compute_target_angles(right_pos, head_pos)
                    else:
                        return False
                else:
                    return False

            if target_yaw is None or target_pitch is None:
                return False

            self.manager.smooth_update(target_yaw, target_pitch)
            self._publish_head_command()
            return True

    def _on_shutdown(self):
        try:
            if rospy.get_param("~owner_id", None) == self._owner_id:
                rospy.set_param("~active", False)
        except Exception:
            pass

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            try:
                self.step_once()
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "head_control_node tick error: %s", exc)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break


if __name__ == "__main__":
    try:
        HeadTrackHandNode().spin()
    except rospy.ROSInterruptException:
        pass
