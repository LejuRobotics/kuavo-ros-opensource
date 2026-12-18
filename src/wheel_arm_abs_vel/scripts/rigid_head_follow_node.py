#!/usr/bin/env python3
"""Follow HMD yaw/pitch in the measured moving torso frame. Head commands are degrees."""
import rigid_control_state as TeleopTcpTarget
import math
import os
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rospkg
import rospy
from scipy.spatial.transform import Rotation
from kuavo_msgs.msg import robotHeadMotionData
from kuavo_msgs.srv import SetHeadControlMode, SetHeadControlModeResponse
from wheel_arm_abs_vel.msg import RigidTeleopAnchor, RigidTeleopTarget, VrRigidTeleopFrame


def rotation(q):
    xyzw = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(xyzw).all() or abs(xyzw @ xyzw - 1.) > 1e-4:
        raise ValueError('invalid head or torso quaternion')
    return Rotation.from_quat(xyzw)


def heading(rot):
    x, y, _ = rot.apply([1., 0., 0.])
    h_fwd = math.hypot(x, y)
    if h_fwd >= 0.55:
        return math.atan2(y, x)
    lx, ly, _ = rot.apply([0., 1., 0.])
    n_lat = math.hypot(ly, -lx)
    if n_lat <= 1e-9:
        return math.atan2(y, x)
    ux_lat, uy_lat = ly / n_lat, -lx / n_lat
    if h_fwd <= 0.20:
        return math.atan2(uy_lat, ux_lat)
    t = (0.55 - h_fwd) / 0.35
    w_lat = t * t * (3. - 2. * t)
    ux_fwd, uy_fwd = x / h_fwd, y / h_fwd
    return math.atan2((1. - w_lat) * uy_fwd + w_lat * uy_lat,
                      (1. - w_lat) * ux_fwd + w_lat * ux_lat)


class HeadFollow:
    def __init__(self, mode, limits):
        self.set_mode(mode)
        self.limits = np.asarray(limits)
        self.angles = np.zeros(2)
        self.align = self.stream = self.last_ns = self.session = None

    def set_mode(self, mode):
        if mode not in ('vr_follow', 'fixed'):
            raise ValueError('supported modes are fixed and vr_follow')
        self.mode = mode

    def observe_session(self, session_id, base_realign_seq=0):
        # Each takeover or completed ManualTransit re-aligns HMD heading with the torso.
        key = (session_id, base_realign_seq)
        if key != self.session:
            self.session = key
            self.align = None

    def step(self, frame, torso, force_zero=False):
        stamp = frame.receive_time_ns
        if self.last_ns is not None and stamp <= self.last_ns:
            raise ValueError('non-monotonic head frame receive time')
        dt = 0. if self.last_ns is None else (stamp-self.last_ns)*1e-9
        self.last_ns = stamp
        stream = (frame.legacy_quest, frame.tracking_epoch)
        if stream != self.stream or dt > .15:
            self.align = None
            dt = 0.
        self.stream = stream
        if force_zero:
            self.align = None
            target = np.zeros(2)
        else:
            if not frame.pose_valid[2] or torso is None:
                return None
            head = rotation(frame.pose[2].orientation)
            if self.align is None:
                self.align = Rotation.from_rotvec([0., 0., heading(torso)-heading(head)])
            if self.mode == 'vr_follow':
                relative = torso.inv() * self.align * head
                yaw = heading(relative)
                level = (Rotation.from_rotvec([0., 0., -yaw])*relative).as_matrix()
                pitch = math.atan2(-level[2, 0], math.hypot(level[2, 1], level[2, 2]))
                target = np.clip([yaw, pitch], self.limits[:, 0], self.limits[:, 1])
            else:
                target = np.zeros(2)
        delta = dt*self.limits[:, 2]
        self.angles += np.clip(target-self.angles, -delta, delta)
        return np.degrees(self.angles).tolist()


def head_limits(version):
    assets = Path(rospkg.RosPack().get_path('kuavo_assets'))
    model = 'biped_s'+str(version)
    xml = ET.parse(str(assets/'models'/model/'urdf'/(model+'.urdf')))
    limits = []
    for name in ('zhead_1_joint', 'zhead_2_joint'):
        limit = xml.find("joint[@name='%s']/limit" % name)
        lo, hi, speed = (float(limit.attrib[k]) for k in ('lower','upper','velocity'))
        if not all(map(math.isfinite, (lo,hi,speed))) or not lo <= 0 <= hi or speed <= 0:
            raise ValueError('invalid URDF limit for '+name)
        limits.append((lo,hi,speed))
    return limits


def main():
    rospy.init_node('rigid_head_follow')
    head = HeadFollow(rospy.get_param('~mode'), head_limits(rospy.get_param('~robot_version')))
    pub = rospy.Publisher('/robot_head_motion_data', robotHeadMotionData, queue_size=1)
    lock = threading.Lock()
    torso = None
    preparing = False
    yielded = False
    last_yield_check = None
    owner_id = "%d:%d" % (os.getpid(), time.monotonic_ns())
    rospy.set_param("~owner_id", owner_id)
    rospy.set_param("~active", True)

    def on_shutdown():
        try:
            if rospy.get_param("~owner_id", None) == owner_id:
                rospy.set_param("~active", False)
        except Exception:
            pass

    rospy.on_shutdown(on_shutdown)

    def standalone_track_active():
        nonlocal yielded, last_yield_check
        now = time.monotonic()
        if last_yield_check is None or (now - last_yield_check) >= 0.2:
            last_yield_check = now
            try:
                active = bool(rospy.get_param("/head_track_hand/active", False))
            except Exception:
                active = False
            if active != yielded:
                rospy.loginfo(
                    "rigid_head_follow %s publishing (/head_track_hand/active=%s)",
                    "paused" if active else "resumed",
                    active,
                )
                yielded = active
        return yielded
    def feedback(msg):
        nonlocal torso
        with lock:
            head.observe_session(msg.session_id, getattr(msg, 'base_realign_seq', 0))
            try:
                torso = rotation(msg.measured_torso_orientation)
            except ValueError as exc:
                torso = None
                rospy.logwarn_throttle(2., str(exc))
    def on_target(msg):
        nonlocal preparing
        with lock:
            preparing = (msg.control_state == TeleopTcpTarget.CONTROL_PREPARE)
    def receive(frame):
        with lock:
            if standalone_track_active():
                return
            try:
                angles = head.step(frame, torso, force_zero=preparing)
            except ValueError as exc:
                rospy.logwarn_throttle(2., str(exc))
                return
            if angles is not None:
                pub.publish(robotHeadMotionData(joint_data=angles))
    def mode(req):
        with lock:
            try:
                head.set_mode(req.mode)
            except ValueError as exc:
                return SetHeadControlModeResponse(False, str(exc), head.mode)
            return SetHeadControlModeResponse(True, 'mode selected', head.mode)
    rospy.Subscriber('/wheel_arm/rigid_anchor', RigidTeleopAnchor, feedback, queue_size=1)
    rospy.Subscriber('/wheel_arm/rigid_teleop_target', RigidTeleopTarget, on_target, queue_size=1)
    rospy.Subscriber('/wheel_arm/vr_rigid_frame', VrRigidTeleopFrame, receive, queue_size=1, tcp_nodelay=True)
    rospy.Service('/quest3/set_head_control_mode', SetHeadControlMode, mode)
    rospy.spin()


if __name__ == '__main__':
    main()
