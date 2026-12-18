"""Event-driven PICO rigid input. PDT1 is decoded before protobuf dispatch."""
import math
import socket
import threading
import time

import rospy
from google.protobuf.message import DecodeError
from kuavo_msgs.msg import JoySticks
from wheel_arm_abs_vel.msg import VrHapticEvent, VrRigidTeleopFrame

from . import body_tracking_extended_pb2 as proto
from .adapter import controller_values, decode_datagram
from .discovery import announce, discovery_pairs


def convert(msg, received):
    frame = msg.rigid_frame
    if (not msg.HasField("rigid_frame") or msg.HasField("full_body") or msg.HasField("upper_body")
            or frame.pose_space != 1 or frame.pose_time_domain not in (1, 2)
            or min(frame.pose_time_ns, frame.send_time_ns) <= 0
            or not math.isfinite(frame.nominal_rate_hz) or frame.nominal_rate_hz <= 0):
        raise ValueError("invalid PICO rigid payload, clock or pose space")
    out = VrRigidTeleopFrame()
    out.header.frame_id = "vr_tracking_robot_axes"
    out.header.stamp = rospy.Time.now()
    out.receive_time_ns = received
    for name in ("pose_time_ns", "send_time_ns", "pose_time_domain", "frame_seq",
                 "tracking_epoch", "nominal_rate_hz"):
        setattr(out, name, getattr(frame, name))
    if not msg.HasField("controller"):
        raise ValueError("missing same-frame PICO buttons")
    buttons = controller_values(msg.controller.controllers)
    out.buttons = JoySticks(**buttons)
    for i, state in enumerate((frame.left_controller, frame.right_controller, frame.hmd)):
        out.pose_valid[i], out.twist_valid[i] = state.pose_valid, state.velocity_valid
        if state.pose_valid:
            p, dest = state.pose, out.pose[i]
            norm = p.rot_qx**2 + p.rot_qy**2 + p.rot_qz**2 + p.rot_qw**2
            if not abs(norm - 1.) < 1e-4 or not all(map(math.isfinite, (p.pos_x, p.pos_y, p.pos_z))):
                raise ValueError("invalid PICO pose")
            k = 1. / math.sqrt(norm)
            dest.position.x, dest.position.y, dest.position.z = -p.pos_z, -p.pos_x, p.pos_y
            q = dest.orientation
            q.x, q.y, q.z, q.w = -p.rot_qz*k, -p.rot_qx*k, p.rot_qy*k, p.rot_qw*k
        if state.velocity_valid:
            for src, dst in ((state.linear_velocity, out.twist[i].linear),
                             (state.angular_velocity, out.twist[i].angular)):
                if not all(map(math.isfinite, (src.x, src.y, src.z))):
                    raise ValueError("invalid PICO twist")
                dst.x, dst.y, dst.z = -src.z, -src.x, src.y
    return out


def run():
    pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=1)
    joy = rospy.Publisher("/quest_joystick_data", JoySticks, queue_size=1)
    peer = rospy.get_param("~peer_ip", "")
    pairs = discovery_pairs(rospy.get_param("~advertise_ip", ""), rospy.get_param("~broadcast_ip", ""))
    stop = threading.Event()
    rospy.on_shutdown(stop.set)

    def advertise():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            while not stop.is_set():
                announce(sock, pairs, rospy.get_param("/end_effector_type", "qiangnao"),
                         lambda local, error: rospy.logwarn_throttle(5., "%s: %s", local, error))
                stop.wait(1.)

    threading.Thread(target=advertise, daemon=True).start()
    previous = None
    last_accepted_ns = 0
    configured_peer = peer
    peer_endpoint = None
    haptic_lock = threading.Lock()
    haptic_seq = 0
    pkt_seq = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((rospy.get_param("~bind_address", "0.0.0.0"), rospy.get_param("~port", 12345)))

        def send_haptic(ev):
            nonlocal haptic_seq, pkt_seq
            if ev.pattern == VrHapticEvent.PATTERN_NONE or "haptic" not in proto.RobotData.DESCRIPTOR.fields_by_name:
                return
            with haptic_lock:
                ep = peer_endpoint
                if ep is None:
                    return
                haptic_seq += 1
                pkt_seq += 1
                out_msg = proto.VRData()
                out_msg.header.timestamp.GetCurrentTime()
                out_msg.header.id = pkt_seq
                hc = out_msg.robot_data.haptic
                hc.event_seq = haptic_seq
                hc.hand_mask = int(ev.hand_mask)
                hc.pattern = int(ev.pattern)
                hc.amplitude = max(0.0, min(1.0, float(ev.amplitude)))
                hc.pulse_ms = int(ev.pulse_ms)
                hc.gap_ms = int(ev.gap_ms)
                hc.pulse_count = max(1, int(ev.pulse_count))
                hc.priority = int(ev.priority)
                hc.reason = str(ev.reason)
                payload = out_msg.SerializeToString()
            try:
                sock.sendto(payload, ep)
            except OSError as error:
                rospy.logwarn_throttle(2., "PICO haptic send failed: %s", error)

        haptic_sub = rospy.Subscriber("/wheel_arm/vr_haptic_event", VrHapticEvent, send_haptic, queue_size=16)
        try:
            while not stop.is_set():
                remaining = last_accepted_ns + 500_000_000 - time.monotonic_ns()
                if previous is not None and remaining <= 0:
                    rospy.set_param("/quest3/connected", False)
                    with haptic_lock:
                        peer_endpoint = None
                        haptic_seq = 0
                    previous, peer = None, configured_peer
                sock.settimeout(remaining * 1e-9 if previous is not None else .5)
                try:
                    raw, addr = sock.recvfrom(65535)
                    received = time.monotonic_ns()
                    if peer and addr[0] != peer:
                        continue
                    msg, _, _ = decode_datagram(raw)
                    out = convert(msg, received)
                    if previous and (out.tracking_epoch < previous.tracking_epoch or
                                     out.frame_seq <= previous.frame_seq or
                                     out.pose_time_ns <= previous.pose_time_ns or
                                     out.send_time_ns <= previous.send_time_ns):
                        continue
                    if previous is None:
                        rospy.set_param("/quest3/connected", True)
                    with haptic_lock:
                        peer_endpoint = addr
                    previous, peer = out, addr[0]
                    pub.publish(out)
                    joy.publish(out.buttons)
                    last_accepted_ns = time.monotonic_ns()
                except socket.timeout:
                    continue
                except (DecodeError, ValueError) as error:
                    rospy.logwarn_throttle(2., "Invalid rigid PICO packet: %s", error)
        finally:
            haptic_sub.unregister()
