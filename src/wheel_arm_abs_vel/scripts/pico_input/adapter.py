"""PICO v248 无状态格式翻译层：80 字节 PDT1 封包拆包、单侧按键门控与 ROS 刚体帧转换。"""
from dataclasses import dataclass
import math
import struct
from typing import Callable, Dict, Optional, Tuple

from . import body_tracking_extended_pb2 as proto

PDT1_MAGIC = b"PDT1"
PDT1_VERSION = 1
HEADER = struct.Struct("!4sHHHHI16sQQQQIIQ")
HEADER_SIZE = HEADER.size

MSG_UNSPECIFIED = 0
MSG_VRDATA = 1
MSG_CLOCK_SYNC_REQUEST = 2
MSG_CLOCK_SYNC_RESPONSE = 3
MSG_DIAGNOSTIC_RESULT = 4
MSG_PICO_SENDER_SUMMARY = 5
MSG_RIGID_PROFILE_REQUEST = 6
MSG_RIGID_PROFILE_RESPONSE = 7

STREAM_CONTROL = 0
STREAM_SKELETON = 1
STREAM_CONTROLLER = 2
STREAM_BUSINESS = 3
STREAM_RIGID = 4

_NS_PER_SEC = 1_000_000_000


def fill_header_timestamp(ts_pb, wall_time_ns: int) -> None:
    """将纳秒墙钟时间戳填入 google.protobuf.Timestamp。"""
    sec, nsec = divmod(max(0, int(wall_time_ns)), _NS_PER_SEC)
    ts_pb.seconds = sec
    ts_pb.nanos = nsec


@dataclass
class Pdt1Header:
    """80 字节大端 PDT1 固定传输头。"""

    protocol_version: int = PDT1_VERSION
    message_type: int = MSG_UNSPECIFIED
    stream: int = STREAM_CONTROL
    flags: int = 0
    session_uuid: bytes = b"\x00" * 16
    packet_sequence: int = 0
    stream_sequence: int = 0
    capture_monotonic_ns: int = 0
    send_monotonic_ns: int = 0
    clock_model_version: int = 0
    payload_size: int = 0
    reserved: int = 0

    def pack(self) -> bytes:
        if len(self.session_uuid) != 16:
            raise ValueError("session_uuid must be exactly 16 bytes")
        return HEADER.pack(
            PDT1_MAGIC,
            HEADER_SIZE,
            int(self.protocol_version),
            int(self.message_type),
            int(self.stream),
            int(self.flags),
            self.session_uuid,
            int(self.packet_sequence),
            int(self.stream_sequence),
            int(self.capture_monotonic_ns),
            int(self.send_monotonic_ns),
            int(self.clock_model_version),
            int(self.payload_size),
            int(self.reserved),
        )


def pack_pdt1(
    message_type: int,
    stream: int,
    session_uuid: bytes,
    payload: bytes,
    packet_sequence: int = 0,
    stream_sequence: int = 0,
    capture_monotonic_ns: int = 0,
    send_monotonic_ns: int = 0,
    clock_model_version: int = 0,
    flags: int = 0,
    reserved: int = 0,
) -> bytes:
    header = Pdt1Header(
        protocol_version=PDT1_VERSION,
        message_type=message_type,
        stream=stream,
        flags=flags,
        session_uuid=session_uuid,
        packet_sequence=packet_sequence,
        stream_sequence=stream_sequence,
        capture_monotonic_ns=capture_monotonic_ns,
        send_monotonic_ns=send_monotonic_ns,
        clock_model_version=clock_model_version,
        payload_size=len(payload),
        reserved=reserved,
    )
    return header.pack() + payload


def unpack_pdt1(raw: bytes) -> Tuple[Pdt1Header, bytes]:
    """解析 80 字节 PDT1 报文，严格拒收裸包、截断包或长度不匹配包。"""
    if len(raw) < HEADER_SIZE or not raw.startswith(PDT1_MAGIC):
        raise ValueError("missing/truncated PDT1 header")
    h = HEADER.unpack_from(raw, 0)
    if h[1] != HEADER_SIZE or h[2] != PDT1_VERSION:
        raise ValueError("unsupported PDT1 header size/version")
    payload = raw[HEADER_SIZE:]
    if h[12] != len(payload):
        raise ValueError("PDT1 payload size mismatch")
    header = Pdt1Header(
        protocol_version=h[2],
        message_type=h[3],
        stream=h[4],
        flags=h[5],
        session_uuid=h[6],
        packet_sequence=h[7],
        stream_sequence=h[8],
        capture_monotonic_ns=h[9],
        send_monotonic_ns=h[10],
        clock_model_version=h[11],
        payload_size=h[12],
        reserved=h[13],
    )
    return header, payload


def decode_datagram(raw: bytes) -> Tuple[proto.VRData, int, Tuple[bytes, int]]:
    """解析 PDT1 1/4 三刚体 VRData 报文（不接受裸包或非 1/4 流）。"""
    header, payload = unpack_pdt1(raw)
    if header.message_type != MSG_VRDATA or header.stream != STREAM_RIGID:
        raise ValueError(
            f"unexpected PDT1 type/stream for rigid frame: {header.message_type}/{header.stream}"
        )
    msg = proto.VRData()
    msg.ParseFromString(payload)
    if not msg.HasField("rigid_frame"):
        raise ValueError("missing rigid_frame in 1/4 datagram")
    return msg, msg.rigid_frame.pose_time_ns, (header.session_uuid, header.capture_monotonic_ns)


def zero_side_values(side: str) -> Dict[str, object]:
    """返回单侧安全释放（全松开、摇杆/扳机/握把归零）的手柄键值。"""
    return {
        f"{side}_x": 0.0,
        f"{side}_y": 0.0,
        f"{side}_trigger": 0.0,
        f"{side}_grip": 0.0,
        f"{side}_first_button_pressed": False,
        f"{side}_second_button_pressed": False,
        f"{side}_first_button_touched": False,
        f"{side}_second_button_touched": False,
    }


def _side_passes_v248_gate(
    controller_state: proto.ControllerState,
    frame: Optional[proto.RigidTeleopFrame],
    side: str,
) -> bool:
    if frame is None:
        if controller_state.HasField("input_valid") and not controller_state.input_valid:
            return False
        return True
    device = frame.left_controller if side == "left" else frame.right_controller
    if not device.pose_valid:
        return False
    if not controller_state.HasField("input_valid") or not controller_state.input_valid:
        return False
    if not controller_state.HasField("input_generation"):
        return False
    return int(controller_state.input_generation) == int(frame.sync_sequence)


def controller_values(
    controllers: Optional[proto.ControllerStates],
    frame: Optional[proto.RigidTeleopFrame] = None,
    on_invalid: Optional[Callable[[str, str], None]] = None,
) -> Dict[str, object]:
    """按左右侧独立执行 Fail-Closed 有效性门控并提取手柄输入，失追/非法单侧归零不丢整帧。"""
    out: Dict[str, object] = {}
    for side in ("left", "right"):
        if controllers is None or not controllers.HasField(side):
            out.update(zero_side_values(side))
            continue
        c = getattr(controllers, side)
        if not _side_passes_v248_gate(c, frame, side):
            out.update(zero_side_values(side))
            continue
        if len(c.thumbstick) != 2:
            if on_invalid is not None:
                on_invalid(side, "thumbstick must have two axes")
            out.update(zero_side_values(side))
            continue
        sx, sy = float(c.thumbstick[0]), float(c.thumbstick[1])
        trig, grip = float(c.trigger_value), float(c.grip_value)
        if not all(math.isfinite(v) for v in (sx, sy, trig, grip)):
            if on_invalid is not None:
                on_invalid(side, "non-finite controller axis value")
            out.update(zero_side_values(side))
            continue
        if abs(sx) > 1.001 or abs(sy) > 1.001 or trig < -0.001 or trig > 1.001 or grip < -0.001 or grip > 1.001:
            if on_invalid is not None:
                on_invalid(side, "controller axis value out of range")
            out.update(zero_side_values(side))
            continue
        out[f"{side}_x"] = max(-1.0, min(1.0, sx))
        out[f"{side}_y"] = max(-1.0, min(1.0, sy))
        out[f"{side}_trigger"] = max(0.0, min(1.0, trig))
        out[f"{side}_grip"] = max(0.0, min(1.0, grip))
        out[f"{side}_first_button_pressed"] = bool(c.primary_button)
        out[f"{side}_second_button_pressed"] = bool(c.secondary_button)
        out[f"{side}_first_button_touched"] = bool(c.primary_touch)
        out[f"{side}_second_button_touched"] = bool(c.secondary_touch)
    return out


def convert(msg: proto.VRData, received: int, on_invalid: Optional[Callable[[str, str], None]] = None):
    """将已解包的 VRData.rigid_frame + controller 翻译为机器人坐标系 ROS VrRigidTeleopFrame。"""
    import rospy
    from kuavo_msgs.msg import JoySticks
    from wheel_arm_abs_vel.msg import VrRigidTeleopFrame

    frame = msg.rigid_frame
    if (
        not msg.HasField("rigid_frame")
        or msg.HasField("full_body")
        or msg.HasField("upper_body")
        or frame.pose_space != 1
        or frame.pose_time_domain not in (1, 2)
        or min(frame.pose_time_ns, frame.send_time_ns) <= 0
        or not math.isfinite(frame.nominal_rate_hz)
        or frame.nominal_rate_hz <= 0
    ):
        raise ValueError("invalid PICO rigid payload, clock or pose space")

    out = VrRigidTeleopFrame()
    out.header.frame_id = "vr_tracking_robot_axes"
    out.header.stamp = rospy.Time.now()
    out.receive_time_ns = received
    for name in (
        "pose_time_ns",
        "send_time_ns",
        "pose_time_domain",
        "frame_seq",
        "tracking_epoch",
        "nominal_rate_hz",
    ):
        setattr(out, name, getattr(frame, name))

    controllers = msg.controller.controllers if msg.HasField("controller") else None
    warn_cb = on_invalid or (
        lambda side, reason: rospy.logwarn_throttle(2.0, "PICO %s controller input released: %s", side, reason)
    )
    out.buttons = JoySticks(**controller_values(controllers, frame=frame, on_invalid=warn_cb))

    for i, state in enumerate((frame.left_controller, frame.right_controller, frame.hmd)):
        out.pose_valid[i] = bool(state.pose_valid)
        out.twist_valid[i] = bool(state.velocity_valid)
        if state.pose_valid:
            p, dest = state.pose, out.pose[i]
            qx, qy, qz, qw = float(p.rot_qx), float(p.rot_qy), float(p.rot_qz), float(p.rot_qw)
            px, py, pz = float(p.pos_x), float(p.pos_y), float(p.pos_z)
            if (
                not all(math.isfinite(v) and abs(v) <= 2.0 for v in (qx, qy, qz, qw))
                or not all(math.isfinite(v) for v in (px, py, pz))
            ):
                raise ValueError("invalid PICO pose")
            norm = qx * qx + qy * qy + qz * qz + qw * qw
            if not abs(norm - 1.0) < 1e-4:
                raise ValueError("invalid PICO pose quaternion norm")
            k = 1.0 / math.sqrt(norm)
            dest.position.x, dest.position.y, dest.position.z = -pz, -px, py
            q = dest.orientation
            q.x, q.y, q.z, q.w = -qz * k, -qx * k, qy * k, qw * k
        if state.velocity_valid:
            lv = state.linear_velocity
            av = state.angular_velocity
            vals = (float(lv.x), float(lv.y), float(lv.z), float(av.x), float(av.y), float(av.z))
            if not all(math.isfinite(v) for v in vals):
                if not state.pose_valid:
                    # 失追侧的异常速度只降级本侧 twist_valid，不丢弃整帧
                    out.twist_valid[i] = False
                else:
                    raise ValueError("invalid PICO twist")
            else:
                out.twist[i].linear.x, out.twist[i].linear.y, out.twist[i].linear.z = -vals[2], -vals[0], vals[1]
                out.twist[i].angular.x, out.twist[i].angular.y, out.twist[i].angular.z = -vals[5], -vals[3], vals[4]
    return out
