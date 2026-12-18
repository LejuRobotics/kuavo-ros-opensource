"""PICO PDT1 rigid controller datagram and button decoder."""
import struct
import numpy as np

from . import body_tracking_extended_pb2 as proto

HEADER = struct.Struct("!4sHHHHI16sQQQQIIQ")


def decode_datagram(raw):
    """Return protobuf and optional capture identity; reject truncated/unknown framing."""
    capture = None
    if raw.startswith(b"PDT1"):
        if len(raw) < HEADER.size:
            raise ValueError("truncated Pico header")
        h = HEADER.unpack(raw[:HEADER.size])
        if h[1] != HEADER.size or h[2] != 1 or h[3] != 1:
            raise ValueError("unsupported Pico transport header/type")
        if h[12] != len(raw) - HEADER.size:
            raise ValueError("Pico payload size mismatch")
        capture = (h[6], h[9])
        raw = raw[HEADER.size:]
    msg = proto.VRData()
    msg.ParseFromString(raw)
    if msg.HasField("rigid_frame"):
        return msg, msg.rigid_frame.pose_time_ns, capture
    stamp = msg.header.timestamp
    if stamp.seconds <= 0 or not 0 <= stamp.nanos < 1000000000:
        raise ValueError("missing/invalid sender timestamp")
    return msg, stamp.seconds * 1000000000 + stamp.nanos, capture


def controller_values(controllers):
    out = {}
    for side in ("left", "right"):
        if not controllers.HasField(side):
            raise ValueError("missing controller side")
        c = getattr(controllers, side)
        if len(c.thumbstick) != 2:
            raise ValueError("controller thumbstick must have two axes")
        values = list(c.thumbstick) + [c.trigger_value, c.grip_value]
        if not np.isfinite(values).all():
            raise ValueError("invalid controller values")
        if any(abs(x) > 1.001 for x in values[:2]) or any(x < 0 or x > 1.001 for x in values[2:]):
            raise ValueError("controller value out of range")
        for key, value in zip(("x", "y", "trigger", "grip"), values):
            out[side + "_" + key] = float(value)
        out[side + "_first_button_pressed"] = c.primary_button
        out[side + "_second_button_pressed"] = c.secondary_button
        out[side + "_first_button_touched"] = bool(getattr(c, "primary_touched", False))
        out[side + "_second_button_touched"] = bool(getattr(c, "secondary_touched", False))
    return out
