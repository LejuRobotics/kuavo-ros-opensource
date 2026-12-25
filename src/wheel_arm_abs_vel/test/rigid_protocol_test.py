#!/usr/bin/env python3
"""Check the PICO v248 wire schema, PDT1 1/4 envelope, fail-closed side gate and axis/clock contract."""
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import rospy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from pico_input import body_tracking_extended_pb2 as proto, rigid
from pico_input.adapter import MSG_VRDATA, STREAM_CONTROL, STREAM_RIGID, decode_datagram, pack_pdt1

packet = subprocess.check_output([sys.argv[1]])
msg = proto.VRData.FromString(packet)
assert msg.HasField("rigid_frame"), "rigid_frame field 10 missing"
f = msg.rigid_frame
pdt = pack_pdt1(
    message_type=MSG_VRDATA,
    stream=STREAM_RIGID,
    session_uuid=b"0" * 16,
    payload=packet,
    packet_sequence=1,
    stream_sequence=1,
    capture_monotonic_ns=13,
    send_monotonic_ns=13,
)

# 1. Bare protobuf and wrong stream must be rejected in v248.
for bad_raw in (
    packet,
    pack_pdt1(MSG_VRDATA, STREAM_CONTROL, b"0" * 16, packet, packet_sequence=1, stream_sequence=1),
):
    try:
        decode_datagram(bad_raw)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted bare or non-stream-4 datagram")

# 2. Valid PDT1 1/4: left pose_valid=False must release left buttons; right valid passes with primary_touch.
with patch.object(rospy.Time, "now", return_value=rospy.Time(1)):
    decoded, _, _ = decode_datagram(pdt)
    result = rigid.convert(decoded, 8888)
    assert list(result.pose_valid) == [False, True, True]
    assert list(result.twist_valid) == [True, True, False]
    assert (result.pose_time_ns, result.send_time_ns, result.receive_time_ns) == (1234567, 987654, 8888)
    assert result.pose[1].position.x == 0.5 and result.twist[1].angular.y == 0.2
    assert result.frame_seq == 13 and result.tracking_epoch == 3
    assert result.buttons.left_first_button_pressed is False
    assert result.buttons.left_trigger == 0.0 and result.buttons.left_x == 0.0
    assert result.buttons.right_first_button_touched is True
    assert abs(result.buttons.right_trigger - 0.4) < 1e-6
    assert abs(result.buttons.right_x - 0.25) < 1e-6

    f.pose_time_domain = proto.POSE_TIME_DOMAIN_UNKNOWN
    try:
        rigid.convert(msg, 8888)
    except ValueError:
        pass
    else:
        raise AssertionError("accepted unknown source clock")

print("PASS rigid PICO v248 PDT1 1/4, fail-closed side gate, independent poses/twists, robot axes and three clocks")
