#!/usr/bin/env python3
"""Unit and loopback WebSocket -> UDP Protobuf + CSV integration tests for Quest WebXR bridge."""
import asyncio
import base64
import json
import math
import os
from pathlib import Path
import socket
import ssl
import struct
import sys
import tempfile
import unittest

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))

import quest_webxr_bridge as bridge  # noqa: E402
import rigid_native_csv  # noqa: E402


def make_binary_frame(
    seq=1,
    pose_ns=1_000_000_000,
    send_ns=1_000_100_000,
    epoch=1,
    rate=120.0,
    flags=0b111111,
    btn_bits=0,
    hmd=(0.0, 1.7, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0, -0.2, 0.0, 0.5, 0.0),
    left=(-0.25, 1.1, -0.35, 0.0, 0.0, 0.0, 1.0, 0.2, 0.3, -0.4, 1.0, -0.5, 0.25),
    right=(0.25, 1.1, -0.35, 0.0, 0.0, 0.0, 1.0, -0.2, 0.1, -0.3, -0.8, 0.4, -0.6),
    joys=(0.2, 0.9, 0.75, 0.25, -0.3, -0.85, 0.80, 0.40),
):
    return bridge.FRAME_STRUCT.pack(
        bridge.MAGIC,
        bridge.VERSION,
        flags,
        btn_bits,
        seq,
        pose_ns,
        send_ns,
        epoch,
        rate,
        *hmd,
        *left,
        *right,
        *joys,
    )


def ws_client_masked_frame(opcode: int, payload: bytes, mask=b"\x37\xfa\x21\x3d") -> bytes:
    header = bytearray([0x80 | (opcode & 0x0F)])
    n = len(payload)
    if n < 126:
        header.append(0x80 | n)
    elif n < 65536:
        header.append(0x80 | 126)
        header.extend(struct.pack("!H", n))
    else:
        header.append(0x80 | 127)
        header.extend(struct.pack("!Q", n))
    header.extend(mask)
    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    return bytes(header) + masked


async def http_get(host: str, port: int, path: str, ssl_ctx=None):
    reader, writer = await asyncio.open_connection(host, port, ssl=ssl_ctx)
    req = f"GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n".encode("ascii")
    writer.write(req)
    await writer.drain()
    raw = await reader.read()
    writer.close()
    await writer.wait_closed()
    head, body = raw.split(b"\r\n\r\n", 1)
    status = head.split(b"\r\n", 1)[0].decode("ascii")
    return status, body


async def ws_connect(host: str, port: int, ssl_ctx=None):
    reader, writer = await asyncio.open_connection(host, port, ssl=ssl_ctx)
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    req = (
        f"GET /ws HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
    ).encode("ascii")
    writer.write(req)
    await writer.drain()
    resp = await reader.readuntil(b"\r\n\r\n")
    assert b"101 Switching Protocols" in resp, resp
    return reader, writer


class QuestWebXRBridgeTest(unittest.TestCase):
    def test_unpack_valid_and_boundary_rejections(self):
        raw = make_binary_frame(btn_bits=0b10100101)
        self.assertEqual(len(raw), 228)
        f = bridge.unpack_frame(raw)
        self.assertEqual(f.frame_seq, 1)
        self.assertEqual(f.tracking_epoch, 1)
        self.assertAlmostEqual(f.nominal_rate_hz, 120.0, places=4)
        self.assertTrue(f.hmd.pose_valid and f.left.vel_valid and f.right.pose_valid)
        self.assertTrue(f.left_joy.first_pressed and not f.left_joy.second_pressed)
        self.assertTrue(f.left_joy.first_touched and not f.left_joy.second_touched)
        self.assertTrue(not f.right_joy.first_pressed and f.right_joy.second_pressed)
        self.assertTrue(not f.right_joy.first_touched and f.right_joy.second_touched)
        self.assertAlmostEqual(f.right_joy.y, -0.85, places=5)

        # Bad length / magic / non-unit quaternion / NaN velocity / zero timestamp
        with self.assertRaises(ValueError):
            bridge.unpack_frame(b"short")
        with self.assertRaises(ValueError):
            bridge.unpack_frame(b"BAD!" + raw[4:])
        with self.assertRaises(ValueError):
            bridge.unpack_frame(make_binary_frame(hmd=(0, 1.7, 0, 0, 0, 0, 0.5, 0, 0, 0, 0, 0, 0)))
        with self.assertRaises(ValueError):
            bridge.unpack_frame(make_binary_frame(left=(0, 1, 0, 0, 0, 0, 1, math.nan, 0, 0, 0, 0, 0)))
        with self.assertRaises(ValueError):
            bridge.unpack_frame(make_binary_frame(pose_ns=0))
        with self.assertRaises(ValueError):
            bridge.unpack_frame(make_binary_frame(joys=(math.nan, 0, 0, 0, 0, 0, 0, 0)))

    def test_end_to_end_http_ws_udp_protobuf_and_csv(self):
        async def scenario():
            with tempfile.TemporaryDirectory() as tmp:
                csv_path = Path(tmp) / "webxr_capture.csv"
                server = bridge.QuestWebXRServer(
                    host="127.0.0.1",
                    port=0,
                    udp_bind="127.0.0.1",
                    udp_port=0,
                    use_udp=True,
                    record_csv=csv_path,
                    adb_reverse=False,
                )
                await server.start()
                try:
                    # 1. Static HTTP files + healthz + 404
                    st_root, body_root = await http_get("127.0.0.1", server.port, "/")
                    self.assertIn("200 OK", st_root)
                    self.assertIn(b"quest_webxr.js", body_root)
                    st_js, body_js = await http_get("127.0.0.1", server.port, "/quest_webxr.js")
                    self.assertIn("200 OK", st_js)
                    self.assertIn(b"local-floor", body_js)
                    st_404, _ = await http_get("127.0.0.1", server.port, "/missing")
                    self.assertIn("404 Not Found", st_404)

                    # 2. UDP "hi" handshake matching quest_rigid_monitor_node.cpp
                    loop = asyncio.get_running_loop()
                    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    udp.setblocking(False)
                    udp.connect(("127.0.0.1", server.udp_port))
                    udp.send(b"hi")
                    self.assertEqual(await asyncio.wait_for(loop.sock_recv(udp, 64), timeout=2.0), b"hi")

                    # 3. Real WebSocket client streaming 3 distinct frames + 1 invalid frame + ping
                    reader, writer = await ws_connect("127.0.0.1", server.port)
                    # Ping/Pong check
                    writer.write(ws_client_masked_frame(0x9, b"ping42"))
                    await writer.drain()
                    op, pong = await bridge._ws_read_message(reader)
                    self.assertEqual((op, pong), (0xA, b"ping42"))

                    # Frame 1: normal tracking, HMD without velocity (WebXR XRViewerPose common case)
                    f1 = make_binary_frame(
                        seq=1, pose_ns=10_000_000, send_ns=10_050_000, epoch=1, rate=120.0,
                        flags=0b111101, btn_bits=0b00010001,
                        joys=(0.0, 0.5, 0.8, 0.1, 0.0, -0.9, 0.9, 0.2),
                    )
                    # Frame 2: left controller occluded (pose_valid=False, vel_valid=False), right+HMD valid
                    f2 = make_binary_frame(
                        seq=2, pose_ns=18_333_333, send_ns=18_383_333, epoch=1, rate=120.0,
                        flags=0b110001, btn_bits=0b00100001,
                    )
                    # Frame 3: Recenter (epoch 1 -> 2), all valid
                    f3 = make_binary_frame(
                        seq=3, pose_ns=26_666_666, send_ns=26_716_666, epoch=2, rate=120.0,
                        flags=0b111111, btn_bits=0,
                    )
                    # Bad frame (non-unit quat) must be rejected without crashing stream
                    bad = make_binary_frame(seq=4, pose_ns=35_000_000, send_ns=35_050_000,
                                            right=(0, 1, 0, 0, 0, 0, 2.0, 0, 0, 0, 0, 0, 0))

                    for pkt in (f1, bad, f2, f3):
                        writer.write(ws_client_masked_frame(0x2, pkt))
                    await writer.drain()

                    sys.path.insert(0, str(PKG.parent / "manipulation_nodes/noitom_hi5_hand_udp_python"))
                    from protos.hand_pose_pb2 import LejuHandPoseEvent
                    event_cls = LejuHandPoseEvent
                    events = []
                    for _ in range(3):
                        raw_udp = await asyncio.wait_for(loop.sock_recv(udp, 65535), timeout=2.0)
                        ev = event_cls()
                        ev.ParseFromString(raw_udp)
                        events.append(ev)

                    # Verify protobuf V1.2 contract
                    self.assertFalse(events[0].IsHandTracking)
                    self.assertEqual(len(events[0].poses), 0)
                    self.assertEqual(events[0].rigid_frame.pose_space, event_cls.CONTROLLER_POSE_GRIP)
                    self.assertEqual(events[0].rigid_frame.pose_time_domain, event_cls.POSE_TIME_PREDICTED_DISPLAY)
                    self.assertTrue(events[0].rigid_frame.hmd.pose_valid)
                    self.assertFalse(events[0].rigid_frame.hmd.velocity_valid)
                    self.assertTrue(events[0].rigid_frame.left_controller.velocity_valid)
                    self.assertAlmostEqual(events[0].right_joystick.y, -0.9, places=5)
                    self.assertTrue(events[0].left_joystick.firstButtonPressed)
                    self.assertTrue(events[0].right_joystick.firstButtonPressed)

                    # Frame 2 occlusion isolation
                    self.assertFalse(events[1].rigid_frame.left_controller.pose_valid)
                    self.assertFalse(events[1].rigid_frame.left_controller.velocity_valid)
                    self.assertTrue(events[1].rigid_frame.right_controller.pose_valid)
                    self.assertTrue(events[1].rigid_frame.hmd.pose_valid)
                    self.assertTrue(events[1].right_joystick.secondButtonPressed)

                    # Frame 3 Recenter epoch
                    self.assertEqual(events[2].rigid_frame.tracking_epoch, 2)
                    self.assertEqual(events[2].rigid_frame.frame_seq, 3)

                    # Healthz check
                    st_h, body_h = await http_get("127.0.0.1", server.port, "/healthz")
                    self.assertIn("200 OK", st_h)
                    stats = json.loads(body_h.decode("utf-8"))
                    self.assertEqual(stats["frames_ok"], 3)
                    self.assertEqual(stats["frames_rejected"], 1)

                    writer.write(ws_client_masked_frame(0x8, b""))
                    await writer.drain()
                    writer.close()
                    udp.close()
                finally:
                    await server.stop()

                # 4. Validate recorded 66-column CSV with rigid_native_csv.read_frames()
                frames = rigid_native_csv.read_frames(csv_path)
                self.assertEqual(len(frames), 3)
                self.assertEqual([fr.seq for fr in frames], [1, 2, 3])
                self.assertEqual([fr.epoch for fr in frames], [1, 1, 2])
                self.assertTrue(frames[0].devices["hmd"].pose and not frames[0].devices["hmd"].twist)
                self.assertFalse(frames[1].devices["left"].pose)
                self.assertTrue(frames[2].devices["left"].pose and frames[2].devices["left"].twist)

        asyncio.run(scenario())

    def test_tls_https_wss_mode(self):
        async def scenario():
            with tempfile.TemporaryDirectory() as tmp:
                cert_path, key_path = bridge.ensure_self_signed_cert(Path(tmp))
                srv_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
                srv_ctx.load_cert_chain(str(cert_path), str(key_path))
                cli_ctx = ssl.create_default_context()
                cli_ctx.check_hostname = False
                cli_ctx.verify_mode = ssl.CERT_NONE

                server = bridge.QuestWebXRServer(
                    host="127.0.0.1", port=0, udp_bind="127.0.0.1", udp_port=0,
                    use_udp=False, ssl_context=srv_ctx, adb_reverse=False,
                )
                await server.start()
                try:
                    st, body = await http_get("127.0.0.1", server.port, "/healthz", ssl_ctx=cli_ctx)
                    self.assertIn("200 OK", st)
                    self.assertTrue(json.loads(body.decode("utf-8"))["ok"])
                    reader, writer = await ws_connect("127.0.0.1", server.port, ssl_ctx=cli_ctx)
                    writer.write(ws_client_masked_frame(0x2, make_binary_frame(seq=1)))
                    writer.write(ws_client_masked_frame(0x8, b""))
                    await writer.drain()
                    await asyncio.sleep(0.05)
                    self.assertEqual(server.frames_ok, 1)
                    writer.close()
                finally:
                    await server.stop()

        asyncio.run(scenario())

    def test_parse_args_strips_ros_remappings(self):
        args = bridge.parse_args([
            "--port", "9000", "--https", "--no-adb",
            "__name:=quest_webxr_bridge", "__log:=/tmp/ros.log",
        ])
        self.assertEqual(args.port, 9000)
        self.assertTrue(args.https)
        self.assertTrue(args.no_adb)


if __name__ == "__main__":
    unittest.main()
