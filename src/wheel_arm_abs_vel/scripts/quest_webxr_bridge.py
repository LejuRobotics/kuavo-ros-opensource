#!/usr/bin/env python3
"""Quest 3 / Quest 3S WebXR rigid-body server and UDP 10019 Protobuf bridge.

Serves the vanilla WebXR client over HTTP (for USB `adb reverse` localhost) or
HTTPS (for Wi-Fi/LAN), receives 228-byte binary frames over WebSocket with
TCP_NODELAY, validates every field at the boundary, and forwards exact
`LejuHandPoseEvent.rigid_frame` packets over UDP to `quest_rigid_monitor_node`.
"""
import argparse
import asyncio
import base64
import csv
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import socket
import ssl
import struct
import subprocess
import sys
import time
import uuid

FRAME_STRUCT = struct.Struct("<4sBBHQQQIf39f8f")
FRAME_BYTES = FRAME_STRUCT.size  # 228 bytes
MAGIC = b"KWXR"
VERSION = 1
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

WEBXR_DIR = Path(__file__).resolve().parent / "quest_webxr"
STATIC_FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/quest_webxr.js": ("quest_webxr.js", "application/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}

CSV_DEVICES = ("hmd", "left", "right")
CSV_META = (
    "schema_version", "stream_id", "frame_seq", "unity_frame", "sync_generation",
    "pose_time_ns", "query_start_ns", "query_end_ns", "xr_time", "tracking_epoch",
    "reference_space", "session_state", "nominal_rate_hz", "scenario", "last_change_time_xr",
)
CSV_FIELDS = (
    "result", "location_flags", "velocity_flags", "active",
    "px", "py", "pz", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz",
)
CSV_HEADER = list(CSV_META) + [f"{d}_{k}" for d in CSV_DEVICES for k in CSV_FIELDS]


@dataclass(frozen=True)
class DeviceSample:
    pose_valid: bool
    vel_valid: bool
    p: tuple
    q: tuple
    v: tuple
    w: tuple


@dataclass(frozen=True)
class JoystickSample:
    x: float
    y: float
    trigger: float
    grip: float
    first_pressed: bool
    second_pressed: bool
    first_touched: bool
    second_touched: bool


@dataclass(frozen=True)
class WebXRFrame:
    frame_seq: int
    pose_time_ns: int
    send_time_ns: int
    tracking_epoch: int
    nominal_rate_hz: float
    hmd: DeviceSample
    left: DeviceSample
    right: DeviceSample
    left_joy: JoystickSample
    right_joy: JoystickSample


def _all_finite(values) -> bool:
    return all(math.isfinite(v) for v in values)


def unpack_frame(payload: bytes) -> WebXRFrame:
    """Decode and strictly validate a 228-byte Quest WebXR binary frame."""
    if len(payload) != FRAME_BYTES:
        raise ValueError(f"expected {FRAME_BYTES}-byte KWXR frame, got {len(payload)}")
    unpacked = FRAME_STRUCT.unpack(payload)
    magic, version, flags, btn_bits, seq, pose_ns, send_ns, epoch, rate = unpacked[:9]
    if magic != MAGIC or version != VERSION:
        raise ValueError(f"unsupported KWXR header magic={magic!r} version={version}")
    if seq <= 0 or pose_ns <= 0 or send_ns <= 0 or not math.isfinite(rate) or rate <= 0.0:
        raise ValueError("invalid KWXR sequence, timestamp or nominal_rate_hz")

    floats = unpacked[9:]
    devices = []
    for idx in range(3):
        base = idx * 13
        pose_valid = bool(flags & (1 << (idx * 2)))
        vel_valid = bool(flags & (1 << (idx * 2 + 1)))
        p = floats[base:base + 3]
        q = floats[base + 3:base + 7]
        v = floats[base + 7:base + 10]
        w = floats[base + 10:base + 13]
        if pose_valid:
            if not (_all_finite(p) and _all_finite(q)):
                raise ValueError(f"non-finite pose on device {idx}")
            norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]
            if abs(norm2 - 1.0) >= 1e-4:
                raise ValueError(f"non-unit quaternion on device {idx}: norm2={norm2}")
        if vel_valid and not (_all_finite(v) and _all_finite(w)):
            raise ValueError(f"non-finite velocity on device {idx}")
        devices.append(DeviceSample(pose_valid, vel_valid, p, q, v, w))

    joy_floats = floats[39:47]
    if not _all_finite(joy_floats):
        raise ValueError("non-finite joystick axis or trigger")

    left_joy = JoystickSample(
        x=joy_floats[0], y=joy_floats[1], trigger=joy_floats[2], grip=joy_floats[3],
        first_pressed=bool(btn_bits & (1 << 0)),
        second_pressed=bool(btn_bits & (1 << 1)),
        first_touched=bool(btn_bits & (1 << 2)),
        second_touched=bool(btn_bits & (1 << 3)),
    )
    right_joy = JoystickSample(
        x=joy_floats[4], y=joy_floats[5], trigger=joy_floats[6], grip=joy_floats[7],
        first_pressed=bool(btn_bits & (1 << 4)),
        second_pressed=bool(btn_bits & (1 << 5)),
        first_touched=bool(btn_bits & (1 << 6)),
        second_touched=bool(btn_bits & (1 << 7)),
    )
    return WebXRFrame(
        frame_seq=seq,
        pose_time_ns=pose_ns,
        send_time_ns=send_ns,
        tracking_epoch=epoch,
        nominal_rate_hz=rate,
        hmd=devices[0],
        left=devices[1],
        right=devices[2],
        left_joy=left_joy,
        right_joy=right_joy,
    )


def _pb_varint(value: int) -> bytes:
    if value < 0:
        value &= (1 << 64) - 1
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            return bytes(out)


def _pb_tag(field_number: int, wire_type: int) -> bytes:
    return _pb_varint((field_number << 3) | wire_type)


def _pb_uint(field_number: int, value: int) -> bytes:
    return _pb_tag(field_number, 0) + _pb_varint(value) if value else b""


def _pb_bool(field_number: int, value: bool) -> bytes:
    return _pb_tag(field_number, 0) + b"\x01" if value else b""


def _pb_float(field_number: int, value: float) -> bytes:
    return _pb_tag(field_number, 5) + struct.pack("<f", value) if value != 0.0 else b""


def _pb_bytes(field_number: int, payload: bytes, force: bool = False) -> bytes:
    if not payload and not force:
        return b""
    return _pb_tag(field_number, 2) + _pb_varint(len(payload)) + payload


def _pb_vec3(v) -> bytes:
    return _pb_float(1, v[0]) + _pb_float(2, v[1]) + _pb_float(3, v[2])


def _pb_quat(q) -> bytes:
    return _pb_float(1, q[0]) + _pb_float(2, q[1]) + _pb_float(3, q[2]) + _pb_float(4, q[3])


def _pb_device(dev: DeviceSample) -> bytes:
    chunks = []
    if dev.pose_valid:
        pose = _pb_bytes(1, _pb_vec3(dev.p), force=True) + _pb_bytes(2, _pb_quat(dev.q), force=True)
        chunks.append(_pb_bytes(1, pose, force=True))
    if dev.vel_valid:
        chunks.append(_pb_bytes(2, _pb_vec3(dev.v), force=True))
        chunks.append(_pb_bytes(3, _pb_vec3(dev.w), force=True))
    chunks.append(_pb_bool(4, dev.pose_valid))
    chunks.append(_pb_bool(5, dev.vel_valid))
    return b"".join(chunks)


def _pb_joystick(joy: JoystickSample) -> bytes:
    return b"".join((
        _pb_float(1, joy.x),
        _pb_float(2, joy.y),
        _pb_float(3, joy.trigger),
        _pb_float(4, joy.grip),
        _pb_bool(5, joy.first_pressed),
        _pb_bool(6, joy.second_pressed),
        _pb_bool(7, joy.first_touched),
        _pb_bool(8, joy.second_touched),
    ))


def encode_hand_pose_event(frame: WebXRFrame) -> bytes:
    """Serialize a V1.2 `protos.LejuHandPoseEvent` directly in standard Proto3 wire format.

    Field numbers match `noitom_hi5_hand_udp_python/protos/hand_pose.proto`:
      LejuHandPoseEvent: left_joystick=5, right_joystick=6, rigid_frame=10
      RigidTeleopFrame:  pose_time_ns=1, send_time_ns=2, pose_time_domain=3 (1=PREDICTED_DISPLAY),
                         frame_seq=4, tracking_epoch=5, pose_space=6 (1=GRIP),
                         nominal_rate_hz=7, hmd=8, left_controller=9, right_controller=10
    """
    rigid = b"".join((
        _pb_uint(1, frame.pose_time_ns),
        _pb_uint(2, frame.send_time_ns),
        _pb_uint(3, 1),  # POSE_TIME_PREDICTED_DISPLAY
        _pb_uint(4, frame.frame_seq),
        _pb_uint(5, frame.tracking_epoch),
        _pb_uint(6, 1),  # CONTROLLER_POSE_GRIP
        _pb_float(7, frame.nominal_rate_hz),
        _pb_bytes(8, _pb_device(frame.hmd), force=True),
        _pb_bytes(9, _pb_device(frame.left), force=True),
        _pb_bytes(10, _pb_device(frame.right), force=True),
    ))
    return b"".join((
        _pb_bytes(5, _pb_joystick(frame.left_joy), force=True),
        _pb_bytes(6, _pb_joystick(frame.right_joy), force=True),
        _pb_bytes(10, rigid, force=True),
    ))


class NativeCsvRecorder:
    """Records WebXR frames into the exact 66-column Quest native v1 CSV schema."""

    def __init__(self, path: Path, scenario: str = "webxr"):
        self.path = Path(path)
        self.scenario = scenario
        self.stream_id = uuid.uuid4().hex
        self.last_seq = 0
        self.last_pose_ns = 0
        self.last_epoch = 0
        self.last_change_xr = 0
        self.count = 0
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fp)
        self._writer.writerow(CSV_HEADER)

    def write(self, frame: WebXRFrame):
        if self.count > 0 and (
            frame.frame_seq <= self.last_seq
            or frame.pose_time_ns <= self.last_pose_ns
            or frame.tracking_epoch < self.last_epoch
        ):
            raise ValueError("CSV recording interrupted by non-monotonic WebXR stream reset")
        if self.count > 0 and frame.tracking_epoch > self.last_epoch:
            self.last_change_xr = frame.pose_time_ns
        row = [
            1,
            self.stream_id,
            frame.frame_seq,
            frame.frame_seq,
            frame.frame_seq,
            frame.pose_time_ns,
            frame.pose_time_ns,
            frame.send_time_ns,
            frame.pose_time_ns,
            frame.tracking_epoch,
            "LOCAL_FLOOR",
            5,
            f"{frame.nominal_rate_hz:.6g}",
            self.scenario,
            self.last_change_xr,
        ]
        for dev in (frame.hmd, frame.left, frame.right):
            active = 1 if dev.pose_valid else 0
            loc_flags = 15 if dev.pose_valid else 0
            vel_flags = 3 if dev.vel_valid else 0
            row.extend([0, loc_flags, vel_flags, active])
            row.extend(dev.p if dev.pose_valid else (0.0, 0.0, 0.0))
            row.extend(dev.q if dev.pose_valid else (0.0, 0.0, 0.0, 1.0))
            row.extend(dev.v if dev.vel_valid else (0.0, 0.0, 0.0))
            row.extend(dev.w if dev.vel_valid else (0.0, 0.0, 0.0))
        self._writer.writerow(row)
        self.last_seq = frame.frame_seq
        self.last_pose_ns = frame.pose_time_ns
        self.last_epoch = frame.tracking_epoch
        self.count += 1

    def close(self):
        if self._fp and not self._fp.closed:
            self._fp.flush()
            self._fp.close()


class UdpQuestProtocol(asyncio.DatagramProtocol):
    """UDP 10019 endpoint responding to `quest_rigid_monitor_node` 'hi' handshakes."""

    def __init__(self, target_peer=None):
        self.transport = None
        self.peers = set()
        if target_peer is not None:
            self.peers.add(target_peer)

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data: bytes, addr):
        if data == b"hi":
            if addr not in self.peers:
                print(f"[quest_webxr_bridge] UDP peer connected: {addr[0]}:{addr[1]}", flush=True)
            self.peers.add(addr)
            if self.transport is not None:
                self.transport.sendto(b"hi", addr)

    def send_payload(self, payload: bytes):
        if self.transport is None:
            return
        for addr in list(self.peers):
            try:
                self.transport.sendto(payload, addr)
            except OSError:
                self.peers.discard(addr)


def ensure_self_signed_cert(cert_dir: Path):
    """Create a self-signed TLS cert via openssl for LAN HTTPS/WSS WebXR access."""
    cert_path = cert_dir / "cert.pem"
    key_path = cert_dir / "key.pem"
    if cert_path.is_file() and key_path.is_file():
        return cert_path, key_path
    cert_dir.mkdir(parents=True, exist_ok=True)
    cmd = [
        "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
        "-keyout", str(key_path), "-out", str(cert_path),
        "-days", "365", "-subj", "/CN=kuavo-quest-webxr",
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    return cert_path, key_path


def _ws_encode_frame(opcode: int, payload: bytes = b"") -> bytes:
    header = bytearray([0x80 | (opcode & 0x0F)])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < 65536:
        header.append(126)
        header.extend(struct.pack("!H", n))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", n))
    return bytes(header) + payload


async def _ws_read_message(reader: asyncio.StreamReader):
    """Read one complete RFC 6455 message (handling fragmentation and masking)."""
    chunks = []
    msg_opcode = None
    while True:
        hdr = await reader.readexactly(2)
        b0, b1 = hdr[0], hdr[1]
        fin = bool(b0 & 0x80)
        opcode = b0 & 0x0F
        masked = bool(b1 & 0x80)
        length = b1 & 0x7F
        if length == 126:
            length = struct.unpack("!H", await reader.readexactly(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", await reader.readexactly(8))[0]
        if length > 1048576:
            raise ValueError("WebSocket frame too large")
        mask = await reader.readexactly(4) if masked else None
        raw = await reader.readexactly(length) if length else b""
        if mask is not None and raw:
            data = bytes(b ^ mask[i & 3] for i, b in enumerate(raw))
        else:
            data = raw
        if opcode >= 0x8:  # control frame (close / ping / pong)
            return opcode, data
        if opcode != 0:
            msg_opcode = opcode
        chunks.append(data)
        if fin:
            return msg_opcode, b"".join(chunks)


class QuestWebXRServer:
    def __init__(self, host: str, port: int, udp_bind: str, udp_port: int,
                 use_udp: bool = True, ssl_context=None,
                 record_csv: Path = None, scenario: str = "webxr",
                 adb_reverse: bool = False):
        self.host = host
        self.port = port
        self.udp_bind = udp_bind
        self.udp_port = udp_port
        self.use_udp = use_udp
        self.ssl_context = ssl_context
        self.record_csv_path = record_csv
        self.scenario = scenario
        self.adb_reverse = adb_reverse

        self.udp_transport = None
        self.udp_protocol = None
        self.tcp_server = None
        self.recorder = NativeCsvRecorder(record_csv, scenario) if record_csv else None

        self.frames_ok = 0
        self.frames_rejected = 0
        self.active_clients = 0
        self._adb_task = None
        self._stop_event = asyncio.Event()

    async def start(self):
        loop = asyncio.get_running_loop()
        if self.use_udp:
            self.udp_transport, self.udp_protocol = await loop.create_datagram_endpoint(
                UdpQuestProtocol, local_addr=(self.udp_bind, self.udp_port),
            )
            self.udp_port = self.udp_transport.get_extra_info("sockname")[1]

        self.tcp_server = await asyncio.start_server(
            self._handle_client, self.host, self.port, ssl=self.ssl_context,
        )
        self.port = self.tcp_server.sockets[0].getsockname()[1]

        if self.adb_reverse:
            self._adb_task = asyncio.create_task(self._adb_loop())

        scheme = "https" if self.ssl_context else "http"
        print(
            f"[quest_webxr_bridge] Serving {scheme}://{self.host}:{self.port} "
            f"(Quest USB URL: {scheme}://127.0.0.1:{self.port}) -> "
            f"{f'UDP {self.udp_bind}:{self.udp_port}' if self.use_udp else 'UDP disabled'}",
            flush=True,
        )

    async def stop(self):
        self._stop_event.set()
        if self._adb_task is not None:
            self._adb_task.cancel()
            try:
                await self._adb_task
            except asyncio.CancelledError:
                pass
        if self.tcp_server is not None:
            self.tcp_server.close()
            await self.tcp_server.wait_closed()
        if self.udp_transport is not None:
            self.udp_transport.close()
        if self.recorder is not None:
            self.recorder.close()

    async def _adb_loop(self):
        adb = shutil.which("adb")
        if not adb:
            print("[quest_webxr_bridge] adb not found on PATH; USB reverse disabled (LAN/Wi-Fi still active).", flush=True)
            return
        forwarded = False
        while not self._stop_event.is_set():
            if self.active_clients == 0:
                proc = await asyncio.create_subprocess_exec(
                    adb, "reverse", f"tcp:{self.port}", f"tcp:{self.port}",
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
                )
                await proc.communicate()
                if proc.returncode == 0 and not forwarded:
                    print(f"[quest_webxr_bridge] USB adb reverse active: tcp:{self.port} -> tcp:{self.port}", flush=True)
                    forwarded = True
                elif proc.returncode != 0 and forwarded:
                    print("[quest_webxr_bridge] USB Quest disconnected; waiting for adb device...", flush=True)
                    forwarded = False
            try:
                await asyncio.wait_for(self._stop_event.wait(), timeout=2.0)
            except asyncio.TimeoutError:
                pass

    async def _send_http(self, writer, status: str, content_type: str, body: bytes):
        headers = (
            f"HTTP/1.1 {status}\r\n"
            f"Content-Type: {content_type}\r\n"
            f"Content-Length: {len(body)}\r\n"
            "Cache-Control: no-store, no-cache, must-revalidate, max-age=0\r\n"
            "Connection: close\r\n\r\n"
        ).encode("ascii")
        writer.write(headers + body)
        await writer.drain()

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        sock = writer.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
        try:
            raw_req = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
        except Exception:
            writer.close()
            return

        lines = raw_req.decode("iso-8859-1", errors="replace").split("\r\n")
        if not lines or len(lines[0].split(" ")) < 2:
            writer.close()
            return
        method, raw_path = lines[0].split(" ")[:2]
        path = raw_path.split("?", 1)[0]
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        if path == "/ws" and headers.get("upgrade", "").lower() == "websocket":
            key = headers.get("sec-websocket-key")
            if not key:
                await self._send_http(writer, "400 Bad Request", "text/plain", b"Missing Sec-WebSocket-Key")
                writer.close()
                return
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
            ).encode("ascii")
            writer.write(resp)
            await writer.drain()
            await self._handle_ws(reader, writer)
            return

        if method != "GET":
            await self._send_http(writer, "405 Method Not Allowed", "text/plain", b"GET only")
            writer.close()
            return

        if path == "/healthz":
            body = json.dumps({
                "ok": True,
                "frames_ok": self.frames_ok,
                "frames_rejected": self.frames_rejected,
                "active_clients": self.active_clients,
                "udp_peers": len(self.udp_protocol.peers) if self.udp_protocol else 0,
            }).encode("utf-8")
            await self._send_http(writer, "200 OK", "application/json", body)
            writer.close()
            return

        entry = STATIC_FILES.get(path)
        if entry is None:
            await self._send_http(writer, "404 Not Found", "text/plain", b"Not Found")
            writer.close()
            return
        filename, content_type = entry
        file_path = WEBXR_DIR / filename
        if not file_path.is_file():
            await self._send_http(writer, "404 Not Found", "text/plain", b"Missing static asset")
            writer.close()
            return
        await self._send_http(writer, "200 OK", content_type, file_path.read_bytes())
        writer.close()

    async def _handle_ws(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        peer = writer.get_extra_info("peername")
        self.active_clients += 1
        print(f"[quest_webxr_bridge] Quest WebXR client connected: {peer}", flush=True)
        try:
            while not self._stop_event.is_set():
                opcode, payload = await _ws_read_message(reader)
                if opcode == 0x8:  # close
                    writer.write(_ws_encode_frame(0x8, b""))
                    await writer.drain()
                    break
                if opcode == 0x9:  # ping
                    writer.write(_ws_encode_frame(0xA, payload))
                    await writer.drain()
                    continue
                if opcode == 0xA:  # pong
                    continue
                if opcode != 0x2:  # binary only for rigid frames
                    self.frames_rejected += 1
                    continue
                try:
                    frame = unpack_frame(payload)
                    if self.use_udp:
                        self.udp_protocol.send_payload(encode_hand_pose_event(frame))
                    if self.recorder is not None:
                        self.recorder.write(frame)
                    self.frames_ok += 1
                except ValueError as exc:
                    self.frames_rejected += 1
                    if self.frames_rejected <= 5 or self.frames_rejected % 120 == 0:
                        print(f"[quest_webxr_bridge] Rejected frame ({self.frames_rejected}): {exc}", flush=True)
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            self.active_clients -= 1
            print(f"[quest_webxr_bridge] Quest WebXR client disconnected: {peer}", flush=True)
            writer.close()


def parse_args(argv):
    # Strip ROS launch remapping args (e.g. __name:=..., __log:=...).
    cleaned = [a for a in argv if ":=" not in a]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="HTTP/WebSocket bind address")
    parser.add_argument("--port", type=int, default=8443, help="HTTP/WebSocket TCP port")
    parser.add_argument("--udp-bind", default="127.0.0.1", help="UDP bind address for quest_rigid_monitor_node")
    parser.add_argument("--udp-port", type=int, default=10019, help="UDP port (default 10019)")
    parser.add_argument("--no-udp", action="store_true", help="Disable UDP Protobuf output (capture-only mode)")
    parser.add_argument("--https", action="store_true", help="Serve HTTPS/WSS (needed for LAN Wi-Fi; unnecessary for USB localhost)")
    parser.add_argument("--cert", type=Path, default=None, help="TLS certificate PEM path")
    parser.add_argument("--key", type=Path, default=None, help="TLS private key PEM path")
    parser.add_argument("--no-adb", action="store_true", help="Disable automatic `adb reverse tcp:<port> tcp:<port>`")
    parser.add_argument("--record-csv", type=Path, default=None, help="Optional path to record 66-column Quest native v1 CSV")
    parser.add_argument("--scenario", default="webxr", help="Scenario tag written to CSV")
    return parser.parse_args(cleaned)


async def _run_cli(args):
    ssl_ctx = None
    if args.https or args.cert or args.key:
        if bool(args.cert) != bool(args.key):
            raise ValueError("--cert and --key must both be specified")
        if args.cert:
            cert_path, key_path = args.cert, args.key
        else:
            cert_dir = Path.home() / ".ros" / "kuavo_webxr_certs"
            cert_path, key_path = ensure_self_signed_cert(cert_dir)
        ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ssl_ctx.load_cert_chain(str(cert_path), str(key_path))

    server = QuestWebXRServer(
        host=args.host,
        port=args.port,
        udp_bind=args.udp_bind,
        udp_port=args.udp_port,
        use_udp=not args.no_udp,
        ssl_context=ssl_ctx,
        record_csv=args.record_csv,
        scenario=args.scenario,
        adb_reverse=not args.no_adb,
    )
    await server.start()
    try:
        while True:
            await asyncio.sleep(3600)
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        await server.stop()


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        asyncio.run(_run_cli(args))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
