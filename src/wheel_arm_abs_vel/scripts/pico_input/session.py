"""PICO v248 纯会话生命周期状态机（IDLE / WAIT_START / ACTIVE）。

职责边界：
- 仅管理会话握手协商、IP 锁、手动 IP START/END、防旧 UUID 复活与 500 ms / 5 s / 10 s 超时；
- 震动/语音与 100 ms 心跳委托给 feedback.FeedbackChannel；
- 收帧进度与时钟对时委托给 diagnostics.PicoDiagnostics；
- 零 ROS 依赖、零 socket I/O，便于确定性单测。
"""

from collections import OrderedDict
from dataclasses import dataclass, field
import secrets
import time
from typing import Callable, List, Optional, Tuple

from google.protobuf.message import DecodeError

from . import body_tracking_extended_pb2 as bte_pb
from . import pico_diagnostics_pb2 as diag_pb
from .adapter import (
    MSG_CLOCK_SYNC_REQUEST,
    MSG_CLOCK_SYNC_RESPONSE,
    MSG_DIAGNOSTIC_RESULT,
    MSG_PICO_SENDER_SUMMARY,
    MSG_RIGID_PROFILE_REQUEST,
    MSG_RIGID_PROFILE_RESPONSE,
    MSG_VRDATA,
    STREAM_BUSINESS,
    STREAM_CONTROL,
    STREAM_RIGID,
    Pdt1Header,
    fill_header_timestamp,
    pack_pdt1,
    unpack_pdt1,
)
from .diagnostics import (
    DIAG_INTERVAL_NS,
    SYNC_FAST_INTERVAL_NS,
    SYNC_STEADY_INTERVAL_NS,
    PicoDiagnostics,
    RobustClockSyncModel,
    Stream4Tracker,
)
from .feedback import (
    HEARTBEAT_INTERVAL_NS,
    HIGH_PRIO_BURST_OFFSETS_NS,
    FeedbackChannel,
    HapticRecord,
    HeartbeatPacer,
    PicoHapticSlot,
    PicoVoiceSlot,
    VoiceRecord,
    is_robot_voice_code,
    normalize_reason,
)

# 协议固定常量
RIGID_PROFILE_VERSION = 2
RIGID_FIELD_NUMBER = 10
RESPONDER_LOWER_MACHINE = "lower_machine"

# 会话状态
STATE_IDLE = "IDLE"
STATE_WAIT_START = "WAIT_START"
STATE_ACTIVE = "ACTIVE"

# 会话超时常量（纳秒）
_NS_PER_MS = 1_000_000
CONTROL_TIMEOUT_NS = 500 * _NS_PER_MS            # 500 ms 控制流暂挂阈值
SESSION_IDLE_DESTROY_NS = 5000 * _NS_PER_MS      # 5 s 无流 4 彻底销毁会话
WAIT_START_TIMEOUT_NS = 10_000 * _NS_PER_MS      # 10 s WAIT_START 空闲回收
CLOSED_UUID_TTL_NS = 30_000 * _NS_PER_MS         # 已关闭 UUID 防复活记忆窗口
CLOSED_UUID_MAX = 16


@dataclass
class OutboundPacket:
    addr: Tuple[str, int]
    payload: bytes


@dataclass
class SessionEvents:
    rigid_vrdata: Optional[bte_pb.VRData] = None
    rigid_recv_ns: int = 0
    gateway_session_id: int = 0
    session_end_ns: Optional[int] = None
    connected_changed: Optional[bool] = None
    reset_frame_continuity: bool = False
    warnings: List[str] = field(default_factory=list)


@dataclass
class _ClosedSessionInfo:
    closed_at_ns: int
    peer_ip: str
    last_packet_seq: int
    last_stream3_seq: int
    last_header_id: int


class PicoV248Session:
    """PICO v248 会话状态机（全内存操作，线程安全由调用方统一加锁保证）。"""

    def __init__(
        self,
        configured_peer: str = "",
        wall_time_ns_fn: Callable[[], int] = time.time_ns,
    ):
        self.configured_peer = configured_peer or ""
        self._wall_time_ns = wall_time_ns_fn
        self.state = STATE_IDLE
        self.session_uuid: Optional[bytes] = None
        self.peer: Optional[Tuple[str, int]] = None
        self.requires_start = False

        self.outbound_packet_seq = 0
        self.outbound_stream3_seq = 0
        self.outbound_header_id = 0

        self.feedback = FeedbackChannel()
        self.diagnostics = PicoDiagnostics()

        self._session_enter_ns = 0
        self._wait_start_enter_ns = 0
        self._last_uplink_stream4_ns = 0
        self._last_accepted_frame_ns = 0
        self._has_forwarded_stream4 = False
        self._control_suspended = False
        # 用进程启动时的非零高位移位随机盐值初始化，防止单独重启网关后 gateway_session_id 从 1 撞号
        self._session_generation = (secrets.randbits(32) | 1) << 24

        self._closed_uuids: "OrderedDict[bytes, _ClosedSessionInfo]" = OrderedDict()

    @property
    def stream4(self) -> Stream4Tracker:
        return self.diagnostics.stream4

    @property
    def clock_sync(self) -> RobustClockSyncModel:
        return self.diagnostics.clock_sync

    @property
    def haptic_slot(self) -> PicoHapticSlot:
        return self.feedback.haptic_slot

    @property
    def voice_slot(self) -> PicoVoiceSlot:
        return self.feedback.voice_slot

    def _next_packet_seq(self) -> int:
        self.outbound_packet_seq += 1
        return self.outbound_packet_seq

    def _next_stream3_ids(self) -> Tuple[int, int, int]:
        self.outbound_packet_seq += 1
        self.outbound_stream3_seq += 1
        self.outbound_header_id += 1
        return self.outbound_packet_seq, self.outbound_stream3_seq, self.outbound_header_id

    def _matches_active_peer(self, header: Pdt1Header, addr: Tuple[str, int], allowed_states: Tuple[str, ...]) -> bool:
        return (
            self.state in allowed_states
            and self.session_uuid == header.session_uuid
            and self.peer is not None
            and addr[0] == self.peer[0]
        )

    def _prune_closed_uuids(self, now_ns: int) -> None:
        while self._closed_uuids:
            oldest_uuid, info = next(iter(self._closed_uuids.items()))
            if (now_ns - info.closed_at_ns) >= CLOSED_UUID_TTL_NS or len(self._closed_uuids) > CLOSED_UUID_MAX:
                self._closed_uuids.pop(oldest_uuid, None)
            else:
                break

    def _remember_closed(self, uuid_bytes: bytes, peer_ip: str, now_ns: int) -> None:
        self._prune_closed_uuids(now_ns)
        if uuid_bytes in self._closed_uuids:
            self._closed_uuids[uuid_bytes].closed_at_ns = now_ns
            self._closed_uuids.move_to_end(uuid_bytes)
            return
        while len(self._closed_uuids) >= CLOSED_UUID_MAX:
            self._closed_uuids.popitem(last=False)
        self._closed_uuids[uuid_bytes] = _ClosedSessionInfo(
            closed_at_ns=now_ns,
            peer_ip=peer_ip,
            last_packet_seq=self.outbound_packet_seq,
            last_stream3_seq=self.outbound_stream3_seq,
            last_header_id=self.outbound_header_id,
        )

    def _reset_session_context(self) -> None:
        self.state = STATE_IDLE
        self.session_uuid = None
        self.peer = None
        self.requires_start = False
        self.outbound_packet_seq = 0
        self.outbound_stream3_seq = 0
        self.outbound_header_id = 0
        self.feedback.reset()
        self.diagnostics.reset()
        self._session_enter_ns = 0
        self._wait_start_enter_ns = 0
        self._last_uplink_stream4_ns = 0
        self._last_accepted_frame_ns = 0
        self._has_forwarded_stream4 = False
        self._control_suspended = False

    def _enter_active(self, now_ns: int) -> None:
        self.state = STATE_ACTIVE
        self._session_enter_ns = now_ns
        self._last_uplink_stream4_ns = now_ns
        self.feedback.start(now_ns)
        self.diagnostics.start(now_ns)

    def _pack_control(self, message_type: int, session_uuid: bytes, payload: bytes, now_ns: int, pkt_seq: int) -> bytes:
        return pack_pdt1(
            message_type=message_type,
            stream=STREAM_CONTROL,
            session_uuid=session_uuid,
            payload=payload,
            packet_sequence=pkt_seq,
            stream_sequence=0,
            send_monotonic_ns=now_ns,
            clock_model_version=self.clock_sync.version,
        )

    def _pack_rigid_profile_ack(
        self,
        req: diag_pb.RigidProfile,
        session_uuid: bytes,
        accepted: bool,
        now_ns: int,
        pkt_seq: int,
        requires_start_override: Optional[bool] = None,
    ) -> bytes:
        resp = diag_pb.RigidProfile()
        resp.version = req.version
        resp.rigid_field = req.rigid_field
        resp.stream = req.stream
        resp.observe_only = req.observe_only
        resp.raw_pxr = req.raw_pxr
        resp.compare_openxr = req.compare_openxr
        resp.accepted = bool(accepted)
        if requires_start_override is not None:
            resp.requires_start = bool(requires_start_override)
        else:
            resp.requires_start = bool(req.requires_start) if req.HasField("requires_start") else False
        return self._pack_control(MSG_RIGID_PROFILE_RESPONSE, session_uuid, resp.SerializeToString(), now_ns, pkt_seq)

    def _pack_teleop_response(
        self,
        session_uuid: bytes,
        ok: bool,
        message: str,
        now_ns: int,
        pkt_seq: int,
        stream3_seq: int,
        header_id: int,
    ) -> bytes:
        vr = bte_pb.VRData()
        wall_ns = self._wall_time_ns()
        fill_header_timestamp(vr.header.timestamp, wall_ns)
        vr.header.id = header_id
        vr.teleop_response.status = bte_pb.TeleopResponse.OK if ok else bte_pb.TeleopResponse.ERROR
        vr.teleop_response.message = message
        fill_header_timestamp(vr.teleop_response.timestamp, wall_ns)
        vr.teleop_response.responder_id = RESPONDER_LOWER_MACHINE
        return pack_pdt1(
            message_type=MSG_VRDATA,
            stream=STREAM_BUSINESS,
            session_uuid=session_uuid,
            payload=vr.SerializeToString(),
            packet_sequence=pkt_seq,
            stream_sequence=stream3_seq,
            send_monotonic_ns=now_ns,
            clock_model_version=self.clock_sync.version,
        )

    def _emit_diagnostic_packet(self, now_ns: int) -> Optional[OutboundPacket]:
        if self.peer is None or self.session_uuid is None:
            return None
        payload = self.diagnostics.build_diagnostic_result_payload(self.session_uuid)
        if payload is None:
            return None
        pkt = self._pack_control(MSG_DIAGNOSTIC_RESULT, self.session_uuid, payload, now_ns, self._next_packet_seq())
        return OutboundPacket(addr=self.peer, payload=pkt)

    def _emit_clock_sync_packet(self, now_ns: int) -> Optional[OutboundPacket]:
        if self.peer is None or self.session_uuid is None:
            return None
        payload = self.diagnostics.build_clock_sync_request_payload(self.session_uuid, now_ns)
        pkt = self._pack_control(MSG_CLOCK_SYNC_REQUEST, self.session_uuid, payload, now_ns, self._next_packet_seq())
        return OutboundPacket(addr=self.peer, payload=pkt)

    def _emit_feedback_packet(self, now_ns: int) -> Optional[OutboundPacket]:
        if self.peer is None or self.session_uuid is None or self.state != STATE_ACTIVE:
            return None
        pkt_seq, stream3_seq, header_id = self._next_stream3_ids()
        payload = self.feedback.build_payload(now_ns, header_id, self._wall_time_ns())
        pkt = pack_pdt1(
            message_type=MSG_VRDATA,
            stream=STREAM_BUSINESS,
            session_uuid=self.session_uuid,
            payload=payload,
            packet_sequence=pkt_seq,
            stream_sequence=stream3_seq,
            send_monotonic_ns=now_ns,
            clock_model_version=self.clock_sync.version,
        )
        return OutboundPacket(addr=self.peer, payload=pkt)

    def push_feedback(self, now_ns: int, **kwargs) -> bool:
        """写入震动/语音反馈事件（仅 ACTIVE 会话接纳），返回是否需要立即唤醒发送。"""
        if self.state != STATE_ACTIVE:
            return False
        return self.feedback.push(now_ns=now_ns, **kwargs)

    def mark_frame_accepted(self, recv_ns: int) -> Optional[bool]:
        """流 4 帧通过单调校验并发布给 ROS 后刷新 500 ms 控制流超时与连接态。"""
        self._last_accepted_frame_ns = recv_ns
        prev_connected = self._has_forwarded_stream4 and not self._control_suspended
        self._has_forwarded_stream4 = True
        self._control_suspended = False
        return True if not prev_connected else None

    def handle_datagram(
        self, raw: bytes, addr: Tuple[str, int], recv_ns: int
    ) -> Tuple[List[OutboundPacket], SessionEvents]:
        outbound: List[OutboundPacket] = []
        events = SessionEvents()
        self._prune_closed_uuids(recv_ns)

        if self.configured_peer and addr[0] != self.configured_peer:
            self.diagnostics.record_unauthorized_dropped()
            return outbound, events

        try:
            header, payload = unpack_pdt1(raw)
        except ValueError as exc:
            self.diagnostics.record_parse_failed()
            events.warnings.append(f"Invalid PDT1 datagram: {exc}")
            return outbound, events

        mtype, stream = header.message_type, header.stream
        if (mtype, stream) == (MSG_RIGID_PROFILE_REQUEST, STREAM_CONTROL):
            self._handle_rigid_profile(header, payload, addr, recv_ns, outbound, events)
        elif (mtype, stream) == (MSG_VRDATA, STREAM_BUSINESS):
            self._handle_teleop_command(header, payload, addr, recv_ns, outbound, events)
        elif (mtype, stream) == (MSG_CLOCK_SYNC_RESPONSE, STREAM_CONTROL):
            self._handle_clock_sync_response(header, payload, addr, recv_ns, events)
        elif (mtype, stream) == (MSG_VRDATA, STREAM_RIGID):
            self._handle_rigid_frame(header, payload, addr, recv_ns, outbound, events)
        elif (mtype, stream) == (MSG_PICO_SENDER_SUMMARY, STREAM_CONTROL):
            return outbound, events
        else:
            events.warnings.append(f"Ignored unsupported PDT1 message {mtype}/{stream}")
        return outbound, events

    def _handle_rigid_profile(
        self,
        header: Pdt1Header,
        payload: bytes,
        addr: Tuple[str, int],
        now_ns: int,
        outbound: List[OutboundPacket],
        events: SessionEvents,
    ) -> None:
        req = diag_pb.RigidProfile()
        try:
            req.ParseFromString(payload)
        except DecodeError as exc:
            self.diagnostics.record_parse_failed()
            events.warnings.append(f"Invalid RigidProfile payload: {exc}")
            return

        valid_profile = (
            req.version == RIGID_PROFILE_VERSION
            and req.rigid_field == RIGID_FIELD_NUMBER
            and req.stream == STREAM_RIGID
            and not req.observe_only
            and not req.raw_pxr
            and not req.compare_openxr
        )
        if not valid_profile or header.session_uuid in self._closed_uuids:
            outbound.append(OutboundPacket(addr, self._pack_rigid_profile_ack(req, header.session_uuid, False, now_ns, 1)))
            return

        # 同 UUID 幂等重传：仅更新源端口，不重置状态/序号/统计/时钟模型；回显网关当前真实的 requires_start
        if self.state != STATE_IDLE and self.session_uuid == header.session_uuid:
            if self.peer is not None and addr[0] != self.peer[0]:
                self.diagnostics.record_unauthorized_dropped()
                outbound.append(OutboundPacket(addr, self._pack_rigid_profile_ack(req, header.session_uuid, False, now_ns, 1)))
                return
            self.peer = addr
            if self.state == STATE_WAIT_START:
                self._wait_start_enter_ns = now_ns
            outbound.append(
                OutboundPacket(
                    addr,
                    self._pack_rigid_profile_ack(
                        req,
                        header.session_uuid,
                        True,
                        now_ns,
                        self._next_packet_seq(),
                        requires_start_override=self.requires_start,
                    ),
                )
            )
            return

        # 已有活跃/等待会话时，拒绝不同 IP 抢占
        if self.state != STATE_IDLE and self.peer is not None and addr[0] != self.peer[0]:
            self.diagnostics.record_unauthorized_dropped()
            outbound.append(OutboundPacket(addr, self._pack_rigid_profile_ack(req, header.session_uuid, False, now_ns, 1)))
            return

        # 同 IP 头显重启换新 UUID：先结束旧会话，确保 mapper 退回 CONTROL_HOLD
        if self.state != STATE_IDLE and self.session_uuid is not None:
            old_ip = self.peer[0] if self.peer else addr[0]
            self._remember_closed(self.session_uuid, old_ip, now_ns)
            if self._has_forwarded_stream4 and not self._control_suspended:
                events.connected_changed = False
            events.session_end_ns = now_ns
            events.reset_frame_continuity = True

        self._reset_session_context()
        self._session_generation += 1
        self.session_uuid = header.session_uuid
        self.peer = addr
        self.requires_start = bool(req.requires_start) if req.HasField("requires_start") else False
        events.reset_frame_continuity = True

        if self.requires_start:
            self.state = STATE_WAIT_START
            self._wait_start_enter_ns = now_ns
        else:
            self._enter_active(now_ns)

        outbound.append(
            OutboundPacket(addr, self._pack_rigid_profile_ack(req, header.session_uuid, True, now_ns, self._next_packet_seq()))
        )

    def _handle_teleop_command(
        self,
        header: Pdt1Header,
        payload: bytes,
        addr: Tuple[str, int],
        now_ns: int,
        outbound: List[OutboundPacket],
        events: SessionEvents,
    ) -> None:
        vr = bte_pb.VRData()
        try:
            vr.ParseFromString(payload)
        except DecodeError as exc:
            events.warnings.append(f"Invalid 1/3 VRData payload: {exc}")
            return
        if not vr.HasField("teleop_command"):
            return

        cmd = vr.teleop_command.command
        if cmd == bte_pb.TeleopCommand.START:
            if self._matches_active_peer(header, addr, (STATE_WAIT_START, STATE_ACTIVE)):
                self.peer = addr
                if self.state == STATE_WAIT_START:
                    self._enter_active(now_ns)
                pkt_seq, s3_seq, hdr_id = self._next_stream3_ids()
                outbound.append(
                    OutboundPacket(addr, self._pack_teleop_response(header.session_uuid, True, "started", now_ns, pkt_seq, s3_seq, hdr_id))
                )
            else:
                outbound.append(
                    OutboundPacket(addr, self._pack_teleop_response(header.session_uuid, False, "no negotiated session", now_ns, 1, 1, 1))
                )
        elif cmd == bte_pb.TeleopCommand.END:
            if self._matches_active_peer(header, addr, (STATE_WAIT_START, STATE_ACTIVE)):
                pkt_seq, s3_seq, hdr_id = self._next_stream3_ids()
                outbound.append(
                    OutboundPacket(addr, self._pack_teleop_response(header.session_uuid, True, "ended", now_ns, pkt_seq, s3_seq, hdr_id))
                )
                self._remember_closed(header.session_uuid, addr[0], now_ns)
                was_connected = self._has_forwarded_stream4 and not self._control_suspended
                self._reset_session_context()
                events.session_end_ns = now_ns
                events.reset_frame_continuity = True
                if was_connected:
                    events.connected_changed = False
                return

            closed_info = self._closed_uuids.get(header.session_uuid)
            if closed_info is not None and closed_info.peer_ip == addr[0]:
                # 幂等补回 END OK，延续单调序号不回退，绝不干扰当前新会话
                closed_info.last_packet_seq += 1
                closed_info.last_stream3_seq += 1
                closed_info.last_header_id += 1
                closed_info.closed_at_ns = now_ns
                self._closed_uuids.move_to_end(header.session_uuid)
                outbound.append(
                    OutboundPacket(
                        addr,
                        self._pack_teleop_response(
                            header.session_uuid,
                            True,
                            "ended",
                            now_ns,
                            closed_info.last_packet_seq,
                            closed_info.last_stream3_seq,
                            closed_info.last_header_id,
                        ),
                    )
                )
        else:
            pkt_seq, s3_seq, hdr_id = (
                self._next_stream3_ids()
                if self._matches_active_peer(header, addr, (STATE_WAIT_START, STATE_ACTIVE))
                else (1, 1, 1)
            )
            outbound.append(
                OutboundPacket(addr, self._pack_teleop_response(header.session_uuid, False, "unknown command", now_ns, pkt_seq, s3_seq, hdr_id))
            )

    def _handle_clock_sync_response(
        self,
        header: Pdt1Header,
        payload: bytes,
        addr: Tuple[str, int],
        recv_ns: int,
        events: SessionEvents,
    ) -> None:
        if not self._matches_active_peer(header, addr, (STATE_ACTIVE,)):
            return
        resp = diag_pb.ClockSyncResponse()
        try:
            resp.ParseFromString(payload)
        except DecodeError as exc:
            self.diagnostics.record_parse_failed()
            events.warnings.append(f"Invalid ClockSyncResponse: {exc}")
            return
        if resp.protocol_version != PDT1_VERSION or resp.session_uuid != self.session_uuid:
            return
        self.peer = addr
        self.diagnostics.observe_clock_sync_response(resp, header, recv_ns)

    def _handle_rigid_frame(
        self,
        header: Pdt1Header,
        payload: bytes,
        addr: Tuple[str, int],
        recv_ns: int,
        outbound: List[OutboundPacket],
        events: SessionEvents,
    ) -> None:
        if not self._matches_active_peer(header, addr, (STATE_ACTIVE,)):
            return
        vr = bte_pb.VRData()
        try:
            vr.ParseFromString(payload)
        except DecodeError as exc:
            self.diagnostics.record_parse_failed()
            events.warnings.append(f"Invalid 1/4 VRData: {exc}")
            return
        if not vr.HasField("rigid_frame"):
            self.diagnostics.record_parse_failed()
            events.warnings.append("1/4 VRData missing rigid_frame")
            return

        self.peer = addr
        self._last_uplink_stream4_ns = recv_ns
        if self.diagnostics.observe_rigid_frame(header, recv_ns):
            diag_pkt = self._emit_diagnostic_packet(recv_ns)
            if diag_pkt is not None:
                outbound.append(diag_pkt)

        events.rigid_vrdata = vr
        events.rigid_recv_ns = recv_ns
        events.gateway_session_id = self._session_generation

    def poll_timers(self, now_ns: int) -> Tuple[List[OutboundPacket], SessionEvents, int]:
        """推进全部周期定时与超时，返回 (待发包列表, 会话事件, 下次唤醒 deadline_ns)。"""
        outbound: List[OutboundPacket] = []
        events = SessionEvents()
        self._prune_closed_uuids(now_ns)

        if self.state == STATE_IDLE:
            return outbound, events, now_ns + 500 * _NS_PER_MS

        if self.state == STATE_WAIT_START:
            if (now_ns - self._wait_start_enter_ns) >= WAIT_START_TIMEOUT_NS:
                # 尚未收到 START 进入运行态：释放占位但不拉黑该 UUID，允许客户端重试握手。
                self._reset_session_context()
                return outbound, events, now_ns + 500 * _NS_PER_MS
            return outbound, events, self._wait_start_enter_ns + WAIT_START_TIMEOUT_NS

        # STATE_ACTIVE：先检查 5 s 彻底销毁（含“持续收到冻结/坏包导致无有效控制帧通过”及“从未通过首帧”的情况）
        last_activity = max(self._session_enter_ns, self._last_uplink_stream4_ns)
        control_stalled = (
            self._has_forwarded_stream4
            and (now_ns - self._last_accepted_frame_ns) >= SESSION_IDLE_DESTROY_NS
        )
        never_accepted_timeout = (
            not self._has_forwarded_stream4
            and (now_ns - self._session_enter_ns) >= SESSION_IDLE_DESTROY_NS
        )
        if (
            (now_ns - last_activity) >= SESSION_IDLE_DESTROY_NS
            or control_stalled
            or never_accepted_timeout
        ):
            if self.session_uuid is not None and self.peer is not None:
                self._remember_closed(self.session_uuid, self.peer[0], now_ns)
            was_connected = self._has_forwarded_stream4 and not self._control_suspended
            self._reset_session_context()
            # 5 秒彻底销毁会话同步通知 mapper 退回安全暂停态，避免后续新会话跳过 X+A 继承旧激活态
            events.session_end_ns = now_ns
            events.reset_frame_continuity = True
            if was_connected:
                events.connected_changed = False
            return outbound, events, now_ns + 500 * _NS_PER_MS

        # 500 ms 控制流暂挂：只置连接态，保留会话与 previous 单调基准（由 mapper 0.32 s 看门狗刹停并 1.0 s 报 303）
        if (
            self._has_forwarded_stream4
            and not self._control_suspended
            and (now_ns - self._last_accepted_frame_ns) >= CONTROL_TIMEOUT_NS
        ):
            self._control_suspended = True
            events.connected_changed = False

        if self.diagnostics.pop_diag_due(now_ns):
            pkt = self._emit_diagnostic_packet(now_ns)
            if pkt is not None:
                outbound.append(pkt)

        if self.diagnostics.pop_sync_due(now_ns):
            pkt = self._emit_clock_sync_packet(now_ns)
            if pkt is not None:
                outbound.append(pkt)

        if self.feedback.pacer.pop_due(now_ns):
            pkt = self._emit_feedback_packet(now_ns)
            if pkt is not None:
                outbound.append(pkt)

        deadlines = [
            last_activity + SESSION_IDLE_DESTROY_NS,
            self.feedback.pacer.next_deadline_ns(),
        ]
        deadlines.extend(self.diagnostics.next_deadlines_ns())
        if self._has_forwarded_stream4:
            deadlines.append(self._last_accepted_frame_ns + SESSION_IDLE_DESTROY_NS)
            if not self._control_suspended:
                deadlines.append(self._last_accepted_frame_ns + CONTROL_TIMEOUT_NS)
        else:
            deadlines.append(self._session_enter_ns + SESSION_IDLE_DESTROY_NS)
        return outbound, events, min(deadlines)
