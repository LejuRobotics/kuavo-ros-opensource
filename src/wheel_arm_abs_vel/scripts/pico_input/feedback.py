"""PICO v248 机器人→头显反馈层：震动槽、语音槽与独立的 100 ms 保活心跳节拍器。

职责边界：
- PicoHapticSlot / PicoVoiceSlot 只负责事件存取（去重序号、过滤本地码、3 s 限频、高优保护）；
- HeartbeatPacer 独立负责发送节拍（新事件立即发、高优 30/100 ms 补发、静默 100 ms 发空心跳）；
- FeedbackChannel 组合上述组件并拼装 VRData.robot_data 载荷，不关心会话握手或 socket I/O。
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Dict, List, Optional, Tuple

from . import body_tracking_extended_pb2 as bte_pb
from .adapter import fill_header_timestamp

_NS_PER_MS = 1_000_000

HEARTBEAT_INTERVAL_NS = 100 * _NS_PER_MS          # 100 ms 业务保活心跳周期
HIGH_PRIO_BURST_OFFSETS_NS = (30 * _NS_PER_MS, 100 * _NS_PER_MS)

# 语音协议常量（过滤由 PICO 本地触发的 100 / 101 / 302）
_ROBOT_VOICE_RANGES = ((102, 108), (201, 205), (301, 301), (303, 308))
_REASON_MAX_CHARS = 64
_VOICE_DEFAULT_TTL_MS = 2000
_VOICE_MAX_TTL_MS = 60000
_VOICE_RESEND_WINDOW_NS = 1500 * _NS_PER_MS
_VOICE_REJECT_THROTTLE_NS = 3000 * _NS_PER_MS
_VOICE_HIGH_PRIO_MIN_FRAMES = 2
_VOICE_HIGH_PRIO_MIN_NS = 200 * _NS_PER_MS
_VOICE_QUEUE_MAX_LEN = 4
_VOICE_EMERGENCY_STOP_CODE = 301
_HAPTIC_RESEND_WINDOW_NS = 1500 * _NS_PER_MS
_HAPTIC_MIN_PROTECT_FRAMES = 2


def normalize_reason(reason: object) -> str:
    """截断到 <= 64 码点并清除孤立 UTF-16 代理字符，避免 protobuf 赋值抛 UnicodeEncodeError。"""
    if not isinstance(reason, str):
        return ""
    return reason[:_REASON_MAX_CHARS].encode("utf-8", "ignore").decode("utf-8", "ignore")


def is_robot_voice_code(code: object) -> bool:
    if not isinstance(code, int) or isinstance(code, bool):
        return False
    return any(lo <= code <= hi for lo, hi in _ROBOT_VOICE_RANGES)


@dataclass
class VoiceRecord:
    event_seq: int
    voice_code: int
    priority: int
    interrupt: bool
    ttl_ms: int
    reason: str


@dataclass
class HapticRecord:
    event_seq: int
    hand_mask: int
    pattern: int
    amplitude: float
    pulse_ms: int
    gap_ms: int
    pulse_count: int
    priority: int
    reason: str


class PicoVoiceSlot:
    """独立于 Quest robot_state_pb2 的 PICO 语音槽（会话内序号从 1 递增）。"""

    def __init__(self):
        self._event_seq = 0
        self._enqueue_seq = 0
        self._pending: Optional[VoiceRecord] = None
        self._expire_at_ns = 0
        self._sent_frames = 0
        self._first_sent_ns = 0
        self._queue: List[Tuple[int, VoiceRecord, bool]] = []
        self._promoted_high_priority = False
        self._last_push_activated = False
        self._last_reject_ns: Dict[int, int] = {}

    def reset(self) -> None:
        self._event_seq = 0
        self._enqueue_seq = 0
        self._pending = None
        self._expire_at_ns = 0
        self._sent_frames = 0
        self._first_sent_ns = 0
        self._queue.clear()
        self._promoted_high_priority = False
        self._last_push_activated = False
        self._last_reject_ns.clear()

    @property
    def last_push_activated(self) -> bool:
        return self._last_push_activated

    def consume_promoted_high_priority(self) -> bool:
        flag = self._promoted_high_priority
        self._promoted_high_priority = False
        return flag

    def _activate_pending(self, template: VoiceRecord, now_ns: int, record_reject: bool) -> None:
        # 仅在真正激活进入待发槽时分配 event_seq，确保线上 VoicePromptCommand.event_seq 严格单调递增
        self._event_seq += 1
        rec = VoiceRecord(
            event_seq=self._event_seq,
            voice_code=template.voice_code,
            priority=template.priority,
            interrupt=template.interrupt,
            ttl_ms=template.ttl_ms,
            reason=template.reason,
        )
        self._pending = rec
        self._sent_frames = 0
        self._first_sent_ns = 0
        self._expire_at_ns = now_ns + _VOICE_RESEND_WINDOW_NS
        self._last_push_activated = True
        if record_reject and 201 <= rec.voice_code <= 205:
            self._last_reject_ns[rec.voice_code] = now_ns

    def _enqueue(self, template: VoiceRecord, record_reject: bool) -> None:
        # 同码去重，按优先级降序 + 先进先出保序；满队时淘汰最低优先级中最旧条目
        self._queue = [item for item in self._queue if item[1].voice_code != template.voice_code]
        self._enqueue_seq += 1
        self._queue.append((self._enqueue_seq, template, record_reject))
        if len(self._queue) > _VOICE_QUEUE_MAX_LEN:
            victim = min(self._queue, key=lambda item: (item[1].priority, item[0]))
            self._queue.remove(victim)
        self._queue.sort(key=lambda item: (-item[1].priority, item[0]))

    def _promote_next(self, now_ns: int) -> bool:
        if not self._queue:
            return False
        _, template, record_reject = self._queue.pop(0)
        self._activate_pending(template, now_ns, record_reject=record_reject)
        if template.priority >= 2:
            self._promoted_high_priority = True
        return True

    def push(
        self,
        now_ns: int,
        voice_code: int,
        priority: int = 0,
        interrupt: bool = False,
        ttl_ms: int = _VOICE_DEFAULT_TTL_MS,
        reason: str = "",
        throttle_rejects: bool = True,
    ) -> Tuple[bool, bool]:
        """写入一条语音事件，返回 (是否接纳, 是否高优需突发)。"""
        self._last_push_activated = False
        if self._pending is not None and now_ns >= self._expire_at_ns:
            self._pending = None
            self._sent_frames = 0
            self._first_sent_ns = 0
            self._promote_next(now_ns)
            self._last_push_activated = False

        if not is_robot_voice_code(voice_code):
            return False, False
        if not isinstance(priority, int) or isinstance(priority, bool):
            prio = 0
        else:
            prio = max(0, min(2, priority))
        if (
            not isinstance(ttl_ms, int)
            or isinstance(ttl_ms, bool)
            or not (1 <= ttl_ms <= _VOICE_MAX_TTL_MS)
        ):
            ttl = _VOICE_DEFAULT_TTL_MS
        else:
            ttl = ttl_ms

        is_reject = 201 <= voice_code <= 205
        if throttle_rejects and is_reject:
            last_ns = self._last_reject_ns.get(voice_code)
            if last_ns is not None and (now_ns - last_ns) < _VOICE_REJECT_THROTTLE_NS:
                return False, False

        template = VoiceRecord(
            event_seq=0,
            voice_code=int(voice_code),
            priority=prio,
            interrupt=bool(interrupt),
            ttl_ms=ttl,
            reason=normalize_reason(reason),
        )
        record_reject = bool(throttle_rejects and is_reject)

        if self._pending is not None:
            # 软急停 301（PICO 500 ms 超时窗口）立即抢占非 301 事件并清空队列
            if template.voice_code == _VOICE_EMERGENCY_STOP_CODE and self._pending.voice_code != _VOICE_EMERGENCY_STOP_CODE:
                self._queue.clear()
                self._activate_pending(template, now_ns, record_reject=False)
                return True, True
            if template.voice_code == self._pending.voice_code:
                self._queue = [item for item in self._queue if item[1].voice_code != template.voice_code]
                self._activate_pending(template, now_ns, record_reject=record_reject)
                return True, (prio >= 2)
            if prio > self._pending.priority:
                self._queue = [
                    item for item in self._queue
                    if item[1].priority >= prio and item[1].voice_code != template.voice_code
                ]
                self._activate_pending(template, now_ns, record_reject=record_reject)
                return True, (prio >= 2)
            if self._is_protected(now_ns, prio):
                self._enqueue(template, record_reject)
                return True, False
            # 保护期已满：先清掉队列里被新事件取代的同码/低优旧项；若队列里仍有更高或同级等待项则优先升格防倒挂
            self._queue = [
                item for item in self._queue
                if item[1].priority >= prio and item[1].voice_code != template.voice_code
            ]
            if self._queue and self._queue[0][1].priority >= prio:
                self._enqueue(template, record_reject)
                self._promote_next(now_ns)
                return True, (self._pending is not None and self._pending.priority >= 2)

        self._queue = [
            item for item in self._queue
            if item[1].priority >= prio and item[1].voice_code != template.voice_code
        ]
        self._activate_pending(template, now_ns, record_reject=record_reject)
        return True, (prio >= 2)

    def _is_protected(self, now_ns: int, incoming_prio: Optional[int] = None) -> bool:
        if self._pending is None:
            return False
        # 软急停 301 始终受满 2 帧 + 200 ms 双重保护，不被同级其他告警提前挤出
        if self._pending.voice_code == _VOICE_EMERGENCY_STOP_CODE:
            if self._sent_frames < _VOICE_HIGH_PRIO_MIN_FRAMES:
                return True
            return self._first_sent_ns > 0 and (now_ns - self._first_sent_ns) < _VOICE_HIGH_PRIO_MIN_NS
        if incoming_prio is not None:
            if incoming_prio > self._pending.priority:
                return False
            if incoming_prio == self._pending.priority:
                return self._sent_frames < _VOICE_HIGH_PRIO_MIN_FRAMES
        elif self._pending.priority < 1:
            return False
        if self._sent_frames < _VOICE_HIGH_PRIO_MIN_FRAMES:
            return True
        if self._pending.priority >= 2:
            return self._first_sent_ns > 0 and (now_ns - self._first_sent_ns) < _VOICE_HIGH_PRIO_MIN_NS
        return False

    def snapshot(self, now_ns: int) -> Optional[VoiceRecord]:
        if self._pending is not None and now_ns >= self._expire_at_ns:
            self._pending = None
            self._sent_frames = 0
            self._first_sent_ns = 0
        if self._pending is None:
            self._promote_next(now_ns)
        if self._pending is None:
            return None

        out = self._pending
        if self._sent_frames == 0:
            self._first_sent_ns = now_ns
        self._sent_frames += 1

        if self._queue and not self._is_protected(now_ns, self._queue[0][1].priority):
            self._promote_next(now_ns)
        return out


class PicoHapticSlot:
    """独立震动槽（会话内序号从 1 递增，支持 NaN 防护与高优保护期）。"""

    def __init__(self):
        self._event_seq = 0
        self._pending: Optional[HapticRecord] = None
        self._expire_at_ns = 0
        self._protect_until_ns = 0
        self._sent_frames = 0

    def reset(self) -> None:
        self._event_seq = 0
        self._pending = None
        self._expire_at_ns = 0
        self._protect_until_ns = 0
        self._sent_frames = 0

    def push(
        self,
        now_ns: int,
        hand_mask: int,
        pattern: int,
        amplitude: float,
        pulse_ms: int,
        gap_ms: int,
        pulse_count: int,
        priority: int,
        reason: str = "",
    ) -> Tuple[bool, bool]:
        if not isinstance(pattern, int) or isinstance(pattern, bool) or not (1 <= pattern <= 6):
            return False, False
        if not isinstance(hand_mask, int) or isinstance(hand_mask, bool) or hand_mask not in (1, 2, 3):
            return False, False
        if not isinstance(pulse_ms, int) or isinstance(pulse_ms, bool) or pulse_ms <= 0:
            return False, False
        try:
            amp_f = float(amplitude)
        except (TypeError, ValueError):
            return False, False
        if not math.isfinite(amp_f) or amp_f <= 0.0:
            return False, False
        amp = max(0.0, min(1.0, amp_f))

        cnt = 1 if (not isinstance(pulse_count, int) or isinstance(pulse_count, bool)) else max(1, min(2, pulse_count))
        gap = 0 if (cnt <= 1 or not isinstance(gap_ms, int) or isinstance(gap_ms, bool)) else max(0, gap_ms)
        prio = 0 if (not isinstance(priority, int) or isinstance(priority, bool)) else max(0, min(2, priority))

        if (
            self._pending is not None
            and now_ns < self._expire_at_ns
            and prio < self._pending.priority
            and (self._sent_frames < _HAPTIC_MIN_PROTECT_FRAMES or now_ns < self._protect_until_ns)
        ):
            return False, False

        self._event_seq += 1
        total_ms = cnt * pulse_ms + max(0, cnt - 1) * gap
        self._pending = HapticRecord(
            event_seq=self._event_seq,
            hand_mask=hand_mask,
            pattern=pattern,
            amplitude=amp,
            pulse_ms=pulse_ms,
            gap_ms=gap,
            pulse_count=cnt,
            priority=prio,
            reason=normalize_reason(reason),
        )
        self._sent_frames = 0
        self._protect_until_ns = now_ns + total_ms * _NS_PER_MS
        self._expire_at_ns = now_ns + _HAPTIC_RESEND_WINDOW_NS
        return True, (prio >= 2)

    def snapshot(self, now_ns: int) -> Optional[HapticRecord]:
        if self._pending is not None and now_ns >= self._expire_at_ns:
            self._pending = None
            self._sent_frames = 0
        if self._pending is None:
            return None
        self._sent_frames += 1
        return self._pending


class HeartbeatPacer:
    """独立的业务下行节拍器：新事件立即发、高优 30/100 ms 补发、静默满 100 ms 发空心跳。"""

    def __init__(self, interval_ns: int = HEARTBEAT_INTERVAL_NS):
        self._interval_ns = int(interval_ns)
        self._next_heartbeat_ns = 0
        self._burst_deadlines_ns: Deque[int] = deque()
        self._immediate_due = False

    def reset(self) -> None:
        self._next_heartbeat_ns = 0
        self._burst_deadlines_ns.clear()
        self._immediate_due = False

    def start(self, now_ns: int) -> None:
        self._next_heartbeat_ns = now_ns
        self._burst_deadlines_ns.clear()
        self._immediate_due = False

    def notify_event(self, now_ns: int, high_priority: bool) -> None:
        self._immediate_due = True
        if high_priority:
            self.schedule_burst(now_ns)

    def schedule_burst(self, now_ns: int) -> None:
        # 槽位切换至新高优事件，重置突发队列保持严格时间有序
        self._burst_deadlines_ns.clear()
        for offset_ns in HIGH_PRIO_BURST_OFFSETS_NS:
            self._burst_deadlines_ns.append(now_ns + offset_ns)

    def pop_due(self, now_ns: int) -> bool:
        """若当前时刻应发出一帧业务包（事件 / 补发 / 心跳），返回 True 并推进心跳周期。"""
        burst_due = False
        while self._burst_deadlines_ns and now_ns >= self._burst_deadlines_ns[0]:
            self._burst_deadlines_ns.popleft()
            burst_due = True
        if not (self._immediate_due or burst_due or now_ns >= self._next_heartbeat_ns):
            return False
        self._immediate_due = False
        self._next_heartbeat_ns = now_ns + self._interval_ns
        return True

    def has_immediate_due(self) -> bool:
        return self._immediate_due

    def next_deadline_ns(self) -> int:
        if self._burst_deadlines_ns:
            return min(self._next_heartbeat_ns, self._burst_deadlines_ns[0])
        return self._next_heartbeat_ns


class FeedbackChannel:
    """整合震动槽、语音槽与独立心跳节拍器，输出流 3 VRData.robot_data 二进制载荷。"""

    def __init__(self):
        self.haptic_slot = PicoHapticSlot()
        self.voice_slot = PicoVoiceSlot()
        self.pacer = HeartbeatPacer()

    def reset(self) -> None:
        self.haptic_slot.reset()
        self.voice_slot.reset()
        self.pacer.reset()

    def start(self, now_ns: int) -> None:
        self.pacer.start(now_ns)

    def push(
        self,
        now_ns: int,
        hand_mask: int = 0,
        pattern: int = 0,
        amplitude: float = 0.0,
        pulse_ms: int = 0,
        gap_ms: int = 0,
        pulse_count: int = 1,
        priority: int = 0,
        reason: str = "",
        voice_code: int = 0,
        voice_interrupt: bool = False,
        voice_ttl_ms: int = _VOICE_DEFAULT_TTL_MS,
        throttle_rejects: bool = True,
    ) -> bool:
        h_ok, h_high = (False, False)
        if pattern != 0:
            h_ok, h_high = self.haptic_slot.push(
                now_ns=now_ns,
                hand_mask=hand_mask,
                pattern=pattern,
                amplitude=amplitude,
                pulse_ms=pulse_ms,
                gap_ms=gap_ms,
                pulse_count=pulse_count,
                priority=priority,
                reason=reason,
            )
        v_ok, v_high = (False, False)
        if voice_code != 0:
            v_ok, v_high = self.voice_slot.push(
                now_ns=now_ns,
                voice_code=voice_code,
                priority=priority,
                interrupt=voice_interrupt,
                ttl_ms=voice_ttl_ms,
                reason=reason,
                throttle_rejects=throttle_rejects,
            )
        if not (h_ok or v_ok):
            return False
        # 仅当震动或语音真正替换当前待发槽位时才立即唤醒发包；语音仅排入等待队列时保留当前 30 ms 突发节拍
        if h_ok or self.voice_slot.last_push_activated:
            self.pacer.notify_event(now_ns, high_priority=(h_high or v_high))
        return True

    def build_payload(self, now_ns: int, header_id: int, wall_time_ns: int) -> bytes:
        """打包一条流 3 VRData（无事件时序列化空 robot_data {} 作为保活心跳）。"""
        vr = bte_pb.VRData()
        fill_header_timestamp(vr.header.timestamp, wall_time_ns)
        vr.header.id = header_id
        # 显式标记 robot_data 存在，确保无事件心跳也在线上序列化空 robot_data {}
        vr.robot_data.SetInParent()

        h = self.haptic_slot.snapshot(now_ns)
        if h is not None:
            hc = vr.robot_data.haptic
            hc.event_seq = h.event_seq
            hc.hand_mask = h.hand_mask
            hc.pattern = h.pattern
            hc.amplitude = h.amplitude
            hc.pulse_ms = h.pulse_ms
            hc.gap_ms = h.gap_ms
            hc.pulse_count = h.pulse_count
            hc.priority = h.priority
            hc.reason = h.reason

        v = self.voice_slot.snapshot(now_ns)
        if self.voice_slot.consume_promoted_high_priority():
            self.pacer.schedule_burst(now_ns)
        if v is not None:
            vc = vr.robot_data.voice
            vc.event_seq = v.event_seq
            vc.voice_code = v.voice_code
            vc.priority = v.priority
            vc.interrupt = v.interrupt
            vc.ttl_ms = v.ttl_ms
            vc.reason = v.reason

        return vr.SerializeToString()
