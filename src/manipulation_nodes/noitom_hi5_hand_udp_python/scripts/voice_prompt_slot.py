#!/usr/bin/env python3
"""机器人 -> Quest 语音事件槽：立即下发 + 1.5s 重发窗口。

纯协议模块：不 import rospy、不打日志，失败一律通过返回值表达，可在宿主单测。
依赖只有标准库 + ``protos.robot_state_pb2``（需要 protobuf 运行时）。

设计要点（见 ``protos/docs/voice_prompt_doc.md``）：

- 单槽，最后写入胜出：任何合法新事件无条件替换 pending 并递增 ``event_seq``；
- ``voice_code == 0`` 视为「无事件」：不递增序号、不替换、不刷新窗口，
  保证高频震动链路不会打断语音重发；
- 窗口判定用 ``time.monotonic()``（可注入），不用 ``time.time()``：后者受 NTP /
  手动校时跳变影响，向后跳会让旧事件持续重发，向前跳会让事件只发一帧就过期。
"""

import enum
import os
import sys
import threading
import time

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../')))
import protos.robot_state_pb2 as robot_state_pb2

# reason 上限按字符计：64 码点 × UTF-8 单码点最多 4 字节 = 256 字节，字节上界恒成立。
# 该不变量由下面的 assert 守住，改 _REASON_MAX_CHARS 时必须同步复核字节上界。
_REASON_MAX_CHARS = 64
_REASON_MAX_BYTES = 4 * _REASON_MAX_CHARS
assert _REASON_MAX_BYTES == 256, '64 码点的字节上界应与文档里的 256 一致'

# 语音事件码的有效区间。区间外的码接收端不播，必须在源头拦住：放行它们会覆盖
# 在途的高优事件（例如误发 109 会把还没发出去的 301 挤掉）。
_VOICE_CODE_RANGES = ((100, 108), (201, 205), (301, 308))

# 高优事件至少先发满这么多帧，才允许被更低 priority 的新事件覆盖。
_MIN_PROTECTED_FRAMES = 2

# event_seq 由单调时钟派生，单位纳秒。
_NS_PER_SEC = 1_000_000_000

# protoc 的 _builder 在运行期建消息类（静态检查器看不到，见 tests/test_voice_prompt_slot.py）。
# 这里**惰性解析**：若 pb2 落后于本脚本（只同步了 scripts/，或 protos/ 被旧副本抢占），
# 模块顶层取值会抛 AttributeError。本模块位于 robot_state_server 的顶层 import 链上，
# 异常冒泡会连带打挂 monitor_quest3 的 10019 上行 / 控制转发 / 15170 三条链路，
# 所以必须自己兜住 —— 降级为「voice 功能禁用」。
_voice_command_class = None
_voice_command_resolved = False


class MountResult(enum.IntEnum):
    """``mount_voice()`` 的三态返回值。

    ``NO_EVENT`` 是常态（每秒 20 次），调用方**不应**据返回值做任何提示。
    """

    MOUNTED = 0    # 已把 pending 事件挂到 robot_state.voice
    NO_EVENT = 1   # 无 pending 或已过期
    ERROR = 2      # 挂载过程异常（pb2 不匹配等）


def _resolve_voice_command_class():
    """惰性解析 ``VoicePromptCommand``；pb2 落后时返回 None（不抛异常）。

    先算到局部变量再一次性发布：否则并发首调时，后进入的线程会看到
    ``_voice_command_resolved == True`` 但 ``_voice_command_class`` 还是 None，
    白丢一次事件（若命中的是 301 就是漏播「机器人已停止」）。
    """
    global _voice_command_class, _voice_command_resolved
    if _voice_command_resolved:
        return _voice_command_class

    try:
        resolved = robot_state_pb2.VoicePromptCommand  # type: ignore[attr-defined]
    except AttributeError:
        resolved = None

    _voice_command_class = resolved
    _voice_command_resolved = True
    return resolved


def voice_command_available():
    """``protos/robot_state_pb2.py`` 是否带 VoicePromptCommand。

    server 启动时用它探测 pb2 是否落后：落后时事件会被静默丢弃，需要一条告警，
    否则只有「15170 正常但头显没声音」这一个现象。
    """
    return _resolve_voice_command_class() is not None


def is_valid_voice_code(code):
    """``code`` 是否落在协议定义的三段有效区间内。"""
    return any(low <= code <= high for low, high in _VOICE_CODE_RANGES)


def _normalize_reason(reason):
    """把 reason 截到「字符 <= 64 且 UTF-8 字节 <= 256」，不劈字符、不留孤立代理。

    清理必须作用在**返回值**上：只算一个干净的副本而返回原串，孤立代理字符仍会
    进 protobuf 赋值并抛 UnicodeEncodeError，被 ``push()`` 的兜底 except 吞成 False
    —— 一条（可能是 301 停止播报的）事件就静默丢了。
    """
    if not isinstance(reason, str):
        return ''
    # 按字符截断，errors='ignore' 同时吃掉入参自带的孤立代理字符。
    # 64 码点最多 256 字节，无需再做字节截断。
    return reason[:_REASON_MAX_CHARS].encode('utf-8', 'ignore').decode('utf-8', 'ignore')


class VoicePromptSlot:
    """机器人 -> Quest 语音事件槽（单槽 + 1.5s 重发窗口）。

    线程模型：``push()`` 由 ROS 回调线程调用，``snapshot()`` 由 20Hz 发布线程
    调用；两者只共享一把 ``threading.Lock``，锁内不做序列化、不做 I/O、
    不调用 ROS。

    所有失败都通过返回值表达（``push`` 返回 False、``snapshot`` 返回 None），
    不写日志、不抛异常 —— 日志与告警是调用方（ROS 节点）的事。
    """

    RESEND_WINDOW_SEC = 1.5

    def __init__(self, clock=time.monotonic):
        """clock: 单调时钟注入点（测试推进假时钟，生产用 time.monotonic）。"""
        self._clock = clock
        self._lock = threading.Lock()
        self._event_seq = 0
        self._pending = None
        self._expire_at = 0.0
        self._sent_frames = 0     # 当前 pending 已经下发的帧数
        self._deferred = None     # 被推迟的新事件（等高优 pending 发满最小帧数）

    def push(self, code, priority=0, interrupt=False, ttl_ms=2000, reason=''):
        """投递一条新语音事件（单槽，最后写入胜出）。

        ``event_seq`` 取单调时钟纳秒值，同一时刻连发也保证严格递增。

        Returns:
            True  事件已入槽（``event_seq`` 递增，重发窗口从本次重置）
            False 被忽略（``code == 0``、参数非法、或 pb2 不匹配）

        线程安全；不抛异常。
        """
        try:
            command_class = _resolve_voice_command_class()
            if command_class is None:
                return False

            if not isinstance(code, int) or isinstance(code, bool):
                return False
            if code == 0:
                # 高频震动占位：不递增序号、不替换 pending、不刷新窗口。
                return False
            if not is_valid_voice_code(code):
                return False

            # priority 只是 Quest 静音策略的元数据，丢弃整条会连带丢掉 301
            # 「机器人已停止」这类安全播报；与 ttl_ms 一致，越界回落而不丢事件。
            if not isinstance(priority, int) or isinstance(priority, bool):
                priority = 0
            elif not 0 <= priority <= 2:
                priority = min(max(priority, 0), 2)

            if not isinstance(ttl_ms, int) or isinstance(ttl_ms, bool) \
                    or not 1 <= ttl_ms <= 60000:
                ttl_ms = 2000

            cmd = command_class()
            cmd.voice_code = code
            cmd.priority = priority
            cmd.interrupt = bool(interrupt)
            cmd.ttl_ms = ttl_ms
            cmd.reason = _normalize_reason(reason)

            with self._lock:
                # event_seq 由单调时钟派生：跨进程重启不回退，避免接收端把重启后的
                # 新事件当成重复丢掉。同一时刻多次 push 由守卫保证严格递增；
                # 只有整机重启才会回退，而重启必然超过接收端的换会话阈值。
                now_ns = int(self._clock() * _NS_PER_SEC)
                self._event_seq = now_ns if now_ns > self._event_seq else self._event_seq + 1
                cmd.event_seq = self._event_seq

                pending = self._pending
                if (pending is not None
                        and self._sent_frames < _MIN_PROTECTED_FRAMES
                        and priority < pending.priority):
                    # 在途的高优事件还没发满最小帧数：把新事件推迟到它之后，
                    # 而不是覆盖它。否则同一次状态联动里后发的低优提示会把
                    # 301「机器人已停止」挤掉，Quest 一帧都收不到。
                    self._deferred = cmd
                    return True

                self._pending = cmd
                self._deferred = None
                self._sent_frames = 0
                self._expire_at = self._clock() + self.RESEND_WINDOW_SEC
            return True
        except Exception:  # 保护 ROS 回调线程
            return False

    def snapshot(self):
        """窗口内返回同一 ``event_seq`` 的新消息副本；无 pending 或已过期返回 None。

        Returns:
            ``protos.robot_state_pb2.VoicePromptCommand`` 副本，或 None

        线程安全；不抛异常。

        分配：窗口内每 20Hz tick 在**锁内** new 一条 6 字段消息并 CopyFrom（约 30 次/1.5s，
        无 I/O、无 ROS 调用）；这是为了不让调用方拿到会被后续 push 改写的共享对象。
        """
        try:
            command_class = _resolve_voice_command_class()
            if command_class is None:
                return None
            with self._lock:
                now = self._clock()
                if self._pending is not None and now >= self._expire_at:
                    self._pending = None
                    self._sent_frames = 0
                if self._pending is None:
                    if self._deferred is None:
                        return None
                    # 窗口已空：把被推迟的事件提上来，重新起算窗口。
                    self._pending = self._deferred
                    self._deferred = None
                    self._sent_frames = 0
                    self._expire_at = now + self.RESEND_WINDOW_SEC

                snapshot = command_class()
                snapshot.CopyFrom(self._pending)
                self._sent_frames += 1
                if self._sent_frames >= _MIN_PROTECTED_FRAMES and self._deferred is not None:
                    self._pending = self._deferred
                    self._deferred = None
                    self._sent_frames = 0
                    self._expire_at = now + self.RESEND_WINDOW_SEC
                return snapshot
        except Exception:  # 保护 20Hz 发布循环
            return None


def mount_voice(robot_state, slot) -> MountResult:
    """把 slot 的 pending 事件挂到 ``robot_state.voice``。

    **不抛异常**。调用方不应据返回值做任何提示（``NO_EVENT`` 是常态，每秒 20 次）。

    Args:
        robot_state: ``protos.robot_state_pb2.RobotState`` 实例
        slot: ``VoicePromptSlot`` 实例

    Returns:
        ``MountResult`` 三态
    """
    try:
        snapshot = slot.snapshot()
    except Exception:  # snapshot() 已保证不抛，这里兜底
        return MountResult.ERROR

    if snapshot is None:
        return MountResult.NO_EVENT

    try:
        robot_state.voice.CopyFrom(snapshot)
    except Exception:
        # 只丢 voice 字段，其余字段（关节/末端/力反馈）不受影响。
        return MountResult.ERROR

    return MountResult.MOUNTED
