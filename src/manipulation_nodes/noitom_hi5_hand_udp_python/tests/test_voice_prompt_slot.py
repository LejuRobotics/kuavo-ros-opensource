#!/usr/bin/env python3
# 静态检查豁免（均为静态分析器的已知局限，不是代码问题）：
# - reportMissingImports / reportAttributeAccessIssue：下面用 sys.path.insert 在运行期
#   注入 scripts 目录，且 protoc 生成的 pb2 在运行期才建消息类，静态分析器看不到；
#   实际可导入性由本文件的用例本身证明（`python3 -m unittest tests.test_voice_prompt_slot`）。
# - E402/I001：import 必须放在 sys.path 设置之后。
# pyright: reportMissingImports=false, reportAttributeAccessIssue=false
# ruff: noqa: E402, I001
"""voice_prompt_slot 单元测试。

零 ROS 依赖，只需 protobuf 运行时；验证「单槽、最后写入胜出」与「1.5s 重发窗口」
两条核心语义，以及 voice 挂载故障不得影响 RobotState 其余字段。

运行（cwd = 包根 `noitom_hi5_hand_udp_python`）：

    python3 -m unittest tests.test_voice_prompt_slot -v
"""

import os
import sys
import threading
import unittest

# 包根供 import protos，scripts 供 import voice_prompt_slot；两者都要，
# 否则 python3 tests/test_voice_prompt_slot.py 会报 No module named 'protos'。
_PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, _PKG_ROOT)
sys.path.insert(0, os.path.join(_PKG_ROOT, 'scripts'))

import protos.robot_state_pb2 as robot_state_pb2
import voice_prompt_slot
from voice_prompt_slot import MountResult, VoicePromptSlot, mount_voice


class _FakeClock:
    """可推进的假时钟。"""

    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now


class _RaisingSlot:
    """snapshot() 必抛的替身，用于验证 mount_voice 的故障隔离。"""

    def snapshot(self):
        raise RuntimeError('boom from slot')


class VoicePromptSlotTest(unittest.TestCase):
    # ---- 事件槽语义 ----

    def test_seq_monotonic(self):
        clock = _FakeClock(now=10.0)
        slot = VoicePromptSlot(clock=clock)
        seqs = []
        for _ in range(3):
            self.assertTrue(slot.push(102))
            seqs.append(slot.snapshot().event_seq)
            clock.now += 0.05
        self.assertEqual(seqs, sorted(seqs))
        self.assertEqual(len(set(seqs)), 3, '每次 push 必须得到不同的序号')

    def test_seq_strictly_increases_at_same_instant(self):
        """时钟不动时连发，序号仍须严格递增（接收端按 > 去重）。"""
        slot = VoicePromptSlot(clock=_FakeClock(now=5.0))
        seqs = []
        for _ in range(5):
            self.assertTrue(slot.push(102))
            seqs.append(slot.snapshot().event_seq)
        self.assertEqual(seqs, sorted(set(seqs)))

    def test_seq_survives_process_restart(self):
        """新进程的序号必须大于旧进程的最后一个序号。

        对应接收端规则 event_seq > last_voice_seq：进程重启后序号若回退，
        新事件（含 301「机器人已停止」）会被当成重复丢掉。
        """
        clock = _FakeClock(now=100.0)
        first = VoicePromptSlot(clock=clock)
        first.push(102)
        last_before = first.snapshot().event_seq

        clock.now += 0.3                     # 重启耗时
        second = VoicePromptSlot(clock=clock)  # 模拟新进程
        second.push(103)
        self.assertGreater(second.snapshot().event_seq, last_before)

    def test_resend_window(self):
        clock = _FakeClock()
        slot = VoicePromptSlot(clock=clock)

        self.assertTrue(slot.push(102))
        first = slot.snapshot()
        self.assertIsNotNone(first)

        clock.now += 1.4
        again = slot.snapshot()
        self.assertIsNotNone(again, '1.4s 内应继续重发')
        self.assertEqual(again.event_seq, first.event_seq, '重发必须是同一 event_seq')

        clock.now += 0.2  # 累计 1.6s > 1.5s 窗口
        self.assertIsNone(slot.snapshot(), '超过 1.5s 窗口应停止重发')

    def test_zero_code_no_override(self):
        clock = _FakeClock()
        slot = VoicePromptSlot(clock=clock)

        self.assertTrue(slot.push(102))
        original = slot.snapshot()
        clock.now += 0.5

        # voice_code == 0 是「高频震动占位」：不递增、不替换、不刷新窗口。
        self.assertFalse(slot.push(0))
        still = slot.snapshot()
        self.assertEqual(still.event_seq, original.event_seq)
        self.assertEqual(still.voice_code, 102)

        clock.now += 1.1  # 距首次 push 累计 1.6s，窗口未被 code=0 刷新
        self.assertIsNone(slot.snapshot())

    def test_preempt(self):
        slot = VoicePromptSlot()
        self.assertTrue(slot.push(102))
        first = slot.snapshot()

        # 窗口内收到急停事件：无条件替换并递增序号（尝试 1 的「低优先级丢弃」已否决）
        self.assertTrue(slot.push(301, priority=2, interrupt=True))
        latest = slot.snapshot()
        self.assertEqual(latest.voice_code, 301)
        self.assertEqual(latest.priority, 2)
        self.assertTrue(latest.interrupt)
        self.assertGreater(latest.event_seq, first.event_seq, '抢占事件必须换新序号')

    def test_bounds(self):
        slot = VoicePromptSlot()

        # 非法 code：0 / 保留区间 1~99 / 类型错 都不产生事件
        self.assertFalse(slot.push(0), 'code=0 不应产生事件')
        self.assertFalse(slot.push(7), 'code 1~99 非法')
        self.assertFalse(slot.push('102'), 'code 类型非法应丢弃')

        # priority 越界不丢事件，clamp 到 [0,2]：
        # 丢弃会把 301「机器人已停止」这类安全播报整条吞掉，与 ttl_ms 策略也不一致。
        # 每组用独立 slot：同一槽里高优事件发满 2 帧前，后续低优 push 会被推迟。
        for bad_priority, expected in ((9, 2), (-1, 0), ('2', 0)):
            case = VoicePromptSlot()
            self.assertTrue(case.push(102, priority=bad_priority))
            self.assertEqual(case.snapshot().priority, expected,
                             f'priority={bad_priority!r} 应回落/夹紧到 {expected}')

        # ttl_ms 越界不丢事件，回落默认 2000
        for bad_ttl in (0, 999999):
            case = VoicePromptSlot()
            self.assertTrue(case.push(103, ttl_ms=bad_ttl))
            self.assertEqual(case.snapshot().ttl_ms, 2000)

        # reason 双上限：64 汉字 / 200 emoji 都不劈 UTF-8，且 <= 256 字节
        for text in ('标' * 200, '🎮' * 200):
            self.assertTrue(slot.push(104, reason=text))
            reason = slot.snapshot().reason
            self.assertLessEqual(len(reason), 64)
            self.assertLessEqual(len(reason.encode('utf-8')), 256)

    def test_reason_lone_surrogate_is_cleaned(self):
        """孤立代理字符必须被清掉。

        否则 protobuf 赋值抛 UnicodeEncodeError，被 push() 的兜底 except 吞成 False，
        一条（可能是 301「机器人已停止」的）事件就静默丢了。
        """
        slot = VoicePromptSlot()

        self.assertTrue(slot.push(301, priority=2, interrupt=True, reason='ab\ud800cd'))
        snapshot = slot.snapshot()
        self.assertIsNotNone(snapshot)
        self.assertEqual(snapshot.voice_code, 301)
        self.assertEqual(snapshot.reason, 'abcd')
        snapshot.reason.encode('utf-8')  # 不应抛

    def test_invalid_voice_code_rejected(self):
        """区间外的码必须丢弃，且不得覆盖在途的高优事件。"""
        slot = VoicePromptSlot()
        self.assertTrue(slot.push(301, priority=2, interrupt=True))
        for bad in (109, 200, 206, 300, 309, 999):
            self.assertFalse(slot.push(bad), f'区间外代码 {bad} 应被拒绝')
        self.assertEqual(slot.snapshot().voice_code, 301)

    def test_urgent_event_protected_until_min_frames(self):
        """301 入槽后同一 tick 内来的低优事件不得把它挤掉，2 帧后才提上来。"""
        slot = VoicePromptSlot(clock=_FakeClock(now=1.0))
        self.assertTrue(slot.push(301, priority=2, interrupt=True))
        self.assertTrue(slot.push(104, priority=0))       # 进推迟槽，不覆盖

        first = slot.snapshot()
        second = slot.snapshot()
        third = slot.snapshot()
        self.assertEqual(first.voice_code, 301)
        self.assertEqual(second.voice_code, 301)
        self.assertEqual(third.voice_code, 104, '发满 2 帧后应提升被推迟的事件')
        self.assertGreater(third.event_seq, second.event_seq)

    def test_high_priority_replaces_immediately(self):
        """同优先级或更高优先级不推迟，立刻替换。"""
        slot = VoicePromptSlot()
        self.assertTrue(slot.push(102, priority=0))
        self.assertTrue(slot.push(301, priority=2))
        self.assertEqual(slot.snapshot().voice_code, 301)

    def test_deferred_keeps_latest_only(self):
        """推迟槽只有一个，后到的低优事件覆盖先到的。"""
        slot = VoicePromptSlot()
        slot.push(301, priority=2)
        slot.push(104, priority=0)
        slot.push(106, priority=0)
        slot.snapshot()
        slot.snapshot()
        self.assertEqual(slot.snapshot().voice_code, 106)

    # ---- 挂载与故障隔离 ----

    def test_mount_voice_no_event(self):
        slot = VoicePromptSlot()
        robot_state = robot_state_pb2.RobotState()
        robot_state.joint_state.position.extend([1.0, 2.0])

        for _ in range(20):
            self.assertEqual(mount_voice(robot_state, slot), MountResult.NO_EVENT)

        self.assertFalse(robot_state.HasField('voice'))
        self.assertEqual(list(robot_state.joint_state.position), [1.0, 2.0])

    def test_mount_voice_error_isolated(self):
        robot_state = robot_state_pb2.RobotState()
        robot_state.joint_state.position.extend([1.0, 2.0])
        robot_state.ee_state.position.extend([3.0])

        # 抛异常的 slot 不得让整条 RobotState 构造失败
        self.assertEqual(mount_voice(robot_state, _RaisingSlot()), MountResult.ERROR)

        self.assertFalse(robot_state.HasField('voice'))
        self.assertEqual(list(robot_state.joint_state.position), [1.0, 2.0])
        self.assertEqual(list(robot_state.ee_state.position), [3.0])

    def test_concurrent_push_and_snapshot(self):
        """并发写读的冒烟用例：不抛异常、序号可达总数、读到的码是合法值。

        注意作用边界：做过变异测试（去掉 push/snapshot 里的 with self._lock），
        本用例仍然全绿——CPython 的 GIL 让「丢失自增」这类竞态很难在小规模并发下
        复现，所以它**不能**证明锁正确，只用于挡住明显的崩溃与撕裂回归。锁的必要性
        由代码评审保证，不要以本用例通过作为互斥已验证的依据。
        """
        slot = VoicePromptSlot()
        stop = threading.Event()
        failures = []

        def writer():
            for i in range(3000):
                slot.push(100 + (i % 2))

        def reader():
            last_seq = 0
            while not stop.is_set():
                snapshot = slot.snapshot()
                if snapshot is None:
                    continue
                if snapshot.event_seq < last_seq:
                    failures.append(('seq 回退', last_seq, snapshot.event_seq))
                last_seq = snapshot.event_seq
                if snapshot.voice_code not in (100, 101):
                    failures.append(('code 撕裂', snapshot.voice_code))

        readers = threading.Thread(target=reader, daemon=True)
        readers.start()
        writers = [threading.Thread(target=writer) for _ in range(2)]
        for thread in writers:
            thread.start()
        for thread in writers:
            thread.join()
        stop.set()
        readers.join(timeout=3)

        self.assertEqual(failures, [])
        self.assertGreater(slot.snapshot().event_seq, 0)

    def test_mount_voice_mounted(self):
        slot = VoicePromptSlot()
        robot_state = robot_state_pb2.RobotState()
        robot_state.joint_state.position.extend([1.0])

        self.assertTrue(slot.push(102))
        self.assertEqual(mount_voice(robot_state, slot), MountResult.MOUNTED)
        self.assertTrue(robot_state.HasField('voice'))
        self.assertEqual(robot_state.voice.voice_code, 102)
        self.assertEqual(list(robot_state.joint_state.position), [1.0])

    def test_voice_command_unavailable_degrades(self):
        """pb2 落后（缺 VoicePromptCommand）时降级为禁用，不抛异常。

        对应评审 P2：旧 pb2 曾让 voice_prompt_slot 在导入期抛 AttributeError，
        连带打挂 monitor_quest3 的三条链路。
        """
        saved = (voice_prompt_slot._voice_command_class,
                 voice_prompt_slot._voice_command_resolved,
                 robot_state_pb2.VoicePromptCommand)
        try:
            # 删掉属性，真实触发解析期的 AttributeError（模拟旧 pb2）
            del robot_state_pb2.VoicePromptCommand
            voice_prompt_slot._voice_command_class = None
            voice_prompt_slot._voice_command_resolved = False

            slot = VoicePromptSlot()
            self.assertFalse(slot.push(102), '不可用时 push 应静默返回 False')
            self.assertIsNone(slot.snapshot(), '不可用时 snapshot 应返回 None')
            self.assertEqual(mount_voice(robot_state_pb2.RobotState(), slot), MountResult.NO_EVENT)
        finally:
            robot_state_pb2.VoicePromptCommand = saved[2]
            voice_prompt_slot._voice_command_class = saved[0]
            voice_prompt_slot._voice_command_resolved = saved[1]


if __name__ == '__main__':
    unittest.main()
