"""PICO v248 诊断与对时层：流 4 去重丢包统计、稳健时钟对时与 DiagnosticResult 组装。

职责边界：
- Stream4Tracker：统计去重后的实收帧数、乱序数、单调高水位与 200 帧滑动窗口丢包率；
- RobustClockSyncModel：通过 2/0 <-> 3/0 对表拟合 PICO 与机器人的时钟映射，计算单向时延供头显展示
  （仅用于诊断面板，不参与下游控制映射）；
- PicoDiagnostics：管理首帧立回 + 80 ms 节流回执与 50 ms / 1 s 对时采样节奏。
"""

from collections import deque
import heapq
import math
import statistics
from typing import Deque, Dict, List, Optional, Set, Tuple

from . import pico_diagnostics_pb2 as diag_pb
from .adapter import PDT1_VERSION, STREAM_RIGID, Pdt1Header

_NS_PER_MS = 1_000_000
DIAG_INTERVAL_NS = 80 * _NS_PER_MS               # 50-100 ms 收帧进度回执周期
SYNC_FAST_INTERVAL_NS = 50 * _NS_PER_MS          # 对时未收敛前 50 ms 采样
SYNC_STEADY_INTERVAL_NS = 1000 * _NS_PER_MS      # 对时收敛后 1 s 维护

# sint64 / uint64 合法边界（防止异常拟合或畸形时间戳导致 protobuf 赋值抛 ValueError）
_INT64_MIN = -(1 << 63)
_INT64_MAX = (1 << 63) - 1
_UINT64_MAX = (1 << 64) - 1


def _clamp_int64(val: int) -> int:
    return max(_INT64_MIN, min(_INT64_MAX, int(val)))


def _clamp_uint64(val: int) -> int:
    return max(0, min(_UINT64_MAX, int(val)))


class Stream4Tracker:
    """流 4 有界去重、单调高水位与 O(1) 滑动窗口丢包率统计。"""

    def __init__(self, dedup_capacity: int = 1024, loss_window_size: int = 200):
        self._dedup_cap = max(64, int(dedup_capacity))
        self._loss_win_size = max(16, int(loss_window_size))
        self.reset()

    def reset(self) -> None:
        self.total_received = 0
        self.total_lost = 0
        self.total_duplicates = 0
        self.total_out_of_order = 0
        self.high_water_packet_seq = 0
        self.high_water_stream_seq = 0
        self._window_origin_seq = 0
        self._seen_heap: List[int] = []
        self._seen_set: Set[int] = set()
        self._loss_window: List[int] = []

    def observe(self, packet_seq: int, stream_seq: int) -> bool:
        """记录一帧有效流 4 包，返回是否产生了新的去重收帧进度。"""
        if stream_seq <= 0:
            # 拒绝非法 0 序号重复包刷计数
            return False

        # 拦截早于有界去重窗下界的极旧重传包，防止虚增累计数
        if self.high_water_stream_seq > self._dedup_cap and stream_seq <= self.high_water_stream_seq - self._dedup_cap:
            self.total_duplicates += 1
            return False

        if stream_seq in self._seen_set:
            self.total_duplicates += 1
            return False

        if packet_seq > self.high_water_packet_seq:
            self.high_water_packet_seq = packet_seq

        heapq.heappush(self._seen_heap, stream_seq)
        self._seen_set.add(stream_seq)
        self.total_received += 1

        if self.high_water_stream_seq == 0:
            self.high_water_stream_seq = stream_seq
            self._window_origin_seq = stream_seq
            self._loss_window.clear()
            heapq.heappush(self._loss_window, stream_seq)
            return True

        if stream_seq > self.high_water_stream_seq:
            gap = stream_seq - self.high_water_stream_seq
            self.high_water_stream_seq = stream_seq
            if gap > 10_000:
                self._window_origin_seq = stream_seq
                self._loss_window.clear()
            else:
                self.total_lost += gap - 1
        else:
            self.total_out_of_order += 1
            if self.total_lost > 0:
                self.total_lost -= 1

        # 按序号从小到大淘汰去重集合，确保所有被踢出序号均落入下界拦截区间
        dedup_floor = self.high_water_stream_seq - self._dedup_cap
        while self._seen_heap and (
            self._seen_heap[0] <= dedup_floor or len(self._seen_heap) > self._dedup_cap
        ):
            old = heapq.heappop(self._seen_heap)
            self._seen_set.discard(old)

        min_allowed = max(self._window_origin_seq - 1, self.high_water_stream_seq - self._loss_win_size)
        if stream_seq > min_allowed:
            heapq.heappush(self._loss_window, stream_seq)
        while self._loss_window and (
            self._loss_window[0] <= min_allowed or len(self._loss_window) > self._loss_win_size
        ):
            heapq.heappop(self._loss_window)
        return True

    def total_loss_rate(self) -> float:
        denom = self.total_received + self.total_lost
        if denom <= 0:
            return 0.0
        return max(0.0, min(1.0, float(self.total_lost) / float(denom)))

    def window_stats(self) -> Tuple[int, int, float]:
        if not self._loss_window:
            return 0, 0, 0.0
        uniq = len(self._loss_window)
        win_start = max(self._window_origin_seq, self.high_water_stream_seq - self._loss_win_size + 1)
        expected = max(uniq, self.high_water_stream_seq - win_start + 1)
        lost = max(0, expected - uniq)
        denom = uniq + lost
        rate = max(0.0, min(1.0, float(lost) / float(denom))) if denom > 0 else 0.0
        return uniq, lost, rate


class RobustClockSyncModel:
    """稳健时钟同步模型（防负 RTT 污染、防大时间戳 OLS 溢出、防重放）。"""

    def __init__(
        self,
        min_valid_samples: int = 12,
        max_valid_rtt_ns: int = 20_000_000,
        max_valid_residual_ns: int = 5_000_000,
        max_pending: int = 64,
    ):
        self.min_valid_samples = max(4, int(min_valid_samples))
        self.max_valid_rtt_ns = max(1, int(max_valid_rtt_ns))
        self.max_valid_residual_ns = max(1, int(max_valid_residual_ns))
        self._max_pending = max(8, int(max_pending))
        self.reset()

    def reset(self) -> None:
        self.samples: Deque[dict] = deque(maxlen=240)
        self._pending: Dict[int, int] = {}
        self._pending_order: Deque[int] = deque()
        self.sync_sequence = 0
        self.version = 0
        self.valid = False
        self.slope = 1.0
        self.offset_ns = 0
        self._x0 = 0
        self._y0 = 0
        self._centered_intercept = 0.0
        self.last_sync_rtt_ns = 0
        self.last_residual_ns = 0
        self.residual_p95_ns = 0

    def register_request(self, t1_ns: int) -> int:
        self.sync_sequence += 1
        seq = self.sync_sequence
        if len(self._pending_order) >= self._max_pending:
            old = self._pending_order.popleft()
            self._pending.pop(old, None)
        self._pending[seq] = int(t1_ns)
        self._pending_order.append(seq)
        return seq

    def observe_response(
        self,
        sync_seq: int,
        echoed_t1_ns: int,
        t2_pico_rx_ns: int,
        t3_pico_tx_ns: int,
        t4_robot_rx_ns: int,
    ) -> bool:
        t1 = self._pending.pop(int(sync_seq), None)
        if t1 is None:
            return False
        if echoed_t1_ns not in (0, t1):
            return False
        t2 = int(t2_pico_rx_ns)
        t3 = int(t3_pico_tx_ns)
        t4 = int(t4_robot_rx_ns)
        if (
            t1 <= 0 or t2 <= 0 or t3 <= 0
            or t1 > _INT64_MAX or t2 > _INT64_MAX or t3 > _INT64_MAX or t4 > _INT64_MAX
            or t4 < t1 or t3 < t2
        ):
            return False
        raw_rtt = (t4 - t1) - (t3 - t2)
        if raw_rtt < 0 or raw_rtt > self.max_valid_rtt_ns:
            return False

        mid_robot = (t1 + t4) // 2
        mid_pico = (t2 + t3) // 2
        self.last_sync_rtt_ns = raw_rtt
        self.samples.append({
            "x": mid_pico,
            "y": mid_robot,
            "rtt": raw_rtt,
            "offset": mid_robot - mid_pico,
        })
        self._refit(mid_pico, mid_robot)
        return True

    def _refit(self, latest_x: int, latest_y: int) -> None:
        if len(self.samples) < self.min_valid_samples:
            self.valid = False
            if self.samples:
                self.offset_ns = _clamp_int64(int(statistics.median(s["offset"] for s in self.samples)))
            return

        # 先按 offset 中位数 + MAD 过滤单点时钟跳变离群样本，再按低 RTT 选前 60%
        offsets = [s["offset"] for s in self.samples]
        med_off = int(statistics.median(offsets))
        mad = int(statistics.median(abs(o - med_off) for o in offsets))
        off_gate = max(20 * _NS_PER_MS, 5 * mad)
        clean_samples = [s for s in self.samples if abs(s["offset"] - med_off) <= off_gate]
        if len(clean_samples) < self.min_valid_samples:
            self.valid = False
            self.offset_ns = _clamp_int64(med_off)
            return

        sorted_s = sorted(clean_samples, key=lambda s: s["rtt"])
        keep_n = max(self.min_valid_samples, int(math.ceil(len(sorted_s) * 0.6)))
        kept = sorted_s[:keep_n]

        # 使用按 x 排序的中位样本作为拟合原点，防止单个极端点拉大浮点量化误差
        kept_by_x = sorted(kept, key=lambda s: s["x"])
        mid_sample = kept_by_x[len(kept_by_x) // 2]
        x0 = mid_sample["x"]
        y0 = mid_sample["y"]
        dxs = [float(s["x"] - x0) for s in kept]
        dys = [float(s["y"] - y0) for s in kept]
        dx_mean = sum(dxs) / len(dxs)
        dy_mean = sum(dys) / len(dys)
        denom = sum((dx - dx_mean) ** 2 for dx in dxs)

        if denom <= 0.0:
            slope = 1.0
        else:
            slope = sum((dx - dx_mean) * (dy - dy_mean) for dx, dy in zip(dxs, dys)) / denom

        if not math.isfinite(slope) or not (0.999 <= slope <= 1.001):
            slope = 1.0
            c_intercept = float(statistics.median(dy - dx for dx, dy in zip(dxs, dys)))
        else:
            c_intercept = dy_mean - slope * dx_mean

        residuals = [int(round(dy - (slope * dx + c_intercept))) for dx, dy in zip(dxs, dys)]
        abs_res = sorted(abs(r) for r in residuals)
        p95_idx = min(len(abs_res) - 1, max(0, int(math.ceil(len(abs_res) * 0.95)) - 1))
        p95 = abs_res[p95_idx]

        global_offset = int(round((y0 - slope * x0) + c_intercept))
        if not (_INT64_MIN <= global_offset <= _INT64_MAX):
            self.valid = False
            return

        self._x0 = x0
        self._y0 = y0
        self._centered_intercept = c_intercept
        self.slope = slope
        self.offset_ns = global_offset
        self.residual_p95_ns = int(p95)
        latest_pred = self._x0_map(latest_x)
        self.last_residual_ns = _clamp_int64(latest_y - latest_pred)

        is_valid = p95 <= self.max_valid_residual_ns
        if is_valid:
            self.version += 1
        self.valid = is_valid

    def _x0_map(self, pico_ns: int) -> int:
        return int(round(self._y0 + self.slope * float(pico_ns - self._x0) + self._centered_intercept))

    def map_pico_to_robot(self, pico_monotonic_ns: int) -> Optional[int]:
        if not self.valid or pico_monotonic_ns <= 0:
            return None
        return self._x0_map(int(pico_monotonic_ns))

    def fill_status_pb(self, pb: diag_pb.ClockModelStatus) -> None:
        pb.clock_model_version = int(self.version)
        pb.valid = bool(self.valid)
        pb.slope = float(self.slope)
        pb.offset_ns = _clamp_int64(self.offset_ns)
        pb.sample_count = len(self.samples)
        pb.last_sync_rtt_ns = _clamp_uint64(self.last_sync_rtt_ns)
        pb.last_residual_ns = _clamp_int64(self.last_residual_ns)
        pb.residual_p95_ns = _clamp_uint64(self.residual_p95_ns)


class PicoDiagnostics:
    """整合流 4 进度回执与时钟同步采样节拍。"""

    def __init__(self):
        self.stream4 = Stream4Tracker()
        self.clock_sync = RobustClockSyncModel()
        self._last_frame_latency_ns: Optional[int] = None
        self._parse_failed_packets = 0
        self._unauthorized_dropped_packets = 0
        self._diag_dirty = False
        self._diag_first_sent = False
        self._next_diag_ns = 0
        self._next_sync_ns = 0

    def reset(self) -> None:
        self.stream4.reset()
        self.clock_sync.reset()
        self._last_frame_latency_ns = None
        self._parse_failed_packets = 0
        self._unauthorized_dropped_packets = 0
        self._diag_dirty = False
        self._diag_first_sent = False
        self._next_diag_ns = 0
        self._next_sync_ns = 0

    def record_parse_failed(self) -> None:
        self._parse_failed_packets += 1

    def record_unauthorized_dropped(self) -> None:
        self._unauthorized_dropped_packets += 1

    def start(self, now_ns: int) -> None:
        self._next_sync_ns = now_ns

    def observe_rigid_frame(self, header: Pdt1Header, recv_ns: int) -> bool:
        """记录流 4 收帧并更新单向延迟估计；若为首帧需立即回传 DiagnosticResult 返回 True。"""
        progressed = self.stream4.observe(header.packet_sequence, header.stream_sequence)
        if not progressed:
            return False
        if header.stream_sequence <= 0 or header.stream_sequence == self.stream4.high_water_stream_seq:
            mapped_send = self.clock_sync.map_pico_to_robot(header.send_monotonic_ns)
            if mapped_send is not None:
                raw_latency = recv_ns - mapped_send
                # 允许 <= 5 ms 微小负对时抖动钳 0；明显负偏或超 5 s 异常标为无效，不谎报 0 ms
                if -5 * _NS_PER_MS <= raw_latency <= 5_000 * _NS_PER_MS:
                    self._last_frame_latency_ns = _clamp_uint64(raw_latency)
                else:
                    self._last_frame_latency_ns = None
            else:
                self._last_frame_latency_ns = None
        if not self._diag_first_sent:
            self._diag_first_sent = True
            self._diag_dirty = False
            self._next_diag_ns = recv_ns + DIAG_INTERVAL_NS
            return True
        self._diag_dirty = True
        return False

    def observe_clock_sync_response(
        self, resp: diag_pb.ClockSyncResponse, header: Pdt1Header, recv_ns: int
    ) -> bool:
        return self.clock_sync.observe_response(
            sync_seq=resp.sync_sequence,
            echoed_t1_ns=resp.ubuntu_send_monotonic_ns,
            t2_pico_rx_ns=resp.pico_receive_monotonic_ns,
            t3_pico_tx_ns=header.send_monotonic_ns,
            t4_robot_rx_ns=recv_ns,
        )

    def pop_diag_due(self, now_ns: int) -> bool:
        if self._diag_dirty and now_ns >= self._next_diag_ns:
            self._diag_dirty = False
            self._next_diag_ns = now_ns + DIAG_INTERVAL_NS
            return True
        return False

    def pop_sync_due(self, now_ns: int) -> bool:
        if now_ns >= self._next_sync_ns:
            interval = SYNC_STEADY_INTERVAL_NS if self.clock_sync.valid else SYNC_FAST_INTERVAL_NS
            self._next_sync_ns = now_ns + interval
            return True
        return False

    def next_deadlines_ns(self) -> List[int]:
        out = [self._next_sync_ns]
        if self._diag_dirty:
            out.append(self._next_diag_ns)
        return out

    def build_diagnostic_result_payload(self, session_uuid: bytes) -> Optional[bytes]:
        if self.stream4.total_received <= 0:
            return None
        res = diag_pb.DiagnosticResult()
        res.protocol_version = PDT1_VERSION
        res.session_uuid = session_uuid
        res.stream = STREAM_RIGID
        res.packet_sequence = self.stream4.high_water_packet_seq
        res.stream_sequence = self.stream4.high_water_stream_seq
        self.clock_sync.fill_status_pb(res.clock_model)
        if self.clock_sync.valid and self._last_frame_latency_ns is not None:
            res.latency_valid = True
            res.one_way_latency_ns = _clamp_uint64(self._last_frame_latency_ns)
        else:
            res.latency_valid = False
        win_rx, win_lost, win_loss_rate = self.stream4.window_stats()
        res.window_received_packets = win_rx
        res.window_lost_packets = win_lost
        res.window_loss_rate = win_loss_rate
        res.total_received_packets = self.stream4.total_received
        res.total_lost_packets = self.stream4.total_lost
        res.total_loss_rate = self.stream4.total_loss_rate()
        res.out_of_order_packets = self.stream4.total_out_of_order
        res.duplicate_packets = self.stream4.total_duplicates
        res.parse_failed_packets = self._parse_failed_packets
        res.unauthorized_dropped_packets = self._unauthorized_dropped_packets
        return res.SerializeToString()

    def build_clock_sync_request_payload(self, session_uuid: bytes, now_ns: int) -> bytes:
        sync_seq = self.clock_sync.register_request(now_ns)
        req = diag_pb.ClockSyncRequest()
        req.protocol_version = PDT1_VERSION
        req.session_uuid = session_uuid
        req.sync_sequence = sync_seq
        return req.SerializeToString()
