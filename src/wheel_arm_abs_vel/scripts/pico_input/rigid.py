"""PICO v248 ROS 接线层：UDP 12345 select.poll() 事件循环与 ROS 话题桥接。

职责边界：
- 订阅 /wheel_arm/vr_haptic_event 与 /quest3/voice_prompt，经非阻塞唤醒管道驱动即时发包；
- 发布 /wheel_arm/vr_rigid_frame、/quest_joystick_data 与 /wheel_arm/vr_session_end；
- 后台线程异步更新 /quest3/connected，避免阻塞实时 UDP 循环；
- 协议编解码、会话生命周期、震动语音与诊断对时分别位于 adapter.py / session.py / feedback.py / diagnostics.py。
"""
import select
import socket
import threading
import time
from typing import Optional

import rospy
from kuavo_msgs.msg import JoySticks
from std_msgs.msg import Int64
from wheel_arm_abs_vel.msg import VrHapticEvent, VrRigidTeleopFrame

try:
    from kuavo_msgs.msg import VoicePromptEvent  # type: ignore
except (ImportError, AttributeError, TypeError):
    VoicePromptEvent = None

from .adapter import convert  # noqa: F401 - 对外继续导出 convert 保持兼容
from .discovery import announce, discovery_pairs
from .session import PicoV248Session, STATE_IDLE

_MAX_RX_BATCH = 64


class _AsyncConnectedParamWriter:
    """后台异步更新 /quest3/connected，避免同步 XML-RPC 阻塞 UDP 主循环。"""

    def __init__(self, stop_event: threading.Event):
        self._stop = stop_event
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending: Optional[bool] = None
        self._thread = threading.Thread(target=self._run, daemon=True, name="pico-conn-param")
        self._thread.start()

    def set(self, value: bool) -> None:
        with self._cond:
            self._pending = bool(value)
            self._cond.notify()

    def close(self) -> None:
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=0.5)

    def _run(self) -> None:
        while True:
            with self._cond:
                while self._pending is None and not self._stop.is_set():
                    self._cond.wait(timeout=0.2)
                if self._pending is None and self._stop.is_set():
                    return
                val = self._pending
                self._pending = None
            try:
                rospy.set_param("/quest3/connected", val)
            except Exception:  # noqa: BLE001 - roscore 关闭期间绝不打挂节点
                pass


def run():
    if not hasattr(VrRigidTeleopFrame, "gateway_session_id"):
        raise RuntimeError(
            "VrRigidTeleopFrame 缺少 gateway_session_id 字段，请先重新编译 wheel_arm_abs_vel 消息后再启动 monitor_pico.py"
        )
    pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=1)
    joy = rospy.Publisher("/quest_joystick_data", JoySticks, queue_size=1)
    session_end_pub = rospy.Publisher("/wheel_arm/vr_session_end", Int64, queue_size=4)
    configured_peer = rospy.get_param("~peer_ip", "")
    pairs = discovery_pairs(rospy.get_param("~advertise_ip", ""), rospy.get_param("~broadcast_ip", ""))
    stop = threading.Event()
    wake_rx, wake_tx = socket.socketpair()
    wake_rx.setblocking(False)
    wake_tx.setblocking(False)

    def signal_wake() -> None:
        try:
            wake_tx.send(b"\x01")
        except (BlockingIOError, OSError, ValueError):
            pass

    def on_shutdown() -> None:
        stop.set()
        signal_wake()

    rospy.on_shutdown(on_shutdown)

    def advertise() -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as adv_sock:
            adv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            while not stop.is_set() and not rospy.is_shutdown():
                try:
                    eef_type = rospy.get_param("/end_effector_type", "qiangnao")
                except Exception:  # noqa: BLE001 - roscore 关闭期间回退默认值
                    eef_type = "qiangnao"
                announce(
                    adv_sock,
                    pairs,
                    eef_type,
                    lambda local, error: rospy.logwarn_throttle(
                        5.0, "PICO discovery broadcast %s failed: %s", local, error
                    ),
                )
                stop.wait(1.0)

    threading.Thread(target=advertise, daemon=True, name="pico-advertise").start()
    conn_writer = _AsyncConnectedParamWriter(stop)
    conn_writer.set(False)

    session_lock = threading.Lock()
    session = PicoV248Session(configured_peer=configured_peer)

    def on_haptic_event(ev) -> None:
        with session_lock:
            now_ns = time.monotonic_ns()
            session.push_feedback(
                now_ns=now_ns,
                hand_mask=int(getattr(ev, "hand_mask", 0)),
                pattern=int(getattr(ev, "pattern", 0)),
                amplitude=float(getattr(ev, "amplitude", 0.0)),
                pulse_ms=int(getattr(ev, "pulse_ms", 0)),
                gap_ms=int(getattr(ev, "gap_ms", 0)),
                pulse_count=int(getattr(ev, "pulse_count", 1)),
                priority=int(getattr(ev, "priority", 0)),
                reason=getattr(ev, "reason", ""),
                voice_code=int(getattr(ev, "voice_code", 0)),
                voice_interrupt=bool(getattr(ev, "voice_interrupt", False)),
                voice_ttl_ms=int(getattr(ev, "voice_ttl_ms", 0)),
                throttle_rejects=True,
            )
            need_wake = session.feedback.pacer.has_immediate_due()
        if need_wake:
            signal_wake()

    def on_voice_event(ev) -> None:
        with session_lock:
            now_ns = time.monotonic_ns()
            session.push_feedback(
                now_ns=now_ns,
                priority=int(getattr(ev, "priority", 0)),
                reason=getattr(ev, "reason", ""),
                voice_code=int(getattr(ev, "voice_code", 0)),
                voice_interrupt=bool(getattr(ev, "interrupt", False)),
                voice_ttl_ms=int(getattr(ev, "ttl_ms", 0)),
                throttle_rejects=True,
            )
            need_wake = session.feedback.pacer.has_immediate_due()
        if need_wake:
            signal_wake()

    haptic_sub = rospy.Subscriber("/wheel_arm/vr_haptic_event", VrHapticEvent, on_haptic_event, queue_size=16)
    voice_sub = None
    if VoicePromptEvent is not None:
        voice_sub = rospy.Subscriber("/quest3/voice_prompt", VoicePromptEvent, on_voice_event, queue_size=16)
    else:
        rospy.logwarn("kuavo_msgs/VoicePromptEvent unavailable; /quest3/voice_prompt bridge disabled")

    previous = None
    last_published_rx_ns = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((rospy.get_param("~bind_address", "0.0.0.0"), int(rospy.get_param("~port", 12345))))
        sock.setblocking(False)
        poller = select.poll()
        poller.register(sock.fileno(), select.POLLIN)
        poller.register(wake_rx.fileno(), select.POLLIN)

        def send_packets(packets) -> None:
            for pkt in packets:
                try:
                    sock.sendto(pkt.payload, pkt.addr)
                except OSError as error:
                    rospy.logwarn_throttle(2.0, "PICO UDP send to %s failed: %s", pkt.addr, error)

        def apply_events(ev) -> None:
            nonlocal previous, last_published_rx_ns
            for warn in ev.warnings:
                rospy.logwarn_throttle(2.0, "%s", warn)
            if ev.reset_frame_continuity:
                previous = None
            if ev.session_end_ns is not None:
                end_ns = max(int(ev.session_end_ns), last_published_rx_ns + 1)
                last_published_rx_ns = end_ns
                session_end_pub.publish(Int64(data=end_ns))
            if ev.connected_changed is not None:
                conn_writer.set(ev.connected_changed)
            if ev.rigid_vrdata is not None:
                try:
                    out = convert(ev.rigid_vrdata, ev.rigid_recv_ns)
                except (ValueError, OverflowError) as error:
                    rospy.logwarn_throttle(2.0, "Invalid rigid PICO packet: %s", error)
                    return
                if previous is not None and (
                    out.tracking_epoch < previous.tracking_epoch
                    or out.frame_seq <= previous.frame_seq
                    or out.pose_time_ns <= previous.pose_time_ns
                    or out.send_time_ns <= previous.send_time_ns
                ):
                    return
                if out.receive_time_ns <= last_published_rx_ns:
                    out.receive_time_ns = last_published_rx_ns + 1
                out.gateway_session_id = int(ev.gateway_session_id)
                last_published_rx_ns = out.receive_time_ns
                previous = out
                pub.publish(out)
                joy.publish(out.buttons)
                with session_lock:
                    conn_changed = session.mark_frame_accepted(ev.rigid_recv_ns)
                if conn_changed is not None:
                    conn_writer.set(conn_changed)

        try:
            while not stop.is_set() and not rospy.is_shutdown():
                now_ns = time.monotonic_ns()
                with session_lock:
                    timer_pkts, timer_ev, next_deadline_ns = session.poll_timers(now_ns)
                # 先提交本地 ROS 会话事件（如 /wheel_arm/vr_session_end），再发 UDP 应答包，降低双话题乱序风险
                apply_events(timer_ev)
                send_packets(timer_pkts)

                remaining_ns = next_deadline_ns - time.monotonic_ns()
                wait_ms = max(1, (remaining_ns + 999_999) // 1_000_000) if remaining_ns > 0 else 0
                try:
                    ready = poller.poll(wait_ms)
                except InterruptedError:
                    continue

                ready_fds = {fd for fd, _ in ready}
                # 铁律顺序：先彻底排空唤醒管道，再由下一拍 poll_timers 拿锁取槽
                if wake_rx.fileno() in ready_fds:
                    while True:
                        try:
                            if not wake_rx.recv(4096):
                                break
                        except BlockingIOError:
                            break
                        except OSError:
                            break

                if sock.fileno() in ready_fds:
                    for _ in range(_MAX_RX_BATCH):
                        try:
                            raw, addr = sock.recvfrom(65535)
                        except BlockingIOError:
                            break
                        except OSError as error:
                            rospy.logwarn_throttle(2.0, "PICO UDP recv failed: %s", error)
                            break
                        recv_ns = time.monotonic_ns()
                        with session_lock:
                            rx_pkts, rx_ev = session.handle_datagram(raw, addr, recv_ns)
                        apply_events(rx_ev)
                        send_packets(rx_pkts)
        finally:
            stop.set()
            with session_lock:
                had_session = session.state != STATE_IDLE
            if had_session and not rospy.is_shutdown():
                try:
                    end_ns = max(time.monotonic_ns(), last_published_rx_ns + 1)
                    session_end_pub.publish(Int64(data=end_ns))
                except Exception:  # noqa: BLE001 - 节点退出期间不阻断清理
                    pass
            haptic_sub.unregister()
            if voice_sub is not None:
                voice_sub.unregister()
            conn_writer.set(False)
            conn_writer.close()
            wake_tx.close()
            wake_rx.close()
