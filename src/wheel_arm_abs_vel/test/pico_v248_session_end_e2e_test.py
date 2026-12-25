#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""私有 roscore E2E：验证 PICO v248 主动 END 与 Wi-Fi 断流行为分离。

覆盖两项核心安全场景：
1. 手动 IP START -> X+A 激活 -> 主动发送 END：
   - 立即收到 TeleopResponse(OK, lower_machine)；
   - mapper 立即下发 CONTROL_HOLD + BASE_MODE_LOCKED + arm_release_hold=[True,True]，
     且 receive_time_ns 严格大于上一帧正常目标（确保不被 IK 第 3317 行丢弃）；
   - 持续观测 >= 1.3 s，零 303 连接中断误报。
2. 在线重连 -> X+A 激活 -> 模拟 Wi-Fi 断流停发流 4：
   - 0.32 s 附近 mapper 立刻下发锁底盘 + arm_release_hold=[True,True] 且时间戳严格递增的暂停目标；
   - 1.0 s 附近通过 PICO UDP 12345 收到 voice_code=303 语音包。
"""

import os
import queue
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))

from pico_input import body_tracking_extended_pb2 as bte_pb
from pico_input import pico_diagnostics_pb2 as diag_pb
import rigid_control_state as TeleopTcpTarget
from pico_input.adapter import (
    MSG_RIGID_PROFILE_REQUEST,
    MSG_RIGID_PROFILE_RESPONSE,
    MSG_VRDATA,
    STREAM_BUSINESS,
    STREAM_CONTROL,
    STREAM_RIGID,
    pack_pdt1,
    unpack_pdt1,
)


def _free_port(sock_type=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, sock_type) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _wait_for_port(port, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"roscore on port {port} did not become ready")


def _run_fixture():
    import rospy
    from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
    from std_msgs.msg import Int64
    from wheel_arm_abs_vel.msg import RigidTeleopAnchor, RigidTeleopTarget, VrHapticEvent, VrRigidTeleopFrame

    rospy.init_node("pico_v248_session_end_e2e_fixture", anonymous=True, disable_signals=True)
    services = [
        rospy.Service(name, changeArmCtrlMode, lambda _req: changeArmCtrlModeResponse(result=True))
        for name in ("/wheel_arm_change_arm_ctrl_mode", "/change_arm_ctrl_mode")
    ]
    anchor_pub = rospy.Publisher("/wheel_arm/rigid_anchor", RigidTeleopAnchor, queue_size=1)
    stale_end_pub = rospy.Publisher("/wheel_arm/vr_session_end", Int64, queue_size=4)
    direct_frame_pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=4)
    seen_frames = queue.Queue()
    f_sub = rospy.Subscriber("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, seen_frames.put, queue_size=64)
    targets = queue.Queue()
    haptics = queue.Queue()
    t_sub = rospy.Subscriber("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, targets.put, queue_size=64)
    h_sub = rospy.Subscriber("/wheel_arm/vr_haptic_event", VrHapticEvent, haptics.put, queue_size=64)

    udp_port = _free_port(socket.SOCK_DGRAM)
    anchor = RigidTeleopAnchor()
    anchor.header.frame_id = "ik_session_base_world"
    anchor.tcp_pose[0].orientation.w = anchor.tcp_pose[1].orientation.w = 1.0
    anchor.tcp_pose[0].position.y = 0.3
    anchor.tcp_pose[1].position.y = -0.3

    procs = []
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.bind(("127.0.0.1", 0))
    server_ep = ("127.0.0.1", udp_port)

    try:
        mapper = subprocess.Popen([
            "rosrun", "wheel_arm_abs_vel", "rigid_controller_mapper_node",
            "_input_source:=pico",
            "_keymap_profile:=dual_mode_grip",
            "_hold_on_stream_loss:=false",
            "_channel_timeout:=0.32",
            "_comm_loss_voice_timeout_s:=1.0",
            "_enable_reachability_base:=true",
        ])
        procs.append(mapper)
        monitor = subprocess.Popen([
            "rosrun", "wheel_arm_abs_vel", "monitor_pico.py",
            "_bind_address:=127.0.0.1",
            "_peer_ip:=127.0.0.1",
            f"_port:={udp_port}",
            "_advertise_ip:=127.0.0.1",
            "_broadcast_ip:=127.0.0.1",
        ])
        procs.append(monitor)

        def negotiate(uuid_bytes, requires_start):
            req = diag_pb.RigidProfile(
                version=2, rigid_field=10, stream=4, observe_only=False, requires_start=requires_start
            )
            pkt = pack_pdt1(
                MSG_RIGID_PROFILE_REQUEST, STREAM_CONTROL, uuid_bytes, req.SerializeToString(),
                packet_sequence=1, stream_sequence=0, send_monotonic_ns=time.monotonic_ns(),
            )
            deadline = time.monotonic() + 8.0
            client.settimeout(0.05)
            while time.monotonic() < deadline:
                client.sendto(pkt, server_ep)
                try:
                    raw, _ = client.recvfrom(4096)
                except socket.timeout:
                    continue
                hdr, body = unpack_pdt1(raw)
                if hdr.message_type == MSG_RIGID_PROFILE_RESPONSE and hdr.session_uuid == uuid_bytes:
                    ack = diag_pb.RigidProfile.FromString(body)
                    assert ack.accepted and ack.HasField("requires_start") and ack.requires_start == requires_start
                    return
            raise AssertionError("PICO v248 negotiate timeout")

        def send_teleop_cmd(uuid_bytes, cmd_type, pkt_seq, expected_msg=None):
            # 先排空之前心跳/重传残留的 UDP 回包，确保精确匹配本次命令的应答
            client.setblocking(False)
            while True:
                try:
                    client.recvfrom(4096)
                except BlockingIOError:
                    break
            client.setblocking(True)
            vr = bte_pb.VRData()
            vr.header.id = pkt_seq
            vr.teleop_command.command = cmd_type
            vr.teleop_command.device_id = "pico-e2e"
            pkt = pack_pdt1(
                MSG_VRDATA, STREAM_BUSINESS, uuid_bytes, vr.SerializeToString(),
                packet_sequence=pkt_seq, stream_sequence=pkt_seq, send_monotonic_ns=time.monotonic_ns(),
            )
            deadline = time.monotonic() + 3.0
            client.settimeout(0.05)
            while time.monotonic() < deadline:
                client.sendto(pkt, server_ep)
                try:
                    raw, _ = client.recvfrom(4096)
                except socket.timeout:
                    continue
                hdr, body = unpack_pdt1(raw)
                if hdr.message_type == MSG_VRDATA and hdr.stream == STREAM_BUSINESS and hdr.session_uuid == uuid_bytes:
                    resp_vr = bte_pb.VRData.FromString(body)
                    if resp_vr.HasField("teleop_response"):
                        if expected_msg is not None and resp_vr.teleop_response.message != expected_msg:
                            continue
                        assert resp_vr.teleop_response.status == bte_pb.TeleopResponse.OK
                        assert resp_vr.teleop_response.responder_id == "lower_machine"
                        return
            raise AssertionError(f"teleop command {cmd_type} ack timeout")

        def make_frame(seq, xa=False, grip=0.0, trigger=0.0, tracking_epoch=1):
            vr = bte_pb.VRData()
            f = vr.rigid_frame
            now_ns = time.monotonic_ns()
            f.pose_time_ns = now_ns
            f.send_time_ns = now_ns + 1_000_000
            f.pose_time_domain = bte_pb.POSE_TIME_MONOTONIC_NOW
            f.frame_seq = seq
            f.tracking_epoch = tracking_epoch
            f.pose_space = bte_pb.CONTROLLER_POSE_GRIP
            f.nominal_rate_hz = 90.0
            f.sync_sequence = seq
            for dev in (f.left_controller, f.right_controller, f.hmd):
                dev.pose_valid = True
                dev.velocity_valid = True
                dev.pose.rot_qw = 1.0
                dev.pose.pos_z = -0.4
            c = vr.controller.controllers
            for side in (c.left, c.right):
                side.input_generation = seq
                side.input_valid = True
                side.thumbstick.extend([0.0, 0.0])
                side.grip_value = grip
                side.trigger_value = trigger
                side.primary_button = xa
            return vr

        def drain_q(q):
            items = []
            while not q.empty():
                items.append(q.get_nowait())
            return items

        def send_frames(uuid_bytes, seq_box, count=8, xa=False, grip=0.0, trigger=0.0, tracking_epoch=1):
            for _ in range(count):
                seq_box[0] += 1
                anchor.generated_monotonic_ns = time.monotonic_ns()
                anchor_pub.publish(anchor)
                vr = make_frame(seq_box[0], xa=xa, grip=grip, trigger=trigger, tracking_epoch=tracking_epoch)
                now_ns = time.monotonic_ns()
                pkt = pack_pdt1(
                    MSG_VRDATA, STREAM_RIGID, uuid_bytes, vr.SerializeToString(),
                    packet_sequence=seq_box[0] + 10, stream_sequence=seq_box[0],
                    capture_monotonic_ns=now_ns, send_monotonic_ns=now_ns,
                )
                client.sendto(pkt, server_ep)
                time.sleep(0.015)

        def stream_until(uuid_bytes, seq_box, pred, xa=False, grip=0.0, trigger=0.0, tracking_epoch=1, timeout=6.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                send_frames(uuid_bytes, seq_box, count=1, xa=xa, grip=grip, trigger=trigger, tracking_epoch=tracking_epoch)
                for item in drain_q(targets):
                    if pred(item):
                        return item
            raise AssertionError("target predicate timed out")

        def wait_topic_connected(topic, timeout=5.0):
            master = rospy.get_master()
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                code, _, state = master.getSystemState()
                if code == 1:
                    pubs, subs, _ = state
                    has_pub = any(t == topic and nodes for t, nodes in pubs)
                    has_sub = any(t == topic and nodes for t, nodes in subs)
                    if has_pub and has_sub:
                        # 给 TCPROS 异步握手留出稳定窗口，避免冷启动首条消息丢失
                        time.sleep(0.25)
                        return
                time.sleep(0.05)
            raise AssertionError(f"ROS topic {topic} did not connect in time")

        wait_topic_connected("/wheel_arm/vr_session_end")
        wait_topic_connected("/wheel_arm/vr_haptic_event")

        # === 场景 1：手动 IP START -> X+A 激活 -> END 立即切 CONTROL_HOLD 且 1.3s 内零 303 ===
        u1 = b"\xa1" * 16
        seq1 = [0]
        negotiate(u1, requires_start=True)
        send_teleop_cmd(u1, bte_pb.TeleopCommand.START, pkt_seq=2, expected_msg="started")
        send_frames(u1, seq1, count=10, xa=False)
        active_t = stream_until(u1, seq1, lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE, xa=True)
        # 确认语音/震动观测通道畅通（收到 X+A 激活语音 102），避免场景 1 负断言空过
        got_102 = False
        ready_deadline = time.monotonic() + 1.0
        while time.monotonic() < ready_deadline and not got_102:
            try:
                if haptics.get(timeout=0.05).voice_code == 102:
                    got_102 = True
            except queue.Empty:
                pass
        assert got_102, "X+A engage did not emit voice 102 on /wheel_arm/vr_haptic_event"
        active_t = stream_until(
            u1, seq1, lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE and not t.arm_release_hold[0],
            xa=False, grip=0.9,
        )
        last_active_rx_ns = active_t.receive_time_ns

        drain_q(targets)
        drain_q(haptics)
        send_teleop_cmd(u1, bte_pb.TeleopCommand.END, pkt_seq=999, expected_msg="ended")

        # Wait for CONTROL_HOLD target with strictly increasing receive_time_ns
        hold_t = None
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and hold_t is None:
            assert all(p.poll() is None for p in procs), "mapper or monitor exited unexpectedly"
            try:
                cand = targets.get(timeout=0.05)
                if cand.control_state == TeleopTcpTarget.CONTROL_HOLD:
                    hold_t = cand
            except queue.Empty:
                pass
        assert hold_t is not None, "END did not emit CONTROL_HOLD target"
        assert hold_t.receive_time_ns > last_active_rx_ns, (
            f"CONTROL_HOLD receive_time_ns ({hold_t.receive_time_ns}) not > last_active ({last_active_rx_ns})"
        )
        assert hold_t.base_control_mode == 0 and list(hold_t.arm_release_hold) == [True, True]

        # Observe >= 1.3 s after END: MUST NOT emit 303 comm_fault!
        observe_until = time.monotonic() + 1.35
        while time.monotonic() < observe_until:
            assert all(p.poll() is None for p in procs), "mapper or monitor exited during END observation"
            for h in drain_q(haptics):
                assert h.voice_code != 303, f"False 303 comm_fault emitted after explicit END: {h}"
            time.sleep(0.05)

        # === 场景 2：在线重连 -> 激活 -> 头显重定位(epoch=2) -> Wi-Fi 断流 0.32s 刹停 + 1.0s 准时经 UDP 12345 收到 303 ===
        u2 = b"\xb2" * 16
        seq2 = [0]
        negotiate(u2, requires_start=False)
        send_frames(u2, seq2, count=10, xa=False)
        active2 = stream_until(u2, seq2, lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE, xa=True)
        # 模拟运行期头显重定位（tracking_epoch 从 1 升为 2）且按住扳机 trigger=0.9：
        # 验证后续断流暂停目标绝不翻转 tracking_epoch，且保留 buttons.trigger 守住末端扳机释放互锁。
        active2 = stream_until(
            u2, seq2, lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE and not t.arm_release_hold[0],
            xa=False, grip=0.9, trigger=0.9, tracking_epoch=2,
        )
        assert active2.tracking_epoch == 1, f"expected effective session epoch 1, got {active2.tracking_epoch}"
        last_active2_rx_ns = active2.receive_time_ns
        drain_q(targets)

        # Stop sending stream 4 (simulate Wi-Fi drop)
        drop_at = time.monotonic()
        pause_t = None
        pause_at = None
        got_303_udp_at = None
        client.settimeout(0.05)
        while time.monotonic() - drop_at < 2.2:
            for cand in drain_q(targets):
                if cand.receive_time_ns > last_active2_rx_ns and cand.base_control_mode == 0 and list(cand.arm_release_hold) == [True, True]:
                    if pause_t is None:
                        pause_t = cand
                        pause_at = time.monotonic() - drop_at
            try:
                raw, _ = client.recvfrom(4096)
                hdr, body = unpack_pdt1(raw)
                if hdr.message_type == MSG_VRDATA and hdr.stream == STREAM_BUSINESS and hdr.session_uuid == u2:
                    vr_in = bte_pb.VRData.FromString(body)
                    if vr_in.HasField("robot_data") and vr_in.robot_data.HasField("voice"):
                        if vr_in.robot_data.voice.voice_code == 303 and got_303_udp_at is None:
                            got_303_udp_at = time.monotonic() - drop_at
            except socket.timeout:
                pass
            if pause_t is not None and got_303_udp_at is not None:
                break

        assert pause_t is not None, "0.32 s stream drop did not emit safe pause target"
        assert 0.25 <= pause_at <= 0.65, f"safe pause timing skewed: {pause_at:.3f}s"
        assert pause_t.tracking_epoch == active2.tracking_epoch, (
            f"safe pause flipped tracking_epoch ({pause_t.tracking_epoch} != {active2.tracking_epoch})"
        )
        assert pause_t.base_realign_seq == active2.base_realign_seq
        assert pause_t.buttons.left_trigger > 0.8 and pause_t.buttons.right_trigger > 0.8, (
            f"safe pause zeroed trigger buttons ({pause_t.buttons.left_trigger}, {pause_t.buttons.right_trigger})"
        )
        assert got_303_udp_at is not None, "1.0 s stream drop did not deliver voice 303 over PICO UDP 12345"
        assert 0.85 <= got_303_udp_at <= 1.35, f"303 delivery timing skewed: {got_303_udp_at:.3f}s"

        # 恢复发帧时保持持续按住 Grip=0.9：应维持同一 session_epoch 且绝不误触发 grip_rising_realign（base_realign_seq 不变）
        drain_q(haptics)
        resumed2 = stream_until(
            u2, seq2,
            lambda t: (
                t.control_state == TeleopTcpTarget.CONTROL_ACTIVE
                and t.receive_time_ns > pause_t.receive_time_ns
                and not t.arm_release_hold[0]
            ),
            xa=False, grip=0.9, tracking_epoch=2,
        )
        assert resumed2.tracking_epoch == active2.tracking_epoch
        assert resumed2.base_realign_seq == active2.base_realign_seq, (
            f"transient stream drop falsely bumped base_realign_seq ({resumed2.base_realign_seq} != {active2.base_realign_seq})"
        )
        # 注入一条时间戳早于当前活跃帧的乱序旧 session_end，验证不会把新会话误打回 CONTROL_HOLD
        pub_dl = time.monotonic() + 2.0
        while stale_end_pub.get_num_connections() < 1 and time.monotonic() < pub_dl:
            time.sleep(0.02)
        assert stale_end_pub.get_num_connections() >= 1, "stale_end_pub did not connect to mapper"
        drain_q(targets)
        stale_end_pub.publish(Int64(data=active2.receive_time_ns))
        time.sleep(0.08)
        after_stale = stream_until(
            u2, seq2, lambda t: t.receive_time_ns > resumed2.receive_time_ns,
            xa=False, grip=0.9, tracking_epoch=2,
        )
        assert after_stale.control_state == TeleopTcpTarget.CONTROL_ACTIVE, (
            f"stale END wrongly dropped active session to state {after_stale.control_state}"
        )
        got_307_ros = False
        got_307_udp = False
        rec_deadline = time.monotonic() + 1.2
        client.settimeout(0.05)
        while time.monotonic() < rec_deadline and not (got_307_ros and got_307_udp):
            for h in drain_q(haptics):
                if h.voice_code == 307:
                    got_307_ros = True
            try:
                raw, _ = client.recvfrom(4096)
                hdr, body = unpack_pdt1(raw)
                if hdr.message_type == MSG_VRDATA and hdr.stream == STREAM_BUSINESS and hdr.session_uuid == u2:
                    vr_in = bte_pb.VRData.FromString(body)
                    if vr_in.HasField("robot_data") and vr_in.robot_data.HasField("voice"):
                        if vr_in.robot_data.voice.voice_code == 307:
                            got_307_udp = True
            except socket.timeout:
                pass
        assert got_307_ros, "stream recovery after 303 did not emit 307 on /wheel_arm/vr_haptic_event"
        assert got_307_udp, "stream recovery after 303 did not deliver voice 307 over PICO UDP 12345"

        # === 场景 3：真正绕开 /wheel_arm/vr_session_end 先行，验证仅凭 gateway_session_id 变化即可强制切回 CONTROL_HOLD ===
        last_seen_frame = None
        for f_item in drain_q(seen_frames):
            last_seen_frame = f_item
        assert last_seen_frame is not None and last_seen_frame.gateway_session_id > 0
        # 构造一条 gateway_session_id+1 且 frame_seq > 旧 last_seq_ 的新会话首帧，直接发往 /wheel_arm/vr_rigid_frame（不发 vr_session_end）
        df_dl = time.monotonic() + 2.0
        while direct_frame_pub.get_num_connections() < 1 and time.monotonic() < df_dl:
            time.sleep(0.02)
        assert direct_frame_pub.get_num_connections() >= 1, "direct_frame_pub did not connect to mapper"
        drain_q(targets)
        ooo_frame = VrRigidTeleopFrame()
        ooo_frame.header.frame_id = "vr_tracking_robot_axes"
        ooo_frame.header.stamp = rospy.Time.now()
        ooo_frame.receive_time_ns = max(time.monotonic_ns(), last_seen_frame.receive_time_ns + 1_000_000)
        ooo_frame.pose_time_ns = last_seen_frame.pose_time_ns + 10_000_000
        ooo_frame.send_time_ns = last_seen_frame.send_time_ns + 10_000_000
        ooo_frame.pose_time_domain = last_seen_frame.pose_time_domain
        ooo_frame.frame_seq = last_seen_frame.frame_seq + 100
        ooo_frame.tracking_epoch = last_seen_frame.tracking_epoch
        ooo_frame.nominal_rate_hz = last_seen_frame.nominal_rate_hz
        ooo_frame.pose_valid = [True, True, True]
        ooo_frame.twist_valid = [True, True, True]
        for i in range(3):
            ooo_frame.pose[i].orientation.w = 1.0
            ooo_frame.pose[i].position.z = -0.4
        ooo_frame.buttons.left_grip = 0.9
        ooo_frame.buttons.right_grip = 0.9
        ooo_frame.gateway_session_id = last_seen_frame.gateway_session_id + 1
        direct_frame_pub.publish(ooo_frame)
        reconn_t = None
        rc_dl = time.monotonic() + 1.5
        while time.monotonic() < rc_dl and reconn_t is None:
            try:
                cand = targets.get(timeout=0.05)
                if cand.frame_seq == ooo_frame.frame_seq:
                    reconn_t = cand
            except queue.Empty:
                pass
        assert reconn_t is not None, "out-of-order gateway_session_id frame produced no target"
        assert reconn_t.control_state == TeleopTcpTarget.CONTROL_HOLD, (
            f"out-of-order new gateway_session_id without vr_session_end skipped X+A into state {reconn_t.control_state}"
        )
        print(
            f"PASS pico_v248_session_end_e2e: END -> CONTROL_HOLD (0 false 303), "
            f"drop -> pause @ {pause_at:.3f}s (epoch={pause_t.tracking_epoch}, trigger preserved) + "
            f"UDP 303 @ {got_303_udp_at:.3f}s + UDP 307 + true out-of-order gateway_session_id -> CONTROL_HOLD"
        )
    finally:
        client.close()
        f_sub.unregister()
        t_sub.unregister()
        h_sub.unregister()
        for srv in services:
            srv.shutdown()
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        rospy.signal_shutdown("e2e complete")


def main():
    if os.environ.get("_PICO_V248_E2E_CHILD") == "1":
        _run_fixture()
        return

    master_port = _free_port(socket.SOCK_STREAM)
    with tempfile.TemporaryDirectory(prefix="pico_v248_e2e_") as td:
        env = os.environ.copy()
        env["ROS_MASTER_URI"] = f"http://127.0.0.1:{master_port}"
        env["ROS_IP"] = "127.0.0.1"
        env.pop("ROS_HOSTNAME", None)
        env["ROS_HOME"] = td
        env["ROS_LOG_DIR"] = td
        env["_PICO_V248_E2E_CHILD"] = "1"
        roscore = subprocess.Popen(
            ["roscore", "-p", str(master_port)],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        try:
            _wait_for_port(master_port)
            subprocess.run([sys.executable, "-B", __file__], env=env, check=True)
        finally:
            try:
                os.killpg(roscore.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                roscore.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(roscore.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                roscore.wait()


if __name__ == "__main__":
    main()
