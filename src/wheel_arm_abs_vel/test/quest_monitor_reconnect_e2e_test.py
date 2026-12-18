#!/usr/bin/env python3
"""Isolated loopback E2E tests for quest_rigid_monitor_node zero-touch VR reconnect.

Runs against a private localhost roscore and ephemeral UDP ports only.
"""
import os
os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
from pathlib import Path
import queue
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client

PKG = Path(__file__).resolve().parents[1]
MAGIC = b"QRT1"


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def compile_proto(tmp_dir: Path):
    subprocess.run(
        ["protoc", f"-I{PKG / 'protos'}", f"--python_out={tmp_dir}", str(PKG / "protos/quest_teleop.proto")],
        check=True,
    )
    sys.path.insert(0, str(tmp_dir))
    import quest_teleop_pb2 as pb
    return pb


def fill_device(dev, route, px, py, pz, pb):
    dev.source = route
    dev.selection = pb.SELECTED
    dev.active = True
    dev.locate_result = 0
    dev.location_flags = 15
    dev.velocity_flags = 3
    dev.pose_valid = True
    dev.velocity_valid = True
    dev.position.x = px
    dev.position.y = py
    dev.position.z = pz
    dev.orientation.w = 1.0
    dev.linear_velocity.x = 0.0
    dev.angular_velocity.z = 0.0


def fill_input(inp, sync_gen):
    inp.valid = True
    inp.sync_generation = sync_gen


def make_motion(pb, session_id: bytes, stream_id: bytes, seq: int, pose_ns: int, epoch: int = 14) -> bytes:
    d = pb.Datagram()
    d.version = 1
    d.session_id = session_id
    d.stream_id = stream_id
    m = d.motion
    m.sample_seq = seq
    m.tx_seq = seq
    m.pose_time_ns = pose_ns
    m.query_end_ns = pose_ns + 100_000
    m.send_time_ns = pose_ns + 200_000
    m.xr_time = pose_ns
    m.sync_generation = seq
    m.tracking_epoch = epoch
    m.reference_space = pb.LOCAL_FLOOR
    fill_device(m.hmd, pb.VIEW, 0.0, 1.5, -0.3, pb)
    fill_device(m.left_grip, pb.HAND, -0.25, 1.1, -0.3, pb)
    fill_device(m.right_grip, pb.HAND, 0.25, 1.1, -0.3, pb)
    fill_input(m.left_input, seq)
    fill_input(m.right_input, seq)
    return MAGIC + d.SerializeToString()


def make_hello_ack(pb, session_id: bytes, stream_id: bytes, accepted: bool, reason: str, hz: float = 120.0) -> bytes:
    d = pb.Datagram()
    d.version = 1
    d.session_id = session_id
    if accepted:
        d.stream_id = stream_id
    d.hello_ack.accepted = accepted
    d.hello_ack.reason = reason
    d.hello_ack.nominal_hz = hz if accepted else 0.0
    return MAGIC + d.SerializeToString()


def start_private_master(tmp_dir: Path):
    port = free_port(socket.SOCK_STREAM)
    env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1", ROS_HOME=str(tmp_dir))
    env.pop("ROS_HOSTNAME", None)
    log_f = open(tmp_dir / "master.log", "w")
    master = subprocess.Popen(
        ["roscore", "-p", str(port)],
        env=env,
        stdout=log_f,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    client = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
    for _ in range(100):
        if master.poll() is not None:
            raise RuntimeError("private roscore exited early")
        try:
            if client.getPid("/quest_reconnect_test")[0] == 1:
                return master, env, log_f
        except OSError:
            pass
        time.sleep(0.1)
    raise RuntimeError("private roscore startup timeout")


def stop_proc(proc):
    if proc is None:
        return
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=3)


def main():
    with tempfile.TemporaryDirectory(prefix="quest-reconnect-e2e-") as td:
        tmp = Path(td)
        pb = compile_proto(tmp)
        master, env, log_f = start_private_master(tmp)
        os.environ.update(ROS_MASTER_URI=env["ROS_MASTER_URI"], ROS_IP="127.0.0.1", ROS_HOME=str(tmp))
        os.environ.pop("ROS_HOSTNAME", None)

        import rospy
        from wheel_arm_abs_vel.msg import VrRigidTeleopFrame

        monitor = None
        monitor2 = None
        try:
            rospy.init_node("quest_reconnect_e2e_fixture", anonymous=True, disable_signals=True)
            frames = queue.Queue()
            sub = rospy.Subscriber("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, frames.put, queue_size=64)

            # Bind mock Quest UDP socket on ephemeral loopback port.
            quest_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            quest_sock.bind(("127.0.0.1", 0))
            quest_port = quest_sock.getsockname()[1]
            quest_sock.settimeout(3.0)

            monitor = subprocess.Popen(
                [
                    "rosrun", "wheel_arm_abs_vel", "quest_rigid_monitor_node",
                    "_peer_ip:=127.0.0.1",
                    f"_port:={quest_port}",
                    "_local_port:=0",
                    "_robot_version:=400062",
                ],
                env=env,
                start_new_session=True,
            )

            # ---- Scenario 1: waiting_native_120hz_routes recovery with stable session_id & zero hi spam ----
            saw_hi_before_qrt1 = False
            saw_hi_after_qrt1 = False
            hello_sessions = []
            peer_addr = None
            stream1 = b"\xA1" * 16
            rejects_sent = 0
            accepted = False
            deadline = time.monotonic() + 8.0
            while not accepted and time.monotonic() < deadline:
                raw, addr = quest_sock.recvfrom(4096)
                peer_addr = addr
                if raw == b"hi":
                    if rejects_sent > 0:
                        saw_hi_after_qrt1 = True
                    else:
                        saw_hi_before_qrt1 = True
                    quest_sock.sendto(b"Message received", addr)
                    continue
                if raw.startswith(MAGIC):
                    d = pb.Datagram()
                    d.ParseFromString(raw[4:])
                    if d.WhichOneof("body") == "hello":
                        hello_sessions.append(d.session_id)
                        if rejects_sent < 3:
                            rejects_sent += 1
                            quest_sock.sendto(
                                make_hello_ack(pb, d.session_id, b"", False, "waiting_native_120hz_routes"),
                                addr,
                            )
                        else:
                            quest_sock.sendto(
                                make_hello_ack(pb, d.session_id, stream1, True, "observation_only", 120.0),
                                addr,
                            )
                            accepted = True
            assert accepted, "Failed to complete QRT1 handshake after waiting_native_120hz_routes"
            assert saw_hi_before_qrt1, "Initial auto probe should still support legacy hi"
            assert not saw_hi_after_qrt1, "Must NOT spam 'hi' once Quest responds with QRT1!"
            assert len(set(hello_sessions)) == 1, f"session_id must stay stable across rejects, got {len(set(hello_sessions))}"
            sess1 = hello_sessions[0]

            # Receive ReceiverStatus heartbeat and stream 10 MotionFrames.
            got_status = False
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end:
                raw, addr = quest_sock.recvfrom(4096)
                if raw.startswith(MAGIC):
                    d = pb.Datagram()
                    d.ParseFromString(raw[4:])
                    if d.WhichOneof("body") == "receiver_status":
                        assert d.session_id == sess1 and d.stream_id == stream1
                        assert d.receiver_status.takeover_active is False
                        got_status = True
                        break
            assert got_status, "Missing initial QRT1 ReceiverStatus"

            pose_ns = 50_000_000_000
            for i in range(1, 11):
                quest_sock.sendto(make_motion(pb, sess1, stream1, 500 + i, pose_ns + i * 8_333_333, epoch=14), peer_addr)
                time.sleep(0.008)

            received_1 = []
            t_end = time.monotonic() + 2.0
            while len(received_1) < 5 and time.monotonic() < t_end:
                try:
                    received_1.append(frames.get(timeout=0.2))
                except queue.Empty:
                    pass
            assert len(received_1) >= 5, f"Expected >=5 VR frames in Scenario 1, got {len(received_1)}"
            last_f1 = received_1[-1]

            # ---- Scenario 2: Headset standby (>1.2s gap) + wake up without restarting VR ----
            time.sleep(1.3)
            # Drain any pending packets, then wait for new QRT1 Hello.
            quest_sock.settimeout(0.05)
            try:
                while True:
                    quest_sock.recvfrom(4096)
            except socket.timeout:
                pass
            quest_sock.settimeout(3.0)

            sess2 = None
            stream2 = b"\xB2" * 16
            t_end = time.monotonic() + 3.0
            while sess2 is None and time.monotonic() < t_end:
                raw, addr = quest_sock.recvfrom(4096)
                peer_addr = addr
                if raw.startswith(MAGIC):
                    d = pb.Datagram()
                    d.ParseFromString(raw[4:])
                    if d.WhichOneof("body") == "hello":
                        sess2 = d.session_id
                        quest_sock.sendto(
                            make_hello_ack(pb, sess2, stream2, True, "observation_only", 120.0),
                            addr,
                        )
            assert sess2 is not None and sess2 != sess1, "Did not receive fresh Hello after timeout"
            # Send lower tx_seq & lower pose_time_ns (simulating fresh Quest resume) -> must be accepted!
            while not frames.empty():
                frames.get_nowait()
            for i in range(1, 8):
                quest_sock.sendto(make_motion(pb, sess2, stream2, 200 + i, 10_000_000_000 + i * 8_333_333, epoch=2), peer_addr)
                time.sleep(0.008)
            f2 = frames.get(timeout=2.0)
            assert f2.frame_seq > last_f1.frame_seq, f"frame_seq must stay monotonic: {f2.frame_seq} <= {last_f1.frame_seq}"
            assert f2.tracking_epoch > last_f1.tracking_epoch, f"tracking_epoch must bump on reconnect: {f2.tracking_epoch} <= {last_f1.tracking_epoch}"

            # ---- Scenario 3: Robot restarts while Quest is ALREADY streaming live pre-restart session ----
            stop_proc(monitor)
            monitor = None
            while not frames.empty():
                frames.get_nowait()

            quest_sock2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            quest_sock2.bind(("127.0.0.1", 0))
            quest_port2 = quest_sock2.getsockname()[1]
            quest_sock2.settimeout(3.0)

            monitor2 = subprocess.Popen(
                [
                    "rosrun", "wheel_arm_abs_vel", "quest_rigid_monitor_node",
                    "_peer_ip:=127.0.0.1",
                    f"_port:={quest_port2}",
                    "_local_port:=0",
                    "_robot_version:=400062",
                ],
                env=env,
                start_new_session=True,
            )
            # Wait for first datagram from restarted monitor2 so we know its ephemeral port, then
            # stream continuous live MotionFrames on an old pre-restart session_id (no HelloAck!).
            _, mon2_addr = quest_sock2.recvfrom(4096)
            old_sess = b"\xCC" * 16
            old_stream = b"\xDD" * 16
            adopted_status = False
            stop_stream = threading.Event()

            def stream_old():
                seq = 900
                t_ns = 90_000_000_000
                while not stop_stream.is_set():
                    seq += 1
                    t_ns += 10_000_000
                    quest_sock2.sendto(make_motion(pb, old_sess, old_stream, seq, t_ns, epoch=9), mon2_addr)
                    time.sleep(0.01)

            thr = threading.Thread(target=stream_old, daemon=True)
            thr.start()
            try:
                f3 = frames.get(timeout=2.0)
                assert f3.pose_valid[0] and f3.pose_valid[1] and f3.pose_valid[2]
                quest_sock2.settimeout(1.5)
                t_end = time.monotonic() + 1.5
                while time.monotonic() < t_end:
                    raw, _ = quest_sock2.recvfrom(4096)
                    if raw.startswith(MAGIC):
                        d = pb.Datagram()
                        d.ParseFromString(raw[4:])
                        if d.WhichOneof("body") == "receiver_status" and d.session_id == old_sess and d.stream_id == old_stream:
                            adopted_status = True
                            break
                assert adopted_status, "Restarted monitor did not send ReceiverStatus for adopted live session"

                # ---- Scenario 4 (Problem 2A): Mid-stream Quest session rotation after brief 160 ms pause ----
                # Previously dropped all live packets for a full 1.000 s until kStreamTimeoutNs!
                # Must now detect rotated session after 120 ms silence & recover in < 0.60 s.
                stop_stream.set()
                thr.join(timeout=2.0)
                time.sleep(0.16)
                while not frames.empty():
                    frames.get_nowait()
                rot_sess = b"\xD4" * 16
                rot_stream = b"\xE4" * 16
                t_rot_start = time.monotonic()
                recovered_rot = None
                for i in range(1, 55):
                    quest_sock2.sendto(
                        make_motion(pb, rot_sess, rot_stream, 10 + i, 90_000_000_000 + i * 8_333_333, epoch=21),
                        mon2_addr,
                    )
                    time.sleep(0.01)
                    try:
                        recovered_rot = frames.get_nowait()
                        break
                    except queue.Empty:
                        pass
                rot_elapsed = time.monotonic() - t_rot_start
                assert recovered_rot is not None, "Monitor failed to adopt rotated live QRT1 session mid-stream!"
                assert rot_elapsed < 0.60, f"Mid-stream rotated session took too long: {rot_elapsed:.3f}s (must be < 0.60s)"
                assert recovered_rot.frame_seq > f3.frame_seq
            finally:
                stop_stream.set()
                thr.join(timeout=2.0)
                quest_sock2.close()
                quest_sock.close()

            print("PASS: quest_monitor_reconnect_e2e_test (waiting_native_120hz_routes, standby/wake, live pre-restart adoption, fast mid-stream session rotation)")
        finally:
            stop_proc(monitor2)
            stop_proc(monitor)
            stop_proc(master)
            log_f.close()


if __name__ == "__main__":
    main()
