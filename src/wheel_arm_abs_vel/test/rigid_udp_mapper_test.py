#!/usr/bin/env python3
"""SDK bytes over localhost UDP -> real monitor and mapper -> typed ROS world target."""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import concurrent.futures
import queue
import socket
import subprocess
import sys
import time
from pathlib import Path

import rospy
from std_msgs.msg import Bool
from wheel_arm_abs_vel.srv import CalibrateRigidArmScale
from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
from wheel_arm_abs_vel.msg import RigidTeleopAnchor, RigidTeleopTarget

package = Path(__file__).resolve().parents[1]
source = sys.argv[3]
if source == "quest":
    sys.path.insert(0, str(package.parent / "manipulation_nodes/noitom_hi5_hand_udp_python"))
    from protos.hand_pose_pb2 import LejuHandPoseEvent
    event = LejuHandPoseEvent()
else:
    sys.path.insert(0, str(package / "scripts"))
    from pico_input.adapter import (
        MSG_DIAGNOSTIC_RESULT,
        MSG_RIGID_PROFILE_REQUEST,
        MSG_RIGID_PROFILE_RESPONSE,
        MSG_VRDATA,
        STREAM_CONTROL,
        STREAM_RIGID,
        pack_pdt1,
        unpack_pdt1,
    )
    from pico_input.body_tracking_extended_pb2 import VRData
    from pico_input.pico_diagnostics_pb2 import RigidProfile
    event = VRData()

f = event.rigid_frame
f.nominal_rate_hz = 90.
f.pose_time_domain = 1
f.pose_space = 1
f.tracking_epoch = 1
for channel in (f.left_controller, f.right_controller, f.hmd):
    channel.pose_valid = channel.velocity_valid = True
    if source == "quest":
        channel.pose.quaternion.w = 1.
    else:
        channel.pose.rot_qw = 1.
if source == "pico":
    buttons = event.controller.controllers
    for side in (buttons.left, buttons.right):
        side.thumbstick.extend([0., 0.])

rospy.init_node("rigid_transport_fixture", anonymous=True, disable_signals=True)
modes = []
def grant(req):
    modes.append(req.control_mode)
    return changeArmCtrlModeResponse(result=True)
services = [rospy.Service(s, changeArmCtrlMode, grant) for s in
            ("/wheel_arm_change_arm_ctrl_mode", "/change_arm_ctrl_mode")]
pub = rospy.Publisher("/wheel_arm/rigid_anchor", RigidTeleopAnchor, queue_size=1)
received = queue.Queue()
sub = rospy.Subscriber("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, received.put)
anchor = RigidTeleopAnchor()
anchor.header.frame_id = "ik_session_base_world"
anchor.tcp_pose[0].orientation.w = anchor.tcp_pose[1].orientation.w = 1.
anchor.tcp_pose[0].position.y = .3
anchor.tcp_pose[1].position.y = -.3
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", 0))
endpoint = sock.getsockname()
if source == "pico":
    sock.close()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(10)
processes = []
try:
    def run(*argv):
        child = subprocess.Popen(["rosrun", "wheel_arm_abs_vel", *argv])
        processes.append(child)
    stops = queue.Queue()
    stop_sub = rospy.Subscriber("/stop_robot",Bool,stops.put)
    run("rigid_controller_mapper_node", "_input_source:=" + source,
        "_quest_stick_confirm_frames:=4","_nominal_arm_span_m:=1.35")
    monitor = ["quest_rigid_monitor_node"] if source == "quest" else ["monitor_pico.py", "--rigid"]
    run(*monitor, "_peer_ip:=127.0.0.1", "_port:=" + str(endpoint[1]),
        "_advertise_ip:=127.0.0.1", "_broadcast_ip:=127.0.0.1")
    if source == "quest":
        hello, endpoint = sock.recvfrom(128)
        assert hello == b"hi"
        sock.sendto(b"Message received", endpoint)
    else:
        pico_uuid_counter = [1]
        pico_pkt_seq = [0]
        pico_stream_seq = [0]
        pico_uuid = [bytes([1]) * 16]

        def pico_negotiate(new_uuid=False):
            if new_uuid:
                pico_uuid_counter[0] += 1
                pico_uuid[0] = bytes([pico_uuid_counter[0]]) * 16
                pico_pkt_seq[0] = 0
                pico_stream_seq[0] = 0
            req = RigidProfile(
                version=2, rigid_field=10, stream=4, observe_only=False, requires_start=False
            )
            pkt = pack_pdt1(
                MSG_RIGID_PROFILE_REQUEST,
                STREAM_CONTROL,
                pico_uuid[0],
                req.SerializeToString(),
                packet_sequence=1,
                stream_sequence=0,
                send_monotonic_ns=time.monotonic_ns(),
            )
            deadline = time.monotonic() + 8.0
            # 先排空之前会话积压的心跳/诊断/对时包，避免握手循环被旧回包拖慢
            sock.setblocking(False)
            while True:
                try:
                    sock.recvfrom(4096)
                except BlockingIOError:
                    break
            sock.setblocking(True)
            sock.settimeout(0.05)
            try:
                while time.monotonic() < deadline:
                    sock.sendto(pkt, endpoint)
                    try:
                        raw_ack, _ = sock.recvfrom(4096)
                    except socket.timeout:
                        continue
                    hdr, body = unpack_pdt1(raw_ack)
                    if hdr.message_type == MSG_RIGID_PROFILE_RESPONSE and hdr.session_uuid == pico_uuid[0]:
                        ack = RigidProfile.FromString(body)
                        assert ack.HasField("accepted") and ack.accepted is True
                        assert ack.HasField("requires_start") and ack.requires_start is False
                        return
                raise AssertionError("PICO v248 RigidProfile handshake timed out")
            finally:
                sock.settimeout(10)

        pico_negotiate(new_uuid=False)

    seq = 0
    def send(pressed):
        global seq
        seq += 1
        if source == "quest":
            event.left_joystick.trigger = event.right_joystick.trigger = pressed
        else:
            buttons.left.trigger_value = buttons.right.trigger_value = pressed
            f.sync_sequence = seq
            for side_msg in (buttons.left, buttons.right):
                side_msg.input_generation = seq
                side_msg.input_valid = True
        anchor.generated_monotonic_ns = time.monotonic_ns()
        pub.publish(anchor)
        f.frame_seq = seq
        f.send_time_ns = time.monotonic_ns()
        f.pose_time_ns = f.send_time_ns + 4000000
        if source == "quest":
            sock.sendto(event.SerializeToString(), endpoint)
        else:
            pico_pkt_seq[0] += 1
            pico_stream_seq[0] += 1
            now_ns = time.monotonic_ns()
            wire = pack_pdt1(
                MSG_VRDATA,
                STREAM_RIGID,
                pico_uuid[0],
                event.SerializeToString(),
                packet_sequence=pico_pkt_seq[0],
                stream_sequence=pico_stream_seq[0],
                capture_monotonic_ns=now_ns,
                send_monotonic_ns=now_ns,
            )
            sock.sendto(wire, endpoint)
        time.sleep(.012)
        assert all(child.poll() is None for child in processes), "monitor/mapper exited"

    def observe(predicate, engaging=False):
        until = time.monotonic() + 12.
        while time.monotonic() < until:
            send(float(engaging and seq % 12 >= 6))
            while not received.empty():
                target = received.get_nowait()
                if predicate(target):
                    return target
        raise AssertionError("no matching " + source + " UDP/ROS target")
    first = observe(lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE, engaging=True)
    assert modes == [2, 2] and first.target_frame_mode == first.WORLD_ALIGNED
    assert first.header.frame_id == anchor.header.frame_id
    assert abs(first.tcp_pose[0].position.y - .3) < 1e-9
    f.left_controller.pose_valid = False
    f.hmd.velocity_valid = False
    if source == "quest":
        f.right_controller.pose.position.z = -.08
    else:
        f.right_controller.pose.pos_z = -.08
        # Inject non-zero left button & empty thumbstick while left pose is invalid:
        # v248 fail-closed side gate must release left side without dropping the frame.
        buttons.left.primary_button = True
        buttons.left.thumbstick[:] = []
    # The 8 cm step has zero reported velocity: it is admitted as a tracking correction
    # at tracking_correction_speed and converges exactly to the raw pose.
    moved = observe(lambda t: not t.arm_pose_valid[0] and abs(t.tcp_pose[1].position.x - .08) < 1e-7)
    assert moved.arm_pose_valid[1] and moved.arm_twist_valid[1] and moved.torso_pose_valid
    assert not moved.torso_twist_valid and abs(moved.tcp_pose[1].position.x - .08) < 1e-7
    if source == "pico":
        assert not moved.buttons.left_first_button_pressed and moved.buttons.left_trigger == 0.0
    if source == "pico":
        f.left_controller.pose_valid = True
        buttons.left.primary_button = False
        buttons.left.thumbstick[:] = [0., 0.]
        observe(lambda t: t.arm_pose_valid[0])
    def pause_chord(pressed):
        if source == "quest":
            event.left_joystick.firstButtonPressed = pressed
            event.right_joystick.secondButtonPressed = pressed
        else:
            buttons.left.primary_button = pressed
            buttons.right.secondary_button = pressed
    pause_chord(True)
    observe(lambda t: t.control_state == TeleopTcpTarget.CONTROL_HOLD)
    pause_chord(False)
    for _ in range(3):
        send(0.)
    pause_chord(True)
    resumed = observe(lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE and t.session_id > first.session_id)
    assert abs(resumed.tcp_pose[1].position.x - anchor.tcp_pose[1].position.x) < 1.e-9
    pause_chord(False)
    f.tracking_epoch += 1
    recentered = observe(lambda t: t.tracking_epoch == 2)
    assert recentered.control_state == TeleopTcpTarget.CONTROL_HOLD
    def clear_targets():
        while not received.empty():
            received.get_nowait()

    def resume():
        pause_chord(False)
        send(0.)
        pause_chord(True)
        observe(lambda t: t.control_state == TeleopTcpTarget.CONTROL_ACTIVE)
        pause_chord(False)
        send(0.)
        clear_targets()

    resume()
    seq = 10000
    send(0.)
    clear_targets()
    if source == "quest":
        seq = 0
        reset_at = time.monotonic()
        recovered = observe(lambda t: t.frame_seq < 10000)
        elapsed = time.monotonic() - reset_at
        assert 1. - .06 < elapsed < 1. + .35, elapsed
        assert recovered.control_state == TeleopTcpTarget.CONTROL_HOLD
    else:
        # PICO v248: headset restart negotiates a new session UUID, which immediately
        # resets mapper to CONTROL_HOLD (via /wheel_arm/vr_session_end) BEFORE any seq=0 frame.
        pico_negotiate(new_uuid=True)
        end_hold = None
        end_deadline = time.monotonic() + 1.5
        while time.monotonic() < end_deadline and end_hold is None:
            try:
                cand = received.get(timeout=0.05)
                if cand.control_state == TeleopTcpTarget.CONTROL_HOLD:
                    end_hold = cand
            except queue.Empty:
                pass
        assert end_hold is not None, "new UUID negotiate did not immediately emit CONTROL_HOLD"
        seq = 0
        recovered = observe(lambda t: t.frame_seq < 10000)
        assert recovered.control_state == TeleopTcpTarget.CONTROL_HOLD
    if source == "quest":
        legacy = LejuHandPoseEvent(IsDataHighConfidence=False)
        for _ in range(26):
            legacy.poses.add().quaternion.w = 1.
        resume()
        def legacy_frame():
            legacy.timestamp = time.monotonic_ns() // 1_000_000
            sock.sendto(legacy.SerializeToString(), endpoint)
            time.sleep(.012)
        deadline = time.monotonic() + 1.4
        while received.empty() and time.monotonic() < deadline:
            legacy_frame()
        old = received.get(timeout=.2)
        assert old.frame_seq == 0 and old.control_state == TeleopTcpTarget.CONTROL_HOLD
        assert old.arm_pose_valid[0] and old.arm_pose_valid[1]
        clear_targets()
        new = observe(lambda t: t.frame_seq > 0)
        assert new.control_state == TeleopTcpTarget.CONTROL_HOLD
    # Calibrate in HOLD. The ROS service must keep the mapping queue running
    # during the sampling window, and reject an ACTIVE request without mutation.
    f.left_controller.pose_valid = True
    if source == "quest":
        f.left_controller.pose.position.x = -.5
        f.right_controller.pose.position.x = .5
        f.right_controller.pose.position.z = 0.
    else:
        f.left_controller.pose.pos_x = -.5
        f.right_controller.pose.pos_x = .5
        f.right_controller.pose.pos_z = 0.
    service = rospy.ServiceProxy("/rigid_teleop/calibrate_arm_scale",CalibrateRigidArmScale)
    for _ in range(4): send(0.)
    with concurrent.futures.ThreadPoolExecutor(1) as pool:
        job = pool.submit(service,False,.14)
        while not job.done(): send(0.)
        scale = job.result()
        assert scale.success and abs(scale.measured_span_m-1.)<1e-6, scale
        assert abs(scale.raw_scale-1.35)<1e-6 and scale.applied_scale==1.2, scale
        job = pool.submit(service,False,.3)
        for _ in range(4): send(0.)
        f.hmd.pose_valid = False
        for _ in range(3): send(0.)
        assert not job.result(timeout=1).success
        assert not service(True,0.).success
        f.hmd.pose_valid = True
        for _ in range(4): send(0.)
    reset=service(True,0.)
    assert reset.success and reset.applied_scale == 1.
    resume()
    assert not service(True,0.).success
    if source == "quest":
        def stick(y, x, count):
            event.right_joystick.y = y
            event.left_joystick.firstButtonPressed = x
            clear_targets()
            for _ in range(count): send(0.)
            result = received.get(timeout=1)
            while not received.empty(): result=received.get_nowait()
            return result
        assert not stick(-1,False,2).torso_position_hold
        stick(0,False,1)
        assert stick(-1,False,6).torso_position_hold
        assert stick(1,False,6).torso_position_hold
        stick(0,False,1)
        unlocked=stick(1,False,6)
        assert unlocked.torso_control_enabled and not unlocked.torso_position_hold
        stick(0,False,1)
        assert not stick(-1,True,6).torso_control_enabled
        stick(0,False,1)
        assert stick(-1,False,6).torso_control_enabled
        event.left_joystick.firstButtonPressed = event.left_joystick.secondButtonPressed = True
    else:
        buttons.left.primary_button = buttons.left.secondary_button = True
    observe(lambda t:t.control_state==TeleopTcpTarget.CONTROL_HOLD)
    for _ in range(5): send(0.)
    assert stops.get(timeout=1).data and stops.empty()
    print("P1", source, "UDP-to-ROS engage, right displacement", moved.tcp_pose[1].position.x,
          "m, isolated validity, recenter HOLD")
finally:
    sock.close()
    for child in processes:
        child.terminate()
    for child in processes:
        try:
            child.wait(timeout=4)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    rospy.signal_shutdown("fixture complete")
