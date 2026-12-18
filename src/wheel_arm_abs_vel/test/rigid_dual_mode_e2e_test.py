#!/usr/bin/env python3
"""Live ROS end-to-end test of dual_mode_grip keymap across compiled C++ mapper + 500 Hz IK + EE bridge."""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import math
import os
import queue
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client
from pathlib import Path

import numpy as np


def run_worker():
    import rospy
    from std_msgs.msg import Bool, Float64MultiArray
    from kuavo_msgs.msg import JoySticks, robotHandPosition, sensorsData
    from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
    from wheel_arm_abs_vel.msg import (
        RigidTeleopAnchor,
        RigidTeleopTarget,
        VelocityIkShadow,
        VrHapticEvent,
        VrRigidTeleopFrame,
        WholeBodyIkReference,
    )

    pkg = Path(__file__).resolve().parents[1]
    rospy.init_node("dual_mode_e2e_plant", anonymous=True, disable_signals=True)
    ik_ns = "/rigid_velocity_ik/"
    map_ns = "/rigid_controller_mapper/"
    subprocess.run(["rosparam", "load", str(pkg / "config/fixed_base_18d.yaml"), ik_ns], check=True)
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_controller_18d.yaml"), ik_ns], check=True)
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_mapper_pico.yaml"), map_ns], check=True)

    arm = [-0.24, 0.28, -0.55, -1.45, 0.1, -0.2, 0.1,
           -0.24, -0.28, 0.55, -1.45, -0.1, 0.2, -0.1]
    q = np.array([0.12, -0.20, 0.08, 0.0] + arm, dtype=float)
    v = np.zeros(18, dtype=float)
    rospy.set_param(ik_ns + "robot_version", 62)
    rospy.set_param("/vr_ik/enable_velocity_ik_takeover", True)
    rospy.set_param(ik_ns + "use_controller_startup_arm_pose", False)
    rospy.set_param(ik_ns + "preparation_arm_position", arm)
    rospy.set_param(ik_ns + "preparation_lower_position", q[:4].tolist())
    rospy.set_param("/whole_body_velocity_ik/reference/transport", "ros")
    rospy.set_param(map_ns + "input_source", "pico")
    rospy.set_param(map_ns + "enable_reachability_base", True)

    sensor = rospy.Publisher("/sensors_data_raw", sensorsData, queue_size=1)
    mode = rospy.Publisher("/humanoid_wheel/arm_control_mode_status", Float64MultiArray, queue_size=1, latch=True)
    vr_pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=1)
    base = "/whole_body_velocity_ik/reference"
    owner = rospy.Publisher(base + "/execution_owner", WholeBodyIkReference, queue_size=2)

    goal = q.copy()
    anchors = []
    targets = []
    haptics = []
    hand_cmds = []
    stops = []
    qp_codes = []
    active_refs = []

    def on_ref(m):
        nonlocal goal
        if not m.producer_instance or len(m.q) != 21:
            return
        if m.valid and m.takeover_active and m.authority_state == m.AUTHORITY_ACTIVE:
            goal = np.array(m.q[3:], dtype=float)
            active_refs.append((np.array(m.q, dtype=float), np.array(m.dq, dtype=float)))
        m.owner_feedback_seq = m.header.seq + 1
        m.header.stamp = rospy.Time.now()
        m.generated_monotonic_ns = time.monotonic_ns()
        m.producer_lease_deadline_ns = m.generated_monotonic_ns + 100_000_000
        m.execution_owner_instance = "dual-mode-owner"
        m.valid = True
        m.authority_state = m.AUTHORITY_ACTIVE
        owner.publish(m)

    def on_shadow(m):
        if m.solve_time_us > 0 and m.solver_valid:
            qp_codes.append(m.primary_qp_return_code)

    subs = [
        rospy.Subscriber(base, WholeBodyIkReference, on_ref, queue_size=5, tcp_nodelay=True),
        rospy.Subscriber("/velocity_ik_shadow/reference", VelocityIkShadow, on_shadow, queue_size=5),
        rospy.Subscriber("/wheel_arm/rigid_anchor", RigidTeleopAnchor, anchors.append, queue_size=1),
        rospy.Subscriber("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, targets.append, queue_size=5),
        rospy.Subscriber("/wheel_arm/vr_haptic_event", VrHapticEvent, haptics.append, queue_size=20),
        rospy.Subscriber("/control_robot_hand_position", robotHandPosition, hand_cmds.append, queue_size=5),
        rospy.Subscriber("/stop_robot", Bool, stops.append, queue_size=5),
    ]

    def grant(req):
        mode.publish(Float64MultiArray(data=[req.control_mode, req.control_mode, 0.0]))
        return changeArmCtrlModeResponse(result=True)

    services = [
        rospy.Service(name, changeArmCtrlMode, grant)
        for name in ("/change_arm_ctrl_mode", "/wheel_arm_change_arm_ctrl_mode")
    ]

    def tick(n=1):
        nonlocal q, v
        for _ in range(n):
            next_q = q + (-math.expm1(-0.004 / 0.015)) * (goal - q)
            v = (next_q - q) / 0.004
            q = next_q
            m = sensorsData()
            m.header.stamp = rospy.Time.now()
            m.joint_data.joint_q = q.tolist()
            m.joint_data.joint_v = v.tolist()
            sensor.publish(m)
            time.sleep(0.004)

    seq = 0
    def send_vr(lg=0.0, rg=0.0, lt=0.0, rt=0.0, x=False, y=False, a=False, b=False,
                ly=0.0, ry=0.0, rx_p=0.0, rv=True, epoch=1, origin_dx=0.0, origin_dy=0.0):
        nonlocal seq
        seq += 1
        f = VrRigidTeleopFrame()
        f.header.frame_id = "vr_tracking_robot_axes"
        f.header.stamp = rospy.Time.now()
        f.receive_time_ns = time.monotonic_ns()
        f.pose_time_ns = f.receive_time_ns - 2_000_000
        f.send_time_ns = f.receive_time_ns - 1_000_000
        f.pose_time_domain = RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW
        f.frame_seq = seq
        f.tracking_epoch = epoch
        f.nominal_rate_hz = 90.0
        f.pose_valid = [True, rv, True]
        f.twist_valid = [True, rv, True]
        for i in range(3):
            f.pose[i].orientation.w = 1.0
            f.pose[i].position.x = origin_dx
            f.pose[i].position.y = origin_dy
        f.pose[0].position.y += 0.25
        f.pose[1].position.y += -0.25
        f.pose[1].position.x += rx_p
        f.pose[2].position.z = 1.60
        f.buttons = JoySticks(
            left_grip=lg, right_grip=rg, left_trigger=lt, right_trigger=rt,
            left_first_button_pressed=x, left_second_button_pressed=y,
            right_first_button_pressed=a, right_second_button_pressed=b,
            left_y=ly, right_y=ry,
        )
        vr_pub.publish(f)
        tick(3)

    procs = []
    def launch(cmd):
        p = subprocess.Popen(cmd)
        procs.append(p)
        return p

    try:
        mode.publish(Float64MultiArray(data=[1.0, 1.0, 0.0]))
        launch(["rosrun", "wheel_arm_abs_vel", "pinocchio_velocity_ik_node", "__name:=rigid_velocity_ik"])
        launch(["rosrun", "wheel_arm_abs_vel", "rigid_controller_mapper_node", "__name:=rigid_controller_mapper"])
        launch([
            "rosrun", "wheel_arm_abs_vel", "rigid_end_effector_bridge.py", "__name:=rigid_end_effector",
            f"_config:={pkg.parent / 'kuavo_assets/config/kuavo_v62/kuavo.json'}",
            "_ee_type:=qiangnao", "_sg100_enabled:=false", "_dexhand_front_trigger:=true",
        ])

        deadline = time.monotonic() + 10.0
        while (not anchors or vr_pub.get_num_connections() == 0) and time.monotonic() < deadline:
            tick(2)
        assert anchors and vr_pub.get_num_connections() > 0, "missing IK anchor or mapper subscriber"
        for _ in range(15):
            send_vr()

        # 01 Prepare: simultaneous X + A (even without grips) -> ACTIVE, WORK mode, fold-arm locked, base linkage OFF!
        for _ in range(4):
            send_vr(lg=0.0, rg=0.0, x=True, a=True)
        for _ in range(15):
            send_vr(lg=1.0, rg=1.0)
        assert targets and targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE, (len(targets), len(haptics))
        assert targets[-1].operation_mode == RigidTeleopTarget.OPERATION_MODE_WORK
        assert targets[-1].base_control_mode == RigidTeleopTarget.BASE_MODE_LOCKED
        assert not targets[-1].torso_control_enabled
        assert any(h.reason == "mode_work" and h.pattern == VrHapticEvent.PATTERN_SHORT_2 and h.voice_code == VrHapticEvent.VOICE_READY_WORK for h in haptics)

        # 03 Work-mode base linkage switch: both_grips + X click toggles AUTO_ASSIST ON (weak short 2) & OFF (weak short 1)!
        send_vr(lg=1.0, rg=1.0, x=True)
        send_vr(lg=1.0, rg=1.0, x=False)
        assert targets[-1].base_control_mode == RigidTeleopTarget.BASE_MODE_AUTO_ASSIST
        assert any(h.reason == "base_linkage_on" and h.pattern == VrHapticEvent.PATTERN_WEAK_SHORT_2 and h.voice_code == VrHapticEvent.VOICE_BASE_LINKAGE_ON for h in haptics)
        send_vr(lg=1.0, rg=1.0, x=True)
        send_vr(lg=1.0, rg=1.0, x=False)
        assert targets[-1].base_control_mode == RigidTeleopTarget.BASE_MODE_LOCKED
        assert any(h.reason == "base_linkage_off" and h.pattern == VrHapticEvent.PATTERN_WEAK_SHORT_1 and h.voice_code == VrHapticEvent.VOICE_BASE_LINKAGE_OFF for h in haptics)

        # Wait for unlock transition to settle
        for _ in range(70):
            send_vr(lg=1.0, rg=1.0, lt=0.80, rt=0.30)
        assert active_refs, "IK did not grant active reference"
        assert hand_cmds and list(hand_cmds[-1].left_hand_position) == [80] * 6, (len(hand_cmds), hand_cmds[-1] if hand_cmds else None)

        # 05 Release BOTH side grips & drop left front trigger to 0.0:
        #   - Session stays ACTIVE (no stale timeout!)
        #   - Left grasp stays frozen at 80% (never drops held object!)
        for _ in range(25):
            send_vr(lg=0.0, rg=0.0, lt=0.0, rt=0.0)
        assert list(targets[-1].arm_release_hold) == [True, True]
        assert list(hand_cmds[-1].left_hand_position) == [80] * 6
        assert np.max(np.abs(active_refs[-1][1][7:21])) < 0.05

        # Squeeze RIGHT grip only & move right controller forward 10 cm: right arm moves, left stays still!
        q_left_before = active_refs[-1][0][7:14].copy()
        q_right_before = active_refs[-1][0][14:21].copy()
        for k in range(1, 26):
            send_vr(lg=0.0, rg=1.0, lt=0.0, rt=0.60, rx_p=0.10 * k / 25.0)
        assert np.max(np.abs(active_refs[-1][0][7:14] - q_left_before)) < 1e-4, "Released left arm drifted!"
        assert np.max(np.abs(active_refs[-1][0][14:21] - q_right_before)) > 0.04, "Authorized right arm did not track!"
        assert list(hand_cmds[-1].left_hand_position) == [80] * 6 and list(hand_cmds[-1].right_hand_position) == [60] * 6

        # 02 Switch WORK -> MOVE via B click; both_grips + left_y -> BASE_MODE_MANUAL_TRANSIT
        send_vr(lg=1.0, rg=1.0, b=True, rx_p=0.10)
        send_vr(lg=1.0, rg=1.0, b=False, rx_p=0.10)
        assert targets[-1].operation_mode == RigidTeleopTarget.OPERATION_MODE_MOVE
        assert any(h.reason == "mode_move" and h.pattern == VrHapticEvent.PATTERN_SHORT_1 and h.voice_code == VrHapticEvent.VOICE_MODE_MOVE for h in haptics)
        send_vr(lg=1.0, rg=1.0, ly=0.8, rx_p=0.10)
        assert targets[-1].base_control_mode == RigidTeleopTarget.BASE_MODE_MANUAL_TRANSIT
        assert targets[-1].manual_base_twist_body.x > 0.01
        # Release one grip -> base immediately locks!
        send_vr(lg=1.0, rg=0.0, ly=0.8, rx_p=0.10)
        assert targets[-1].base_control_mode == RigidTeleopTarget.BASE_MODE_LOCKED

        # Switch MOVE -> WORK via B click, then 04 both_grips + Y click enables fold-arm & right_y lifts torso Z!
        send_vr(lg=1.0, rg=1.0, ly=0.0, b=True, rx_p=0.10)
        send_vr(lg=1.0, rg=1.0, ly=0.0, b=False, rx_p=0.10)
        assert targets[-1].operation_mode == RigidTeleopTarget.OPERATION_MODE_WORK
        send_vr(lg=1.0, rg=1.0, rt=0.9, y=True, rx_p=0.10)
        send_vr(lg=1.0, rg=1.0, rt=0.9, y=False, rx_p=0.10)
        assert targets[-1].torso_control_enabled
        assert any(h.reason == "mode_work" and h.voice_code == VrHapticEvent.VOICE_MODE_WORK for h in haptics)
        assert any(h.reason == "fold_enabled" and h.hand_mask == VrHapticEvent.HAND_LEFT and h.voice_code == VrHapticEvent.VOICE_FOLD_ARM_ON for h in haptics)
        z0 = targets[-1].torso_target[1]
        for _ in range(15):
            send_vr(lg=1.0, rg=1.0, ry=1.0, rx_p=0.10)
        z_lifted = targets[-1].torso_target[1]
        assert z_lifted > z0 + 0.015, (z0, z_lifted)
        # Return right_y to 0 -> must NOT snap back to z0!
        for _ in range(5):
            send_vr(lg=1.0, rg=1.0, ry=0.0, rx_p=0.10)
        assert abs(targets[-1].torso_target[1] - z_lifted) < 0.003, (z_lifted, targets[-1].torso_target[1])

        # Verify 1-frame optical flicker (pose_valid=False for 1 frame) NEVER drops into CONTROL_HOLD
        # or triggers re-anchor/session change, and extended WiFi silence (~0.78s > 0.70s channel_timeout)
        # NEVER drops into CONTROL_HOLD and seamlessly resumes in the SAME session without pressing X + A!
        prev_session = targets[-1].session_id
        send_vr(lg=1.0, rg=1.0, rx_p=0.11, rv=False)
        send_vr(lg=1.0, rg=1.0, rx_p=0.115, rv=True)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE
        assert targets[-1].session_id == prev_session
        tick(195)  # ~0.78s VR stream silence (> 0.70s channel_timeout) while robot plant keeps running
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE
        for _ in range(6):
            send_vr(lg=1.0, rg=1.0, rx_p=0.12)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE
        assert targets[-1].session_id == prev_session

        # X + A while active in absolute mode triggers full-body joint-space reset (waist + arms -> initial values)!
        q_init_lower = np.array([0.12, -0.20, 0.08, 0.0], dtype=float)
        q_init_arm = np.array(arm, dtype=float)
        q_lower_before_reset = active_refs[-1][0][3:7].copy()
        assert np.max(np.abs(q_lower_before_reset - q_init_lower)) > 0.015, (
            "Waist did not move before reset!", q_lower_before_reset, q_init_lower)
        for _ in range(4):
            send_vr(lg=0.0, rg=0.0, rx_p=0.12)
        for _ in range(3):
            send_vr(lg=0.0, rg=0.0, x=True, a=True, rx_p=0.12)
        for _ in range(140):
            send_vr(lg=0.0, rg=0.0, x=False, a=False, rx_p=0.12)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_PREPARE
        assert any(h.reason == "mode_reset" and h.pattern == VrHapticEvent.PATTERN_SHORT_1 and h.voice_code == VrHapticEvent.VOICE_NONE for h in haptics)
        q_lower_after_reset = active_refs[-1][0][3:7].copy()
        q_arm_after_reset = active_refs[-1][0][7:21].copy()
        lower_err_after = float(np.max(np.abs(q_lower_after_reset - q_init_lower)))
        arm_err_after = float(np.max(np.abs(q_arm_after_reset - q_init_arm)))
        assert lower_err_after < 0.012, (
            "X+A reset failed to return waist motors to initial values!",
            q_lower_before_reset.tolist(), q_lower_after_reset.tolist(), q_init_lower.tolist())
        assert arm_err_after < 0.030, (
            "X+A reset failed to return arm motors to initial values!", arm_err_after)

        # Press X + A again from CONTROL_PREPARE to restart active teleop:
        # Must NOT change waist lock/active state (was enabled via Both Grips+Y before X+A)!
        for _ in range(3):
            send_vr(lg=0.0, rg=0.0, x=True, a=True, rx_p=0.12)
        for _ in range(3):
            send_vr(lg=0.0, rg=0.0, x=False, a=False, rx_p=0.12)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE
        # Blind duplicate X+A 0.35s after engage (before any Side Grip is squeezed, matching 1217ik 5x double-toggle)
        # MUST NOT toggle back to CONTROL_PREPARE, and must re-confirm Ready/Work!
        tick(70)
        prev_ready_cnt = sum(1 for h in haptics if h.voice_code == VrHapticEvent.VOICE_READY_WORK)
        for _ in range(3):
            send_vr(lg=0.0, rg=0.0, x=True, a=True, rx_p=0.12)
        for _ in range(3):
            send_vr(lg=0.0, rg=0.0, x=False, a=False, rx_p=0.12)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE, "Blind duplicate X+A mistakenly reset active session!"
        assert sum(1 for h in haptics if h.voice_code == VrHapticEvent.VOICE_READY_WORK) > prev_ready_cnt
        # Hold both grips -> waist follow must STILL be ACTIVE (preserved across X+A reset & re-engage)!
        for _ in range(4):
            send_vr(lg=1.0, rg=1.0, rx_p=0.12)
        assert targets[-1].torso_control_enabled, "X+A altered waist active state back to locked!" 

        # Quest 15170 voice tracking loss (>= 0.35s -> 305) + full recovery (308), and comm timeout (>= 1.0s -> 303) + recovery (307):
        assert not any(h.voice_code in (VrHapticEvent.VOICE_COMM_LOST, VrHapticEvent.VOICE_COMM_RECOVERED) for h in haptics)
        for _ in range(18):  # ~0.22s (< 0.35s) -> must NOT fire 305 yet
            send_vr(lg=1.0, rg=1.0, rx_p=0.12, rv=False)
        assert not any(h.voice_code == VrHapticEvent.VOICE_TRACKING_LOST_RIGHT for h in haptics)
        for _ in range(22):  # total ~0.48s (>= 0.35s) -> fires 305 once
            send_vr(lg=1.0, rg=1.0, rx_p=0.12, rv=False)
        assert any(h.voice_code == VrHapticEvent.VOICE_TRACKING_LOST_RIGHT and h.pattern == VrHapticEvent.PATTERN_NONE and h.voice_interrupt for h in haptics)
        for _ in range(4):
            send_vr(lg=1.0, rg=1.0, rx_p=0.12, rv=True)
        assert any(h.voice_code == VrHapticEvent.VOICE_TRACKING_RECOVERED and h.pattern == VrHapticEvent.PATTERN_NONE and not h.voice_interrupt for h in haptics)
        tick(275)  # ~1.10s silence (>= 1.0s comm_loss_voice_timeout_s) -> 303
        assert any(h.voice_code == VrHapticEvent.VOICE_COMM_LOST and h.pattern == VrHapticEvent.PATTERN_NONE and h.voice_interrupt for h in haptics)
        for _ in range(4):
            send_vr(lg=1.0, rg=1.0, rx_p=0.12)
        assert any(h.voice_code == VrHapticEvent.VOICE_COMM_RECOVERED and h.pattern == VrHapticEvent.PATTERN_NONE and not h.voice_interrupt for h in haptics)

        # Grip-held Quest Guardian recenter / tracking_epoch jump (+35 cm X, +25 cm Y whole-origin shift):
        # Must re-align VR origin automatically while grips stay held, stay CONTROL_ACTIVE, and produce
        # ZERO impulsive joint jump!
        q_arm_pre_epoch = active_refs[-1][0][7:21].copy()
        for _ in range(8):
            send_vr(lg=1.0, rg=1.0, rx_p=0.12, epoch=2, origin_dx=0.35, origin_dy=0.25)
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE
        q_arm_post_epoch = active_refs[-1][0][7:21].copy()
        assert float(np.max(np.abs(q_arm_post_epoch - q_arm_pre_epoch))) < 0.08, (
            "Grip-held tracking_epoch origin jump caused unaligned arm snap!",
            float(np.max(np.abs(q_arm_post_epoch - q_arm_pre_epoch))))

        # 06 X + Y soft stop -> /stop_robot & long fault haptic + voice 301!
        send_vr(lg=1.0, rg=1.0, x=True, y=True, rx_p=0.10)
        send_vr(lg=1.0, rg=1.0, x=False, y=False, rx_p=0.10)
        assert stops and stops[-1].data is True
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_HOLD
        assert any(h.reason == "soft_stop" and h.pattern == VrHapticEvent.PATTERN_LONG_1 and h.voice_code == VrHapticEvent.VOICE_SOFT_STOP and h.voice_interrupt for h in haptics)
        assert qp_codes and set(qp_codes) == {0}, set(qp_codes)
        print("rigid_dual_mode_e2e_test PASS: 01-06 + X+A start/reset + X base-linkage + stream-pause resilience + haptics + QP=0")
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()
        for p in procs:
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        rospy.signal_shutdown("done")


def main():
    if "--worker" in sys.argv:
        run_worker()
        return
    pkg = Path(__file__).resolve().parents[1]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1")
    env.pop("ROS_HOSTNAME", None)
    with tempfile.TemporaryDirectory(prefix="dual-mode-e2e-") as tmp:
        env["ROS_HOME"] = tmp
        with open(Path(tmp) / "master.log", "w") as log:
            master = subprocess.Popen(
                ["roscore", "-p", str(port)],
                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            try:
                client = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
                for _ in range(100):
                    if master.poll() is not None:
                        raise RuntimeError("private ROS master exited")
                    try:
                        if client.getPid("/dual_mode_e2e")[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(0.1)
                contract = subprocess.check_output([
                    sys.executable, str(pkg / "scripts/resolve_velocity_model.py"),
                    "--robot-version", "62",
                    "--assets", str(pkg.parent / "kuavo_assets"),
                    "--wheel-interface", str(pkg.parent / "humanoid-wheel-control/humanoid_wheel_interface"),
                    "--overlay-dir", str(pkg / "config"),
                ], env=env, text=True)
                client.setParam("/dual_mode_e2e", "/whole_body_velocity_ik/model_contract_json", contract)
                subprocess.run([sys.executable, __file__, "--worker"], env=env, check=True, timeout=60)
            finally:
                if master.poll() is None:
                    os.killpg(master.pid, signal.SIGINT)
                try:
                    master.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(master.pid, signal.SIGTERM)
                    master.wait(timeout=5)


if __name__ == "__main__":
    main()
