#!/usr/bin/env python3
"""E2E regression for BOTH S63 (63) and S62 (62) in 21D reachability_base mode:
1) No /odom publisher at all -> rigid_anchor MUST still publish, X+A MUST engage cleanly into
   CONTROL_ACTIVE, and arms MUST track with base strictly locked at 0 (zero prepare_rejected deadlock!).
2) Live /odom with child_frame_id='base_footprint' (Jaten/UCore 5.111) even with strict_base_state_frame=True
   -> MUST be accepted directly and publish live base pose in rigid_anchor!
"""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path:
    _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client
from pathlib import Path
import numpy as np


def run_worker(robot_version, with_odom_footprint):
    import rospy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64MultiArray
    from kuavo_msgs.msg import sensorsData
    from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
    from wheel_arm_abs_vel.msg import (
        RigidTeleopAnchor,
        RigidTeleopTarget,
        VrRigidTeleopFrame,
        WholeBodyIkReference,
    )

    pkg = Path(__file__).resolve().parents[1]
    rospy.init_node(f"s{robot_version}_odom_e2e", anonymous=True, disable_signals=True)
    ik_ns = "/rigid_velocity_ik/"
    map_ns = "/rigid_controller_mapper/"
    subprocess.run(["rosparam", "load", str(pkg / "config/fixed_base_18d.yaml"), ik_ns], check=True)
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_controller_18d.yaml"), ik_ns], check=True)
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_controller_21d_reachability_base.yaml"), ik_ns], check=True)
    chassis_yaml = "rigid_controller_21d_s63_chassis.yaml" if robot_version % 100 == 63 else "rigid_controller_21d_s62_chassis.yaml"
    subprocess.run(["rosparam", "load", str(pkg / "config" / chassis_yaml), ik_ns], check=True)
    # Explicitly test strict_base_state_frame=True with base_footprint to verify C++ baseStateCallback tolerance too!
    if with_odom_footprint:
        rospy.set_param(ik_ns + "strict_base_state_frame", True)
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_mapper_quest.yaml"), map_ns], check=True)

    arm = [-0.24, 0.28, -0.55, -1.45, 0.1, -0.2, 0.1,
           -0.24, -0.28, 0.55, -1.45, -0.1, 0.2, -0.1]
    q = np.array([0.0, 0.0, 0.0, 0.0] + arm, dtype=float)
    v = np.zeros(18, dtype=float)
    import rospkg
    rp = rospkg.RosPack()
    contract_json = subprocess.check_output([
        "/usr/bin/python3", str(pkg / "scripts/resolve_velocity_model.py"),
        f"--robot-version={robot_version}",
        "--assets", rp.get_path("kuavo_assets"),
        "--wheel-interface", rp.get_path("humanoid_wheel_interface"),
        "--overlay-dir", str(pkg / "config"),
    ], text=True)
    rospy.set_param("/whole_body_velocity_ik/model_contract_json", contract_json)
    rospy.set_param(ik_ns + "robot_version", robot_version)
    rospy.set_param("/vr_ik/enable_velocity_ik_takeover", True)
    rospy.set_param(ik_ns + "use_controller_startup_arm_pose", False)
    rospy.set_param(ik_ns + "preparation_arm_position", arm)
    rospy.set_param(ik_ns + "preparation_lower_position", q[:4].tolist())
    rospy.set_param("/whole_body_velocity_ik/reference/transport", "ros")
    rospy.set_param(map_ns + "input_source", "quest")
    rospy.set_param(map_ns + "enable_reachability_base", True)

    sensor = rospy.Publisher("/sensors_data_raw", sensorsData, queue_size=1)
    odom_pub = rospy.Publisher("/odom", Odometry, queue_size=1) if with_odom_footprint else None
    mode = rospy.Publisher("/humanoid_wheel/arm_control_mode_status", Float64MultiArray, queue_size=1, latch=True)
    vr_pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=1)
    base = "/whole_body_velocity_ik/reference"
    owner = rospy.Publisher(base + "/execution_owner", WholeBodyIkReference, queue_size=2)

    goal = q.copy()
    anchors = []
    targets = []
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
        m.execution_owner_instance = "odom-fallback-owner"
        m.valid = True
        m.authority_state = m.AUTHORITY_ACTIVE
        owner.publish(m)

    subs = [
        rospy.Subscriber(base, WholeBodyIkReference, on_ref, queue_size=5, tcp_nodelay=True),
        rospy.Subscriber("/wheel_arm/rigid_anchor", RigidTeleopAnchor, anchors.append, queue_size=5),
        rospy.Subscriber("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, targets.append, queue_size=5),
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
            now = rospy.Time.now()
            sm = sensorsData()
            sm.header.stamp = now
            sm.joint_data.joint_q = list(q) + [0.0, 0.0]
            sm.joint_data.joint_v = list(v) + [0.0, 0.0]
            sensor.publish(sm)
            if odom_pub is not None:
                om = Odometry()
                om.header.stamp = now
                om.header.frame_id = "odom"
                om.child_frame_id = "base_footprint"
                om.pose.pose.position.x = 0.25
                om.pose.pose.position.y = -0.15
                om.pose.pose.orientation.w = 1.0
                odom_pub.publish(om)
            time.sleep(0.004)

    seq = 0
    def send_vr(lg=0.0, rg=0.0, x=False, a=False, rx_p=0.0):
        nonlocal seq
        seq += 1
        f = VrRigidTeleopFrame()
        f.header.stamp = rospy.Time.now()
        f.header.frame_id = "vr_tracking_robot_axes"
        f.receive_time_ns = time.monotonic_ns()
        f.pose_time_ns = f.receive_time_ns
        f.send_time_ns = f.receive_time_ns
        f.pose_time_domain = RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW
        f.frame_seq = seq
        f.tracking_epoch = 1
        f.nominal_rate_hz = 120.0
        f.pose_valid = [True, True, True]
        f.twist_valid = [True, True, True]
        f.pose[2].position.z = 1.55
        f.pose[2].orientation.w = 1.0
        f.pose[0].position.x = 0.32
        f.pose[0].position.y = 0.24
        f.pose[0].position.z = 1.25
        f.pose[0].orientation.w = 1.0
        f.pose[1].position.x = 0.32 + rx_p
        f.pose[1].position.y = -0.24
        f.pose[1].position.z = 1.25
        f.pose[1].orientation.w = 1.0
        f.buttons.left_grip = lg
        f.buttons.right_grip = rg
        f.buttons.left_first_button_pressed = x
        f.buttons.right_first_button_pressed = a
        vr_pub.publish(f)
        tick(2)

    procs = [
        subprocess.Popen(["rosrun", "wheel_arm_abs_vel", "pinocchio_velocity_ik_node", "__name:=rigid_velocity_ik"]),
        subprocess.Popen(["rosrun", "wheel_arm_abs_vel", "rigid_controller_mapper_node", "__name:=rigid_controller_mapper"]),
    ]
    try:
        mode.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        t0 = time.monotonic()
        while not anchors and time.monotonic() - t0 < 8.0:
            tick(5)
        assert anchors, f"robot_version={robot_version} with_odom={with_odom_footprint}: NO /wheel_arm/rigid_anchor published!"
        if with_odom_footprint:
            t_odom = time.monotonic()
            while (abs(anchors[-1].base_pose[0] - 0.25) >= 1e-3 or abs(anchors[-1].base_pose[1] + 0.15) >= 1e-3) and time.monotonic() - t_odom < 3.0:
                tick(5)
            assert abs(anchors[-1].base_pose[0] - 0.25) < 1e-3 and abs(anchors[-1].base_pose[1] + 0.15) < 1e-3, (
                f"Expected base_footprint /odom pose (0.25, -0.15), got {anchors[-1].base_pose}"
            )
        else:
            assert abs(anchors[-1].base_pose[0]) < 1e-6 and not anchors[-1].base_moving

        # Wait for rigid_controller_mapper to complete ROS TCP subscription to /wheel_arm/rigid_anchor
        for _ in range(15):
            send_vr()
        # Engage via X+A and verify CONTROL_ACTIVE + valid formal references
        for _ in range(4):
            send_vr(x=True, a=True)
        for _ in range(6):
            send_vr()
        assert targets and targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE, (
            f"robot_version={robot_version} with_odom={with_odom_footprint}: X+A failed to engage!"
        )
        # Squeeze right grip & move hand +0.08 m -> verify arms track smoothly & base stays 0 when no /odom
        for k in range(35):
            send_vr(rg=1.0, rx_p=0.08 * min(1.0, k / 20.0))
        assert len(active_refs) >= 15, f"Expected active formal references, got {len(active_refs)}"
        if not with_odom_footprint:
            max_base_dq = max(float(np.max(np.abs(dq[:3]))) for _, dq in active_refs)
            assert max_base_dq < 1e-9, f"Base moved ({max_base_dq}) during no-/odom 18D fallback!"
        print(f"PASSED robot_version={robot_version} with_odom_footprint={with_odom_footprint}: "
              f"anchors={len(anchors)} active_refs={len(active_refs)}")
    finally:
        for s in subs:
            s.unregister()
        for sv in services:
            sv.shutdown()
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


def run_case(robot_version, with_odom_footprint):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1")
    env.pop("ROS_HOSTNAME", None)
    with tempfile.TemporaryDirectory(prefix=f"s{robot_version}-odom-") as tmp:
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
                        raise RuntimeError("private roscore exited")
                    try:
                        if client.getPid("/s63_odom_e2e")[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(0.1)
                subprocess.run(
                    [sys.executable, __file__, "--worker", str(robot_version),
                     "1" if with_odom_footprint else "0"],
                    env=env, check=True, timeout=45,
                )
            finally:
                if master.poll() is None:
                    os.killpg(master.pid, signal.SIGINT)
                try:
                    master.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(master.pid, signal.SIGTERM)
                    master.wait(timeout=5)


def main():
    if "--worker" in sys.argv:
        idx = sys.argv.index("--worker")
        run_worker(int(sys.argv[idx + 1]), sys.argv[idx + 2] == "1")
        return
    for ver in (63, 62):
        run_case(ver, with_odom_footprint=False)
        run_case(ver, with_odom_footprint=True)
    print("ALL S63 & S62 NO-ODOM FALLBACK & BASE_FOOTPRINT E2E TESTS PASSED!")


if __name__ == "__main__":
    main()
