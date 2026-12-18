#!/usr/bin/env python3
"""Live CycloneDDS -> ROS1 E2E test: QuestMotionFrame_ -> quest_dds_rigid_bridge_node -> rigid_controller_mapper_node."""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client
from pathlib import Path


def run_worker(publisher_bin):
    import rospy
    from kuavo_msgs.msg import JoySticks
    from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
    from wheel_arm_abs_vel.msg import (
        RigidTeleopAnchor,
        RigidTeleopTarget,
        VrRigidTeleopFrame,
    )

    pkg = Path(__file__).resolve().parents[1]
    domain_id = 197
    topic_name = "rt/teleoperation/quest/motion_frame"

    rospy.init_node("quest_dds_e2e_harness", anonymous=True, disable_signals=True)
    map_ns = "/rigid_controller_mapper/"
    bridge_ns = "/quest_dds_rigid_bridge/"
    subprocess.run(["rosparam", "load", str(pkg / "config/rigid_mapper_quest.yaml"), map_ns], check=True)
    rospy.set_param(map_ns + "input_source", "quest_dds")
    rospy.set_param(map_ns + "keymap_profile", "dual_mode_grip")
    rospy.set_param(map_ns + "enable_reachability_base", True)
    rospy.set_param(bridge_ns + "dds_domain_id", domain_id)
    rospy.set_param(bridge_ns + "dds_topic", topic_name)
    rospy.set_param(bridge_ns + "input_invalid_hold_s", 0.15)

    srv1 = rospy.Service("/wheel_arm_change_arm_ctrl_mode", changeArmCtrlMode,
                         lambda req: changeArmCtrlModeResponse(result=True))
    srv2 = rospy.Service("/change_arm_ctrl_mode", changeArmCtrlMode,
                         lambda req: changeArmCtrlModeResponse(result=True))

    anchor_pub = rospy.Publisher("/wheel_arm/rigid_anchor", RigidTeleopAnchor, queue_size=1)
    stop_anchor = threading.Event()

    def publish_anchor():
        while not stop_anchor.is_set() and not rospy.is_shutdown():
            m = RigidTeleopAnchor()
            m.header.stamp = rospy.Time.now()
            m.header.frame_id = "odom"
            m.generated_monotonic_ns = time.monotonic_ns()
            for i in range(2):
                m.tcp_pose[i].position.x = 0.35
                m.tcp_pose[i].position.y = 0.25 if i == 0 else -0.25
                m.tcp_pose[i].position.z = 1.05
                m.tcp_pose[i].orientation.w = 1.0
            m.torso_feature = [0.0, 0.95, 0.0, 0.0]
            m.base_pose = [0.0, 0.0, 0.0]
            m.base_velocity = [0.0, 0.0, 0.0]
            m.base_moving = False
            anchor_pub.publish(m)
            time.sleep(0.01)

    anchor_thread = threading.Thread(target=publish_anchor, daemon=True)
    anchor_thread.start()

    frames = []
    joys = []
    targets = []
    subs = [
        rospy.Subscriber("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, frames.append, queue_size=500),
        rospy.Subscriber("/quest_joystick_data", JoySticks, joys.append, queue_size=500),
        rospy.Subscriber("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, targets.append, queue_size=500),
    ]

    procs = [
        subprocess.Popen(["rosrun", "wheel_arm_abs_vel", "rigid_controller_mapper_node",
                          "__name:=rigid_controller_mapper"]),
        subprocess.Popen(["rosrun", "wheel_arm_abs_vel", "quest_dds_rigid_bridge_node",
                          "__name:=quest_dds_rigid_bridge"]),
    ]
    try:
        time.sleep(0.8)
        subprocess.run([publisher_bin, str(domain_id), topic_name], check=True, timeout=20)
        time.sleep(0.4)

        assert len(frames) >= 70, f"expected >=70 bridged frames, got {len(frames)}"
        assert len(joys) >= 70, f"expected >=70 bridged joystick msgs, got {len(joys)}"
        assert len(targets) >= 50, f"expected >=50 mapper targets, got {len(targets)}"
        assert rospy.get_param("/quest3/connected") is True

        # Monotonic frame_seq and robot axes header.
        seqs = [f.frame_seq for f in frames]
        assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs), "frame_seq must strictly increase"
        assert all(f.header.frame_id == "vr_tracking_robot_axes" for f in frames)
        assert all(f.pose_time_domain == RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW for f in frames)

        # OpenXR (+X right, +Y up, +Z back) -> Robot (+X forward, +Y left, +Z up):
        # HMD (0, 1.55, 0) -> (0, 0, 1.55); left (-0.25, 1.25, -0.35) -> (0.35, 0.25, 1.25).
        f0 = frames[0]
        assert abs(f0.pose[2].position.z - 1.55) < 1e-5
        assert abs(f0.pose[0].position.x - 0.35) < 1e-5 and abs(f0.pose[0].position.y - 0.25) < 1e-5

        # Phase 2/3: Engaged into WORK mode with both arms authorized.
        active_work = [
            t for t in targets
            if t.control_state == TeleopTcpTarget.CONTROL_ACTIVE
            and t.operation_mode == RigidTeleopTarget.OPERATION_MODE_WORK
            and not t.arm_release_hold[0] and not t.arm_release_hold[1]
        ]
        assert len(active_work) >= 10, f"expected active WORK targets, got {len(active_work)}"

        # Phase 5: Sustained right_input.valid=false -> right arm enters arm_release_hold while trigger stays 0.8.
        sustained_release = [
            t for t in targets
            if t.control_state == TeleopTcpTarget.CONTROL_ACTIVE
            and not t.arm_release_hold[0] and t.arm_release_hold[1]
            and abs(t.buttons.right_trigger - 0.8) < 1e-4
        ]
        assert len(sustained_release) >= 5, f"expected safe right arm_release_hold with preserved trigger, got {len(sustained_release)}"

        # Phase 6: B click switched to MOVE mode.
        move_targets = [
            t for t in targets
            if t.control_state == TeleopTcpTarget.CONTROL_ACTIVE
            and t.operation_mode == RigidTeleopTarget.OPERATION_MODE_MOVE
        ]
        assert len(move_targets) >= 3, f"expected MOVE mode targets after B click, got {len(move_targets)}"

        # Phase 7: Gateway stream restart (tx_seq=1) bumped bridge frame tracking_epoch while
        # RigidMapper keeps CONTROL_ACTIVE (no unwanted CONTROL_HOLD on stream drop/reconnect!).
        epochs = sorted({f.tracking_epoch for f in frames})
        assert len(epochs) >= 2, f"expected tracking_epoch bump on stream restart, got {epochs}"
        assert targets[-1].control_state == TeleopTcpTarget.CONTROL_ACTIVE, (
            f"expected continuous CONTROL_ACTIVE after stream restart, got {targets[-1].control_state}"
        )
        print(f"rigid_quest_dds_e2e PASSED: frames={len(frames)} targets={len(targets)} epochs={epochs}")
    finally:
        stop_anchor.set()
        anchor_thread.join(timeout=2)
        for s in subs:
            s.unregister()
        srv1.shutdown()
        srv2.shutdown()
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
        idx = sys.argv.index("--worker")
        run_worker(sys.argv[idx + 1])
        return
    if len(sys.argv) < 2:
        raise SystemExit("usage: rigid_quest_dds_e2e_test.py <rigid_quest_dds_test_publisher>")
    publisher_bin = sys.argv[1]
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, ROS_MASTER_URI=f"http://127.0.0.1:{port}", ROS_IP="127.0.0.1")
    env.pop("ROS_HOSTNAME", None)
    with tempfile.TemporaryDirectory(prefix="quest-dds-e2e-") as tmp:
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
                        if client.getPid("/quest_dds_e2e")[0] == 1:
                            break
                    except OSError:
                        pass
                    time.sleep(0.1)
                subprocess.run(
                    [sys.executable, __file__, "--worker", publisher_bin],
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


if __name__ == "__main__":
    main()
