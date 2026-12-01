#!/usr/bin/env python3
"""Live MPC/WBC acceptance: run in the competition container, on a dedicated ROS master."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["MUJOCO_GL"] = "egl"
os.environ["COMPETITION_HEADLESS"] = "1"
import argparse
import json
from pathlib import Path
import sys
import subprocess
import itertools
import hashlib
import gc
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import mujoco
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage
from kuavo_msgs.msg import jointCmd
from ocs2_msgs.msg import mpc_flattened_controller
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.tasks.task1 import prepare
from robot_competition.tasks.push_action import PushAction

def capture(env, output):
    import subprocess
    with env.lock:
        (output / "scene.xml").write_text(env.scene.xml)
        np.savez(str(output / "state.npz"), qpos=env.scene.data.qpos,
                 mocap_pos=env.scene.data.mocap_pos, mocap_quat=env.scene.data.mocap_quat)
    subprocess.run([sys.executable, str(Path(__file__).with_name("render_snapshot.py")), str(output)], check=True)

def run(seed, stand, output, external_policy=False, spawn_positions=None):
    output.mkdir(parents=True, exist_ok=True)
    counts = {name: [] for name in ("command", "mpc", "head", "left", "right")}
    command_sequence = []
    def counter(name):
        def receive(msg):
            counts[name].append(time.monotonic())
            if name == "command":
                command_sequence.append((msg.header.seq, msg.header.stamp.to_sec()))
        return receive
    subscriptions = [
        rospy.Subscriber("/joint_cmd", jointCmd, counter("command"), queue_size=100),
        rospy.Subscriber("/humanoid_mpc_policy", mpc_flattened_controller, counter("mpc"), queue_size=10)]
    for name, topic in (("head", "/cam_h/color"), ("left", "/cam_l/color"), ("right", "/cam_r/color")):
        subscriptions.append(rospy.Subscriber(topic + "/image_raw/compressed", CompressedImage, counter(name), queue_size=10))
    package = Path(__file__).resolve().parents[1]
    report = {"seed": seed, "external_policy": external_policy,
              "source_sha256": {
                  name: hashlib.sha256((package / name).read_bytes()).hexdigest()
                  for name in ("python/robot_competition/tasks/push_action.py",
                               "python/robot_competition/tasks/task1.py",
                               "config/torque_control.yaml", "scripts/task1_action.py",
                               "python/robot_competition/tasks/conveyor.py",
                               "python/robot_competition/tasks/appearance.py",
                               "python/robot_competition/common/warehouse_scene.py")}}
    try:
        with ShutdownGuard(1) as guard, prepare(seed, guard) as env:
            if spawn_positions is not None:
                env.scene.spawn_x[:] = spawn_positions
                report["spawn_positions"] = list(spawn_positions)
            report["spawn_positions"] = env.scene.spawn_x.tolist()
            report["box_colors"], report["light"] = env.scene.colors, env.scene.light
            env.initialize()
            s = env.scene
            error = [0.]
            gripper_error = [0.]
            motion = []
            original_step = s.step
            def checked_step():
                original_step()
                if s.running or s.done:
                    motion.append(np.r_[s.elapsed, s.data.qpos[s.joint_q],
                                        s.data.qvel[s.joint_v], s.last_tau,
                                        s.data.qpos[:7]])
                gripper_error[0] = max(gripper_error[0], float(np.max(np.abs(s.data.qpos[s.joint_q[28:]]))))
                if gripper_error[0] > .005:
                    raise AssertionError("gripper closure: q={} tau={} simulation_time={}".format(
                        s.data.qpos[s.joint_q[28:]], s.last_tau[28:], s.data.time))
                difference = np.max(np.abs(s.data.qfrc_actuator[s.joint_v] - s.last_tau))
                error[0] = max(error[0], float(difference))
                if difference > 1e-12:
                    raise AssertionError("applied torque differs from /joint_cmd")
            s.step = checked_step
            began, steps = time.monotonic(), env.bridge.steps
            for values in counts.values():
                values.clear()
            command_sequence.clear()
            env.wait_control(stand)
            if stand:
                capture(env, output)
            report["stand_seconds"] = stand
            action = PushAction()
            target_pub = rospy.Publisher("/competition/task1/right_target", PoseStamped, queue_size=1)
            env.before_start()
            report["start_state"] = env.start_snapshot
            task_start = time.monotonic()
            next_log = 0
            policy_log = None
            if external_policy:
                policy_log = (output / "action.log").open("w")
                guard.add(subprocess.Popen(env.action_command, stdout=policy_log,
                          stderr=subprocess.STDOUT, start_new_session=True), process_group=True)
            try:
                while True:
                    env.check()
                    with env.lock:
                        result = env.sample(time.monotonic() - task_start)
                        state = s.state()
                        previous_phase = action.phase
                        command = action.command(state) if not external_policy else None
                        if action.phase != previous_phase:
                            print("transition", previous_phase, "->", action.phase, "t", state["elapsed"],
                                  "box", action.box, "high", state["belt_box_high"][action.box] if action.box is not None else None,
                                  "velocity", state["belt_box_velocity"][action.box] if action.box is not None else None, flush=True)
                        base_z = float(s.data.qpos[2])
                    if base_z < .65:
                        raise AssertionError("robot fell: base z=" + str(base_z))
                    if result["done"]:
                        break
                    if command is not None:
                        msg = PoseStamped()
                        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "world"
                        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = command
                        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = action.quaternion
                        target_pub.publish(msg)
                    if state["elapsed"] >= next_log:
                        print("seed", seed, "t", round(state["elapsed"], 2), "phase", "external" if external_policy else action.phase,
                              "score", result["total"], "tip", state["right_tip"], flush=True)
                        next_log += 5
                    time.sleep(.02)
            finally:
                target_pub.unregister()
                if policy_log is not None:
                    policy_log.close()
            duration = time.monotonic() - began
            report.update(result=result, torque_error_max=error[0], gripper_angle_max=gripper_error[0],
                          physics_hz=(env.bridge.steps-steps)/duration,
                          command_publisher_hz=(command_sequence[-1][0]-command_sequence[0][0]) /
                              (command_sequence[-1][1]-command_sequence[0][1]),
                          rates={k: (len(v)-1)/(v[-1]-v[0]) if len(v)>1 else 0 for k,v in counts.items()},
                          base_pose=s.data.qpos[:7].tolist(), simulation_time=float(s.data.time))
            applied = np.asarray(env.bridge.applied_commands, dtype=np.int64)
            held = [len(list(group)) for _, group in itertools.groupby(applied[:, 0])]
            report["command_hold_steps"] = dict(
                maximum=max(held), p99=float(np.percentile(held, 99)),
                over_5=sum(n > 5 for n in held), commands=len(held))
            report["command_to_state_ms"] = dict(zip(
                ("p50", "p95", "p99", "max"),
                np.percentile((applied[:, 3] - applied[:, 1]) / 1e6, [50, 95, 99, 100]).tolist()))
            samples = np.asarray(motion)
            np.savez_compressed(str(output / "motion.npz"), samples=samples,
                                columns="elapsed,q30,v30,tau30,base7")
            head_error = np.abs(np.rad2deg(samples[:, 28]) - 25.)
            report["head_error_deg_max"] = float(np.max(head_error))
            report["head_error_deg_rms"] = float(np.sqrt(np.mean(head_error**2)))
            report["run_diagnostics"] = str(env.run_dir)
            report["maximum_arrival_gap_ms"] = {
                k: float(np.max(np.diff(v)) * 1000) if len(v) > 1 else None for k, v in counts.items()}
            assert report["head_error_deg_max"] <= .1, report
            from scipy.signal import butter, sosfiltfilt
            # Use the physical 1 kHz samples, not aliased 30 Hz video observations.
            active = samples[:, 0] >= 18
            velocity = samples[:, 31:61]
            ripple = sosfiltfilt(butter(4, 5, fs=1000, output="sos",
                                      btype="highpass"), velocity, axis=0)
            report["right_velocity_ripple_rms"] = np.sqrt(
                np.mean(ripple[active, 19:26]**2, axis=0)).tolist()
            report["right_velocity_peak"] = np.max(
                np.abs(velocity[:, 19:26]), axis=0).tolist()
            report["base_xyz_peak_to_peak"] = np.ptp(samples[:, 91:94], axis=0).tolist()
            capture(env, output)
            print(json.dumps(report, indent=2), flush=True)
            assert result["success"] and result["total"] == 100, "task did not finish within 45s"
            assert report["physics_hz"] >= 950, report
            assert report["command_publisher_hz"] >= 950, report
            for camera in ("head", "left", "right"):
                assert report["rates"][camera] >= 29, report
    finally:
        for sub in subscriptions:
            sub.unregister()
        (output / "report.json").write_text(json.dumps(report, indent=2))

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, nargs="+", default=[1])
    parser.add_argument("--stand", type=float, default=60.)
    parser.add_argument("--external-policy", action="store_true",
                        help="exercise the production 30 Hz observations / 50 Hz action process")
    parser.add_argument("--boundary", action="store_true",
                        help="exercise all eight min/max spawn combinations instead of random seeds")
    parser.add_argument("--output", type=Path, default=Path(".competition/mpc-wbc-validation"))
    args = parser.parse_args()
    with ModelMaster():
        rospy.init_node("competition_control_validation", disable_signals=True)
        if args.boundary:
            for index, positions in enumerate(itertools.product((.315, .565), repeat=3), 1):
                run(index, args.stand, args.output / ("boundary-" + str(index)),
                    args.external_policy, positions)
                gc.collect()
        else:
            for seed in args.seeds:
                run(seed, args.stand, args.output / ("seed-" + str(seed)), args.external_policy)
                gc.collect()
