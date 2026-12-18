#!/usr/bin/env python3
"""Full-Physics MuJoCo + WBC Dual-Placement Physical Grasp-and-Lift Benchmark
for Kuavo 5W S62 (robot_version:=62, Qiangnao) + RIGID_WORLD_6D 21-DOF Reachability Base.

Directly verifies the primary acceptance test from Kuavo5W底盘按需联动方案.md:
  - Same robot: Kuavo 5W S62 (biped_s62.xml) full MuJoCo physics + 500 Hz Wheel WBC +
                500 Hz RIGID_WORLD_6D Pinocchio Velocity IK + async BaseReachabilityPlanner
  - Same solid end-effector collision pads (zarm_l7_end_effector / zarm_r7_end_effector)
  - Same dynamic rigid box resting on floor (mass=0.35 kg, 6.4x26.0x29.0 cm, z0=0.145 m)
  - Identical box-relative grasp-and-lift trajectory:
      1) Crouch & approach box sides (x_box, +/-0.205, 0.255)
      2) Squeeze inward onto box faces (x_box, +/-0.118, 0.255)
      3) Lift straight up off the floor (x_box, +/-0.118, 0.560)
      4) Hold lifted object & verify standing-up stays put (zero return drift)

Placement A (x_box = 0.580 m, in-place reachable):
  - Final WBC /move_base/base_cmd_vel MUST be strictly 0.0 EVERY SINGLE FRAME
  - IK base reference dq[:3] MUST be strictly 0.0 EVERY SINGLE FRAME
  - Box physically lifted off the ground (dz_obj >= 0.15 m)

Placement B (x_box = 0.405 m, close to 0.37 m wheeled base nose -> clearance blocked):
  - Robot simultaneously crouches and smoothly retreats via /move_base/base_cmd_vel
  - Positive 3D link clearance maintained while grasping
  - Box physically lifted off the ground (dz_obj >= 0.15 m)
  - After lift & stand-up, base remains strictly stationary at the new parking spot
"""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from wheel_arm_abs_vel.msg import (
    RigidTeleopAnchor,
    RigidTeleopTarget,
    VelocityIkShadow,
    WholeBodyIkReference,
)


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE.parent
SCENE_DIR = WORKSPACE_SRC / "kuavo_assets/models/biped_s62/xml"
TMP_SCENE = SCENE_DIR / "_tmp_scene_s62_pickup_benchmark.xml"


def write_pickup_scene(x_box, y_box=0.0, z_box=0.145):
    xml = f"""<?xml version='1.0' encoding='UTF-8'?>
<mujoco model="kuavo s62 rigid pickup benchmark">
  <include file="biped_s62.xml"/>

  <statistic center="0 0 1" extent="1.8"/>

  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge"
             rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane" friction="2.0 0.3 0.01"/>

    <!-- Real dynamic graspable parcel box resting squarely on floor z=0 -->
    <body name="pickup_target" pos="{x_box:.4f} {y_box:.4f} {z_box:.4f}">
      <freejoint name="pickup_target_joint"/>
      <inertial pos="0 0 0" mass="0.35" diaginertia="0.004 0.003 0.003"/>
      <geom name="pickup_box_geom" type="box" size="0.032 0.130 0.145"
            friction="2.5 0.05 0.01" solimp="0.95 0.99 0.001" solref="0.01 1.0"
            rgba="0.9 0.25 0.1 1.0" contype="1" conaffinity="1"/>
    </body>
  </worldbody>
</mujoco>
"""
    TMP_SCENE.write_text(xml)


class BenchmarkMonitor:
    def __init__(self):
        self.lock = threading.Lock()
        self.odom_pose = None
        self.odom_history = []
        self.cmd_vel_samples = []
        self.ik_base_dq_samples = []
        self.obj_pose = None
        self.obj_z_history = []
        self.anchor = None
        self.shadow = None
        self.diag = None
        self.formal = None
        self.solve_us_samples = []
        self.plan_ms_samples = []
        self.rt_clr_samples = []
        self.verdict_counts = {}
        self.recording = False
        self.seq = 0
        self.record_t0 = 0.0
        self.last_left_pos = None
        self.trace_diag = os.environ.get("TRACE_DIAG", "0") == "1"
        self.trace_count = 0

        rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=20)
        rospy.Subscriber("/move_base/base_cmd_vel", Twist, self._on_cmd_vel, queue_size=50)
        rospy.Subscriber("/mujoco/pickup_target_pose", PoseStamped, self._on_obj, queue_size=20)
        rospy.Subscriber("/wheel_arm/rigid_anchor", RigidTeleopAnchor, self._on_anchor, queue_size=20)
        rospy.Subscriber("/whole_body_velocity_ik/diagnostics/reference", VelocityIkShadow, self._on_shadow, queue_size=20)
        rospy.Subscriber("/whole_body_velocity_ik/reference", WholeBodyIkReference, self._on_formal, queue_size=50)
        rospy.Subscriber("/whole_body_velocity_ik/diagnostics/reachability_base_v1", Float64MultiArray, self._on_diag, queue_size=20)
        self.target_pub = rospy.Publisher("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, queue_size=4)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odom_pose = np.array([p.x, p.y, yaw], dtype=float)
            if self.recording:
                self.odom_history.append(self.odom_pose.copy())

    def _on_cmd_vel(self, msg):
        v = np.array([msg.linear.x, msg.linear.y, msg.angular.z], dtype=float)
        with self.lock:
            if self.recording:
                self.cmd_vel_samples.append(v)

    def _on_obj(self, msg):
        p = msg.pose.position
        with self.lock:
            self.obj_pose = np.array([p.x, p.y, p.z], dtype=float)
            if self.recording:
                self.obj_z_history.append(float(p.z))

    def _on_anchor(self, msg):
        with self.lock:
            self.anchor = msg

    def _on_formal(self, msg):
        with self.lock:
            self.formal = msg
            if self.recording and msg.valid and len(msg.dq) >= 3:
                self.ik_base_dq_samples.append(np.array(msg.dq[:3], dtype=float))

    def _on_shadow(self, msg):
        with self.lock:
            self.shadow = msg
            if self.recording and msg.solve_time_us > 0:
                self.solve_us_samples.append(float(msg.solve_time_us))

    def _on_diag(self, msg):
        d = list(msg.data)
        with self.lock:
            self.diag = d
            if self.recording and len(d) >= 22:
                v = int(round(d[3]))
                self.verdict_counts[v] = self.verdict_counts.get(v, 0) + 1
                if self.trace_diag and v != 0:
                    if self.trace_count < 20 or self.trace_count % 25 == 0:
                        dt_s = time.monotonic() - self.record_t0
                        print(
                            f"  [D#{self.trace_count} t={dt_s:.2f}s] v={v} act={int(round(d[4]))} reloc={int(round(d[5]))} "
                            f"base={d[6]:.3f} tgt={d[9]:.3f} fclr={d[15]:.4f} rtclr={d[20]:.4f} "
                            f"fpe={d[22] if len(d)>22 else -1:.4f} foe={d[23] if len(d)>23 else -1:.3f} lp={self.last_left_pos}",
                            flush=True,
                        )
                    self.trace_count += 1
                if math.isfinite(d[20]):
                    self.rt_clr_samples.append(float(d[20]))
                if math.isfinite(d[18]) and d[18] > 0:
                    self.plan_ms_samples.append(float(d[18]))

    def reset_recording(self):
        with self.lock:
            self.odom_history = []
            self.cmd_vel_samples = []
            self.ik_base_dq_samples = []
            self.obj_z_history = []
            self.solve_us_samples = []
            self.plan_ms_samples = []
            self.rt_clr_samples = []
            self.verdict_counts = {}
            self.record_t0 = time.monotonic()
            self.trace_count = 0
            self.recording = True

    def stop_recording(self):
        with self.lock:
            self.recording = False
            return dict(
                odom=np.array(self.odom_history) if self.odom_history else np.zeros((1, 3)),
                cmd_vel=np.array(self.cmd_vel_samples) if self.cmd_vel_samples else np.zeros((1, 3)),
                ik_base_dq=np.array(self.ik_base_dq_samples) if self.ik_base_dq_samples else np.zeros((1, 3)),
                obj_z=np.array(self.obj_z_history) if self.obj_z_history else np.zeros(1),
                solve_us=np.array(self.solve_us_samples) if self.solve_us_samples else np.zeros(1),
                plan_ms=np.array(self.plan_ms_samples) if self.plan_ms_samples else np.zeros(1),
                rt_clr=np.array(self.rt_clr_samples) if self.rt_clr_samples else np.array([float("nan")]),
                verdicts=dict(self.verdict_counts),
            )

    def send_world_target(self, left_pos, right_pos, torso_target, ql=(0.0, 0.0, 0.0, 1.0), qr=(0.0, 0.0, 0.0, 1.0)):
        self.seq += 1
        msg = RigidTeleopTarget()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "odom"
        msg.target_frame_mode = RigidTeleopTarget.WORLD_ALIGNED
        msg.session_id = 1
        msg.generation = 1
        msg.control_state = TeleopTcpTarget.CONTROL_ACTIVE
        msg.receive_time_ns = time.monotonic_ns()
        msg.frame_seq = self.seq
        msg.pose_time_domain = RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW
        for a, (p, q) in enumerate(((left_pos, ql), (right_pos, qr))):
            msg.tcp_pose[a].position.x, msg.tcp_pose[a].position.y, msg.tcp_pose[a].position.z = p
            (
                msg.tcp_pose[a].orientation.x,
                msg.tcp_pose[a].orientation.y,
                msg.tcp_pose[a].orientation.z,
                msg.tcp_pose[a].orientation.w,
            ) = q
            msg.arm_pose_valid[a] = True
            msg.arm_twist_valid[a] = False
        msg.torso_target = list(torso_target)
        msg.torso_pose_valid = True
        msg.torso_twist_valid = False
        msg.torso_control_enabled = True
        msg.torso_position_hold = False
        msg.base_control_mode = RigidTeleopTarget.BASE_MODE_AUTO_ASSIST
        self.last_left_pos = [round(float(x), 3) for x in left_pos]
        self.target_pub.publish(msg)


def run_placement(label, x_box_rel, expect_base_move, dynamics_backend="wbc"):
    print("\n======================================================================", flush=True)
    print(f"  S62 MUJOCO + {dynamics_backend.upper()} RIGID BENCHMARK: {label} (x_box_rel={x_box_rel:.3f} m)", flush=True)
    print("======================================================================", flush=True)
    write_pickup_scene(x_box=x_box_rel, y_box=0.0, z_box=0.145)

    port = 11373 if not expect_base_move else 11374
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["ROS_IP"] = "127.0.0.1"
    env["MUJOCO_HEADLESS"] = "1"
    env["KUAVO_RUNTIME_PARTITION"] = "0"
    env["__GL_SYNC_TO_VBLANK"] = "0"
    env["ROBOT_VERSION"] = "62"

    roscore = subprocess.Popen(
        ["roscore", "-p", str(port)],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    sim_proc = None
    ik_proc = None
    res = None
    try:
        time.sleep(2.0)
        sim_log = open(f"/tmp/rigid_mj_bench_sim_{port}.log", "w")
        sim_proc = subprocess.Popen(
            [
                "roslaunch",
                "wheel_arm_abs_vel",
                "load_kuavo_absolute_sim_base.launch",
                "robot_version:=62",
                "with_ik:=false",
                f"dynamics_backend:={dynamics_backend}",
                "rnea_profile:=rigid",
                "base_locked:=false",
                "use_whole_body_base_reference:=true",
                "reference_transport:=ros",
                "rviz:=false",
                "visualize_humanoid:=false",
                "use_joystick:=false",
                f"scene_xml:={TMP_SCENE}",
            ],
            env=env,
            stdout=sim_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        # Wait for MuJoCo + WBC topics
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30.0:
            try:
                out = subprocess.check_output(["rostopic", "list"], env=env, text=True, timeout=3.0)
                if "/odom" in out and "/mujoco/pickup_target_pose" in out and "/move_base/base_cmd_vel" in out and "/sensors_data_raw" in out:
                    break
            except Exception:
                pass
            time.sleep(0.5)

        try:
            subprocess.call(
                ["rosservice", "call", "/sim_start", "data: true"],
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=5.0,
            )
        except Exception:
            pass
        time.sleep(2.5)  # Let S62 settle cleanly on floor

        # Switch WBC arms to external control mode 2
        for srv in ("/wheel_arm_change_arm_ctrl_mode", "/change_arm_ctrl_mode"):
            try:
                subprocess.call(
                    ["rosservice", "call", srv, "control_mode: 2"],
                    env=env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=5.0,
                )
            except Exception:
                pass

        # Load exact production RIGID_WORLD_6D 21D IK parameters onto /rigid_velocity_ik
        for cfg in (
            "fixed_base_18d.yaml",
            "rigid_controller_18d.yaml",
            "rigid_controller_21d_reachability_base.yaml",
        ):
            subprocess.check_call(
                ["rosparam", "load", str(PACKAGE / "config" / cfg), "/rigid_velocity_ik"],
                env=env,
            )
        for k, v in [
            ("/vr_ik/enable_velocity_ik_takeover", "true"),
            ("/rigid_velocity_ik/robot_version", "62"),
            ("/rigid_velocity_ik/ctrl_arm_idx", "2"),
            ("/rigid_velocity_ik/solver_rate_hz", "500.0"),
            ("/rigid_velocity_ik/enable_takeover", "true"),
            ("/rigid_velocity_ik/unlock_transition_enabled", "false"),
            ("/rigid_velocity_ik/use_controller_startup_arm_pose", "false"),
            ("/rigid_velocity_ik/require_external_arm_mode", "false"),
            ("/rigid_velocity_ik/output_prefix", "/whole_body_velocity_ik/diagnostics"),
            ("/rigid_velocity_ik/formal_reference_topic", "/whole_body_velocity_ik/reference"),
            ("/rigid_velocity_ik/mode_topic", "/humanoid_wheel/arm_control_mode_status"),
        ]:
            subprocess.check_call(["rosparam", "set", k, v], env=env)

        ik_log = open(f"/tmp/rigid_mj_bench_ik_{port}.log", "w")
        ik_proc = subprocess.Popen(
            [str(PACKAGE.parents[1] / "devel/lib/wheel_arm_abs_vel/pinocchio_velocity_ik_node"), "__name:=rigid_velocity_ik"],
            env=env,
            stdout=ik_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        # Spawn isolated Python driver on this ROS_MASTER_URI
        driver_code = f"""
import json, math, sys, time
import numpy as np
import rospy
sys.path.insert(0, {str(PACKAGE / 'test')!r})
from rigid_mujoco_dual_placement_pickup_benchmark import BenchmarkMonitor

rospy.init_node('rigid_mj_pickup_driver', anonymous=True)
mon = BenchmarkMonitor()
t0 = time.monotonic()
while time.monotonic() - t0 < 20.0:
    with mon.lock:
        if mon.odom_pose is not None and mon.obj_pose is not None and mon.anchor is not None and mon.formal is not None:
            break
    time.sleep(0.05)

with mon.lock:
    assert mon.odom_pose is not None, 'No /odom!'
    assert mon.obj_pose is not None, 'No /mujoco/pickup_target_pose!'
    assert mon.anchor is not None, 'No /wheel_arm/rigid_anchor!'
    assert mon.formal is not None, 'No /whole_body_velocity_ik/reference!'
    a0 = mon.anchor
    hand0_l = np.array([a0.tcp_pose[0].position.x, a0.tcp_pose[0].position.y, a0.tcp_pose[0].position.z])
    hand0_r = np.array([a0.tcp_pose[1].position.x, a0.tcp_pose[1].position.y, a0.tcp_pose[1].position.z])
    ql0 = (a0.tcp_pose[0].orientation.x, a0.tcp_pose[0].orientation.y, a0.tcp_pose[0].orientation.z, a0.tcp_pose[0].orientation.w)
    qr0 = (a0.tcp_pose[1].orientation.x, a0.tcp_pose[1].orientation.y, a0.tcp_pose[1].orientation.z, a0.tcp_pose[1].orientation.w)
    torso0 = np.array(a0.torso_feature, dtype=float)
    odom0 = mon.odom_pose.copy()
    obj0 = mon.obj_pose.copy()

print(f'  [Settled] odom0={{odom0.round(4)}}, obj0={{obj0.round(4)}}, hand0_l={{hand0_l.round(4)}}, torso0={{torso0.round(4)}}', flush=True)

# 1. Latch active takeover cleanly at settled physical FK pose
r = rospy.Rate(100.0)
ts = time.monotonic()
while time.monotonic() - ts < 1.4:
    mon.send_world_target(hand0_l, hand0_r, torso0, ql=ql0, qr=qr0)
    r.sleep()

with mon.lock:
    assert mon.formal is not None and mon.formal.takeover_active, 'WBC 21D takeover did not activate!'
    odom0 = mon.odom_pose.copy()
    obj0 = mon.obj_pose.copy()

def interp_seg(dur, p0_l, p1_l, p0_r, p1_r, t0_f, t1_f):
    ts = time.monotonic()
    while time.monotonic() - ts < dur and not rospy.is_shutdown():
        u = min(1.0, (time.monotonic() - ts) / max(dur, 1e-3))
        s = 0.5 * (1.0 - math.cos(math.pi * u))
        pl = (1.0 - s) * p0_l + s * p1_l
        pr = (1.0 - s) * p0_r + s * p1_r
        tf = (1.0 - s) * t0_f + s * t1_f
        mon.send_world_target(pl, pr, tf)
        r.sleep()

# Raise hands smoothly from MuJoCo q=0 hang to natural VR chest-ready pose before benchmark
ready_l = np.array([0.42, 0.24, 0.82])
ready_r = np.array([0.42, -0.24, 0.82])
interp_seg(1.6, hand0_l, ready_l, hand0_r, ready_r, torso0, torso0)
interp_seg(0.6, ready_l, ready_l, ready_r, ready_r, torso0, torso0)

with mon.lock:
    odom0 = mon.odom_pose.copy()
    obj0 = mon.obj_pose.copy()

mon.reset_recording()

bx, by = obj0[0], obj0[1]
z_grasp = 0.255
z_lift = 0.560
y_open = 0.205
y_squeeze = 0.118

t_crouch = torso0 + np.array([0.14, -0.21, 0.65, 0.0])
t_lift = torso0 + np.array([0.02, -0.05, 0.10, 0.0])

# Phase 1: Crouch + approach box sides (triggers retreat automatically on Placement B!)
pre_l = np.array([bx, by + y_open, z_grasp])
pre_r = np.array([bx, by - y_open, z_grasp])
interp_seg(2.5, ready_l, pre_l, ready_r, pre_r, torso0, t_crouch)
interp_seg(2.5, pre_l, pre_l, pre_r, pre_r, t_crouch, t_crouch)

# Phase 2: Squeeze hands onto box faces (real MuJoCo contact friction grasp!)
sq_l = np.array([bx, by + y_squeeze, z_grasp])
sq_r = np.array([bx, by - y_squeeze, z_grasp])
interp_seg(1.2, pre_l, sq_l, pre_r, sq_r, t_crouch, t_crouch)
interp_seg(0.5, sq_l, sq_l, sq_r, sq_r, t_crouch, t_crouch)

# Phase 3: Lift box straight up off floor!
lift_l = np.array([bx, by + y_squeeze, z_lift])
lift_r = np.array([bx, by - y_squeeze, z_lift])
interp_seg(2.2, sq_l, lift_l, sq_r, lift_r, t_crouch, t_lift)
interp_seg(1.0, lift_l, lift_l, lift_r, lift_r, t_lift, t_lift)

data = mon.stop_recording()
with mon.lock:
    odom_end = mon.odom_pose.copy()
    obj_end = mon.obj_pose.copy()

# Phase 4: Post-lift stand-up stability for 1.5 s (must NOT drift back!)
mon.reset_recording()
interp_seg(1.5, lift_l, lift_l, lift_r, lift_r, t_lift, t_lift)
post = mon.stop_recording()
with mon.lock:
    odom_post = mon.odom_pose.copy()

odom_arr = data['odom']
odom_path = float(np.sum(np.linalg.norm(np.diff(odom_arr[:, :2], axis=0), axis=1))) if len(odom_arr) > 1 else 0.0
res = dict(
    odom0=odom0.tolist(),
    odom_end=odom_end.tolist(),
    dx_odom=float(odom_end[0] - odom0[0]),
    dy_odom=float(odom_end[1] - odom0[1]),
    odom_path_m=odom_path,
    max_wbc_cmd_vel=float(np.max(np.abs(data['cmd_vel']))),
    wbc_cmd_vel_frames=int(len(data['cmd_vel'])),
    max_ik_base_dq=float(np.max(np.abs(data['ik_base_dq']))),
    obj_z_start=float(obj0[2]),
    obj_z_max=float(np.max(data['obj_z'])),
    obj_z_end=float(obj_end[2]),
    obj_dz_lift=float(obj_end[2] - obj0[2]),
    min_rt_clearance_m=float(np.nanmin(data['rt_clr'])) if len(data['rt_clr']) else float('nan'),
    plan_ms_p95=float(np.percentile(data['plan_ms'], 95)) if len(data['plan_ms']) else 0.0,
    solve_us_p95=float(np.percentile(data['solve_us'], 95)) if len(data['solve_us']) else 0.0,
    verdicts=data['verdicts'],
    post_max_wbc_cmd_vel=float(np.max(np.abs(post['cmd_vel']))),
    post_drift_m=float(np.linalg.norm(odom_post[:2] - odom_end[:2])),
)
print('RESULT_JSON:' + json.dumps(res), flush=True)
"""
        out = subprocess.check_output(
            ["/usr/bin/python3", "-c", driver_code],
            env=env,
            text=True,
            timeout=90.0,
        )
        res = None
        for line in out.splitlines():
            if line.startswith("RESULT_JSON:"):
                res = json.loads(line[len("RESULT_JSON:"):])
            else:
                print(line, flush=True)
        assert res is not None, f"Driver produced no RESULT_JSON:\n{out}"
        print(f"  [SUMMARY {label}]", flush=True)
        print(
            f"    WBC /move_base/base_cmd_vel: max={res['max_wbc_cmd_vel']:.9f} "
            f"(frames={res['wbc_cmd_vel_frames']}), IK max|dq_base|={res['max_ik_base_dq']:.9f}",
            flush=True,
        )
        print(
            f"    Odom displacement: dx={res['dx_odom']:.4f}m, dy={res['dy_odom']:.4f}m, path={res['odom_path_m']:.4f}m",
            flush=True,
        )
        print(
            f"    Object Z height:   start={res['obj_z_start']:.4f}m -> end={res['obj_z_end']:.4f}m "
            f"(max={res['obj_z_max']:.4f}m, lifted={res['obj_dz_lift']:.4f}m)",
            flush=True,
        )
        print(
            f"    Clearance & Perf:  min_3d_clr={res['min_rt_clearance_m']:.4f}m, "
            f"plan_p95={res['plan_ms_p95']:.2f}ms, 500Hz_p95={res['solve_us_p95']:.0f}us",
            flush=True,
        )
        print(
            f"    Verdicts:          {res['verdicts']} | Post-lift cmd_vel max={res['post_max_wbc_cmd_vel']:.9f}, "
            f"drift={res['post_drift_m']:.5f}m",
            flush=True,
        )
        return res
    finally:
        for proc in (ik_proc, sim_proc, roscore):
            if proc is not None and proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                    proc.wait(timeout=6.0)
                except Exception:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except Exception:
                        pass
        for log_path in (f"/tmp/rigid_mj_bench_sim_{port}.log", f"/tmp/rigid_mj_bench_ik_{port}.log"):
            if os.path.exists(log_path) and res is None:
                lines = Path(log_path).read_text(errors="replace").splitlines()
                print(f"\n--- TAIL {log_path} ---", flush=True)
                for ln in lines[-40:]:
                    print("  " + ln, flush=True)
        if TMP_SCENE.exists():
            TMP_SCENE.unlink()


def main():
    dynamics_backend = sys.argv[1] if len(sys.argv) > 1 else "wbc"
    resA = run_placement("Placement A (In-Place Reachable)", x_box_rel=0.580, expect_base_move=False, dynamics_backend=dynamics_backend)
    resB = run_placement("Placement B (Front-Blocked Close to Base)", x_box_rel=0.405, expect_base_move=True, dynamics_backend=dynamics_backend)

    assert resA["max_ik_base_dq"] == 0.0, f"Placement A IK base ref moved: {resA['max_ik_base_dq']}"
    assert resA["max_wbc_cmd_vel"] == 0.0, f"Placement A {dynamics_backend.upper()} /move_base/base_cmd_vel non-zero: {resA['max_wbc_cmd_vel']}"
    assert resA["obj_dz_lift"] >= 0.15, f"Placement A failed to physically lift box! dz={resA['obj_dz_lift']}"

    assert resB["dx_odom"] < -0.05, f"Placement B did not retreat backward! dx_odom={resB['dx_odom']}"
    assert resB["obj_dz_lift"] >= 0.15, f"Placement B failed to physically lift box! dz={resB['obj_dz_lift']}"
    assert resB["min_rt_clearance_m"] > 0.008, f"Placement B violated 3D clearance! min_clr={resB['min_rt_clearance_m']}"
    assert resB["post_max_wbc_cmd_vel"] == 0.0 and resB["post_drift_m"] < 0.01, (
        f"Placement B drifted after lift! cmd={resB['post_max_wbc_cmd_vel']}, drift={resB['post_drift_m']}"
    )

    print(f"\n=== S62 MUJOCO + {dynamics_backend.upper()} RIGID DUAL-PLACEMENT PHYSICAL GRASP-AND-LIFT BENCHMARK ALL PASSED! ===", flush=True)


if __name__ == "__main__":
    main()
