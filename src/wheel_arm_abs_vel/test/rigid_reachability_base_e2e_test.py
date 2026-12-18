#!/usr/bin/env python3
"""Live 500 Hz Closed-Loop E2E Test for RIGID_WORLD_6D 21-DOF Reachability Mobile Base.

Exercises the REAL compiled `rigid_controller_mapper_node` + `pinocchio_velocity_ik_node`
together over live ROS topics on Kuavo 5W S62 (qiangnao) with async BaseReachabilityPlanner,
3D LinkClearanceModel CBF, exact IEEE-zero base lock, standalone B toggle, X+B chord
immunity, and Left-Grip + Sticks ManualTransit SE(2) co-transport:

  Scenario 1: Fast 1.2 Hz waving + Placement A (x=0.58, z=0.255, in-place reachable)
              -> base reference velocity strictly IEEE 0.0 EVERY SINGLE FRAME!
  Scenario 2: Globally unreachable 12 cm dual-hand target
              -> base velocity strictly IEEE 0.0 EVERY SINGLE FRAME, verdict=HEIGHT_UNREACHABLE (1)
  Scenario 3: Placement B (x=0.405, z=0.255, front-blocked by 0.37 m chassis)
              -> crouches + smoothly retreats minimally (-x), tracks world odom grasp target,
                 maintains positive 3D link clearance, settles cleanly to zero!
  Scenario 4: Stand up at new parking spot
              -> base stays strictly stationary (zero rubber-banding back to x=0)!
  Scenario 5: Far forward target (+1.62 m ahead) + mid-motion abort brake
              -> advances forward minimally (+x), stops cleanly, and brakes cleanly on abort!
  Scenario 6: Full rigid_controller_mapper_node button/stick pipeline over VrRigidTeleopFrame:
              - Engage via trigger cycles -> BASE_MODE_AUTO_ASSIST (1)
              - Standalone B short-click -> BASE_MODE_LOCKED (0) without pausing, base stays 0.0
              - Standalone B again -> BASE_MODE_AUTO_ASSIST (1)
              - X+B pause chord -> CONTROL_HOLD without falsely flipping B lock state
              - Left Grip + Left/Right Sticks -> BASE_MODE_MANUAL_TRANSIT (2), smooth SE(2)
                linear+yaw travel with co-transported arms, clean brake & base_realign_seq bump!
"""
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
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
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from kuavo_msgs.msg import JoySticks, sensorsData
from kuavo_msgs.srv import changeArmCtrlMode, changeArmCtrlModeResponse
from wheel_arm_abs_vel.msg import (
    RigidTeleopAnchor,
    RigidTeleopTarget,
    VelocityIkShadow,
    VrRigidTeleopFrame,
    WholeBodyIkReference,
)


PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE.parent


def quat_from_rpy(roll=0.0, pitch=0.0, yaw=0.0):
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def load_launch_params(robot_version=62):
    import roslaunch.config

    launch_path = str(PACKAGE / "launch/quest_rigid_controller.launch")
    cfg = roslaunch.config.load_config_default(
        [(launch_path, [f"robot_version:={robot_version}", "real:=false", "start_controller:=true", "enable_reachability_base:=true", "base_locked:=false"])],
        None,
        verbose=False,
    )
    for key, param in cfg.params.items():
        rospy.set_param(key, param.value)


class Rigid21DPlant:
    def __init__(self):
        self.lock = threading.Lock()
        self.q = np.zeros(21, dtype=float)
        # Comfortable low-ready elbow-bent arm posture (S62 URDF)
        self.q[3:7] = [0.0, 0.0, 0.0, 0.0]
        self.q[7:14] = [-0.20, 0.15, -0.35, -1.25, 0.0, 0.0, 0.0]
        self.q[14:21] = [-0.20, -0.15, 0.35, -1.25, 0.0, 0.0, 0.0]
        self.dq = np.zeros(21, dtype=float)

        self.latest_ref = None
        self.latest_shadow = None
        self.latest_anchor = None
        self.latest_diag = None
        self.latest_mapper_target = None
        self.owner_seq = 0
        self.ref_count = 0
        self.recording = False
        self.base_vel_samples = []
        self.solve_us_samples = []
        self.rt_clr_samples = []

        self.sensor_pub = rospy.Publisher("/sensors_data_raw", sensorsData, queue_size=2)
        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=2)
        self.mode_pub = rospy.Publisher("/whole_body_velocity_ik/mode", Float64MultiArray, queue_size=2)
        self.owner_pub = rospy.Publisher(
            "/whole_body_velocity_ik/reference/execution_owner", WholeBodyIkReference, queue_size=2
        )
        self.target_pub = rospy.Publisher("/wheel_arm/rigid_teleop_target", RigidTeleopTarget, queue_size=2)
        self.vr_pub = rospy.Publisher("/wheel_arm/vr_rigid_frame", VrRigidTeleopFrame, queue_size=2)

        self.ref_sub = rospy.Subscriber(
            "/whole_body_velocity_ik/reference", WholeBodyIkReference, self._on_ref, queue_size=8
        )
        self.shadow_sub = rospy.Subscriber(
            "/whole_body_velocity_ik/diagnostics/reference", VelocityIkShadow, self._on_shadow, queue_size=4
        )
        self.anchor_sub = rospy.Subscriber(
            "/wheel_arm/rigid_anchor", RigidTeleopAnchor, self._on_anchor, queue_size=4
        )
        self.diag_sub = rospy.Subscriber(
            "/whole_body_velocity_ik/diagnostics/reachability_base_v1",
            Float64MultiArray,
            self._on_diag,
            queue_size=8,
        )
        self.mapper_sub = rospy.Subscriber(
            "/wheel_arm/rigid_teleop_target", RigidTeleopTarget, self._on_mapper_target, queue_size=4
        )
        self.mode_svcs = [
            rospy.Service(s, changeArmCtrlMode, lambda req: changeArmCtrlModeResponse(result=True))
            for s in ("/wheel_arm_change_arm_ctrl_mode", "/change_arm_ctrl_mode")
        ]

    def _on_ref(self, msg):
        with self.lock:
            self.latest_ref = msg
            self.ref_count += 1
            if msg.valid and msg.takeover_active and len(msg.q) == 21 and len(msg.dq) == 21:
                self.q[:] = msg.q
                self.dq[:] = msg.dq
                if self.recording:
                    self.base_vel_samples.append(np.array(msg.dq[:3], dtype=float))
            ack = WholeBodyIkReference()
            ack.header.stamp = rospy.Time.now()
            ack.dof_layout_version = msg.dof_layout_version
            ack.dof_names = list(msg.dof_names)
            ack.dof_groups = list(msg.dof_groups)
            ack.session_id = msg.session_id
            ack.generation = msg.generation
            ack.reference_seq = msg.reference_seq
            ack.authority_state = WholeBodyIkReference.AUTHORITY_ACTIVE
            ack.valid = True
            ack.takeover_requested = True
            ack.takeover_active = True
            ack.q = list(msg.q) if len(msg.q) == 21 else list(self.q)
            ack.dq = list(msg.dq) if len(msg.dq) == 21 else [0.0] * 21
            ack.ddq = list(msg.ddq) if len(msg.ddq) == 21 else [0.0] * 21
            ack.stopping_acceleration = (
                list(msg.stopping_acceleration) if len(msg.stopping_acceleration) == 21 else [2.0] * 21
            )
            ack.position_lower = list(msg.position_lower) if len(msg.position_lower) == 21 else [-10.0] * 21
            ack.position_upper = list(msg.position_upper) if len(msg.position_upper) == 21 else [10.0] * 21
            ack.execution_clock_domain = msg.execution_clock_domain
            ack.producer_instance = msg.producer_instance
            ack.execution_owner_instance = "rigid_reachability_e2e_owner"
            ack.execution_epoch = msg.execution_epoch
            ack.recovery_anchor_seq = msg.recovery_anchor_seq
            ack.safety_braking = False
            ack.generated_monotonic_ns = time.monotonic_ns()
            self.owner_seq += 1
            ack.owner_feedback_seq = self.owner_seq
            ack.producer_lease_deadline_ns = ack.generated_monotonic_ns + int(0.30e9)
            self.owner_pub.publish(ack)

    def _on_shadow(self, msg):
        with self.lock:
            self.latest_shadow = msg
            if self.recording and msg.solve_time_us > 0:
                self.solve_us_samples.append(float(msg.solve_time_us))

    def _on_anchor(self, msg):
        with self.lock:
            self.latest_anchor = msg

    def _on_diag(self, msg):
        d = list(msg.data)
        with self.lock:
            self.latest_diag = d
            if self.recording and len(d) > 20 and math.isfinite(d[20]):
                self.rt_clr_samples.append(float(d[20]))

    def _on_mapper_target(self, msg):
        with self.lock:
            self.latest_mapper_target = msg

    def start_record(self):
        with self.lock:
            self.base_vel_samples = []
            self.solve_us_samples = []
            self.rt_clr_samples = []
            self.recording = True

    def stop_record(self):
        with self.lock:
            self.recording = False
            b = np.array(self.base_vel_samples) if self.base_vel_samples else np.zeros((1, 3))
            s = np.array(self.solve_us_samples) if self.solve_us_samples else np.zeros(1)
            c = np.array(self.rt_clr_samples) if self.rt_clr_samples else np.array([float("nan")])
        return b, s, c

    def publish_plant_state(self):
        with self.lock:
            q = self.q.copy()
            dq = self.dq.copy()
        now = rospy.Time.now()
        sd = sensorsData()
        sd.header.stamp = now
        sd.joint_data.joint_q = list(q[3:21]) + [0.0, 0.0]
        sd.joint_data.joint_v = list(dq[3:21]) + [0.0, 0.0]
        self.sensor_pub.publish(sd)

        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = "odom"
        od.child_frame_id = "base_link"
        od.pose.pose.position.x = q[0]
        od.pose.pose.position.y = q[1]
        yaw = q[2]
        od.pose.pose.orientation.z = math.sin(0.5 * yaw)
        od.pose.pose.orientation.w = math.cos(0.5 * yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        od.twist.twist.linear.x = c * dq[0] + s * dq[1]
        od.twist.twist.linear.y = -s * dq[0] + c * dq[1]
        od.twist.twist.angular.z = dq[2]
        self.odom_pub.publish(od)
        self.mode_pub.publish(Float64MultiArray(data=[2.0, 2.0, 0.0]))

    def publish_direct_target(
        self,
        seq,
        left_pos,
        right_pos,
        torso_target,
        left_quat=(0.0, 0.0, 0.0, 1.0),
        right_quat=(0.0, 0.0, 0.0, 1.0),
        base_mode=RigidTeleopTarget.BASE_MODE_AUTO_ASSIST,
        manual_twist=(0.0, 0.0, 0.0),
        session_id=100,
    ):
        msg = RigidTeleopTarget()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "odom"
        msg.target_frame_mode = RigidTeleopTarget.WORLD_ALIGNED
        msg.session_id = session_id
        msg.generation = session_id
        msg.control_state = TeleopTcpTarget.CONTROL_ACTIVE
        msg.receive_time_ns = time.monotonic_ns()
        msg.frame_seq = seq
        msg.pose_time_domain = RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW
        for a, (p, q) in enumerate(((left_pos, left_quat), (right_pos, right_quat))):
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
        msg.base_control_mode = base_mode
        msg.manual_base_twist_body.x, msg.manual_base_twist_body.y, msg.manual_base_twist_body.z = manual_twist
        self.target_pub.publish(msg)


def run_e2e():
    ver = 62
    load_launch_params(ver)
    rospy.set_param("/whole_body_velocity_ik/reference/transport", "ros")
    for k, v in {
        "/rigid_velocity_ik/enable_takeover": True,
        "/rigid_velocity_ik/unlock_transition_enabled": False,
        "/rigid_velocity_ik/use_controller_startup_arm_pose": False,
        "/rigid_velocity_ik/output_prefix": "/whole_body_velocity_ik/diagnostics",
        "/rigid_velocity_ik/formal_reference_topic": "/whole_body_velocity_ik/reference",
        "/rigid_velocity_ik/mode_topic": "/whole_body_velocity_ik/mode",
    }.items():
        rospy.set_param(k, v)

    ik_proc = subprocess.Popen(
        [str(PACKAGE.parents[1] / "devel/lib/wheel_arm_abs_vel/pinocchio_velocity_ik_node"), "__name:=rigid_velocity_ik"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    mapper_proc = None
    try:
        plant = Rigid21DPlant()
        stop_flag = threading.Event()

        def plant_loop():
            r = rospy.Rate(250.0)
            while not stop_flag.is_set() and not rospy.is_shutdown():
                plant.publish_plant_state()
                r.sleep()

        t_plant = threading.Thread(target=plant_loop, daemon=True)
        t_plant.start()

        # Wait for IK node + anchor
        t0 = time.monotonic()
        while (plant.ref_count < 10 or plant.latest_anchor is None) and time.monotonic() - t0 < 15.0:
            time.sleep(0.05)
        assert plant.ref_count >= 10 and plant.latest_anchor is not None, "IK node did not initialize"

        with plant.lock:
            a0 = plant.latest_anchor
            p0_l = np.array([a0.tcp_pose[0].position.x, a0.tcp_pose[0].position.y, a0.tcp_pose[0].position.z])
            p0_r = np.array([a0.tcp_pose[1].position.x, a0.tcp_pose[1].position.y, a0.tcp_pose[1].position.z])
            q0_l = (a0.tcp_pose[0].orientation.x, a0.tcp_pose[0].orientation.y, a0.tcp_pose[0].orientation.z, a0.tcp_pose[0].orientation.w)
            q0_r = (a0.tcp_pose[1].orientation.x, a0.tcp_pose[1].orientation.y, a0.tcp_pose[1].orientation.z, a0.tcp_pose[1].orientation.w)
            torso0 = np.array(a0.torso_feature, dtype=float)
        print(f"[Init] S62 anchor frame={a0.header.frame_id}, p0_l={p0_l.round(4)}, torso0={torso0.round(4)}", flush=True)
        assert a0.header.frame_id == "odom", f"Expected odom anchor frame, got {a0.header.frame_id}"

        seq = 1

        def run_seg(dur_s, fn):
            nonlocal seq
            r = rospy.Rate(100.0)
            ts = time.monotonic()
            while time.monotonic() - ts < dur_s and not rospy.is_shutdown():
                el = time.monotonic() - ts
                u = min(1.0, el / max(dur_s, 1e-3))
                kw = fn(u, el)
                seq += 1
                plant.publish_direct_target(seq, **kw)
                r.sleep()

        # Acquire takeover cleanly at initial pose
        run_seg(1.2, lambda u, t: dict(left_pos=p0_l, right_pos=p0_r, left_quat=q0_l, right_quat=q0_r, torso_target=torso0))
        with plant.lock:
            assert plant.latest_ref is not None and plant.latest_ref.takeover_active, "21D rigid takeover did not activate"

        # ------------------------------------------------------------------
        # Scenario 1: Fast 1.2 Hz waving + Placement A (x=0.58, z=0.255)
        # ------------------------------------------------------------------
        plant.start_record()
        base_s1 = plant.q[:3].copy()
        run_seg(
            1.6,
            lambda u, t: dict(
                left_pos=p0_l + np.array([0.08 * math.sin(2 * math.pi * 1.2 * t), 0.0, 0.06 * math.cos(2 * math.pi * 1.2 * t)]),
                right_pos=p0_r + np.array([-0.08 * math.sin(2 * math.pi * 1.2 * t), 0.0, 0.06 * math.cos(2 * math.pi * 1.2 * t)]),
                left_quat=q0_l,
                right_quat=q0_r,
                torso_target=torso0,
            ),
        )
        pA_l = np.array([0.58, 0.20, 0.255])
        pA_r = np.array([0.58, -0.20, 0.255])
        tA = torso0 + np.array([0.14, -0.21, 0.65, 0.0])
        run_seg(
            1.6,
            lambda u, t: dict(
                left_pos=(1 - u) * p0_l + u * pA_l,
                right_pos=(1 - u) * p0_r + u * pA_r,
                torso_target=(1 - u) * torso0 + u * tA,
            ),
        )
        run_seg(0.8, lambda u, t: dict(left_pos=pA_l, right_pos=pA_r, torso_target=tA))
        b1, s1, _ = plant.stop_record()
        max_b1 = float(np.max(np.abs(b1)))
        disp_s1 = float(np.linalg.norm(plant.q[:3] - base_s1))
        with plant.lock:
            err1 = max(plant.latest_anchor.reference_position_error)
        print(
            f"[S1 Fast Wave + Placement A] frames={len(b1)}, max|dq_base|={max_b1:.9f}, "
            f"disp={disp_s1:.9f}m, err={err1:.4f}m, 500Hz_p95={np.percentile(s1, 95):.0f}us",
            flush=True,
        )
        assert max_b1 == 0.0 and disp_s1 == 0.0, f"S1 base moved! max_b={max_b1}, disp={disp_s1}"
        assert err1 < 0.03, f"S1 did not converge in-place: err={err1}"

        # ------------------------------------------------------------------
        # Scenario 2: Globally unreachable 12 cm dual-hand
        # ------------------------------------------------------------------
        plant.start_record()
        p12_l = np.array([0.45, 0.20, 0.12])
        p12_r = np.array([0.45, -0.20, 0.12])
        run_seg(1.2, lambda u, t: dict(left_pos=p12_l, right_pos=p12_r, torso_target=tA))
        b2, _, _ = plant.stop_record()
        max_b2 = float(np.max(np.abs(b2)))
        with plant.lock:
            d2 = plant.latest_diag
        v2 = int(round(d2[3])) if d2 and len(d2) > 4 else -1
        a2 = int(round(d2[4])) if d2 and len(d2) > 4 else -1
        print(f"[S2 Unreachable 12cm] max|dq_base|={max_b2:.9f}, verdict={v2} (1=HEIGHT_UNREACHABLE), action={a2} (2=HOLD)", flush=True)
        assert max_b2 == 0.0, f"S2 base moved on 12 cm target! max_b={max_b2}"
        assert v2 == 1 and a2 == 2, f"Expected verdict=1/action=2, got {v2}/{a2}"

        # Return upright
        run_seg(1.0, lambda u, t: dict(left_pos=p0_l, right_pos=p0_r, left_quat=q0_l, right_quat=q0_r, torso_target=torso0))

        # ------------------------------------------------------------------
        # Scenario 3: Placement B (close to nose x=0.405, z=0.255)
        # ------------------------------------------------------------------
        plant.start_record()
        base_s3 = plant.q[:3].copy()
        pB_l = np.array([0.405, 0.18, 0.255])
        pB_r = np.array([0.405, -0.18, 0.255])
        run_seg(
            1.4,
            lambda u, t: dict(
                left_pos=(1 - u) * p0_l + u * pB_l,
                right_pos=(1 - u) * p0_r + u * pB_r,
                torso_target=(1 - u) * torso0 + u * tA,
            ),
        )
        run_seg(2.4, lambda u, t: dict(left_pos=pB_l, right_pos=pB_r, torso_target=tA))
        b3, s3, clr3 = plant.stop_record()
        retreat_dx = float(plant.q[0] - base_s3[0])
        settled_spd3 = float(np.max(np.abs(plant.dq[:3])))
        with plant.lock:
            err3 = max(plant.latest_anchor.reference_position_error)
            min_clr3 = float(np.nanmin(clr3))
            plan_ms3 = float(plant.latest_diag[18]) if (plant.latest_diag and len(plant.latest_diag) > 18) else float("nan")
        print(
            f"[S3 Placement B (x=0.405, z=0.255)] retreat_dx={retreat_dx:.4f}m, settled_spd={settled_spd3:.6f}, "
            f"err={err3:.4f}m, min_3d_clr={min_clr3:.4f}m, plan_ms={plan_ms3:.2f}ms, 500Hz_p95={np.percentile(s3, 95):.0f}us",
            flush=True,
        )
        assert -0.35 < retreat_dx < -0.05, f"S3 did not retreat minimally! dx={retreat_dx}"
        assert settled_spd3 < 0.005, f"S3 did not settle! spd={settled_spd3}"
        assert err3 < 0.03, f"S3 did not reach world target! err={err3}"
        assert min_clr3 > 0.010, f"S3 violated 3D clearance! min_clr={min_clr3}"

        # ------------------------------------------------------------------
        # Scenario 4: Stand up at new parking spot -> ZERO rubber-banding!
        # ------------------------------------------------------------------
        plant.start_record()
        base_s4 = plant.q[:3].copy()
        lift_l = np.array([0.405, 0.18, 0.68])
        lift_r = np.array([0.405, -0.18, 0.68])
        run_seg(
            1.4,
            lambda u, t: dict(
                left_pos=(1 - u) * pB_l + u * lift_l,
                right_pos=(1 - u) * pB_r + u * lift_r,
                torso_target=(1 - u) * tA + u * torso0,
            ),
        )
        run_seg(0.8, lambda u, t: dict(left_pos=lift_l, right_pos=lift_r, torso_target=torso0))
        b4, _, _ = plant.stop_record()
        max_b4 = float(np.max(np.abs(b4)))
        drift4 = float(np.linalg.norm(plant.q[:3] - base_s4))
        print(f"[S4 Stand-up at New Spot] max|dq_base|={max_b4:.9f}, drift={drift4:.9f}m", flush=True)
        assert max_b4 == 0.0 and drift4 < 1e-4, f"S4 drifted on stand-up! max_b={max_b4}, drift={drift4}"

        # ------------------------------------------------------------------
        # Scenario 5: Far forward target (+1.62 m, reaching forward) + mid-motion abort brake
        # ------------------------------------------------------------------
        base_s5 = plant.q[:3].copy()
        pF_l = np.array([base_s5[0] + 1.62, 0.22, 0.85])
        pF_r = np.array([base_s5[0] + 1.62, -0.22, 0.85])
        q_fwd = quat_from_rpy(pitch=-0.6)
        run_seg(4.3, lambda u, t: dict(left_pos=pF_l, right_pos=pF_r, left_quat=q_fwd, right_quat=q_fwd, torso_target=torso0))
        adv_dx = float(plant.q[0] - base_s5[0])
        settled_spd5 = float(np.max(np.abs(plant.dq[:3])))
        print(f"[S5A Far Forward (+1.62m)] advance_dx={adv_dx:.4f}m, settled_spd={settled_spd5:.6f}", flush=True)
        assert adv_dx > 0.15 and settled_spd5 < 0.01, f"S5A advance/stop failed: dx={adv_dx}, spd={settled_spd5}"

        # Trigger retreat then abort back to in-place chest immediately
        bx = float(plant.q[0])
        run_seg(0.55, lambda u, t: dict(left_pos=[bx + 0.36, 0.18, 0.255], right_pos=[bx + 0.36, -0.18, 0.255], torso_target=tA))
        base_abort = plant.q[:3].copy()
        run_seg(1.0, lambda u, t: dict(left_pos=[base_abort[0] + 0.42, 0.22, 0.88], right_pos=[base_abort[0] + 0.42, -0.22, 0.88], torso_target=torso0))
        abort_dist = float(np.linalg.norm(plant.q[:2] - base_abort[:2]))
        abort_spd = float(np.max(np.abs(plant.dq[:3])))
        print(f"[S5B Mid-Retreat Abort Brake] brake_dist={abort_dist:.4f}m, end_spd={abort_spd:.6f}", flush=True)
        assert abort_dist < 0.12 and abort_spd < 1e-4, f"S5B abort failed: dist={abort_dist}, spd={abort_spd}"

        # ------------------------------------------------------------------
        # Scenario 6: Live rigid_controller_mapper_node controls over VrRigidTeleopFrame
        # ------------------------------------------------------------------
        with plant.lock:
            plant.latest_mapper_target = None
        mapper_proc = subprocess.Popen(
            [
                str(PACKAGE.parents[1] / "devel/lib/wheel_arm_abs_vel/rigid_controller_mapper_node"),
                "__name:=rigid_mapper_e2e",
                "_input_source:=quest",
                "_enable_reachability_base:=true",
                "_world_frame:=odom",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        t_wait = time.monotonic()
        while plant.vr_pub.get_num_connections() == 0 and time.monotonic() - t_wait < 5.0:
            time.sleep(0.05)
        time.sleep(0.25)
        vr_seq = 0

        def send_vr(trig=0.0, btn_x=False, btn_b=False, left_grip=0.0, ly=0.0, lx=0.0, rx=0.0, hmd_x=0.0, hmd_z=1.60, hmd_pitch=0.0, hand_dx=0.0, hand_dz=0.0):
            nonlocal vr_seq
            vr_seq += 1
            f = VrRigidTeleopFrame()
            now_ns = time.monotonic_ns()
            f.header.stamp = rospy.Time.now()
            f.header.frame_id = "vr_tracking_robot_axes"
            f.receive_time_ns = now_ns
            f.send_time_ns = now_ns
            f.pose_time_ns = now_ns
            f.pose_time_domain = RigidTeleopTarget.POSE_TIME_MONOTONIC_NOW
            f.frame_seq = vr_seq
            f.tracking_epoch = 1
            f.nominal_rate_hz = 90.0
            for i in range(3):
                f.pose_valid[i] = True
                f.twist_valid[i] = False
                f.pose[i].orientation.w = 1.0
            f.pose[0].position.x = hand_dx
            f.pose[0].position.y = 0.25
            f.pose[0].position.z = 1.15 + hand_dz
            f.pose[1].position.x = hand_dx
            f.pose[1].position.y = -0.25
            f.pose[1].position.z = 1.15 + hand_dz
            f.pose[2].position.x = hmd_x
            f.pose[2].position.z = hmd_z
            qh = quat_from_rpy(pitch=hmd_pitch)
            f.pose[2].orientation.x, f.pose[2].orientation.y, f.pose[2].orientation.z, f.pose[2].orientation.w = qh
            b = JoySticks()
            b.left_trigger = trig
            b.right_trigger = trig
            b.left_first_button_pressed = btn_x
            b.right_second_button_pressed = btn_b
            b.left_grip = left_grip
            b.left_y = ly
            b.left_x = lx
            b.right_x = rx
            f.buttons = b
            plant.vr_pub.publish(f)

        # Engage via 3 trigger pull/release cycles
        r_vr = rospy.Rate(90.0)
        for _ in range(120):
            send_vr(trig=1.0 if (vr_seq % 12 >= 6) else 0.0)
            r_vr.sleep()
            with plant.lock:
                mt = plant.latest_mapper_target
                if mt is not None and mt.control_state == TeleopTcpTarget.CONTROL_ACTIVE and mt.session_id >= 1:
                    break
        with plant.lock:
            mt = plant.latest_mapper_target
        assert mt is not None and mt.control_state == TeleopTcpTarget.CONTROL_ACTIVE, "Mapper did not engage!"
        assert mt.base_control_mode == RigidTeleopTarget.BASE_MODE_AUTO_ASSIST, f"Expected AUTO_ASSIST on engage, got {mt.base_control_mode}"

        # Wait 0.4s for new session takeover on IK
        for _ in range(40):
            send_vr()
            r_vr.sleep()

        # Standalone B short-click -> BASE_MODE_LOCKED (0), still CONTROL_ACTIVE
        for _ in range(6):
            send_vr(btn_b=True)
            r_vr.sleep()
        for _ in range(10):
            send_vr(btn_b=False)
            r_vr.sleep()
        with plant.lock:
            mt_locked = plant.latest_mapper_target
        assert mt_locked.control_state == TeleopTcpTarget.CONTROL_ACTIVE and mt_locked.base_control_mode == RigidTeleopTarget.BASE_MODE_LOCKED, (
            f"Standalone B click did not toggle BASE_MODE_LOCKED! state={mt_locked.control_state}, mode={mt_locked.base_control_mode}"
        )

        # Standalone B again -> BASE_MODE_AUTO_ASSIST (1)
        for _ in range(6):
            send_vr(btn_b=True)
            r_vr.sleep()
        for _ in range(10):
            send_vr(btn_b=False)
            r_vr.sleep()
        with plant.lock:
            mt_auto = plant.latest_mapper_target
        assert mt_auto.base_control_mode == RigidTeleopTarget.BASE_MODE_AUTO_ASSIST, (
            f"Second B click did not re-enable AUTO_ASSIST! mode={mt_auto.base_control_mode}"
        )

        # X+B chord pauses to HOLD without flipping base_auto_enabled_!
        for _ in range(6):
            send_vr(btn_x=True, btn_b=True)
            r_vr.sleep()
        for _ in range(10):
            send_vr(btn_x=False, btn_b=False)
            r_vr.sleep()
        with plant.lock:
            mt_hold = plant.latest_mapper_target
        assert mt_hold.control_state == TeleopTcpTarget.CONTROL_HOLD, "X+B did not pause"
        # Resume with X+B again -> still BASE_MODE_AUTO_ASSIST!
        for _ in range(6):
            send_vr(btn_x=True, btn_b=True)
            r_vr.sleep()
        for _ in range(25):
            send_vr(btn_x=False, btn_b=False)
            r_vr.sleep()
        with plant.lock:
            mt_resumed = plant.latest_mapper_target
        assert mt_resumed.control_state == TeleopTcpTarget.CONTROL_ACTIVE and mt_resumed.base_control_mode == RigidTeleopTarget.BASE_MODE_AUTO_ASSIST, (
            f"X+B pause/resume corrupted B-lock! state={mt_resumed.control_state}, mode={mt_resumed.base_control_mode}"
        )

        # Left Grip + Left Stick forward + Right Stick yaw -> ManualTransit SE(2) co-transport!
        base_m0 = plant.q[:3].copy()
        realign0 = mt_resumed.base_realign_seq
        saw_manual_mode = False
        for _ in range(90):
            send_vr(left_grip=1.0, ly=0.8, rx=-0.6)
            r_vr.sleep()
            with plant.lock:
                if plant.latest_mapper_target.base_control_mode == RigidTeleopTarget.BASE_MODE_MANUAL_TRANSIT:
                    saw_manual_mode = True
        # Release Left Grip and let it brake + settle
        for _ in range(110):
            send_vr(left_grip=0.0, ly=0.0, rx=0.0)
            r_vr.sleep()
        base_m1 = plant.q[:3].copy()
        settled_spd_m = float(np.max(np.abs(plant.dq[:3])))
        with plant.lock:
            realign1 = plant.latest_mapper_target.base_realign_seq
            end_mode_m = plant.latest_mapper_target.base_control_mode
        travel_m = float(np.linalg.norm(base_m1[:2] - base_m0[:2]))
        dyaw_m = float(abs(base_m1[2] - base_m0[2]))
        print(
            f"[S6 Mapper B/X+B/ManualTransit] saw_manual={saw_manual_mode}, travel={travel_m:.4f}m, "
            f"dyaw={dyaw_m:.4f}rad, settled_spd={settled_spd_m:.6f}, realign_seq={realign0}->{realign1}, end_mode={end_mode_m}",
            flush=True,
        )
        assert saw_manual_mode, "Left Grip did not enter BASE_MODE_MANUAL_TRANSIT"
        assert travel_m > 0.08 and dyaw_m > 0.08, f"ManualTransit did not move/turn! travel={travel_m}, dyaw={dyaw_m}"
        assert settled_spd_m < 1e-4, f"ManualTransit did not brake to zero! spd={settled_spd_m}"
        assert realign1 > realign0 and end_mode_m == RigidTeleopTarget.BASE_MODE_AUTO_ASSIST, (
            f"ManualTransit did not bump realign_seq or return to AUTO_ASSIST! {realign0}->{realign1}, mode={end_mode_m}"
        )

        # ------------------------------------------------------------------
        # Scenario 7: Live Mapper -> 500 Hz IK HMD Posture Intent Gate
        # ------------------------------------------------------------------
        # Re-anchor mapper cleanly at stationary pose after ManualTransit
        hmd_x_anchor = 0.0
        for _ in range(35):
            send_vr(hmd_x=hmd_x_anchor, hand_dx=0.0)
            r_vr.sleep()
        plant.start_record()
        # 7A: Push hands +0.42 m beyond reach while HMD stays stationary -> base strictly 0.0!
        for k in range(110):
            u = min(1.0, (k + 1) / 35.0)
            send_vr(hmd_x=hmd_x_anchor, hand_dx=0.42 * u)
            r_vr.sleep()
        b7a, _, _ = plant.stop_record()
        max_b7a = float(np.max(np.abs(b7a)))
        with plant.lock:
            mt7a = plant.latest_mapper_target
        print(
            f"[S7A Live Mapper->IK HMD Gate Block] hmd_valid={mt7a.hmd_intent_valid}, "
            f"max|dq_base|={max_b7a:.9f}",
            flush=True,
        )
        assert mt7a.hmd_intent_valid, "Mapper did not populate hmd_intent_valid!"
        assert max_b7a == 0.0, f"Stationary HMD failed to gate base motion! max|dq_base|={max_b7a}"

        # 7B: Lean HMD co-directionally (+0.15 m) -> unlocks local base advance and settles!
        bx7_0 = float(plant.q[0])
        for _ in range(160):
            send_vr(hmd_x=hmd_x_anchor + 0.15, hand_dx=0.42)
            r_vr.sleep()
        dx7b = float(plant.q[0] - bx7_0)
        spd7b = float(np.max(np.abs(plant.dq[:3])))
        with plant.lock:
            mt7b = plant.latest_mapper_target
            d7b = plant.latest_diag
        print(
            f"[S7B Live Mapper->IK HMD Lean Unlock] advance_dx={dx7b:.4f}m, settled_spd={spd7b:.6f}, hmd_d=({mt7b.hmd_chest_delta_world.x:.3f},{mt7b.hmd_chest_delta_world.y:.3f}), verdict={d7b[3]}, action={d7b[4]}, tgt=({d7b[9]:.3f},{d7b[10]:.3f},{d7b[11]:.3f}), gate={d7b[24:]}",
            flush=True,
        )
        assert dx7b > 0.05 and dx7b <= 0.52, f"Live HMD lean did not unlock bounded advance! dx={dx7b}"
        assert spd7b < 0.01, f"Live HMD lean relocation did not settle! spd={spd7b}"

        stop_flag.set()
        t_plant.join(timeout=1.0)
        print("\n=== ALL 7 RIGID_WORLD_6D 21-DOF REACHABILITY BASE E2E SCENARIOS PASSED! ===", flush=True)
    finally:
        for proc in (mapper_proc, ik_proc):
            if proc is not None:
                try:
                    proc.send_signal(signal.SIGINT)
                    out, _ = proc.communicate(timeout=4.0)
                except Exception:
                    proc.kill()
                    out, _ = proc.communicate()
                for line in out.splitlines():
                    if any(k in line for k in ["ERROR", "FATAL", "fault", "Demand-driven"]):
                        print("  [node]", line, flush=True)


if __name__ == "__main__":
    rospy.init_node("rigid_reachability_base_e2e_test", anonymous=True)
    run_e2e()
