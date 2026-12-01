import os
"""ROS transport for the dev biped controller; only final /joint_cmd drives physics."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
import threading
import time

import mujoco
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from kuavo_msgs.msg import jointCmd, sensorsData, robotHandPosition
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt64MultiArray
from std_srvs.srv import SetBool, SetBoolResponse
from .conveyor import JOINT_NAMES, scene_xml
from ..common.gripper import gripper_message, DEXHAND_FRAME
from ..common.diagnostics import diagnostic_io, diagnostic_log, source_revision


class TorqueBridge:
    def __init__(self, environment):
        self.env = environment
        self.scene = environment.scene
        self.timing = environment.timing
        self._imu_rotation = np.zeros(9)
        self.dexterous = self.scene.version == 100049
        self.names = self.scene.joint_names
        self._init_feedback_messages()
        self.started = False
        self.waiting_for_start = True
        self.received = 0.
        self.command_lock = threading.Lock()
        self.pending_command = None
        self.command_stamp = 0
        self.command_seq = 0
        self.steps = 0
        self.command_steps = 0
        self.sensor_epoch = None
        self.state_stamp = None
        self.applied_commands = []
        self.command_age_max = 0.
        self.step_cost_max = 0.
        self.step_cost_total = 0.
        self.policy_received = False
        self.log = None
        self.log_scope = None
        self.process = None
        self.gripper_state_pub = rospy.Publisher("/dexhand/state" if self.dexterous else "/gripper/state", JointState, queue_size=100)
        self.gripper_command_pub = rospy.Publisher("/dexhand/commanded_position" if self.dexterous else "/gripper/command", JointState, queue_size=100)
        self.hand_target_pub = (rospy.Publisher("/control_robot_hand_position", robotHandPosition, queue_size=100)
                                if self.dexterous else None)
        self.last_hand_target_ns = 0
        self.sub = rospy.Subscriber("/joint_cmd", jointCmd, self.command, queue_size=1, tcp_nodelay=True)
        self.service = rospy.Service("/sim_start", SetBool, self.start)
        self.applied = rospy.Publisher("/competition/applied_command", UInt64MultiArray, queue_size=100)
        self.base_pub = rospy.Publisher("/competition/base_pose", PoseStamped, queue_size=10)
        self.metadata = rospy.Publisher("/competition/control_metadata", String, queue_size=1, latch=True)
        from ocs2_msgs.msg import mpc_flattened_controller
        self.policy_sub = rospy.Subscriber("/humanoid_mpc_policy", mpc_flattened_controller,
                                          self.policy, queue_size=1)
        self.sensor_ids = {n: self.scene.model.sensor(n).adr[0]
                           for n in ("BodyAcc", "BodyGyro", "BodyQuat")}
        self.acc = self.sensor_ids["BodyAcc"]
        self.gyro = self.sensor_ids["BodyGyro"]
        self.quat = self.sensor_ids["BodyQuat"]

    def policy(self, _msg):
        self.policy_received = True

    def command(self, msg):
        began = time.monotonic()
        try:
            fields = ("joint_q", "joint_v", "tau", "tau_max", "tau_ratio",
                      "joint_kp", "joint_kd", "control_modes")
            if msg.header.frame_id != "competition_final_tau_v1":
                raise ValueError("refusing non-final joint_cmd publisher")
            if any(len(getattr(msg, name)) != len(self.names) for name in fields):
                raise ValueError("joint_cmd arrays must match model joint count")
            if any(msg.joint_kp) or any(msg.joint_kd) or any(m != 2 for m in msg.control_modes):
                raise ValueError("joint_cmd must be final torque mode with zero PD gains")
            if not all(math.isfinite(v) for values in
                       (msg.joint_q, msg.joint_v, msg.tau_max, msg.tau_ratio) for v in values):
                raise ValueError("nonfinite joint_cmd")
            if not np.array_equal(msg.tau_max, self.scene.torque_limits) or any(r != 1 for r in msg.tau_ratio):
                raise ValueError("joint_cmd limits/ratio do not match the scene")
            age = (rospy.Time.now() - msg.header.stamp).to_sec()
            if msg.header.stamp.is_zero() or age < -.05 or age > .1:
                raise ValueError("final joint_cmd timestamp missing/stale/future: {:.3f}s".format(age))
            tau = np.asarray(msg.tau, dtype=float)
            if not np.all(np.isfinite(tau)):
                raise ValueError("joint_cmd must contain 30 finite final torques")
            if np.any(np.abs(tau) > self.scene.torque_limits):
                raise ValueError("final torque exceeds model limit; receiver never clips")
            # Receiving must not wait for physics, rendering snapshots or IK.
            # Only the physics thread touches MuJoCo; it consumes the newest
            # complete torque/sequence/stamp tuple at the next step boundary.
            with self.command_lock:
                self.pending_command = (tau, msg.header.seq, msg.header.stamp.to_nsec(), time.monotonic())
                self.command_age_max = max(self.command_age_max, age)
            # Record the validated controller target, never infer it from feedback.
            self.publish_hand(self.gripper_command_pub, msg.header.stamp, msg.joint_q[28:], 255.)
            if self.dexterous:
                self.publish_hand_target(msg.header.stamp, msg.joint_q[28:])
        except Exception as error:
            if self.env.error is None:
                self.env.error = error
            self.env.stop.set()
        finally:
            self.timing.record("command_callback", time.monotonic() - began)

    def publish_hand(self, publisher, stamp, values, scale):
        if self.dexterous:
            message = JointState()
            message.header.stamp = stamp
            message.name = self.scene.channel_names
            message.position = self.scene.hand_channels(values)
        else:
            message = gripper_message(stamp, values, scale)
        publisher.publish(message)

    def publish_hand_target(self, stamp, values):
        # Record the accepted 12-channel target at 50 Hz, including waiting.
        # The frame marker prevents this compatibility publication from feeding
        # back into the public command input.
        if stamp.to_nsec() - self.last_hand_target_ns < 20_000_000:
            return
        self.last_hand_target_ns = stamp.to_nsec()
        channels = np.rint(self.scene.hand_channels(values)).astype(int).tolist()
        message = robotHandPosition()
        message.header.stamp, message.header.frame_id = stamp, DEXHAND_FRAME
        message.left_hand_position, message.right_hand_position = channels[:6], channels[6:]
        self.hand_target_pub.publish(message)

    def start(self, request):
        self.started = bool(request.data)
        return SetBoolResponse(True, "competition physics " + ("started" if self.started else "paused"))

    def launch(self):
        root = Path(__file__).resolve().parents[5]
        sources = Path(os.environ.get("COMPETITION_SOURCE_ROOT", root / "src"))
        rospy.set_param("/competition/head_first_moments", self.scene.head_first_moments())
        rospy.set_param("/competition/joint_names", self.names)
        # SDK reads and caches this identity before constructing its hand publisher.
        if self.dexterous:
            rospy.set_param("/end_effector_type", "qiangnao")
            rospy.set_param("/competition/finger_ranges", self.scene.finger_ranges.tolist())
        elif rospy.get_param("/end_effector_type", None) == "qiangnao":
            rospy.delete_param("/end_effector_type")
        rospy.set_param("/competition/resume_wbc_budget", getattr(self.scene, "resume_wbc_budget", False))
        rospy.set_param("/competition/gripper_kp", getattr(self.scene, "gripper_kp", 10.))
        rospy.set_param("/competition/ready_gripper_q", getattr(self.scene, "ready_gripper_q", 0.))
        rospy.set_param("/competition/torque_limits", self.scene.torque_limits.tolist())
        rospy.set_param("/competition/actuator_config", str(sources / "mujoco/config/actuator_dynamics_config.yaml"))
        # Do not let a previous round's initial state unlock a new controller.
        if rospy.has_param("/robot_init_state_param"):
            rospy.delete_param("/robot_init_state_param")
        log_dir = self.env.run_dir
        self.log_scope = diagnostic_log(log_dir / "task1-controller.log", self.env.mode, "w")
        self.log = self.log_scope.__enter__()
        launch = root / "src/robot_competition/launch/biped_control.launch"
        self.process = self.env.guard.add(subprocess.Popen(
            ["roslaunch", str(launch), "robot_version:=" + str(self.scene.version), "eval_mode:=" + str(self.env.mode == "eval").lower()], stdout=self.log, stderr=subprocess.STDOUT,
            start_new_session=True), graceful=True, process_group=True)
        deadline = time.monotonic() + 300
        while not rospy.has_param("/robot_init_state_param"):
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError("controller did not produce initial pose; see run diagnostics/task1-controller.log")
            time.sleep(.05)
        with self.env.lock:
            initial = rospy.get_param("/robot_init_state_param")
            with diagnostic_io(self.env.mode, "task1-initial-state.json"):
                (log_dir / "task1-initial-state.json").write_text(json.dumps(initial))
            self.scene.initialize_robot(initial)
            self.initial_height = float(initial[2])
        import yaml
        config = yaml.safe_load((sources / "mujoco/config/actuator_dynamics_config.yaml").read_text())
        import platform
        import cv2
        files = list((root / "src/robot_competition/python").rglob("*.py"))
        files += list((root / "src/robot_competition/config").glob("*"))
        files += list((root / "src/robot_competition/launch").glob("*"))
        files += [sources / "humanoid-control/humanoid_controllers/include/humanoid_controllers/CompetitionTorque.h",
                  sources / "humanoid-control/humanoid_controllers/src/humanoidController.cpp"]
        files += [sources / "humanoid-control/humanoid_interface_ros/src/visualization/HumanoidVisualizer.cpp",
                  sources / "humanoid-control/humanoid_interface_ros/include/humanoid_interface_ros/visualization/HumanoidVisualizer.h"]
        assets = sources / ("kuavo_assets/models/biped_s" + str(self.scene.version))
        files += [assets / p.relative_to(root / ("src/kuavo_assets/models/biped_s" + str(self.scene.version)))
                  for p in (root / ("src/kuavo_assets/models/biped_s" + str(self.scene.version))).rglob("*")
                  if p.is_file() and p.suffix.lower() in (".xml", ".urdf", ".stl", ".obj")]
        files += [sources / "mujoco/config/actuator_dynamics_config.yaml"]
        files += list((sources / "humanoid-control/humanoid_wbc/src").glob("*.cpp"))
        files += list((sources / "humanoid-control/humanoid_wbc/include/humanoid_wbc").glob("*.h"))
        files += [sources / "humanoid-control/humanoid_controllers/src/controllerNodelet.cpp"]
        files += [root / "src/openlet_4pro_overlay/manifest.json"]
        revision = source_revision(root)
        release = root / "installed/4pro/release.json"
        if not (root / "src/humanoid-control/humanoid_interface/package.xml").exists() and release.is_file():
            files.append(release)
        self.provenance = dict(
            git_revision=revision,
            source_sha256={str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
            scene_sha256=hashlib.sha256(self.scene.xml.encode()).hexdigest(),
            mujoco=mujoco.__version__, python=platform.python_version(), opencv=cv2.__version__,
            platform=platform.platform(), head_first_moments=self.scene.head_first_moments(),
            gripper_tracking_kp=getattr(self.scene, "gripper_kp", 10.))
        with diagnostic_io(self.env.mode, "provenance.json"):
            (log_dir / "provenance.json").write_text(json.dumps(self.provenance, indent=2))
        self.metadata.publish(json.dumps(dict(
            schema="joint_cmd/final_tau_v1", robot=self.scene.version, joint_names=self.names,
            gripper_ready=("open, six Inspire channels" if self.dexterous else "open, q=-0.4 rad" if getattr(self.scene, "ready_gripper_q", 0.) == -.4
                           else "closed, q=0 rad"), sensor_clock="epoch + physics steps * timestep",
            tau_units="Nm", state_units="rad,rad/s,Nm", command_units="joint_q:rad,joint_v:rad/s,tau:Nm",
            torque_limits=self.scene.torque_limits.tolist(), timestep=self.scene.model.opt.timestep,
            controller="dev double-support MPC/WBC", seed=self.scene.seed,
            initial_state=initial, git_revision=revision,
            controller_source_sha256=hashlib.sha256((sources / "humanoid-control/humanoid_controllers/include/humanoid_controllers/CompetitionTorque.h").read_bytes()).hexdigest(),
            tracking=yaml.safe_load((root / "src/robot_competition/config/torque_control.yaml").read_text()),
            gripper_tracking_kp=getattr(self.scene, "gripper_kp", 10.),
            compensation=config, model_sha256=hashlib.sha256(self.scene.xml.encode()).hexdigest(),
            applied_command_fields=["joint_cmd.header.seq", "joint_cmd.header.stamp_ns", "simulation_time_ns", "joint_states.header.stamp_ns"])))

    def controller_failure(self, fallback):
        # /rosout may disconnect during shutdown; the per-round launch log is retained.
        from .startup_diagnostics import ControlFault
        path = self.env.run_dir / "task1-controller.log"
        with diagnostic_io(self.env.mode, path):
            if path.exists():
                for line in path.read_text(errors="replace").splitlines():
                    if ("[competition_wbc_fault]" in line or
                            "[humanoid Controller] Safety check failed!" in line):
                        return ControlFault(line.strip())
        return RuntimeError(fallback)

    def check(self):
        if self.process is not None and self.process.poll() is not None:
            raise self.controller_failure("MPC/WBC launch exited; see run diagnostics/task1-controller.log")

    def _init_feedback_messages(self):
        # Non-latched rospy publishers serialize before queuing immutable bytes.
        # These objects belong exclusively to the physics thread; all sampled
        # fields below are replaced before every publish.
        self._joint_message = JointState()
        self._joint_message.name = list(self.names)
        self._sensor_message = sensorsData()
        self._sensor_message.header.frame_id = "world"

    def feedback(self, stamp):
        self.state_stamp = stamp
        s = self.scene
        state = self._joint_message
        state.header.stamp = stamp
        state.position = s.data.qpos[s.joint_q].tolist()
        state.velocity = s.data.qvel[s.joint_v].tolist()
        state.effort = s.data.qfrc_actuator[s.joint_v].tolist()
        self.env.joint_pub.publish(state)
        self.publish_hand(self.gripper_state_pub, stamp, state.position[28:], .8)
        msg = self._sensor_message
        msg.header.stamp = stamp
        if self.sensor_epoch is None:
            self.sensor_epoch = stamp
        # Match native MuJoCo: IMU/joint acquisition time follows integrated
        # physics, not Python scheduling jitter or bursts of wall-clock callbacks.
        msg.sensor_time = self.sensor_epoch + rospy.Duration.from_sec(self.steps * s.model.opt.timestep)
        msg.joint_data.joint_q = state.position[:28]
        msg.joint_data.joint_v = state.velocity[:28]
        msg.joint_data.joint_vd = s.data.qacc[s.joint_v[:28]].tolist()
        msg.joint_data.joint_torque = state.effort[:28]
        sd = s.data.sensordata
        qw, qx, qy, qz = sd[self.quat:self.quat+4]
        msg.imu_data.quat.w, msg.imu_data.quat.x = qw, qx
        msg.imu_data.quat.y, msg.imu_data.quat.z = qy, qz
        rot = self._imu_rotation
        mujoco.mju_quat2Mat(rot, sd[self.quat:self.quat+4])
        gravity = rot[6:9] * 9.81
        # No integration before startup: stationary specific force, as in native MuJoCo.
        acc = sd[self.acc:self.acc+3] if self.steps else gravity
        msg.imu_data.acc.x, msg.imu_data.acc.y, msg.imu_data.acc.z = acc
        msg.imu_data.gyro.x, msg.imu_data.gyro.y, msg.imu_data.gyro.z = sd[self.gyro:self.gyro+3]
        free = acc - gravity
        msg.imu_data.free_acc.x, msg.imu_data.free_acc.y, msg.imu_data.free_acc.z = free
        self.env.sensor_pub.publish(msg)

    def tick(self):
        with self.command_lock:
            command, self.pending_command = self.pending_command, None
        if command is not None:
            tau, self.command_seq, self.command_stamp, self.received = command
            self.scene.command_torque(tau)
            self.command_steps = 0
        stepped = False
        if self.started and self.policy_received and self.received and (self.steps or time.monotonic() - self.received < .05):
            if time.monotonic() - self.received > .1:
                raise self.controller_failure("final /joint_cmd interrupted for 100 ms; physics paused")
            # Bound zero-order hold in simulation time during catch-up bursts.
            # All tasks wait for fresh torque until accepted start. After start,
            # preserve each task's runtime limit, without extrapolation or local PD.
            hold_limit = 1 if self.waiting_for_start else getattr(self.scene, "max_steps_per_command", 0)
            if not hold_limit or self.command_steps < hold_limit:
                task_running = self.scene.running
                began = time.monotonic()
                self.scene.step()
                cost = time.monotonic() - began
                self.timing.record("scene_step", cost)
                self.step_cost_total += cost
                self.step_cost_max = max(self.step_cost_max, cost)
                self.steps += 1
                stepped = True
                self.command_steps += 1
        # Timestamp the acquired post-step state, not the beginning of integration.
        stamp = rospy.Time.now()
        if stepped:
            mapping = [self.command_seq, self.command_stamp, round(self.scene.data.time * 1e9), stamp.to_nsec()]
            self.applied.publish(UInt64MultiArray(data=mapping))
            if task_running:
                self.applied_commands.append(mapping)
        began = time.monotonic()
        self.feedback(stamp)
        self.timing.record("feedback", time.monotonic() - began)

    def base_state(self):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "world"
        d = self.scene.data
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = d.qpos[:3]
        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = d.qpos[3:7]
        self.base_pub.publish(msg)

    def close(self):
        self.sub.unregister()
        self.policy_sub.unregister()
        self.service.shutdown()
        if self.hand_target_pub is not None:
            self.hand_target_pub.unregister()
        for pub in (self.applied, self.base_pub, self.metadata, self.gripper_state_pub, self.gripper_command_pub):
            pub.unregister()
        if self.process is not None:
            # This round's guard owns the launch process group, never unrelated ROS nodes.
            self.env.guard.sweep(grace=5)
        if self.log_scope is not None:
            scope, self.log_scope = self.log_scope, None
            scope.__exit__(None, None, None)
