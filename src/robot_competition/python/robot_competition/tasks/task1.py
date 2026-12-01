"""ROS adapter for the stationary 4pro conveyor task."""
import contextlib
from ..common.diagnostics import diagnostic_io
import json
import os
from pathlib import Path
import threading
import time

PACKAGE = Path(__file__).resolve().parents[3]

CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FPS = 640, 480, 30
JPEG_QUALITY = 95
EVAL_WARNING_AFTER = 55.


def jpeg_image(rgb):
    import cv2
    ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                               [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise RuntimeError("相机 JPEG 编码失败")
    return encoded.tobytes()


def preflight(mode, version_default=200049):
    import importlib.util
    for name in ("mujoco", "numpy", "rospy", "cv2"):
        if importlib.util.find_spec(name) is None:
            raise RuntimeError("缺少依赖 {}，请先 setup/build".format(name))
    if os.environ.get("COMPETITION_HEADLESS") != "1" and not os.environ.get("DISPLAY"):
        raise RuntimeError("原生窗口需要 DISPLAY；后台运行请加 --headless")
    version = os.environ.get("COMPETITION_ROBOT_VERSION", str(version_default))
    if version != str(version_default):
        raise ValueError("当前任务需要机器人型号 {}".format(version_default))


@contextlib.contextmanager
def prepare(seed, guard, mode="action"):
    environment = Environment(seed, guard, mode)
    try:
        yield environment
    except BaseException as error:
        if environment.error is None:
            environment.error = error
        raise
    finally:
        environment.close()


class Environment:
    robot_version = 200049
    task_id = 1
    scene_module = ".conveyor"

    def __init__(self, seed, guard, mode="action"):
        # Set before importing MuJoCo/OpenGL. The packaged image supports EGL with PyOpenGL 3.1.7.
        os.environ.setdefault("MUJOCO_GL", "egl")
        import rospy
        import importlib
        spec = importlib.import_module(self.scene_module, __package__)
        Scene, LIMIT = spec.Scene, spec.LIMIT
        self.home, self.home_rotations = spec.HOME, spec.HOME_ROTATIONS
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import PoseStamped
        from kuavo_msgs.msg import sensorsData, robotHandPosition
        from datetime import datetime, timezone
        import uuid
        self.run_dir = PACKAGE.parents[1] / ".competition/runs" / (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S") +
            "-{}-seed{}-".format(mode, seed) + uuid.uuid4().hex[:8])
        with diagnostic_io(mode, self.run_dir):
            self.run_dir.mkdir(parents=True)
        self.mode = mode
        from .runtime_timing import RuntimeTiming
        self.timing = RuntimeTiming(self.run_dir, mode, seed)
        self.start_snapshot = None
        self.guard = guard
        self.viewer = None
        self.rospy = rospy
        self.scene = Scene(seed, int(os.environ.get("COMPETITION_ROBOT_VERSION", str(self.robot_version))),
                           time_limit=None if mode == "eval" else LIMIT)
        self.scene.timing = self.timing
        print("场景 seed={}，物块颜色={}，灯光={}".format(
            seed, "/".join({"black": "黑", "white": "白", "yellow": "黄", "orange": "橙",
                            "lime": "黄绿", "blue": "蓝", "violet": "紫", "pink": "粉"}.get(c, c) for c in self.scene.colors),
            self.scene.light), flush=True)
        with diagnostic_io(mode, "scene.xml"):
            (self.run_dir / "scene.xml").write_text(self.scene.xml)
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.images_ready = threading.Event()
        self.error = None
        self.accept = False
        self.external_control = False
        self.reported = False
        self.eval_timeout_reported = False
        self.threads = []
        self.subscribers = [
            rospy.Subscriber("/gripper/command", JointState, self.gripper_command, queue_size=1),
            rospy.Subscriber("/control_robot_hand_position", robotHandPosition, self.hand_command, queue_size=1),
            rospy.Subscriber("/kuavo_arm_traj", JointState, self.arm_command, queue_size=1),
            rospy.Subscriber("/competition/task{}/right_target".format(self.task_id), PoseStamped, self.pose_command, queue_size=1)]
        self.state_pub = rospy.Publisher("/competition/task{}/state".format(self.task_id), String, queue_size=1, latch=True)
        self.joint_pub = rospy.Publisher("/joint_states", JointState, queue_size=100)
        # Match joint_states buffering for brief recorder/network scheduling stalls.
        # Preserve real sample stamps; controller freshness checks still apply.
        self.sensor_pub = rospy.Publisher("/sensors_data_raw", sensorsData, queue_size=100)
        import tf2_ros
        self.static_tf = tf2_ros.StaticTransformBroadcaster()
        self.publish_camera_mounts()
        self.arm_pub = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=1)
        self.hand_pub = rospy.Publisher("/competition/hand_target", robotHandPosition, queue_size=1)
        self.controller_arm_pub = rospy.Publisher("/competition/arm_target", JointState, queue_size=1)
        from .torque_bridge import TorqueBridge
        self.bridge = TorqueBridge(self)
        from .startup_diagnostics import StartupDiagnostics
        self.diagnostics = StartupDiagnostics(self)
        self.pose_pubs = [rospy.Publisher("/mujoco/box{}/pose".format(i+1), PoseStamped, queue_size=1) for i in range(3)]
        self.record_topics = ["/joint_cmd", "/joint_states", "/sensors_data_raw",
                              "/gripper/state", "/gripper/command", "/tf", "/tf_static",
                              "/kuavo_arm_traj",
                              "/cam_h/color/image_raw/compressed", "/cam_l/color/image_raw/compressed",
                              "/cam_r/color/image_raw/compressed", "/cam_h/color/camera_info",
                              "/cam_l/color/camera_info", "/cam_r/color/camera_info"]
        self.action_command = ["python3", str(PACKAGE / "scripts/task{}_action.py".format(self.task_id))]

    def accepts_commands(self):
        return (self.accept and not self.stop.is_set() and not self.scene.done
                and (self.scene.running or (self.mode == "eval" and self.external_control)))

    def gripper_command(self, msg):
        # The recorded controller target uses this same topic: never feed it back.
        from ..common.gripper import GRIPPER_FRAME
        if self.mode != "eval" or msg.header.frame_id == GRIPPER_FRAME:
            return
        import numpy as np
        from kuavo_msgs.msg import robotHandPosition
        if len(msg.position) != 2 or not np.all(np.isfinite(msg.position)):
            self.rospy.logwarn_throttle(2., "gripper command requires two finite closure values")
            return
        values = np.clip(msg.position, 0., 255.) * (100. / 255.)
        command = robotHandPosition()
        command.left_hand_position = [int(round(values[0]))]
        command.right_hand_position = [int(round(values[1]))]
        self.hand_command(command)

    def hand_command(self, msg):
        with self.lock:
            if self.accepts_commands():
                import numpy as np
                values = list(msg.left_hand_position) + list(msg.right_hand_position)
                if (any(len(v) not in (0, 1, 6) for v in (msg.left_hand_position, msg.right_hand_position))
                        or not values or not np.all(np.isfinite(values)) or any(v < 0 or v > 100 for v in values)):
                    self.rospy.logwarn_throttle(2., "hand target requires 1 or 6 finite values per hand in [0,100]")
                    return
                self.hand_pub.publish(msg)

    def arm_command(self, msg):
        import numpy as np
        # Our Cartesian controller publishes its resolved commands for recording.
        if msg.header.frame_id == "competition_standard_action":
            return
        with self.lock:
            if self.accepts_commands():
                try:
                    self.validate_command_header(msg.header)
                    angles = np.deg2rad(msg.position)
                    if np.shape(angles) == (14,) and np.all(np.isfinite(angles)):
                        limits = self.scene.model.jnt_range[self.scene.arm_joints]
                        if np.any(angles < limits[:, 0]) or np.any(angles > limits[:, 1]):
                            self.rospy.logwarn_throttle(2., "arm target clipped to model joint limits")
                    self.scene.command_arm(angles, both=self.mode == "eval")
                    msg.position = np.rad2deg(self.scene.targets[self.scene.arm_act]).tolist()
                    from .conveyor import ARM_NAMES
                    msg.name = ARM_NAMES
                    self.controller_arm_pub.publish(msg)
                except ValueError as e:
                    self.rospy.logwarn_throttle(2., str(e))

    def pose_command(self, msg):
        import numpy as np
        p = msg.pose.position
        target = np.array([p.x, p.y, p.z])
        with self.lock:
            if self.accepts_commands():
                q = msg.pose.orientation
                try:
                    self.validate_command_header(msg.header, "world")
                    self.scene.command_pose(target, [q.w, q.x, q.y, q.z])
                except ValueError as error:
                    self.rospy.logwarn_throttle(2., str(error))

    def initialize(self):
        from .startup_diagnostics import ControlFault
        from ..common.errors import RoundStartupError
        try:
            self._initialize()
        except ControlFault as error:
            raise RoundStartupError(str(error) + "; diagnostics=" + str(self.run_dir)) from error

    def initialization_poses(self):
        return ((self.home, self.home_rotations, 4., 8.),)

    def _initialize(self):
        import math
        import numpy as np
        HOME, HOME_ROTATIONS = self.home, self.home_rotations
        from kuavo_msgs.srv import changeArmCtrlMode
        from kuavo_msgs.msg import robotHeadMotionData
        # Build the EGL context before starting the 1 kHz control loop.
        camera_thread = threading.Thread(target=self.run_thread, args=(self.cameras,), daemon=True)
        self.threads.append(camera_thread)
        camera_thread.start()
        deadline = time.monotonic() + 30
        while not self.images_ready.wait(.05):
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError("相机启动超时")
        self.bridge.launch()
        self.ready_limits = self.rospy.get_param("/competition/ready_limits")
        thread = threading.Thread(target=self.run_thread, args=(self.physics,), daemon=True)
        self.threads.append(thread)
        thread.start()
        deadline = time.monotonic() + 300
        while not (self.bridge.received and self.bridge.policy_received):
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError("MPC policy/final joint_cmd startup timed out")
            time.sleep(.05)
        # This subscriber only proves receipt of the first valid MPC policy.
        # The C++ controller keeps its own subscription; avoid decoding unused
        # full trajectories in this Python process for the rest of the round.
        self.bridge.policy_sub.unregister()
        # Allow the estimator and double-support controller to settle.
        self.wait_standing()
        rospy = self.rospy
        rospy.wait_for_service("/enable_wbc_arm_trajectory_control", timeout=15)
        control = rospy.ServiceProxy("/enable_wbc_arm_trajectory_control", changeArmCtrlMode)
        response = control(3)  # native bounded q/v interpolation, then final torque
        if not response.result:
            raise RuntimeError("external arm mode rejected: " + response.message)
        rospy.wait_for_service("/humanoid_change_arm_ctrl_mode", timeout=15)
        response = rospy.ServiceProxy("/humanoid_change_arm_ctrl_mode", changeArmCtrlMode)(2)
        if not response.result:
            raise RuntimeError("MPC external arm mode rejected: " + response.message)
        rospy.wait_for_service("/humanoid_get_arm_ctrl_mode", timeout=15)
        mode = rospy.ServiceProxy("/humanoid_get_arm_ctrl_mode", changeArmCtrlMode)
        deadline = time.monotonic() + 15
        with self.lock:
            held = self.scene.data.qpos[self.scene.arm_q].copy()
        while mode(0).mode != 2:
            self.send_arm(held)
            self.wait_control(.05)
            if time.monotonic() > deadline:
                raise RuntimeError("MPC external arm mode transition timed out")
        self.wait_standing()
        from .conveyor import rotation_error
        head = rospy.Publisher("/robot_head_motion_data", robotHeadMotionData, queue_size=1)
        for stage, (positions, rotations, move_seconds, total_seconds) in enumerate(self.initialization_poses()):
            with self.lock:
                initial = self.scene.data.qpos[self.scene.arm_q].copy()
                goal = np.r_[self.scene.ik("l", positions["l"], iterations=240, rotation=rotations["l"]),
                             self.scene.ik("r", positions["r"], iterations=240, rotation=rotations["r"])]
            for elapsed in self.initialization_progress(total_seconds):
                alpha = min(1., elapsed / move_seconds)
                blend = alpha * alpha * (3 - 2 * alpha)
                if alpha >= 1.:
                    with self.lock:
                        goal = np.r_[self.scene.ik("l", positions["l"], iterations=3, rotation=rotations["l"]),
                                     self.scene.ik("r", positions["r"], iterations=3, rotation=rotations["r"])]
                self.send_arm(initial + blend * (goal - initial))
                head.publish(robotHeadMotionData(joint_data=[0., 25. * (blend if stage == 0 else 1.)]))
        head.unregister()
        with self.lock:
            with diagnostic_io(self.mode, "ready.npz"):
                np.savez(str(self.run_dir / "ready.npz"),
                         qpos=self.scene.data.qpos, qvel=self.scene.data.qvel, tau=self.scene.last_tau,
                         goal=goal, time=self.scene.data.time)
            self.scene.targets[self.scene.arm_act] = goal
            self.scene.ik_targets.clear()
            for side in ("l", "r"):
                site = self.scene.model.site(side + "_push").id
                pos_error = np.linalg.norm(self.scene.data.site_xpos[site] - HOME[side])
                angle_error = np.linalg.norm(rotation_error(
                    self.scene.data.site_xmat[site].reshape(3, 3), HOME_ROTATIONS[side]))
                print("ready {}: position error {:.4f}m, angle {:.2f}deg".format(
                    side, pos_error, math.degrees(angle_error)), flush=True)
                if pos_error > .025 or angle_error > math.radians(1):
                    raise RuntimeError("手部初始化未到达目标姿态: " + side)
            if abs(self.scene.data.qpos[self.scene.head_q] - math.radians(25)) > math.radians(.1):
                raise RuntimeError("头部实测角度未达到向下 25 度 +/-0.1 度")
        self.wait_ready()
        self.diagnostics.save("startup")
        if os.environ.get("COMPETITION_HEADLESS") != "1":
            from ..common.native_viewer import NativeViewer
            self.viewer = NativeViewer(self.scene.xml, self.scene.data, self.guard)
        for target in (self.arm_targets,):
            thread = threading.Thread(target=self.run_thread, args=(target,), daemon=True)
            self.threads.append(thread)
            thread.start()
        deadline = time.monotonic() + 30
        while not self.images_ready.wait(.05):
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError("相机启动超时")
        self.accept = True
        print("task{} MPC/WBC 就绪：{}，最终力矩 /joint_cmd，".format(self.task_id, self.scene.version) +
              ("eval 不因超时自动结束" if self.scene.time_limit is None else "限时 {:g} 秒".format(self.scene.time_limit)), flush=True)

    def validate_command_header(self, header, frame=None):
        if frame is not None and header.frame_id != frame:
            raise ValueError("target frame must be " + frame + "; got " + repr(header.frame_id))
        # Zero is the legacy unstamped command API; nonzero stamps must be fresh.
        if not header.stamp.is_zero():
            age = (self.rospy.Time.now() - header.stamp).to_sec()
            if age < -.05 or age > .5:
                raise ValueError("target timestamp stale/future: {:.3f}s".format(age))

    def wait_standing(self):
        """Require physical settling before either arm-control handover."""
        import math
        import numpy as np
        from .startup_diagnostics import ControlFault
        wall_began, began, stable_since = time.monotonic(), self.simulation_time(), None
        while True:
            self.check()
            with self.lock:
                s = self.scene
                w, x, y, z = s.data.qpos[3:7]
                tilt = math.degrees(math.acos(np.clip(1 - 2*(x*x+y*y), -1, 1)))
                metrics = dict(
                    tilt_deg=tilt, height_m=float(s.data.qpos[2]),
                    base_linear_speed_m_s=float(np.linalg.norm(s.data.qvel[:3])),
                    base_angular_speed_rad_s=float(np.linalg.norm(s.data.qvel[3:6])),
                    joint_speed_rad_s=float(np.max(np.abs(s.data.qvel[s.joint_v]))))
                stable = (tilt < 10 and abs(metrics["height_m"] - self.bridge.initial_height) < .03
                          and all(metrics[k] <= self.ready_limits[k] for k in (
                              "base_linear_speed_m_s", "base_angular_speed_rad_s", "joint_speed_rad_s")))
            now = self.simulation_time()
            stable_since = (stable_since if stable_since is not None else now) if stable else None
            if stable_since is not None and now - stable_since >= 1. and now - began >= 3.:
                print("站姿稳定，允许手臂控制切换: " + json.dumps(metrics), flush=True)
                return
            if now - began >= 15 or time.monotonic() - wall_began >= 45:
                error = ControlFault("站姿未稳定，禁止手臂控制切换: " + json.dumps(metrics))
                self.fail(error)
                raise error
            self.wait_control(.02)

    def readiness(self):
        import math
        import numpy as np
        from .conveyor import rotation_error
        HOME, HOME_ROTATIONS = self.home, self.home_rotations
        s = self.scene
        errors = {}
        for side in ("l", "r"):
            site = s.model.site(side + "_push").id
            errors[side + "_position_m"] = float(np.linalg.norm(s.data.site_xpos[site] - HOME[side]))
            errors[side + "_angle_deg"] = math.degrees(np.linalg.norm(rotation_error(
                s.data.site_xmat[site].reshape(3, 3), HOME_ROTATIONS[side])))
        errors.update(head_error_deg=abs(math.degrees(s.data.qpos[s.head_q]) - 25.),
                      head_speed_deg_s=abs(math.degrees(s.data.qvel[s.joint_v[27]])),
                      joint_speed_rad_s=float(np.max(np.abs(s.data.qvel[s.joint_v]))),
                      base_linear_speed_m_s=float(np.linalg.norm(s.data.qvel[:3])),
                      base_angular_speed_rad_s=float(np.linalg.norm(s.data.qvel[3:6])),
                      gripper_error_rad=float(np.max(np.abs(
                          s.data.qpos[s.joint_q[28:]] - getattr(s, "ready_gripper_q", 0.)))))
        return all(errors[k] <= v for k, v in self.ready_limits.items()), errors

    def wait_ready(self):
        wall_began, began, stable_since = time.monotonic(), self.simulation_time(), None
        samples = []
        while True:
            self.check()
            with self.lock:
                ready, errors = self.readiness()
            now = self.simulation_time()
            samples.append(dict(errors, time=time.monotonic(), simulation_time=now, ready=ready))
            stable_since = (stable_since if stable_since is not None else now) if ready else None
            if stable_since is not None and now - stable_since >= 1.:
                print("准备状态稳定 1 仿真秒，头部实测误差 {:.4f} 度".format(errors["head_error_deg"]), flush=True)
                with diagnostic_io(self.mode, "readiness.json"):
                    (self.run_dir / "readiness.json").write_text(json.dumps(samples))
                return errors
            if now - began >= 15 or time.monotonic() - wall_began >= 45:
                with diagnostic_io(self.mode, "readiness.json"):
                    (self.run_dir / "readiness.json").write_text(json.dumps(samples))
                raise RuntimeError("准备姿态未稳定: " + json.dumps(errors))
            self.wait_control(.02)

    def simulation_time(self):
        with self.lock:
            return float(self.scene.data.time)

    def initialization_progress(self, seconds):
        """Follow physical progress, with a bounded wall-time escape for stalls."""
        began, wall_began = self.simulation_time(), time.monotonic()
        while True:
            self.check()
            elapsed = self.simulation_time() - began
            if elapsed >= seconds:
                return
            if time.monotonic() - wall_began >= 3 * seconds:
                raise RuntimeError("初始化物理推进超时: {:.3f}/{:g} 仿真秒，墙钟上限 {:g} 秒".format(
                    elapsed, seconds, 3 * seconds))
            yield elapsed
            self.wait_control(.02)

    def on_start(self):
        # Called once, after the shared Episode accepts and persists start.
        with self.lock:
            self.bridge.waiting_for_start = False

    def before_start(self):
        try:
            if self.mode == "eval":
                self.check()
                if not self.external_control or not self.accepts_commands():
                    raise RuntimeError("eval has not handed over control")
                with self.lock:
                    _, errors = self.readiness()  # Snapshot only; not an acceptance gate.
            else:
                errors = self.wait_ready()
        except Exception as error:
            self.error = error
            self.stop.set()
            raise
        with self.lock:
            self.start_snapshot = dict(qpos=self.scene.data.qpos.tolist(), qvel=self.scene.data.qvel.tolist(),
                simulation_time=float(self.scene.data.time), readiness=errors,
                stamp_ns=self.bridge.state_stamp.to_nsec())
        with diagnostic_io(self.mode, "start.json"):
            (self.run_dir / "start.json").write_text(json.dumps(self.start_snapshot, indent=2))

    def recording_metadata(self):
        from .appearance import LIGHT_TINTS
        metadata = dict(mode=self.mode, seed=self.scene.seed, box_colors=list(self.scene.colors),
                    spawn_x_m=self.scene.spawn_x.tolist(), light=self.scene.light,
                    light_diffuse=list(LIGHT_TINTS[self.scene.light]),
                    provenance=self.bridge.provenance, start_state=self.start_snapshot,
                    control_metrics=dict(command_age_max_ms=self.bridge.command_age_max*1000,
                        physics_step_compute_max_ms=self.bridge.step_cost_max*1000,
                        physics_step_compute_mean_ms=self.bridge.step_cost_total*1000/max(1, self.bridge.steps)),
                    applied_commands=dict(columns=["joint_cmd_seq", "joint_cmd_stamp_ns", "simulation_time_ns", "joint_states_stamp_ns"],
                        samples=list(self.bridge.applied_commands)),
                    result=self.scene.result(), diagnostics=str(self.run_dir.relative_to(PACKAGE.parents[1])))
        if hasattr(self.scene, "randomization_metadata"):
            metadata.update(self.scene.randomization_metadata())
        return metadata

    def wait_control(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.check()
            time.sleep(min(.02, max(0, deadline - time.monotonic())))

    def send_arm(self, angles):
        import numpy as np
        from sensor_msgs.msg import JointState
        from .conveyor import ARM_NAMES
        msg = JointState()
        msg.header.stamp = self.rospy.Time.now()
        msg.header.frame_id = "competition_standard_action"
        msg.name, msg.position = ARM_NAMES, np.rad2deg(angles).tolist()
        self.controller_arm_pub.publish(msg)
        self.arm_pub.publish(msg)

    def arm_targets(self):
        while not self.stop.is_set():
            with self.lock:
                scene = self.scene
                if scene.cartesian:
                    for side, position in scene.cartesian.items():
                        q = scene.ik(side, position, iterations=3, rotation=scene.cartesian_rotation[side])
                        scene.targets[scene.arm_act[:7] if side == "l" else scene.arm_act[7:]] = q
                if scene.cartesian or (not scene.running and
                        not (self.mode == "eval" and self.external_control and self.accept)):
                    self.send_arm(scene.targets[scene.arm_act])
            self.stop.wait(.02)

    def fail(self, error):
        # Keep the original controller failure when shutdown causes other errors.
        if self.error is None:
            self.error = error
        self.stop.set()

    def run_thread(self, target):
        try:
            target()
        except BaseException as error:
            self.fail(error)
            import numpy as np
            with diagnostic_io(self.mode, "failure.npz"):
                np.savez(str(self.run_dir / "failure.npz"),
                         qpos=self.scene.data.qpos, qvel=self.scene.data.qvel,
                         tau=self.scene.last_tau, time=self.scene.data.time)
            self.stop.set()

    def physics(self):
        # Linux pid=0 here means this native thread, not all process threads.
        # Camera/ROS/MPC/WBC threads keep their existing scheduling and affinity.
        from .runtime_timing import performance_cpus
        if hasattr(os, "sched_getaffinity") and hasattr(os, "sched_setaffinity"):
            allowed = os.sched_getaffinity(0)
            preferred = performance_cpus(allowed)
            try:
                if preferred != allowed:
                    os.sched_setaffinity(0, preferred)
                    print("物理线程使用高基频 CPU: " + str(sorted(preferred)), flush=True)
            except OSError as error:
                print("[WARN] 物理线程保留系统 CPU 调度: " + str(error), flush=True)
            self.timing.physics_affinity = dict(
                native_thread_id=threading.get_native_id(),
                allowed_before=sorted(allowed), allowed_after=sorted(os.sched_getaffinity(0)))
        deadline = time.monotonic()
        count = 0
        while not self.stop.is_set():
            began = time.monotonic()
            with self.lock:
                acquired = time.monotonic()
                self.timing.record("physics_lock_wait", acquired - began)
                self.bridge.tick()
                diagnostic_begin = time.monotonic()
                self.diagnostics.tick()
                self.timing.record("startup_diagnostics", time.monotonic() - diagnostic_begin)
                if count % 33 == 0:
                    publish_begin = time.monotonic()
                    self.publish()
                    self.bridge.base_state()
                    if self.viewer is not None:
                        self.viewer.offer(self.scene.data)
                    self.timing.record("scene_publish_viewer", time.monotonic() - publish_begin)
                    self.timing.clock = dict(
                        physics_steps=self.bridge.steps, simulation_time_s=float(self.scene.data.time),
                        task_elapsed_s=self.scene.elapsed, spawned=sum(self.scene.spawned),
                        feedback_stamp_ns=self.bridge.state_stamp.to_nsec(),
                        sensor_stamp_ns=(self.bridge.sensor_epoch +
                            self.rospy.Duration.from_sec(self.bridge.steps * self.scene.model.opt.timestep)).to_nsec())
            count += 1
            deadline += self.scene.model.opt.timestep
            now = time.monotonic()
            lag = now - deadline
            self.timing.record("physics_loop", now - began)
            self.timing.observe_lag(lag)
            if lag > 2 and self.mode != "eval":
                raise RuntimeError("仿真实时运行落后超过 2 秒")
            self.stop.wait(max(0., -lag))

    def publish(self):
        from geometry_msgs.msg import PoseStamped
        s = self.scene
        stamp = self.rospy.Time.now()
        self.state_pub.publish(json.dumps(s.state()))
        for i, publisher in enumerate(self.pose_pubs):
            if not s.spawned[i]:
                continue
            p = PoseStamped()
            p.header.stamp, p.header.frame_id = stamp, "world"
            p.pose.position.x, p.pose.position.y, p.pose.position.z = s.data.xpos[s.box_bodies[i]]
            p.pose.orientation.w, p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z = s.data.xquat[s.box_bodies[i]]
            publisher.publish(p)

    def publish_camera_mounts(self):
        """Use the rendered model's fixed extrinsics, attached to the robot TF tree."""
        import mujoco
        import numpy as np
        from geometry_msgs.msg import TransformStamped
        model = self.scene.model
        transforms = []
        for name in ("head", "l_wrist", "r_wrist"):
            cid = model.camera(name).id
            transform = TransformStamped()
            transform.header.stamp = self.rospy.Time.now()
            transform.header.frame_id = model.body(int(model.cam_bodyid[cid])).name
            transform.child_frame_id = name + "_optical"
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = model.cam_pos[cid]
            rotation = np.zeros(9)
            mujoco.mju_quat2Mat(rotation, model.cam_quat[cid])
            # MuJoCo views along -Z, ROS optical uses +Z forward and +Y down.
            quaternion = np.zeros(4)
            mujoco.mju_mat2Quat(quaternion, (rotation.reshape(3, 3) @ np.diag([1., -1., -1.])).ravel())
            transform.transform.rotation.w, transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z = quaternion
            transforms.append(transform)
        self.static_tf.sendTransform(transforms)

    def cameras(self):
        import cv2
        import math
        import mujoco
        from sensor_msgs.msg import CompressedImage, CameraInfo
        cv2.setNumThreads(1)
        model = mujoco.MjModel.from_xml_string(self.scene.xml)
        data = mujoco.MjData(model)
        width, height = CAMERA_WIDTH, CAMERA_HEIGHT
        model.vis.global_.offwidth, model.vis.global_.offheight = width, height
        renderer = mujoco.Renderer(model, height, width)
        topics = (("head", "/cam_h/color"), ("l_wrist", "/cam_l/color"), ("r_wrist", "/cam_r/color"))
        pubs = []
        try:
            for name, topic in topics:
                info = CameraInfo()
                info.width, info.height, info.distortion_model = width, height, "plumb_bob"
                f = height / (2 * math.tan(math.radians(model.cam_fovy[model.camera(name).id]) / 2))
                info.K = [f, 0, width / 2, 0, f, height / 2, 0, 0, 1]
                info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
                info.P = [f, 0, width / 2, 0, 0, f, height / 2, 0, 0, 0, 1, 0]
                info.D = [0.] * 5
                pubs.append((name,
                    self.rospy.Publisher(topic + "/image_raw/compressed", CompressedImage, queue_size=1),
                    self.rospy.Publisher(topic + "/camera_info", CameraInfo, queue_size=1), info))
            deadline = time.monotonic()
            while not self.stop.is_set():
                began = time.monotonic()
                with self.lock:
                    acquired = time.monotonic()
                    data.qpos[:] = self.scene.data.qpos
                    data.mocap_pos[:] = self.scene.data.mocap_pos
                    data.mocap_quat[:] = self.scene.data.mocap_quat
                    stamp = self.bridge.state_stamp or self.rospy.Time.now()
                copied = time.monotonic()
                self.timing.record("camera_lock_wait", acquired - began)
                self.timing.record("camera_snapshot", copied - acquired)
                mujoco.mj_forward(model, data)
                for name, pub, info_pub, info in pubs:
                    renderer.update_scene(data, camera=name)
                    msg = CompressedImage()
                    msg.header.stamp, msg.header.frame_id = stamp, name + "_optical"
                    msg.format = "rgb8; jpeg compressed bgr8"
                    msg.data = jpeg_image(renderer.render())
                    pub.publish(msg)
                    info.header = msg.header
                    info_pub.publish(info)
                self.images_ready.set()
                self.timing.record("camera_render_encode_publish", time.monotonic() - copied)
                deadline += 1 / CAMERA_FPS
                if time.monotonic() - deadline > 1 / CAMERA_FPS:
                    deadline = time.monotonic()
                self.stop.wait(max(0., deadline - time.monotonic()))
        finally:
            renderer.close()
            for _, pub, info_pub, _ in pubs:
                pub.unregister()
                info_pub.unregister()

    def sample(self, elapsed):
        with self.lock:
            self.scene.start()
            # Action/collect keep the wall-clock limit; eval has no deadline.
            limit = self.scene.time_limit
            if limit is not None and elapsed >= limit and not self.scene.done:
                self.scene.done = True
                self.scene.running = False
            result = self.scene.result()
            if (self.task_id == 1 and limit is None and not result["done"]
                    and elapsed >= EVAL_WARNING_AFTER and not self.eval_timeout_reported):
                from ..common.score_store import print_score
                print_score("[task1 eval] 已达到 {:g} 秒：仅提示超时，不扣分、不结束；继续等待任务完成或 reset。".format(
                    EVAL_WARNING_AFTER), 93)
                self.eval_timeout_reported = True
            if result["done"] and not self.reported:
                print("task{} 结束：{} 分，{:.2f} 秒，{}".format(
                    self.task_id, result["total"], elapsed, "成功" if result["success"] else "超时"), flush=True)
                self.reported = True
            return result

    def handover(self):
        if self.mode == "eval":
            self.rospy.set_param("/competition/eval_external_control", True)
            self.external_control = True
        return True

    def complete(self):
        """Keep the achieved arm pose instead of pulling back to the ready pose."""
        self.accept = False
        self.rospy.set_param("/competition/eval_commands_blocked", True)
        with self.lock:
            self.scene.cartesian.clear()
            self.scene.targets[self.scene.arm_act] = self.scene.data.qpos[self.scene.arm_q]
            self.send_arm(self.scene.targets[self.scene.arm_act])

    def suspend(self, error):
        """Freeze the last acquired state; the eval supervisor still owns reset."""
        self.accept = False
        self.fail(error)
        self.timing.flush(force=True)
        self.rospy.set_param("/competition/eval_commands_blocked", True)


    def check(self):
        if self.error is not None:
            from .startup_diagnostics import ControlFault
            if isinstance(self.error, ControlFault):
                raise self.error
            raise RuntimeError("task{} 仿真异常: {}".format(self.task_id, self.error)) from self.error
        self.bridge.check()
        self.timing.flush()
        if self.viewer is not None:
            self.viewer.check()

    def close(self):
        self.accept = False
        self.stop.set()

        def failure_snapshot():
            if self.error is not None:
                self.diagnostics.save("control-failure")
                import numpy as np
                with self.lock, diagnostic_io(self.mode, "failure.npz"):
                    np.savez(str(self.run_dir / "failure.npz"), qpos=self.scene.data.qpos,
                             qvel=self.scene.data.qvel, tau=self.scene.last_tau, time=self.scene.data.time)

        def result_snapshot():
            if hasattr(self.bridge, "provenance"):
                with diagnostic_io(self.mode, "result.json"):
                    (self.run_dir / "result.json").write_text(json.dumps(
                        dict(self.recording_metadata(), error=str(self.error) if self.error else None), indent=2))

        operations = []
        if self.mode == "eval":
            operations.append(lambda: self.rospy.set_param("/competition/eval_external_control", False))
        if self.viewer is not None:
            operations.append(self.viewer.close)
        operations.extend(lambda t=t: t.join(timeout=10) for t in self.threads)
        operations.extend((lambda: self.timing.flush(force=True), self.diagnostics.close,
                           failure_snapshot, result_snapshot, self.bridge.close))
        operations.extend(sub.unregister for sub in self.subscribers)
        operations.extend(pub.unregister for pub in [self.state_pub, self.joint_pub, self.sensor_pub,
            self.arm_pub, self.controller_arm_pub, self.hand_pub, self.static_tf.pub_tf] + self.pose_pubs)
        failures = []
        for operation in operations:
            try:
                operation()
            except Exception as error:
                if self.mode != "eval":
                    raise
                failures.append(str(error))
        if any(t.is_alive() for t in self.threads):
            failures.append("task{} 仿真线程未退出".format(self.task_id))
        if failures:
            raise RuntimeError("资源清理失败: " + "; ".join(failures))
