"""Parcel sorting reuses the competition biped, episode and recording lifecycle."""
import contextlib
import time
from .task1 import Environment as BipedEnvironment, preflight as check_biped
from ..common.gripper import DEXHAND_FRAME


def preflight(mode):
    check_biped(mode, version_default=100049)


class Environment(BipedEnvironment):
    task_id = 3
    robot_version = 100049
    scene_module = ".parcels"

    def __init__(self, seed, guard, mode="action"):
        super().__init__(seed, guard, mode)
        self.scene.finish_at_observation = mode in ("action", "collect")
        if mode == "eval":
            print("Task3 eval：70 秒后每满 1 秒扣 2 分，最多扣 20 分；不因超时自动结束。", flush=True)
        from geometry_msgs.msg import PoseStamped
        self.subscribers.append(self.rospy.Subscriber("/competition/task3/left_target", PoseStamped,
                                                      lambda msg: self.pose_command(msg, "l"), queue_size=1))
        from kuavo_msgs.msg import robotHandPosition
        self.subscribers.append(self.rospy.Subscriber("/competition/task3/hand_target", robotHandPosition,
                                                      self.hand_command, queue_size=1))
        self.record_topics = [t for t in self.record_topics if not t.startswith("/gripper/")]
        self.record_topics += ["/dexhand/state", "/dexhand/commanded_position", "/control_robot_hand_position"]

    def sample(self, elapsed):
        with self.lock:
            # Use the accepted start's wall clock, not slower physics time.
            if self.scene.task_started_at is None:
                self.scene.task_started_at=time.monotonic()-elapsed
            if self.scene.time_limit is not None and elapsed>=self.scene.time_limit and not self.scene.done:
                self.scene.finish()
            return super().sample(elapsed)

    def handover(self):
        # SDK caches this identity at initialization; reject before publishing ready.
        eef_type = self.rospy.get_param("/end_effector_type", None)
        if eef_type != "qiangnao":
            raise RuntimeError("Task3 SDK末端类型错误：/end_effector_type={!r}，应为qiangnao；请重新启动仿真和模型。".format(eef_type))
        return super().handover()

    def initialize(self):
        # Keep parcels clear of the arm's startup sweep. Place them on the table
        # once both hands reach home, before readiness or collection begins.
        for i in range(3):
            q=self.scene.model.joint("parcel_free"+str(i)).qposadr[0]
            self.scene.data.qpos[q:q+3]=[-3.,i*.3,.025]
        super().initialize()
        import numpy as np
        with self.lock:
            self.scene.ik_ready={side:self.scene.data.qpos[self.scene.arm_q[section]].copy()
                                 for side,section in (("l",slice(0,7)),("r",slice(7,14)))}
            actual=self.scene.data.xpos[self.scene.box_bodies,:2]
            error=np.linalg.norm(actual-self.scene.positions,axis=1)
            if np.any(error>.008):
                raise RuntimeError("包裹初始位置受到碰撞干扰，偏差米："+str(error.tolist()))

    def readiness(self):
        import numpy as np
        _, errors = super().readiness()
        errors["gripper_error_rad"] = float(np.max(np.abs(
            self.scene.data.qpos[self.scene.joint_q[28:]] - self.scene.ready_hand_q)))
        fixture_limits = {"fixture_position_m": .005, "fixture_angle_deg": .5,
                          "fixture_speed_m_s": .01, "fixture_angular_speed_rad_s": .03}
        errors.update({key: 0. for key in fixture_limits})
        for name in ("scanner_free", "bin_free"):
            joint = self.scene.model.joint(name)
            q, v = joint.qposadr[0], joint.dofadr[0]
            actual = self.scene.data.qpos[q:q+7]
            initial = self.scene.model.qpos0[q:q+7]
            values = (np.linalg.norm(actual[:3]-initial[:3]),
                      np.degrees(2*np.arccos(np.clip(abs(np.dot(actual[3:], initial[3:])), 0., 1.))),
                      np.linalg.norm(self.scene.data.qvel[v:v+3]),
                      np.linalg.norm(self.scene.data.qvel[v+3:v+6]))
            for key, value in zip(fixture_limits, values):
                errors[key] = max(errors[key], float(value))
        ready = all(errors[k] <= v for k, v in self.ready_limits.items())
        return ready and all(errors[k] <= v for k, v in fixture_limits.items()), errors

    def initialization_poses(self):
        from kuavo_msgs.msg import robotHandPosition
        # Initialization only: lower both thumbs without flexing them; four fingers stay open.
        # Runtime hand commands and the sorting policy remain unchanged.
        target = list(self.scene.ready_hand_channels)
        self.hand_pub.publish(robotHandPosition(left_hand_position=target, right_hand_position=target))
        from .conveyor import HOME, HOME_ROTATIONS
        clearance = {side: position - [.09, 0, .01] for side,position in HOME.items()}
        from .parcels import HAND_POINTS
        for side in "lr":
            clearance[side]+=HOME_ROTATIONS[side]@(HAND_POINTS[side]-[0.,0.,-.225])
        yield clearance, HOME_ROTATIONS, 5., 7.
        yield self.home, self.home_rotations, 3., 5.
        self.scene.place_initial_parcels=True
        for _ in self.initialization_progress(.5):
            pass

    def hand_command(self,msg):
        if msg.header.frame_id == DEXHAND_FRAME:
            return
        from kuavo_msgs.msg import robotHandPosition
        left,right=list(msg.left_hand_position),list(msg.right_hand_position)
        # LeTools expands its one-value Inspire action to [u,100,u,u,u,u].
        # Treat that documented eval pattern as open/close, just like a scalar.
        def sdk_pattern(values):
            return len(values)==6 and values[1]==100 and all(v==values[0] for v in values[2:])
        scalar=len(left)==len(right)==1
        sdk=(self.mode=="eval" and sdk_pattern(left) and sdk_pattern(right))
        if scalar or sdk:
            from .parcels import BODY_OPEN, BODY_CLOSED
            def pinch(side,value):
                value=max(0,min(100,value))
                opened,closed=BODY_OPEN[side],BODY_CLOSED[side]
                # Preserve both standard approach and closed-grip presets.
                # The opposition axis is a posture, not finger closure.
                if value==0:
                    return [0,opened[1],0,0,0,0]
                if value<=opened[0]:
                    a,b,u=(0,opened[1],0,0,0,0),opened,value/opened[0]
                else:
                    a,b,u=opened,closed,(value-opened[0])/(100-opened[0])
                return [round(x+(y-x)*u) for x,y in zip(a,b)]
            msg = robotHandPosition(header=msg.header, left_hand_position=pinch("l",left[0]),
                                    right_hand_position=pinch("r",right[0]))
        if len(msg.left_hand_position) == len(msg.right_hand_position) == 6:
            super().hand_command(msg)

    def pose_command(self,msg,side="r"):
        import numpy as np
        p,q=msg.pose.position,msg.pose.orientation
        with self.lock:
            if self.accepts_commands():
                try:
                    self.validate_command_header(msg.header,"world")
                    self.scene.command_pose([p.x,p.y,p.z],[q.w,q.x,q.y,q.z],side=side)
                except ValueError as error:
                    self.rospy.logwarn_throttle(2.,str(error))


@contextlib.contextmanager
def prepare(seed,guard,mode="action"):
    with contextlib.ExitStack() as stack:
        env=Environment(seed,guard,mode)
        stack.callback(env.close)
        try:
            yield env
        except BaseException as error:
            if env.error is None:
                env.error=error
            raise
