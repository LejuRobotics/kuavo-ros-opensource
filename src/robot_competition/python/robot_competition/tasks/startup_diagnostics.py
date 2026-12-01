"""Bounded in-memory control evidence; never added to the collection BAG."""
from collections import deque
from ..common.diagnostics import diagnostic_io
import json
import time

import numpy as np
import rospy
from rosgraph_msgs.msg import Log
from std_msgs.msg import Float64MultiArray


class ControlFault(RuntimeError):
    """A positively identified controller failure, not a transport/config error."""


class StartupDiagnostics:
    def __init__(self, env):
        self.env = env
        self.samples = np.empty((30000, 18 + 3 * len(env.scene.joint_q)))
        self.sample_count = self.sample_cursor = 0
        self.events = deque(maxlen=2000)
        self.observations = deque(maxlen=4000)
        self.last_tick = None
        self.active = True
        self.subs = [rospy.Subscriber("/rosout", Log, self.log, queue_size=100)]
        for topic in ("/humanoid_controller/measuredRbdState_",
                      "/humanoid_controller/optimizedState_wbc_mrt_origin",
                      "/humanoid_controller/optimizedInput_wbc_mrt_origin",
                      "/humanoid_controller/wbc_planned_joint_acc"):
            self.subs.append(rospy.Subscriber(topic, Float64MultiArray,
                lambda msg, name=topic: self.observations.append(
                    (time.monotonic(), name, list(msg.data))), queue_size=5))

    def log(self, msg):
        if msg.name not in ("/competition_controller_manager", "/humanoid_sqp_mpc"):
            return
        self.events.append(dict(wall_ns=msg.header.stamp.to_nsec(),
                                monotonic=time.monotonic(), level=msg.level,
                                node=msg.name, message=msg.msg))
        if msg.name == "/competition_controller_manager" and (
                "[competition_wbc_fault]" in msg.msg or
                "[humanoid Controller] Safety check failed!" in msg.msg):
            self.env.fail(ControlFault(msg.msg))

    def tick(self):
        if not self.active and getattr(self.env, "task_id", None) != 3:
            return
        now = time.monotonic()
        if not self.active and self.last_tick is not None and now - self.last_tick < .02:
            return
        b, s = self.env.bridge, self.env.scene
        interval = 0. if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        row = self.samples[self.sample_cursor]
        n = len(s.joint_q)
        row[:5] = now, s.data.time, interval, now - b.received if b.received else -1., b.command_seq
        row[5:12] = s.data.qpos[:7]
        np.take(s.data.qpos, s.joint_q, out=row[12:12+n])
        row[12+n:18+n] = s.data.qvel[:6]
        np.take(s.data.qvel, s.joint_v, out=row[18+n:18+2*n])
        row[18+2*n:] = s.last_tau
        self.sample_cursor = (self.sample_cursor + 1) % len(self.samples)
        self.sample_count = min(self.sample_count + 1, len(self.samples))
        # qpos/v/torque are copied at the same physics boundary.

    def save(self, name):
        joints = len(self.env.scene.joint_q)
        # Copy under the physics lock; compression and disk I/O stay outside it.
        with self.env.lock:
            if self.sample_count < len(self.samples):
                samples = self.samples[:self.sample_count].copy()
            else:
                samples = np.concatenate((self.samples[self.sample_cursor:],
                                          self.samples[:self.sample_cursor]))
        with diagnostic_io(self.env.mode, name):
            np.savez_compressed(str(self.env.run_dir / (name + ".npz")),
                samples=samples,
                columns=f"monotonic,sim_time,tick_interval,command_age,seq,base7,q{joints},base_v6,v{joints},tau{joints}")
            (self.env.run_dir / (name + ".json")).write_text(json.dumps(dict(
                events=list(self.events), observations=list(self.observations)), ensure_ascii=False))
        if name == "startup":
            with self.env.lock:
                self.active = False
                self.samples = np.empty((500, self.samples.shape[1]))
                self.sample_count = self.sample_cursor = 0
            self.observations.clear()
            for sub in self.subs[1:]:
                sub.unregister()
            self.subs = self.subs[:1]

    def close(self):
        for sub in self.subs:
            sub.unregister()
