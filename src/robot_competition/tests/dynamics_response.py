#!/usr/bin/env python3
"""Floating-base MPC/WBC wrist responses, using real references and feedback."""
import os
os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
                  MUJOCO_GL="egl", COMPETITION_HEADLESS="1")
import json
import math
from pathlib import Path
import sys
import time
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import rospy
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.tasks.task1 import prepare

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=False)
samples, results = [], []
with ModelMaster():
    rospy.init_node("competition_dynamics_response", disable_signals=True)
    with ShutdownGuard(1) as guard, prepare(47, guard) as env:
        env.initialize()
        with env.lock:
            home = env.scene.targets[env.scene.arm_act].copy()
        # Each wrist axis moves 0.05 rad and returns with a 0.5 s cosine ramp.
        # Keep the floating base, contacts, normal torque limits and controller.
        for axis in (11, 12, 13):
            lower, upper = env.scene.model.jnt_range[env.scene.arm_joints[axis]]
            first_direction = 1 if home[axis] + .05 <= upper else -1
            assert lower <= home[axis] + first_direction*.05 <= upper
            for direction in (first_direction, -first_direction):
                with env.lock:
                    initial = env.scene.targets[env.scene.arm_act].copy()
                    initial_actual = float(env.scene.data.qpos[env.scene.arm_q[axis]])
                delta = direction * .05
                began = time.monotonic()
                segment = []
                last_stamp = None
                while time.monotonic() - began < 2.:
                    env.check()
                    elapsed = time.monotonic() - began
                    blend = .5 - .5 * math.cos(math.pi * min(elapsed / .5, 1.))
                    goal = initial.copy()
                    goal[axis] += blend * delta
                    with env.lock:
                        s = env.scene
                        s.targets[s.arm_act] = goal
                        stamp = env.bridge.state_stamp.to_nsec()
                        row = dict(axis=axis, direction=direction, time=elapsed,
                                   stamp_ns=stamp, reference_delta=blend*delta,
                                   actual_delta=float(s.data.qpos[s.arm_q[axis]])-initial_actual,
                                   speed=float(s.data.qvel[s.arm_v[axis]]),
                                   head_deg=math.degrees(s.data.qpos[s.head_q]),
                                   torque_error=float(np.max(np.abs(
                                       s.data.qfrc_actuator[s.joint_v]-s.last_tau))))
                    if stamp != last_stamp:
                        segment.append(row)
                        last_stamp = stamp
                    env.wait_control(.01)
                samples.extend(segment)
                settled = [r for r in segment if r["time"] >= 1.5]
                peak_error = max(abs(r["actual_delta"]-delta) for r in settled)
                overshoot = max(0., max(direction*r["actual_delta"] for r in segment)-abs(delta))
                result = dict(axis=axis, direction=direction,
                              settled_increment_error_rad=peak_error, overshoot_rad=overshoot,
                              settled_speed_rad_s=max(abs(r["speed"]) for r in settled))
                results.append(result)
                print(json.dumps(result), flush=True)
        report = dict(results=results, diagnostics=str(env.run_dir),
                      source=env.bridge.provenance,
                      torque_error_max=max(r["torque_error"] for r in samples),
                      head_error_deg_max=max(abs(r["head_deg"]-25) for r in samples))
        (out / "samples.json").write_text(json.dumps(samples))
        (out / "report.json").write_text(json.dumps(report, indent=2))
        assert report["torque_error_max"] <= 1e-12, report
        assert report["head_error_deg_max"] <= .1, report
        assert all(r["settled_increment_error_rad"] <= .005 and
                   r["overshoot_rad"] <= .01 and r["settled_speed_rad_s"] <= .03
                   for r in results), results
print("PASS all wrist response checks", flush=True)
