#!/usr/bin/env python3
"""Real ROS eval: changed ready pose, >45s, invalid torque/reset, then success."""
import os
os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
                  MUJOCO_GL="egl", COMPETITION_HEADLESS="1")
import contextlib
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import traceback
import numpy as np
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
import rospy
from kuavo_msgs.msg import robotHeadMotionData, jointCmd
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.evaluation import evaluate
from robot_competition.tasks import task1

output = Path(sys.argv[1])
output.mkdir(parents=True, exist_ok=False)
envs, errors, checks = [], [], []


def wait_for(predicate, timeout=90):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError("validation condition timed out")
        time.sleep(.05)


class Task:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode="eval"):
        with task1.prepare(seed, guard, mode) as env:
            envs.append(env)
            yield env


with ShutdownGuard(1) as actions, ModelMaster():
    rospy.init_node("eval_handover_validation", disable_signals=True)
    store = ScoreStore(output / "scores", "eval", 1)

    def harness():
        try:
            rospy.wait_for_service("/simulator/start", timeout=120)
            start = rospy.ServiceProxy("/simulator/start", Trigger)
            reset = rospy.ServiceProxy("/simulator/reset", Trigger)
            wait_for(lambda: len(envs) == 1 and envs[0].external_control)
            env = envs[0]
            head = rospy.Publisher("/robot_head_motion_data", robotHeadMotionData, queue_size=1)
            arms = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=1)
            claw = rospy.Publisher("/gripper/command", JointState, queue_size=1)
            wait_for(lambda: head.get_num_connections() and arms.get_num_connections() and claw.get_num_connections())
            initial = env.scene.data.qpos[env.scene.arm_q].copy()
            goal = initial.copy()
            goal[[0, 7]] += .04
            arm = JointState()
            arm.position = np.rad2deg(goal).tolist()
            gripper = JointState()
            gripper.position = [0., 127.5]
            for _ in range(5):
                head.publish(robotHeadMotionData(joint_data=[0., 0.]))
                arms.publish(arm)
                claw.publish(gripper)
                time.sleep(.1)
            time.sleep(2)
            with env.lock:
                head_deg = float(np.rad2deg(env.scene.data.qpos[env.scene.head_q]))
                actual = env.scene.data.qpos[env.scene.arm_q].copy()
                gripper_q = env.scene.data.qpos[env.scene.joint_q[28:]].copy()
                assert abs(head_deg) < .2, head_deg
                np.testing.assert_allclose(actual[[0, 7]], goal[[0, 7]], atol=.015)
                # This tests command ownership, not linkage end-stop calibration.
                assert np.all(gripper_q < -.02), gripper_q
            commanded = rospy.wait_for_message("/joint_cmd", jointCmd, timeout=5)
            np.testing.assert_allclose(commanded.joint_q[28:], [-.4, -.2], atol=.005)
            checks.append(dict(changed_pose_before_start=True, head_deg=head_deg,
                               gripper_q=gripper_q.tolist()))
            assert start().success
            began = time.monotonic()
            while time.monotonic() - began < 48:
                env.check()
                time.sleep(.1)
            assert not env.scene.done and env.scene.elapsed > 45, env.scene.result()
            checks.append(dict(eval_over_45_seconds=env.scene.elapsed))
            assert reset().success
            wait_for(lambda: len(envs) == 2 and envs[1].external_control)
            assert start().success
            env = envs[1]
            message = rospy.wait_for_message("/joint_cmd", jointCmd, timeout=5)
            message.tau = list(message.tau)
            message.tau[0] = float("nan")
            env.bridge.command(message)
            wait_for(lambda: store.current["status"] == "invalid")
            frozen = env.scene.data.time
            stamp = env.bridge.state_stamp.to_nsec()
            time.sleep(.5)
            assert env.scene.data.time == frozen
            assert env.bridge.state_stamp.to_nsec() == stamp
            assert not start().success
            assert reset().success
            checks.append(dict(invalid_torque_pauses_without_fake_feedback=True, reset_accepted=True))
            wait_for(lambda: len(envs) == 3 and envs[2].external_control)
            assert start().success
            with (output / "action.log").open("w") as log:
                process = actions.add(subprocess.Popen(envs[2].action_command,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True), process_group=True)
                process.wait(timeout=70)
            wait_for(lambda: store.current["status"] == "completed")
            assert store.current["total"] == 100, store.current
            wait_for(lambda: not envs[2].accept)
            checks.append(dict(success_score=100, control_revoked=True))
        except BaseException as error:
            errors.append(traceback.format_exc())
            rospy.signal_shutdown(str(error))

    thread = threading.Thread(target=harness, daemon=True)
    thread.start()
    try:
        with (output / "children.log").open("w") as log:
            evaluate(Task, 1, store, log, seeds=[47, 48, 47], count=3)
        thread.join(timeout=10)
        assert not thread.is_alive() and not errors, errors
        assert len(store.records) == 2, store.records
        print("PASS eval handover, both arms/grippers, >45s, fault/reset and success", flush=True)
    finally:
        (output / "report.json").write_text(json.dumps(dict(checks=checks, errors=errors,
            runs=[str(e.run_dir) for e in envs]), indent=2))
