#!/usr/bin/env python3
"""Live task2 eval: external commands, duplicate start, success and cross-round reset."""
import contextlib
import json
import os
from pathlib import Path
import sys
import subprocess
import threading
import time
import traceback

os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
                  MUJOCO_GL="egl", COMPETITION_HEADLESS="1")
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.evaluation import evaluate
from robot_competition.tasks import task2

output = Path(sys.argv[1])
output.mkdir(parents=True, exist_ok=False)
environments, errors, checks = [], [], []


def wait_for(condition, timeout=90):
    deadline = time.monotonic()+timeout
    while not condition():
        if time.monotonic() >= deadline:
            raise TimeoutError("task2 eval validation timed out")
        time.sleep(.05)


class Task:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode="eval"):
        with task2.prepare(seed, guard, mode) as environment:
            environments.append(environment)
            yield environment


with ShutdownGuard(2) as actions, ModelMaster():
    rospy.init_node("task2_eval_validation", disable_signals=True)
    init = rospy.Service("/simulator/init", Trigger, lambda _: TriggerResponse(True, "test client ready"))
    store = ScoreStore(output / "scores", "eval", 2)

    def harness():
        try:
            rospy.wait_for_service("/simulator/start", timeout=120)
            start = rospy.ServiceProxy("/simulator/start", Trigger)
            reset = rospy.ServiceProxy("/simulator/reset", Trigger)
            for index in range(2):
                wait_for(lambda: len(environments)>index and environments[index].external_control)
                assert store.round == index, "reset must not increment scored round"
                assert start().success
                assert start().success
                assert store.round == index+1, "duplicate start must be idempotent"
                with (output / ("external-action-"+str(index+1)+".log")).open("w") as log:
                    action = actions.add(subprocess.Popen(
                        ["python3", str(PACKAGE / "scripts/task2_action.py")],
                        stdout=log, stderr=log, start_new_session=True), process_group=True)
                    wait_for(lambda: len(store.records)>=index+1, timeout=65)
                    result = dict(store.current)
                    assert result["success"], result
                    assert result["components"]["nest"] == 40 and result["components"]["bonus"] == 10, result
                    assert result["total"] == sum(result["components"].values()), result
                    action.wait(timeout=10)
                    assert action.returncode == 0
                checks.append(dict(round=index+1, seed=result["seed"], total=result["total"],
                                   duplicate_start_idempotent=True))
                if index == 0:
                    assert reset().success
        except BaseException:
            errors.append(traceback.format_exc())
            rospy.signal_shutdown("task2 validation failed")

    thread = threading.Thread(target=harness)
    thread.start()
    try:
        evaluate(Task, 2, store, output / "eval.log", seeds=[47,48], count=2)
    finally:
        thread.join(timeout=10)
        init.shutdown()
        (output / "result.json").write_text(json.dumps(dict(checks=checks, errors=errors), indent=2))
    if errors or len(checks)!=2:
        raise RuntimeError("task2 eval validation failed: "+str(errors))
    print(json.dumps(checks), flush=True)
