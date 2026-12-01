#!/usr/bin/env python3
"""Controlled startup tilt fault, batch recovery and isolated real collection."""
import os
os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
                 MUJOCO_GL="egl", COMPETITION_HEADLESS="1")
import argparse
import contextlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
import mujoco
import numpy as np
import rospy
from robot_competition.common.runner import action_round
from robot_competition.common.collection import collect_rounds, read_bag_seeds
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.session import Session
from robot_competition.common.model_master import ModelMaster
from robot_competition.tasks.task1 import prepare

parser = argparse.ArgumentParser()
parser.add_argument("output", type=Path)
parser.add_argument("--failures", type=int, default=1, choices=[1, 3])
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
runs = []
@contextlib.contextmanager
def controlled_prepare(seed, guard, mode):
    with prepare(seed, guard, mode) as env:
        runs.append(dict(seed=seed, diagnostics=str(env.run_dir), injected=len(runs) < args.failures))
        if runs[-1]["injected"]:
            original = env.scene.step
            injected = False
            def step():
                nonlocal injected
                original()
                if env.scene.data.time >= .5 and not injected:
                    injected = True
                    env.scene.data.qpos[3:7] = [np.cos(np.pi/6), np.sin(np.pi/6), 0, 0]
                    mujoco.mj_forward(env.scene.model, env.scene.data)
            env.scene.step = step
        yield env

with Session("startup_fault_test", 1), ModelMaster():
    rospy.init_node("startup_fault_test", disable_signals=True)
    store = ScoreStore(args.output/"scores", "collect", 1)
    with (args.output/"action.log").open("w") as log:
        def attempt(n):
            return action_round(SimpleNamespace(prepare=controlled_prepare), 214+n, store,
                                "collect", 1, args.output/"bags", log)
        if args.failures == 3:
            try:
                collect_rounds(1, True, attempt)
            except RuntimeError as error:
                assert "连续3次" in str(error), error
            else:
                raise AssertionError("three startup failures did not stop")
            assert len(runs) == 3 and not store.records
            assert not list(args.output.rglob("*.bag"))
        else:
            assert collect_rounds(1, True, attempt) == (2, 1)
            assert read_bag_seeds(args.output/"bags/task1") == {"task1_001.bag": 216}
            assert len(store.records) == 1 and store.records[0]["total"] == 100
(args.output/"report.json").write_text(json.dumps(runs, indent=2))
print("PASS real startup fault/recovery", args.failures, flush=True)
