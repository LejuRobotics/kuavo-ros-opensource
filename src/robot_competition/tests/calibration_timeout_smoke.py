#!/usr/bin/env python3
"""Forced failure with real standard actions: boxes deliberately miss the belt."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MUJOCO_GL='egl', COMPETITION_HEADLESS='1')
import contextlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
import mujoco
import rospy
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.runner import action_round
from robot_competition.tasks import task1
from robot_competition.tasks.conveyor import TABLE_Z
out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=False)
reports = []
class Task:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode):
        with task1.prepare(seed, guard, mode) as env:
            original_start, original_sample = env.before_start, env.sample
            wall = [0.]
            def start():
                original_start()
                # Test fixture only: all three switches fall onto the tabletop
                # outside the belt. Scorer, controller and action script unchanged.
                with env.lock:
                    for i in range(3):
                        env.scene.spawn(i)
                        q = env.scene.box_q[i]
                        env.scene.data.qpos[q:q+3] = [.78, .35-.25*i, TABLE_Z+.12]
                        env.scene.data.qvel[env.scene.box_v[i]:env.scene.box_v[i]+6] = 0
                    mujoco.mj_forward(env.scene.model, env.scene.data)
            def sample(elapsed):
                wall[0] = elapsed
                return original_sample(elapsed)
            env.before_start, env.sample = start, sample
            yield env
            with env.lock:
                result = env.scene.result()
                heights = [float(env.scene.box_pose(i)[0][2]) for i in range(3)]
            assert result['total'] == 0 and result['reason'] == 'timeout', result
            assert 45 <= wall[0] <= 45.15, wall
            reports.append(dict(mode=mode, result=result, wall_seconds=wall[0], box_center_z=heights,
                fixture='three switches outside belt at x=.78; real standard action unchanged', diagnostics=str(env.run_dir)))
with ModelMaster():
    rospy.init_node('calibration_timeout_validation', disable_signals=True)
    for mode in ('action','collect'):
        with (out / (mode+'.log')).open('w') as log:
            assert not action_round(Task,47,ScoreStore(out/'scores',mode,1),mode,1,out/'bags',log)
assert not list((out/'bags').rglob('*.bag'))
assert not list((out/'bags').rglob('*.active'))
assert not list((out/'bags').rglob('bag_seeds.json'))
(out/'report.json').write_text(json.dumps(reports,indent=2))
print('PASS forced failure: standard actions run, both modes time out, failed BAG discarded',flush=True)
