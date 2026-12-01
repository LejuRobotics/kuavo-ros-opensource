#!/usr/bin/env python3
"""Real eval: idle >45 s, Reset, then standard action through the external API."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MUJOCO_GL='egl', COMPETITION_HEADLESS='1')
import contextlib
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'python'))
import rospy
from std_srvs.srv import Trigger
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.evaluation import evaluate
from robot_competition.tasks import task1

output = Path(sys.argv[1])
output.mkdir(parents=True, exist_ok=False)
environments, reports, errors = [], [], []

class Task:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode='eval'):
        with task1.prepare(seed, guard, mode) as env:
            environments.append(env)
            try:
                yield env
            finally:
                reports.append(env.recording_metadata())

with ShutdownGuard(1) as actions, ModelMaster():
    rospy.init_node('calibration_eval_validation', disable_signals=True)
    def harness():
        try:
            rospy.wait_for_service('/simulator/start', timeout=90)
            start = rospy.ServiceProxy('/simulator/start', Trigger)
            reset = rospy.ServiceProxy('/simulator/reset', Trigger)
            assert start().success
            began = time.monotonic()
            while time.monotonic() - began < 46:
                environments[0].check()
                time.sleep(.05)
            with environments[0].lock:
                result = environments[0].scene.result()
                assert result['elapsed'] > 45 and not result['done'], result
            reports.append(dict(eval_unlimited_after_seconds=time.monotonic()-began, result=result))
            assert reset().success
            assert start().success
            # Same seed again: starts from a fresh physical environment.
            with (output / 'action.log').open('w') as log:
                process = actions.add(subprocess.Popen(environments[-1].action_command,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True), process_group=True)
                process.wait(timeout=65)
        except BaseException as error:
            errors.append(repr(error))
            rospy.signal_shutdown(str(error))
    thread = threading.Thread(target=harness, daemon=True)
    thread.start()
    try:
        with (output / 'eval.log').open('w') as log:
            evaluate(Task, 1, ScoreStore(output / 'scores', 'eval', 1), log, seeds=[47,47], count=2)
        thread.join(timeout=10)
        assert not thread.is_alive() and not errors, errors
        assert reports[-1]['result']['success'], reports[-1]['result']
        assert len(environments) == 2
        print('PASS eval >45 s without timeout, Reset and real action success', flush=True)
    finally:
        (output / 'report.json').write_text(json.dumps(dict(rounds=reports, errors=errors), indent=2))
