#!/usr/bin/env python3
"""Real MuJoCo/ROS recovery with explicit startup, cleanup and disk fault injection."""
import contextlib
import json
import os
from pathlib import Path
import sys
import threading
import time
import traceback
import rospy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, TriggerResponse
from robot_competition.common.evaluation import evaluate
from robot_competition.common.errors import ScoreWriteError
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.session import Session
from robot_competition.tasks import task2

out = Path(sys.argv[1]).resolve()
out.mkdir(parents=True, exist_ok=False)
blocker = out/'blocked-diagnostics'; blocker.write_text('test-owned file, not a directory')
active, notifications, errors, checks = [], [], [], []
cleanup_attempts = []

class Task:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode='eval'):
        with task2.prepare(seed, guard, mode) as env:
            active.append(env)
            index = len(active)
            # Deny diagnostic I/O in a test-owned path, while scores stay writable.
            env.run_dir = blocker/('attempt-'+str(index))
            env.timing.path = env.run_dir/'performance.jsonl'
            original_initialize = env.initialize
            def initialize():
                original_initialize()
                if index == 1:
                    raise RuntimeError('injected initialization failure after controller startup')
            env.initialize = initialize
            if index == 2:
                original_close = env.close
                def close():
                    cleanup_attempts.append(index)
                    if len(cleanup_attempts) == 1:
                        raise RuntimeError('injected first cleanup failure')
                    original_close()
                env.close = close
            yield env

def wait(predicate, seconds=180):
    deadline = time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>deadline:
            raise TimeoutError('recovery smoke timeout')
        time.sleep(.025)

with Session('eval-recovery-validation',2), ModelMaster():
    rospy.init_node('eval_once_retry_validation',disable_signals=True)
    init=rospy.Service('/simulator/init',Trigger,lambda _:TriggerResponse(True,'client ready'))
    subscriber=rospy.Subscriber('/simulator/success',Bool,lambda msg:notifications.append(msg.data),queue_size=20)
    store=ScoreStore(out/'scores','eval',2)
    def client():
        try:
            rospy.wait_for_service('/simulator/start',timeout=30)
            start=rospy.ServiceProxy('/simulator/start',Trigger)
            reset=rospy.ServiceProxy('/simulator/reset',Trigger)
            # Early reset is accepted without creating an extra seed/round.
            assert reset().success
            wait(lambda:len(active)==2 and active[1].external_control and subscriber.get_num_connections()>0)
            assert [env.scene.seed for env in active]==[47,47] and store.round==0
            assert start().success and store.round==1
            checks.append('one initialization retry reused seed47; diagnostic disk errors did not block ready/start')
            active[1].fail(RuntimeError('injected running worker fault'))
            wait(lambda:notifications.count(True)==1,10)
            assert store.current['status']=='invalid' and reset().success
            wait(lambda:len(active)==3 and active[2].external_control)
            assert len(cleanup_attempts)==2 and active[2].scene.seed==48 and store.round==1
            assert start().success and store.round==2
            checks.append('reset cleanup retried once before next seed48; round increased only on start')
            # Real filesystem error in isolated score output, not a mocked exception.
            score_txt=store.directory/'score.txt'
            score_txt.unlink()
            score_txt.mkdir()
        except Exception:
            errors.append(traceback.format_exc())
            rospy.signal_shutdown('recovery client failed')
    thread=threading.Thread(target=client);thread.start()
    fatal=None
    try:
        evaluate(Task,2,store,None,seeds=[47,48],count=2)
    except ScoreWriteError as error:
        fatal=str(error)
        checks.append('real score.txt replace failure terminated eval without success notification/reinitialization')
    finally:
        thread.join(timeout=10);init.shutdown();subscriber.unregister()
    assert fatal and not errors and len(active)==3 and notifications.count(True)==1, (fatal,errors,notifications)
    assert store.round==2 and store.average['valid_rounds']==0
    report=dict(checks=checks,errors=errors,fatal=fatal,seeds=[e.scene.seed for e in active],
                cleanup_attempts=len(cleanup_attempts),notifications=notifications,rounds=store.round,
                valid_rounds=store.average['valid_rounds'])
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False),flush=True)
