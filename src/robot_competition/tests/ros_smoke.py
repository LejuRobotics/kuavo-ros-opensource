#!/usr/bin/env python3
"""Real ROS transport/bag smoke test. No robot or production registry changes."""
import contextlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from unittest.mock import patch

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.runner import action_round
from robot_competition.common.evaluation import evaluate
from robot_competition.common.collection import collect_rounds, read_bag_seeds
from robot_competition.common.seeds import seed_for_round

import rospy
import rosbag
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, TriggerResponse

publisher_code = """
import rospy,time
from std_msgs.msg import String
rospy.init_node('competition_test_action')
p=rospy.Publisher('/competition_test/data',String,queue_size=10)
deadline=time.monotonic()+1.5
while not rospy.is_shutdown() and time.monotonic()<deadline:
 p.publish('test-only')
 time.sleep(.02)
"""


class Environment:
    record_topics = ["/competition_test/data"]
    action_command = [sys.executable, "-c", publisher_code]

    def __init__(self, seed):
        self.seed = seed

    def initialize(self):
        time.sleep(.05)

    def handover(self):
        return True

    def check(self):
        pass

    def sample(self, elapsed):
        done = elapsed >= 1.8
        success = done and self.seed % 2 == 0
        return dict(total=100 if success else 0, components={"test": int(success)},
                    done=done, success=success, reason="test_complete")


class Task:
    @staticmethod
    def preflight(mode): pass

    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode="action"):
        yield Environment(seed)


class EvalEnvironment(Environment):
    def complete(self):
        pass

    def sample(self, elapsed):
        done = elapsed >= .2 and self.seed != 10
        return dict(total=100 if done else 0, components={}, done=done, success=done)

class EvalTask(Task):
    prepared = []
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode="action"):
        EvalTask.prepared.append(seed)
        time.sleep(.1)
        yield EvalEnvironment(seed)


def finite_eval_checks(root, log):
    for count in (3, 1):
        EvalTask.prepared = []
        store = ScoreStore(root / ("finite-" + str(count)), "eval", 1)
        success = threading.Event()
        errors = []
        subscriber = rospy.Subscriber("/simulator/success", Bool,
            lambda msg: success.set() if msg.data else None, queue_size=1)
        init_service = rospy.Service("/simulator/init", Trigger,
            lambda _: TriggerResponse(True, "test ready"))
        def harness():
            try:
                rospy.wait_for_service("/simulator/reset", timeout=10)
                rospy.wait_for_service("/simulator/start", timeout=10)
                start = rospy.ServiceProxy("/simulator/start", Trigger)
                reset = rospy.ServiceProxy("/simulator/reset", Trigger)
                # Readiness resets do not consume the first seed or a round.
                assert reset().success
                assert start().success
                assert start().success
                # Seed10 never succeeds in this test adapter; reset counts as a failed round.
                assert reset().success
                if count == 3:
                    assert start().success
                    assert success.wait(10), "seed30 success missing"
                    success.clear()
                    assert reset().success
                    assert start().success
                    assert success.wait(10), "last seed31 success notification lost"
                    # The last success must end finite eval without another reset.
            except BaseException as error:
                errors.append(error)
                os.kill(os.getpid(), signal.SIGINT)
        thread = threading.Thread(target=harness)
        thread.start()
        try:
            evaluate(EvalTask, 1, store, log, seeds=[10, 30], count=count)
        except KeyboardInterrupt:
            if not errors:
                raise
        finally:
            thread.join(timeout=15)
            subscriber.unregister()
            init_service.shutdown("test complete")
        assert not thread.is_alive()
        if errors:
            raise errors[0]
        records = store.records
        expected = [10, 30, 31] if count == 3 else [10]
        assert [r["seed"] for r in records] == expected, records
        assert [r["round"] for r in records] == list(range(1, len(expected)+1)), records
        assert not records[0]["success"]
        assert all(r["success"] for r in records[1:])
        assert EvalTask.prepared == [10, 10] + expected[1:], EvalTask.prepared
        print("PASS finite eval {}: seeds {}, reset failure counted, no extra scene".format(count, expected), flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix="competition-smoke-") as temporary:
        root = Path(temporary)
        with ShutdownGuard(0), ModelMaster():
            rospy.init_node("competition_smoke", disable_signals=True)
            with (root / "children.log").open("w") as log:
                store = ScoreStore(root / "scores", "collect", 1)
                with patch.object(Environment, "action_command", [sys.executable, "-c", publisher_code.replace("+1.5", "+2.2")]):
                    attempted, saved = collect_rounds(1, True,
                        lambda attempt: action_round(Task, seed_for_round([47, 80], attempt - 1), store, "collect", 1, root / "bags", log))
                assert (attempted, saved) == (2, 1), (attempted, saved)
                bags = list((root / "bags/task1").glob("*.bag"))
                assert len(bags) == 1
                assert bags[0].name == "task1_001.bag", bags[0]
                with rosbag.Bag(str(bags[0])) as bag:
                    assert bag.get_message_count() > 0
                assert not list((root / "bags").rglob("*.active"))
                average = json.loads((store.directory / "average.json").read_text())
                assert average["valid_rounds"] == 2 and average["average"] == 50, average
                assert read_bag_seeds(root / "bags/task1") == {"task1_001.bag": 80}
                with patch.object(Environment, "action_command", [sys.executable, "-c", publisher_code.replace("+1.5", "+2.2")]):
                    assert action_round(Task, 82, store, "collect", 1, root / "bags", log)
                assert read_bag_seeds(root / "bags/task1") == {
                    "task1_001.bag": 80, "task1_002.bag": 82}
                print("PASS real BAG: failed seed47 discarded, seed80/82 mapped to 001/002, old mapping retained", flush=True)

                interrupted_store = ScoreStore(root / "scores", "collect", 2)
                interrupter = threading.Thread(target=lambda: (
                    time.sleep(1.0), os.kill(os.getpid(), signal.SIGINT)))
                interrupter.start()
                try:
                    with patch.object(Environment, "action_command", [sys.executable, "-c", publisher_code.replace("+1.5", "+60")]):
                        action_round(Task, 2, interrupted_store, "collect", 2, root / "bags", log)
                    raise AssertionError("interrupt was not propagated")
                except KeyboardInterrupt:
                    pass
                interrupter.join()
                assert not list((root / "bags/task2").iterdir())
                assert json.loads((interrupted_store.directory / "score.json").read_text())["status"] == "invalid"
                print("PASS Ctrl+C: partial BAG removed, score invalid, owned processes cleaned", flush=True)

                eval_store = ScoreStore(root / "scores", "eval", 1)
                success = threading.Event()
                subscriber = rospy.Subscriber("/simulator/success", Bool,
                    lambda msg: success.set() if msg.data else None, queue_size=1)
                initialized = threading.Event()
                init_service = rospy.Service("/simulator/init", Trigger,
                    lambda _: (initialized.set() or TriggerResponse(True, "test harness ready")))
                errors = []
                def harness():
                    try:
                        rospy.wait_for_service("/simulator/reset", timeout=10)
                        rospy.wait_for_service("/simulator/start", timeout=10)
                        start = rospy.ServiceProxy("/simulator/start", Trigger)
                        reset = rospy.ServiceProxy("/simulator/reset", Trigger)
                        # Typical external harness resets as soon as services exist.
                        assert reset().success
                        initialized.clear()
                        assert start().success
                        assert start().success
                        assert success.wait(10), "first success missing"
                        success.clear()
                        assert reset().success
                        # Deliberately clear after reset, as the upstream harness does.
                        initialized.clear()
                        # A start arriving immediately after reset must wait for new ready.
                        assert start().success
                        assert success.wait(10), "second success missing"
                    except BaseException as error:
                        errors.append(error)
                    finally:
                        os.kill(os.getpid(), signal.SIGINT)
                thread = threading.Thread(target=harness)
                thread.start()
                try:
                    evaluate(EvalTask, 1, eval_store, log)
                except KeyboardInterrupt:
                    pass
                thread.join(timeout=15)
                assert not thread.is_alive()
                if errors:
                    raise errors[0]
                averages = json.loads((eval_store.directory / "average.json").read_text())
                assert averages["valid_rounds"] == 2, averages
                assert [r["round"] for r in averages["rounds"]] == [1, 2], averages
                assert [r["seed"] for r in averages["rounds"]] == [47, 48], averages
                assert EvalTask.prepared == [47, 47, 48], EvalTask.prepared
                subscriber.unregister()
                init_service.shutdown("test complete")
                print("PASS persistent eval: pre-start reset keeps47, duplicate start consumes once, next seed48", flush=True)
                finite_eval_checks(root, log)


if __name__ == "__main__":
    main()
