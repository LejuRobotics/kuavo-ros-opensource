import contextlib
import os
from pathlib import Path
import subprocess
import time

from ..tasks.registry import load_task
from .collection import Recorder, collect_rounds, prepare_bag_seeds
from .seeds import seed_for_round
from .episode import Episode
from .score_store import ScoreStore, print_score
from .session import Session, status, stop
from .lifecycle import ShutdownGuard
from .diagnostics import diagnostic_log

PACKAGE = Path(__file__).resolve().parents[3]
OUTPUTS = PACKAGE / "outputs"


from .errors import RoundStartupError, BagRecordingError


def action_round(task, seed, store, mode, task_id, collect_root, log):
    print("任务 {} {}，seed={}".format(task_id, mode, seed), flush=True)
    store.prepare(seed)
    initialized = False
    try:
        with ShutdownGuard(task_id) as guard:
            with task.prepare(seed, guard, mode=mode) as environment:
                environment.initialize()
                initialized = True
                store.consecutive_startup_failures = 0
                episode = Episode(environment, store)
                recorder = Recorder(collect_root, task_id, environment.record_topics, guard, log, seed=seed) if mode == "collect" else contextlib.nullcontext()
                with recorder as recording:
                    episode.start()
                    if recording:
                        recording.mark_task_start()
                    with contextlib.ExitStack() as action_scope:
                        actions = ShutdownGuard(task_id)
                        action_scope.callback(actions.sweep, grace=3)
                        action = actions.add(subprocess.Popen(
                            environment.action_command, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True), process_group=True)
                        while True:
                            if recording:
                                recording.check()
                            sample = episode.sample()
                            if sample["done"] or action.poll() is not None:
                                if not sample["done"] and action.poll() == 0 and hasattr(environment, "finish_action"):
                                    environment.finish_action()
                                    sample = episode.sample()
                                break
                            time.sleep(0.05)
                        # Freeze the score at task completion, excluding teardown time.
                        result = episode.finish(sample.get("reason", "action_finished"), sample)
                        if recording:
                            recording.mark_task_end()
                    # The action tree has stopped; flush and validate the recording.
                    return recording.finish(result["success"],
                        metadata=environment.recording_metadata() if hasattr(environment, "recording_metadata") else None
                    ) if recording else result["success"]
    except RoundStartupError as error:
        store.invalidate(error)
        if initialized:
            raise
        store.consecutive_startup_failures = getattr(store, "consecutive_startup_failures", 0) + 1
        message = "本轮初始化失败（连续 {} 次）: {}".format(store.consecutive_startup_failures, error)
        if mode == "collect":
            print_score("[采集失败] seed={} | {}".format(seed, message), 91)
        else:
            print(message, flush=True)
        if store.consecutive_startup_failures >= 3:
            raise RuntimeError("连续3次初始化控制失败，停止运行；最后原因: " + str(error)) from error
        return False
    except BagRecordingError as error:
        # invalidate leaves already-settled task scores intact.
        store.invalidate(str(error))
        # collect_rounds decides whether this recording can be retried.
        raise
    except BaseException as error:
        store.invalidate(str(error) or "interrupted")
        if mode == "collect":
            print_score("[采集中断] seed={} | 原因：{}".format(seed, str(error) or type(error).__name__), 91)
        raise


def main(args):
    if args.command == "stop":
        stop()
        return 0
    if args.command == "status":
        status()
        return 0
    os.environ["COMPETITION_HEADLESS"] = "1" if args.headless else "0"
    task = load_task(args.task_id)
    task.preflight(args.mode)
    collect_root = Path(os.environ.get("COMPETITION_COLLECT_ROOT", str(OUTPUTS / "bags")))
    if args.mode == "collect":
        import tempfile
        collect_root.mkdir(parents=True, exist_ok=True)
        prepare_bag_seeds(collect_root, args.task_id)
        with tempfile.TemporaryFile(dir=str(collect_root)):
            pass
    with Session(args.mode, args.task_id), ShutdownGuard(args.task_id):
        from .model_master import ModelMaster
        with ModelMaster():
            import rospy
            rospy.init_node("robot_competition", disable_signals=True)
            store = ScoreStore(OUTPUTS / "scores", args.mode, args.task_id)
            try:
                logs = OUTPUTS / "logs" / args.mode / ("task" + str(args.task_id))
                with diagnostic_log(logs / (store.session_id + ".log"), args.mode) as log:
                    if args.mode == "eval":
                        from .evaluation import evaluate
                        evaluate(task, args.task_id, store, log, seeds=args.seed, count=args.rounds)
                    elif args.mode == "action":
                        successes = 0
                        for index in range(args.rounds):
                            seed = seed_for_round(args.seed, index)
                            successes += int(action_round(task, seed, store, args.mode,
                                                          args.task_id, collect_root, log))
                            print("动作进度: 已执行 {}，成功 {}，目标 {}".format(
                                index + 1, successes, args.rounds), flush=True)
                        return 0 if successes == args.rounds else 1
                    else:
                        collect_rounds(args.collect, args.real,
                            lambda attempt: action_round(task, seed_for_round(args.seed, attempt - 1),
                                                         store, args.mode, args.task_id, collect_root, log))
            finally:
                store.print_summary()
    return 0
