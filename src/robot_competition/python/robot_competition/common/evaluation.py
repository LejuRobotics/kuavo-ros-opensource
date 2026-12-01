"""Persistent reset/start services with round replacement in the supervisor."""
import contextlib
import threading
import time

from .episode import Episode
from .errors import ScoreWriteError
from .init_notification import notify_init
from .lifecycle import ShutdownGuard
from .seeds import seed_for_round


class Evaluation:
    def __init__(self):
        import rospy
        from std_msgs.msg import Bool
        self.condition = threading.Condition(threading.RLock())
        self.episode = None
        self.ready = False
        self.reset_pending = False
        self.closed = False
        self.fault = None
        self.fatal_error = None
        self.ready_pub = rospy.Publisher("/model_simulator/ready", Bool, queue_size=1, latch=True)
        self.accept_pub = rospy.Publisher("/model_simulator/accept_commands", Bool, queue_size=1, latch=True)
        # Synchronous delivery keeps the last success notification ahead of finite-run teardown.
        self.success_pub = rospy.Publisher("/simulator/success", Bool, queue_size=None)
        self.services = []
        self.publish_ready(False)

    def serve(self):
        # Services belong to the session, including bounded initialization retries.
        if not self.services:
            import rospy
            from std_srvs.srv import Trigger
            self.services = [
                rospy.Service("/simulator/reset", Trigger, self.reset),
                rospy.Service("/simulator/start", Trigger, self.start)]

    def publish_ready(self, value):
        self.accept_pub.publish(bool(value))
        self.ready_pub.publish(bool(value))
        self.ready = value

    def reset(self, _request):
        from std_srvs.srv import TriggerResponse
        with self.condition:
            if self.closed or self.reset_pending:
                return TriggerResponse(False, "simulator unavailable or reset already pending")
            self.reset_pending = True
            self.publish_ready(False)
            self.condition.notify_all()
            # No initialization or callback here: supervisor rebuilds after returning.
            return TriggerResponse(True, "reset accepted; wait for simulator/init")

    def start(self, _request):
        from std_srvs.srv import TriggerResponse
        deadline = time.monotonic() + 60
        with self.condition:
            while not self.closed:
                if self.fault and not self.reset_pending:
                    return TriggerResponse(False, "control fault; reset required: " + self.fault)
                if self.episode is not None and self.episode.finished and not self.reset_pending:
                    return TriggerResponse(False, "round ended; reset required")
                if self.ready and not self.reset_pending and self.episode is not None:
                    try:
                        self.episode.start()
                    except ScoreWriteError as error:
                        self.fatal_error = error
                        self.ready = False
                        self.condition.notify_all()
                        return TriggerResponse(False, str(error))
                    except Exception as error:
                        self.publish_ready(False)
                        self.condition.notify_all()
                        return TriggerResponse(False, "episode start rejected: " + str(error))
                    return TriggerResponse(True, "episode started")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return TriggerResponse(False, "scene is still initializing")
                self.condition.wait(min(0.1, remaining))
            return TriggerResponse(False, "evaluation is stopping")

    def fail_round(self, environment, store, error):
        """End an active faulted round through the existing model notification."""
        with self.condition:
            if self.fault is not None:
                return
            episode = self.episode
            notify = (episode is not None and episode.started_at is not None
                      and not episode.finished and not self.reset_pending and not self.closed)
            # Lock the round before any ROS or file operation can fail.
            self.fault = str(error)
            self.ready = False
            if episode is not None:
                episode.finished = True
            self.condition.notify_all()
            try:
                environment.suspend(error)
            except Exception as secondary:
                print("[eval 异常处理] 暂停物理失败：{}".format(secondary), flush=True)
            # Score persistence is mandatory. Failure must reach the supervisor,
            # not be mistaken for a recoverable worker/diagnostic error.
            store.invalidate("control_fault: " + str(error))
            try:
                self.publish_ready(False)
            except Exception as secondary:
                print("[eval 异常处理] 发布未就绪状态失败：{}".format(secondary), flush=True)
            print("[eval 控制异常] {}；本轮停止，等待模型 reset。".format(error), flush=True)
            if notify:
                try:
                    # LeTools uses True to end its rollout, including on faults.
                    # Simulator scores remain invalid; this is not a scored success.
                    self.success_pub.publish(True)
                except Exception as notification_error:
                    print("[eval 通知失败] 本轮结束信号发送失败：{}；reset 服务保留。".format(
                        notification_error), flush=True)
                else:
                    print("[eval 通知] 已发送本轮结束信号 /simulator/success=True；"
                          "仿真成绩仍为无效，等待模型 reset。", flush=True)

    def close(self):
        with self.condition:
            self.closed = True
            self.ready = False
            self.condition.notify_all()
            try:
                self.publish_ready(False)
            finally:
                for service in self.services:
                    service.shutdown("evaluation stopped")


def evaluate(task, task_id, store, log, seeds=None, count=None):
    import rospy
    protocol = Evaluation()
    scope = environment = guard = None
    cleanup_exhausted = False
    recovery_failures = 0

    def cleanup():
        nonlocal scope, environment, guard
        # ExitStack always sweeps processes even if environment.close raises.
        # A consumed context cannot be re-entered; retry the same owned resources.
        if scope is not None:
            closing, scope = scope, None
            closing.close()
        elif environment is not None:
            try:
                environment.close()
            finally:
                guard.sweep()
        elif guard is not None:
            guard.sweep()
        environment = guard = None

    def recovery_failed(error, seed, phase):
        nonlocal recovery_failures, cleanup_exhausted
        recovery_failures += 1
        store.preparation_failed(seed, recovery_failures, error)
        print("[eval 恢复失败] {} 第{}/2次，seed={}：{}".format(
            phase, recovery_failures, seed, error), flush=True)
        if recovery_failures >= 2:
            cleanup_exhausted = phase == "资源清理"
            raise RuntimeError("eval 最多重试1次，仍未恢复；退出服务：" + str(error)) from error
        print("[eval 重试] 保持同一 seed，不增加轮次；最多再尝试1次。", flush=True)
        time.sleep(1.)

    try:
        protocol.serve()
        while not rospy.is_shutdown():
            finished = count is not None and store.round >= count
            seed = seed_for_round(seeds, store.round) if not finished else store.current["seed"]
            phase = "资源清理"
            try:
                cleanup()
                if finished:
                    print("评测完成: 已执行 {} 轮".format(store.round), flush=True)
                    return
                phase = "初始化"
                store.prepare(seed)
                print("准备评测第 {} 轮，seed={}，尝试 {}/2".format(
                    store.round + 1, seed, recovery_failures + 1), flush=True)
                scope = contextlib.ExitStack()
                guard = scope.enter_context(ShutdownGuard(task_id))
                environment = scope.enter_context(task.prepare(seed, guard, mode="eval"))
                environment.initialize()
                if environment.handover() is not True:
                    raise RuntimeError("任务未确认外部模型控制权交接")
            except ScoreWriteError:
                raise
            except Exception as error:
                recovery_failed(error, seed, phase)
                continue
            episode = Episode(environment, store)
            with protocol.condition:
                protocol.episode = episode
                protocol.fault = None
                protocol.reset_pending = False
                protocol.success_pub.publish(False)
                protocol.publish_ready(True)
                protocol.condition.notify_all()
            acknowledged = False
            next_notify = 0.0
            restart_before_start = False
            while not rospy.is_shutdown():
                with protocol.condition:
                    if protocol.fatal_error is not None:
                        raise protocol.fatal_error
                    if episode.started_at is not None:
                        recovery_failures = 0
                    if protocol.reset_pending:
                        break
                    if protocol.fault is None:
                        try:
                            environment.check()
                            if episode.started_at is not None and not episode.finished:
                                result = episode.sample()
                                if result["done"]:
                                    result = episode.finish(result.get("reason", "task_finished"), result)
                                    environment.complete()
                                    protocol.publish_ready(False)
                                    if result["success"]:
                                        protocol.success_pub.publish(True)
                                    if count is not None and store.round >= count:
                                        protocol.closed = True
                                        protocol.condition.notify_all()
                                        break
                        except ScoreWriteError:
                            raise
                        except Exception as error:
                            if episode.started_at is None:
                                protocol.ready = False
                                protocol.episode = None
                                protocol.publish_ready(False)
                                recovery_failed(error, seed, "start前准备")
                                restart_before_start = True
                                break
                            protocol.fail_round(environment, store, error)
                    started = episode.started_at is not None
                if protocol.fault is None and not started and not acknowledged and time.monotonic() >= next_notify:
                    acknowledged = notify_init(lambda: protocol.reset_pending or rospy.is_shutdown())
                    next_notify = time.monotonic() + 1
                time.sleep(0.05)
            if rospy.is_shutdown():
                raise KeyboardInterrupt
            if restart_before_start:
                continue
            with protocol.condition:
                try:
                    episode.finish("reset")
                except ScoreWriteError:
                    raise
                except Exception as error:
                    protocol.fail_round(environment, store, error)
                protocol.episode = None
                protocol.publish_ready(False)
                # A reset without a start is not a scored round. It must not
                # grant extra retries to a repeatedly failing initialization.
    except ScoreWriteError as error:
        print("[eval 成绩保存失败] {}；停止评测并清理资源。".format(error), flush=True)
        raise
    except BaseException as error:
        store.invalidate(str(error) or "interrupted")
        raise
    finally:
        try:
            if not cleanup_exhausted:
                # Exit cleanup never launches another environment.
                try:
                    cleanup()
                except Exception as error:
                    print("[eval 退出清理] 首次失败，重试1次：{}".format(error), flush=True)
                    cleanup()
        finally:
            protocol.close()
