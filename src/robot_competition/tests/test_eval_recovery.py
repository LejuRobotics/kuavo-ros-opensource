"""Bounded recovery and persistence policy; ROS/physics are stubbed here."""
import contextlib
import errno
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from robot_competition.common import evaluation
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.errors import ScoreWriteError
from robot_competition.common.diagnostics import diagnostic_io, diagnostic_log


class Environment:
    def __init__(self, spec, seed):
        self.spec, self.seed = spec, seed
        self.closes = 0
        self.closed = False

    def initialize(self):
        if self.spec.get("interrupt"):
            raise KeyboardInterrupt
        if self.spec.get("initialize"):
            raise RuntimeError("initialization unavailable")

    def handover(self):
        return True

    def before_start(self):
        pass

    def check(self):
        if self.spec.get("check"):
            raise RuntimeError("not ready")

    def sample(self, _elapsed):
        return dict(total=100, components={"bonus": 100}, done=True, success=True)

    def complete(self):
        pass

    def close(self):
        self.closes += 1
        if self.closes <= self.spec.get("close_failures", 0):
            raise RuntimeError("owned resources still alive")
        self.closed = True


class RecoveryTests(unittest.TestCase):
    def run_eval(self, specs, count=1, score_failure=None, before_start=False):
        self.environments = []
        self.protocol = None
        owner = self
        class Task:
            @staticmethod
            @contextlib.contextmanager
            def prepare(seed, guard, mode):
                if owner.environments:
                    assert owner.environments[-1].closed, "new environment before old cleanup"
                env = Environment(specs[len(owner.environments)], seed)
                owner.environments.append(env)
                try:
                    yield env
                finally:
                    env.close()
        original = evaluation.Evaluation
        def protocol():
            owner.protocol = original()
            def publish(value):
                if value:
                    owner.protocol.reset(None)
            owner.protocol.success_pub.publish.side_effect = publish
            return owner.protocol
        def notify(_cancelled):
            return owner.protocol.start(None).success
        with tempfile.TemporaryDirectory() as directory:
            self.store = ScoreStore(directory, "eval", 1)
            if score_failure:
                method = getattr(self.store, score_failure)
                setattr(self.store, score_failure, Mock(side_effect=ScoreWriteError("score disk full")))
            with patch("rospy.Publisher", side_effect=lambda *a, **k: Mock()), \
                 patch("rospy.Service", side_effect=lambda *a, **k: Mock()), \
                 patch("rospy.is_shutdown", return_value=False), \
                 patch.object(evaluation, "Evaluation", side_effect=protocol), \
                 patch.object(evaluation, "notify_init", side_effect=notify), \
                 patch.object(evaluation.time, "sleep"):
                evaluation.evaluate(Task, 1, self.store, None, seeds=[47,48], count=count)

    def test_one_initialization_retry_keeps_seed_and_round(self):
        self.run_eval([{"initialize": True}, {}])
        self.assertEqual([e.seed for e in self.environments], [47,47])
        self.assertEqual(self.store.round, 1)
        self.assertEqual(len(self.store.records), 1)
        self.assertTrue(all(e.closed for e in self.environments))

    def test_two_initialization_failures_exit_without_start(self):
        with self.assertRaisesRegex(RuntimeError, "最多重试1次"):
            self.run_eval([{"initialize": True}, {"initialize": True}])
        self.assertEqual(len(self.environments), 2)
        self.assertEqual(self.store.round, 0)
        self.assertFalse(self.store.records)
        self.assertEqual(self.store.current["preparation_failure"]["attempt"], 2)
        self.assertTrue(self.protocol.closed)

    def test_cleanup_retry_before_next_seed(self):
        self.run_eval([{"close_failures": 1}, {}], count=2)
        self.assertEqual([e.seed for e in self.environments], [47,48])
        self.assertEqual(self.environments[0].closes, 2)
        self.assertEqual(self.store.round, 2)
        self.assertEqual(len(self.store.records), 2)

    def test_next_round_initialization_retry_keeps_next_seed(self):
        self.run_eval([{}, {"initialize": True}, {}], count=2)
        self.assertEqual([e.seed for e in self.environments], [47,48,48])
        self.assertEqual(self.store.round, 2)
        self.assertEqual(len(self.store.records), 2)

    def test_user_interrupt_does_not_retry(self):
        with self.assertRaises(KeyboardInterrupt):
            self.run_eval([{"interrupt": True}])
        self.assertEqual(len(self.environments), 1)
        self.assertTrue(self.environments[0].closed)
        self.assertTrue(self.protocol.closed)

    def test_cleanup_and_initialization_share_one_retry(self):
        with self.assertRaisesRegex(RuntimeError, "最多重试1次"):
            self.run_eval([{"close_failures": 1}, {"initialize": True}], count=2)
        self.assertEqual(len(self.environments), 2)
        self.assertEqual(self.store.round, 1)
        self.assertEqual(self.store.current["preparation_failure"]["seed"], 48)

    def test_two_cleanup_failures_do_not_start_another_environment(self):
        with self.assertRaisesRegex(RuntimeError, "最多重试1次"):
            self.run_eval([{"close_failures": 5}], count=2)
        self.assertEqual(len(self.environments), 1)
        self.assertEqual(self.environments[0].closes, 2)
        self.assertTrue(self.protocol.closed)

    def test_pre_start_checks_have_same_retry_budget(self):
        with self.assertRaisesRegex(RuntimeError, "最多重试1次"):
            self.run_eval([{"check": True}, {"check": True}])
        self.assertEqual(len(self.environments), 2)
        self.assertEqual(self.store.round, 0)
        self.protocol.success_pub.publish.assert_called_with(False)
        self.assertFalse(any(call.args == (True,) for call in self.protocol.success_pub.publish.call_args_list))

    def test_score_failure_is_fatal_without_reinitialization_or_success(self):
        for method in ("prepare", "start", "update", "write_average"):
            with self.subTest(method=method), self.assertRaises(ScoreWriteError):
                self.run_eval([{}], score_failure=method)
            self.assertLessEqual(len(self.environments), 1)
            self.assertTrue(all(e.closed for e in self.environments))
            self.assertTrue(self.protocol.closed)
            self.assertFalse(any(call.args == (True,) for call in self.protocol.success_pub.publish.call_args_list))

    def test_reset_is_available_during_initialization(self):
        with patch("rospy.Publisher", side_effect=lambda *a, **k: Mock()):
            p = evaluation.Evaluation()
            self.assertTrue(p.reset(None).success)
            self.assertFalse(p.reset(None).success)

    def test_every_eval_score_file_failure_has_fatal_type(self):
        from robot_competition.common import score_store
        for filename in ("score.json", "score.txt", "average.json", "average.txt"):
            with self.subTest(filename=filename), tempfile.TemporaryDirectory() as directory:
                store = ScoreStore(directory, "eval", 1)
                original = score_store.atomic_write
                def write(path, text):
                    if path.name == filename:
                        raise OSError(errno.ENOSPC, "disk full")
                    original(path, text)
                with patch.object(score_store, "atomic_write", side_effect=write):
                    with self.assertRaisesRegex(ScoreWriteError, filename):
                        (store.write_average if filename.startswith("average") else store.write)()

    def test_log_errors_warn_and_control_flow_continues(self):
        with patch("builtins.print") as output:
            with diagnostic_io("eval", "snapshot"):
                raise OSError(errno.ENOSPC, "diagnostics full")
            with tempfile.TemporaryDirectory() as directory:
                blocker = Path(directory)/"file"; blocker.write_text("not a directory")
                with diagnostic_log(blocker/"controller.log", "eval") as stream:
                    self.assertIsNone(stream)
            self.assertIn("继续运行", str(output.call_args_list))
        with self.assertRaises(OSError):
            with diagnostic_io("collect", "snapshot"):
                raise OSError("preserve collect behavior")
        with self.assertRaises(ValueError):
            with diagnostic_io("eval", "snapshot"):
                raise ValueError("not a disk failure")

    def test_score_error_inside_log_context_is_not_swallowed(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ScoreWriteError):
                with diagnostic_log(Path(directory)/"run.log", "eval"):
                    raise ScoreWriteError("cannot save result")


if __name__ == "__main__":
    unittest.main()
