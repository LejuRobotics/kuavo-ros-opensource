import contextlib
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from robot_competition.common import runner
from robot_competition.common.collection import collect_rounds
from robot_competition.common.errors import RoundStartupError
from robot_competition.common.score_store import ScoreStore


class StartupRecovery(unittest.TestCase):
    def run_round(self, store, error):
        env = Mock()
        env.initialize.side_effect = error
        task = Mock()
        task.prepare.side_effect = lambda *a, **k: contextlib.nullcontext(env)
        with patch.object(runner, "ShutdownGuard", side_effect=lambda *a: contextlib.nullcontext()), \
             patch.object(runner, "Recorder") as recorder, \
             contextlib.redirect_stdout(io.StringIO()):
            result = runner.action_round(task, 215, store, "collect", 1, Path("/unused"), None)
            recorder.assert_not_called()
            return result

    def test_three_recognized_startup_failures_stop_without_scores(self):
        with tempfile.TemporaryDirectory() as root:
            store = ScoreStore(root, "collect", 1)
            for i in (1, 2):
                self.assertFalse(self.run_round(store, RoundStartupError("QP failed")))
                self.assertEqual(store.consecutive_startup_failures, i)
            with self.assertRaisesRegex(RuntimeError, "连续3次"):
                self.run_round(store, RoundStartupError("QP failed"))
            self.assertEqual(store.records, [])
            self.assertEqual(store.current["status"], "preparing")
            self.assertEqual(store.round, 0)

    def test_unknown_errors_and_interrupt_are_not_retried(self):
        for error in (RuntimeError("unknown"), OSError("disk"), KeyboardInterrupt()):
            with tempfile.TemporaryDirectory() as root:
                store = ScoreStore(root, "collect", 1)
                with self.assertRaises(type(error)):
                    self.run_round(store, error)

    def test_real_replaces_failed_attempt_and_preserves_seed_order(self):
        attempts = []
        with contextlib.redirect_stdout(io.StringIO()):
            result = collect_rounds(2, True, lambda n: attempts.append(214+n) or n != 1)
        self.assertEqual(result, (3, 2))
        self.assertEqual(attempts, [215, 216, 217])

    def test_post_initialization_fault_stays_fatal_and_resets_streak(self):
        with tempfile.TemporaryDirectory() as root:
            store = ScoreStore(root, "collect", 1)
            store.consecutive_startup_failures = 2
            env = SimpleNamespace(initialize=lambda: None)
            task = Mock()
            task.prepare.side_effect = lambda *a, **k: contextlib.nullcontext(env)
            with patch.object(runner, "ShutdownGuard", side_effect=lambda *a: contextlib.nullcontext()), \
                 patch.object(runner, "Episode", side_effect=RoundStartupError("after initialization")):
                with self.assertRaisesRegex(RoundStartupError, "after initialization"):
                    runner.action_round(task, 215, store, "collect", 1, Path(root), None)
            self.assertEqual(store.consecutive_startup_failures, 0)

class FaultClassification(unittest.TestCase):
    def test_only_recognized_initialization_fault_is_recoverable(self):
        from robot_competition.tasks.task1 import Environment
        from robot_competition.tasks.startup_diagnostics import ControlFault
        env = Environment.__new__(Environment)
        env.run_dir = Path("/diagnostics")
        env._initialize = Mock(side_effect=ControlFault("WBC failed"))
        with self.assertRaisesRegex(RoundStartupError, "WBC failed"):
            env.initialize()
        env._initialize.side_effect = RuntimeError("unknown")
        with self.assertRaises(RuntimeError) as caught:
            env.initialize()
        self.assertNotIsInstance(caught.exception, RoundStartupError)

    def test_controller_fault_survives_secondary_teardown_error(self):
        from robot_competition.tasks.task1 import Environment
        from robot_competition.tasks.startup_diagnostics import ControlFault
        import threading
        env = Environment.__new__(Environment)
        env.error = None
        env.stop = threading.Event()
        env.bridge = Mock()
        env.viewer = None
        first = ControlFault("Safety check failed")
        env.fail(first)
        env.fail(RuntimeError("launch exited"))
        self.assertIs(env.error, first)
        with self.assertRaises(ControlFault):
            env.check()
        env.bridge.check.assert_not_called()

    def test_rosout_ignores_unrelated_nodes_and_unrecognized_errors(self):
        from collections import deque
        from robot_competition.tasks.startup_diagnostics import StartupDiagnostics
        diag = StartupDiagnostics.__new__(StartupDiagnostics)
        diag.events = deque(maxlen=10)
        diag.env = Mock()
        msg = SimpleNamespace(name="/unrelated", msg="[competition_wbc_fault]", level=8,
                              header=SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda: 1)))
        diag.log(msg)
        diag.env.fail.assert_not_called()
        msg.name, msg.msg = "/competition_controller_manager", "SeatConfig not available"
        diag.log(msg)
        diag.env.fail.assert_not_called()
        msg.msg = "[competition_wbc_fault] init=64"
        diag.log(msg)
        diag.env.fail.assert_called_once()
