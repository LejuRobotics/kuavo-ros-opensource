"""Task1 eval warns once after 55 wall seconds without changing control or score."""
import contextlib
import io
import threading
import unittest
from types import SimpleNamespace

from robot_competition.tasks.task1 import Environment, EVAL_WARNING_AFTER
from robot_competition.tasks.conveyor import LIMIT


class Task1Timing(unittest.TestCase):
    def environment(self, limit=None, task_id=1):
        env = Environment.__new__(Environment)
        env.task_id = task_id
        env.lock = threading.RLock()
        env.reported = True
        env.eval_timeout_reported = False
        env.accept = env.external_control = True
        scene = SimpleNamespace(time_limit=limit, done=False, running=True, elapsed=.1)
        scene.start = lambda: None
        scene.result = lambda: dict(total=30, components={"edge": 20, "bin": 10},
                                    done=scene.done, success=False)
        env.scene = scene
        return env

    def test_eval_warns_once_at_wall_threshold_and_keeps_running(self):
        self.assertEqual(EVAL_WARNING_AFTER, 55.)
        env = self.environment()
        with contextlib.redirect_stdout(io.StringIO()) as output:
            before = env.sample(54.99)
            self.assertEqual(output.getvalue(), "")
            for elapsed in (55., 55.8, 56., 300.):
                self.assertEqual(env.sample(elapsed), before)
        self.assertEqual(output.getvalue().count("仅提示超时"), 1)
        self.assertTrue(env.scene.running)
        self.assertTrue(env.accept and env.external_control)
        self.assertFalse(env.scene.done)
        self.assertNotIn("time_penalty", before["components"])

    def test_action_collect_deadline_stays_45_without_warning(self):
        self.assertEqual(LIMIT, 45.)
        env = self.environment(LIMIT)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertFalse(env.sample(44.99)["done"])
            self.assertTrue(env.sample(45.)["done"])
            env.sample(55.)
        self.assertFalse(env.scene.running)
        self.assertEqual(output.getvalue(), "")

    def test_completed_round_and_other_tasks_do_not_warn(self):
        completed = self.environment()
        completed.scene.done = True
        with contextlib.redirect_stdout(io.StringIO()) as output:
            completed.sample(100.)
            for task_id in (2, 3):
                self.environment(task_id=task_id).sample(100.)
        self.assertEqual(output.getvalue(), "")

    def test_new_environment_gets_its_own_warning(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            for _ in range(2):
                self.environment().sample(55.)
        self.assertEqual(output.getvalue().count("仅提示超时"), 2)
