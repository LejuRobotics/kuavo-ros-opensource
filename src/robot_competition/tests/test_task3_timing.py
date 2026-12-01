"""Task3 penalties use wall time; timeouts do not end eval."""
import contextlib
import io
import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from robot_competition.tasks.parcels import Scene, LIMIT, EVAL_LIMIT
from robot_competition.tasks.task3 import Environment
from robot_competition.common.score_store import ScoreStore


class Task3Timing(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Scene(47)

    def setUp(self):
        s = self.scene
        s.events[:] = False
        s.running = s.done = False
        s.elapsed = 0.
        s.task_started_at = s.finished_elapsed = None
        s.finish_at_observation = s.completed_at_observation = False
        s.observation_ready_since = None
        s.time_limit = None

    def environment(self):
        env = Environment.__new__(Environment)
        env.scene = self.scene
        env.lock = threading.RLock()
        env.reported = True
        return env

    def test_whole_seconds_cap_and_zero_floor(self):
        s = self.scene
        s.events[:, :4] = True  # 48 process points, incomplete task.
        for elapsed, penalty in [(60.8,0),(69.9,0),(70.,0),(70.8,0),(71.,2),
                                 (79.99,18),(80.,20),(300.,20)]:
            s.elapsed = elapsed
            result = s.result()
            self.assertEqual(result["components"]["time_penalty"], -penalty)
            self.assertEqual(result["total"], 48-penalty)
            self.assertFalse(result["done"])
        s.events[:] = False
        self.assertEqual(s.result()["total"], 0)

    def test_sample_uses_start_wall_clock_and_does_not_end_eval(self):
        s = self.scene
        s.elapsed = 1.  # Slow physics must not delay penalties.
        with patch("robot_competition.tasks.task3.time.monotonic", return_value=171.):
            result = self.environment().sample(71.)
        self.assertEqual(s.task_started_at, 100.)
        self.assertEqual(result["components"]["time_penalty"], -2)
        self.assertFalse(result["done"])
        self.assertTrue(s.running)

    def test_completion_below_100_is_success_and_freezes_penalty(self):
        s = self.scene
        s.task_started_at = 100.
        s.events[:] = True
        with patch("robot_competition.tasks.parcels.time.monotonic", return_value=175.8):
            s.update_score()
            result = s.result()
        self.assertTrue(result["done"])
        self.assertTrue(result["success"])
        self.assertEqual(result["total"], 90)
        with patch("robot_competition.tasks.parcels.time.monotonic", return_value=300.):
            s.update_score()
            self.assertEqual(s.result(), result)

    def test_action_collect_deadline_without_penalty(self):
        self.assertEqual(LIMIT, 60.)
        self.assertEqual(EVAL_LIMIT, 70.)
        s = self.scene
        s.time_limit = LIMIT
        s.finish_at_observation = True
        env = self.environment()
        self.assertFalse(env.sample(59.9)["done"])
        result = env.sample(60.)
        self.assertTrue(result["done"])
        self.assertFalse(result["success"])
        self.assertNotIn("time_penalty", result["components"])

    def test_score_logs_and_average_use_penalized_result(self):
        s = self.scene
        s.events[:, :4] = True
        s.elapsed = 70.
        with tempfile.TemporaryDirectory() as directory, contextlib.redirect_stdout(io.StringIO()) as output:
            store = ScoreStore(directory, "eval", 3)
            store.prepare(47)
            store.start()
            store.update(s.result())
            s.elapsed = 71.
            store.update(s.result())
            self.assertIn("超时扣分 -2", output.getvalue())
            # Completion after the penalty cap still counts as a successful task.
            s.elapsed = 80.
            s.events[:] = True
            s.update_score()
            store.complete(s.result(), "success")
            saved = json.loads((Path(directory)/"eval/task3/score.json").read_text())
            average = json.loads((Path(directory)/"eval/task3/average.json").read_text())
            self.assertTrue(saved["success"])
            self.assertEqual(saved["total"], 80)
            self.assertEqual(average["average"], 80)


if __name__ == "__main__":
    unittest.main()
