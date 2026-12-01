"""Initialization uses physical progress without changing runtime or acceptance."""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from robot_competition.tasks.task1 import Environment
from robot_competition.common.episode import Episode
from robot_competition.common.errors import ScoreWriteError


class InitializationTiming(unittest.TestCase):
    def environment(self, rate=.5):
        e = Environment.__new__(Environment)
        e.lock = threading.RLock()
        e.scene = SimpleNamespace(data=SimpleNamespace(time=0.))
        e.bridge = SimpleNamespace(waiting_for_start=True)
        e.check = Mock()
        self.wall = 0.
        def advance(seconds):
            self.wall += seconds
            e.scene.data.time += rate * seconds
        e.wait_control = advance
        self.patch = patch("robot_competition.tasks.task1.time.monotonic", lambda: self.wall)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        return e

    def test_motion_waits_for_physical_duration(self):
        e = self.environment()
        elapsed = list(e.initialization_progress(1.))
        self.assertGreaterEqual(e.scene.data.time, 1.)
        self.assertGreaterEqual(self.wall, 2.)
        self.assertLess(self.wall, 2.03)
        self.assertLess(max(elapsed), 1.)

    def test_stalled_physics_has_wall_deadline(self):
        e = self.environment(rate=0.)
        with self.assertRaisesRegex(RuntimeError, "初始化物理推进超时"):
            list(e.initialization_progress(1.))
        self.assertGreaterEqual(self.wall, 3.)
        self.assertLess(self.wall, 3.03)

    def test_ready_stability_is_one_physical_second(self):
        e = self.environment()
        e.mode = "action"
        e.readiness = Mock(return_value=(True, {"head_error_deg": 0.}))
        with tempfile.TemporaryDirectory() as directory:
            e.run_dir = Path(directory)
            e.wait_ready()
        self.assertGreaterEqual(e.scene.data.time, 1.)
        self.assertGreaterEqual(self.wall, 2.)

    def test_stalled_ready_does_not_pass_on_wall_time_alone(self):
        e = self.environment(rate=0.)
        e.mode = "action"
        e.readiness = Mock(return_value=(True, {"head_error_deg": 0.}))
        with tempfile.TemporaryDirectory() as directory:
            e.run_dir = Path(directory)
            with self.assertRaisesRegex(RuntimeError, "准备姿态未稳定"):
                e.wait_ready()
        self.assertGreaterEqual(self.wall, 45.)
        self.assertLess(self.wall, 45.03)

    def test_standing_uses_physical_minimum_duration(self):
        import numpy as np
        e = self.environment()
        e.scene.data.qpos = np.array([0., 0., 1., 1., 0., 0., 0.])
        e.scene.data.qvel = np.zeros(8)
        e.scene.joint_v = np.array([6, 7])
        e.bridge.initial_height = 1.
        e.ready_limits = dict(base_linear_speed_m_s=.1, base_angular_speed_rad_s=.1,
                              joint_speed_rad_s=.1)
        e.fail = Mock()
        e.wait_standing()
        self.assertGreaterEqual(e.scene.data.time, 3.)
        self.assertGreaterEqual(self.wall, 6.)
        e.fail.assert_not_called()

    def test_ready_failure_keeps_fifteen_physical_second_budget(self):
        e = self.environment()
        e.mode = "action"
        e.readiness = Mock(return_value=(False, {"head_error_deg": 1.}))
        with tempfile.TemporaryDirectory() as directory:
            e.run_dir = Path(directory)
            with self.assertRaisesRegex(RuntimeError, "准备姿态未稳定"):
                e.wait_ready()
        self.assertGreaterEqual(e.scene.data.time, 15.)
        self.assertGreaterEqual(self.wall, 30.)
        self.assertLess(self.wall, 30.03)

    def test_only_accepted_first_start_releases_initialization(self):
        e = self.environment()
        e.before_start = Mock()
        e.on_start = Mock(wraps=e.on_start)
        store = SimpleNamespace(start=Mock(side_effect=ScoreWriteError("disk")), round=1, current={"seed": 47})
        episode = Episode(e, store)
        with self.assertRaises(ScoreWriteError):
            episode.start()
        self.assertTrue(e.bridge.waiting_for_start)
        e.on_start.assert_not_called()
        store.start.side_effect = None
        episode.start()
        episode.start()
        self.assertFalse(e.bridge.waiting_for_start)
        e.on_start.assert_called_once()
        e.scene.running = False
        self.assertFalse(e.bridge.waiting_for_start)


if __name__ == "__main__":
    unittest.main()
