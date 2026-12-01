"""Diagnostic ring preserves physical samples, order, and runtime sampling rules."""
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from robot_competition.tasks.startup_diagnostics import StartupDiagnostics


class DiagnosticSamples(unittest.TestCase):
    def make(self, root, n=30, task=1):
        scene = SimpleNamespace(joint_q=np.arange(7, 7+n), joint_v=np.arange(6, 6+n),
            data=SimpleNamespace(qpos=np.arange(n+7, dtype=float),
                                 qvel=np.arange(n+6, dtype=float), time=0.),
            last_tau=np.arange(n, dtype=float))
        env = SimpleNamespace(scene=scene, task_id=task, mode="eval", run_dir=Path(root),
            lock=threading.RLock(), bridge=SimpleNamespace(received=2., command_seq=9))
        with patch("robot_competition.tasks.startup_diagnostics.rospy.Subscriber", side_effect=lambda *a, **k: Mock()):
            return StartupDiagnostics(env)

    def test_exact_old_layout_and_wrapped_order(self):
        for n in (30, 48):
            with self.subTest(joints=n), tempfile.TemporaryDirectory() as root:
                diag = self.make(root, n)
                diag.samples = np.empty((3, 18+3*n))
                expected = []
                for i in range(7):
                    s, b = diag.env.scene, diag.env.bridge
                    now = 3. + i*.001
                    s.data.time = i*.001
                    s.data.qpos += .25
                    s.data.qvel -= .1
                    s.last_tau += .5
                    expected.append(np.r_[now, s.data.time, 0. if i==0 else now-diag.last_tick,
                        now-b.received, b.command_seq, s.data.qpos[:7], s.data.qpos[s.joint_q],
                        s.data.qvel[:6], s.data.qvel[s.joint_v], s.last_tau])
                    with patch("robot_competition.tasks.startup_diagnostics.time.monotonic", return_value=now):
                        diag.tick()
                diag.save("control-failure")
                recorded = np.load(Path(root)/"control-failure.npz")
                np.testing.assert_array_equal(recorded["samples"], expected[-3:])
                self.assertEqual(diag.sample_count, 3)
                self.assertTrue(diag.active)

    def test_startup_transition_and_task3_runtime_rate(self):
        for task in (1, 3):
            with self.subTest(task=task), tempfile.TemporaryDirectory() as root:
                diag = self.make(root, task=task)
                original_subs = list(diag.subs)
                with patch("robot_competition.tasks.startup_diagnostics.time.monotonic", return_value=3.):
                    diag.tick()
                diag.save("startup")
                self.assertFalse(diag.active)
                self.assertEqual(diag.samples.shape, (500, 108))
                self.assertEqual(diag.sample_count, 0)
                self.assertEqual(len(diag.subs), 1)
                original_subs[0].unregister.assert_not_called()
                for sub in original_subs[1:]:
                    self.assertTrue(sub.unregister.called)
                with patch("robot_competition.tasks.startup_diagnostics.time.monotonic", return_value=3.01):
                    diag.tick()
                self.assertEqual(diag.sample_count, 0)
                with patch("robot_competition.tasks.startup_diagnostics.time.monotonic", return_value=3.021):
                    diag.tick()
                self.assertEqual(diag.sample_count, int(task==3))
                saved = np.load(Path(root)/"startup.npz")["samples"]
                self.assertEqual(saved.shape, (1, 108))

    def test_empty_snapshot_and_diagnostic_write_failure(self):
        with tempfile.TemporaryDirectory() as root:
            diag = self.make(root)
            diag.save("empty")
            self.assertEqual(np.load(Path(root)/"empty.npz")["samples"].shape, (0, 108))
            diag.env.run_dir = Path(root)/"missing"/"subdir"
            diag.save("startup")  # eval diagnostic I/O remains nonfatal
            self.assertFalse(diag.active)


if __name__ == "__main__":
    unittest.main()
