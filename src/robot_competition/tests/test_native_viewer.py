"""Viewer process contract checks; no X server or ROS required."""
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_competition.common.native_viewer import NativeViewer


class Values:
    def __init__(self, values=()):
        self.values = list(values)

    def tolist(self):
        return self.values


class Data:
    time = 0.

    def __init__(self, size=1):
        for name in ("qpos", "qvel", "act", "ctrl", "mocap_pos", "mocap_quat"):
            setattr(self, name, Values([0.] * size))


class Guard:
    def __init__(self):
        self.children = []

    def add(self, process, **_kwargs):
        self.children.append(process)
        return process


class WindowProcess(unittest.TestCase):
    def launch(self, directory, code, data, guard):
        path = Path(directory) / "fake_window.py"
        path.write_text(code)
        with patch("robot_competition.common.native_viewer.SCRIPT", path):
            return NativeViewer("<mujoco/>", data, guard)

    def test_window_close_is_interrupt_and_reaped(self):
        code = (
            "import json,sys\n"
            "print('READY',flush=True)\n"
            "for line in sys.stdin:\n"
            " if json.loads(line)['time'] == 1:\n"
            "  print('CLOSED',flush=True)\n"
            "  break\n")
        with tempfile.TemporaryDirectory() as directory:
            data, guard = Data(), Guard()
            viewer = self.launch(directory, code, data, guard)
            try:
                data.time = 1.
                viewer.offer(data)
                deadline = time.monotonic() + 5
                while not viewer.user_closed.wait(.02):
                    self.assertLess(time.monotonic(), deadline)
                with self.assertRaises(KeyboardInterrupt):
                    viewer.check()
            finally:
                viewer.close()
            self.assertIsNotNone(guard.children[0].poll())
            self.assertFalse(any(t.is_alive() for t in viewer.threads))

    def test_stalled_viewer_never_blocks_physics(self):
        code = "import time\nprint('READY',flush=True)\ntime.sleep(60)\n"
        with tempfile.TemporaryDirectory() as directory:
            viewer = self.launch(directory, code, Data(), Guard())
            try:
                # The child never reads its pipe. The writer will block, but offer must not.
                data = Data(10000)
                began = time.monotonic()
                for _ in range(100):
                    viewer.offer(data)
                self.assertLess(time.monotonic() - began, 1)
                self.assertLessEqual(viewer.frames.qsize(), 1)
            finally:
                viewer.close()
            self.assertFalse(any(t.is_alive() for t in viewer.threads))

    def test_startup_failure_reaps_child(self):
        with tempfile.TemporaryDirectory() as directory:
            guard = Guard()
            with self.assertRaisesRegex(RuntimeError, "unavailable"):
                self.launch(directory, "print('ERROR display unavailable',flush=True)\n",
                            Data(), guard)
            self.assertIsNotNone(guard.children[0].poll())


if __name__ == "__main__":
    unittest.main()
