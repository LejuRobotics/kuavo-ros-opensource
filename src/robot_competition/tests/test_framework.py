"""Run with: python3 -m unittest discover -s tests -v (no ROS required)."""
import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, Mock, MagicMock

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))

from robot_competition.cli import parse_args
from robot_competition.tasks.registry import load_task
from robot_competition.common.collection import collect_rounds, Recorder
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.episode import Episode
from robot_competition.common.session import Session, active, birth, stop
from robot_competition.common.lifecycle import ShutdownGuard


def result(total=10, success=True, done=True):
    return dict(total=total, components={"work": total}, success=success, done=done)


class Arguments(unittest.TestCase):
    def test_bash_entry_without_arguments_shows_help(self):
        completed = subprocess.run(
            ["bash", str(PACKAGE.parents[1] / "run_sim_competition.sh")],
            capture_output=True, text=True)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("setup", completed.stdout)
        self.assertIn("task", completed.stdout)
        self.assertEqual(completed.stderr, "")

    def test_defaults_and_success_count(self):
        self.assertEqual(parse_args(["task", "1"]).mode, "eval")
        self.assertFalse(parse_args(["task", "1"]).headless)
        self.assertTrue(parse_args(["task", "1", "--headless"]).headless)
        self.assertEqual(parse_args(["task", "1", "--collect"]).collect, 1)
        args = parse_args(["task", "3", "--collect", "100", "--real"])
        self.assertEqual((args.collect, args.real, args.mode), (100, True, "collect"))
        self.assertEqual(parse_args(["task", "1", "--collect", "--real"]).collect, 1)

    def test_reject_invalid_before_running(self):
        for args in (["task", "1", "--real"], ["task", "1", "--collect", "0"],
                     ["task", "1", "--collect", "-1"], ["task", "1", "--collect", "a"],
                     ["task", "1", "--action", "--eval"], ["task", "4"]):
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parse_args(args)

    def test_menu_and_registered_tasks(self):
        with patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="2"), contextlib.redirect_stdout(io.StringIO()):
            args = parse_args(["task"])
        self.assertEqual((args.task_id, args.mode), (2, "eval"))
        self.assertTrue(callable(load_task(1).prepare))
        self.assertTrue(callable(load_task(2).prepare))
        self.assertTrue(callable(load_task(3).prepare))
        with patch("sys.stdin.isatty", return_value=False), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                parse_args(["task"])


class Collection(unittest.TestCase):
    def test_attempts_and_successes(self):
        with contextlib.redirect_stdout(io.StringIO()):
            attempts, saved = collect_rounds(3, False, lambda n: n % 2 == 0)
            self.assertEqual((attempts, saved), (3, 1))
            attempts, saved = collect_rounds(3, True, lambda n: n % 2 == 0)
            self.assertEqual((attempts, saved), (6, 3))

    def test_infrastructure_error_stops(self):
        calls = []
        def failed(n):
            calls.append(n)
            raise OSError("disk full")
        with self.assertRaises(OSError):
            collect_rounds(100, True, failed)
        self.assertEqual(calls, [1])

    def test_success_numbering_resume_isolation_and_no_overwrite(self):
        rosbag = MagicMock()
        rosbag.Bag.return_value.__enter__.return_value.get_message_count.return_value = 1
        with tempfile.TemporaryDirectory() as directory, patch.dict(sys.modules, {"rosbag": rosbag}):
            def save(task, success=True):
                recorder = Recorder(directory, task, ["/test"], None, None, seed=47)
                recorder.process = Mock()
                recorder.process.poll.return_value = None
                recorder.process.wait.return_value = 0
                recorder.temporary.write_bytes(b"new")
                self.assertEqual(recorder.finish(success), success)
                recorder.process.poll.return_value = 0
                recorder.__exit__(None, None, None)
                return recorder.final
            self.assertEqual(save(1).name, "task1_001.bag")
            save(1, False)
            self.assertEqual(save(1).name, "task1_002.bag")
            self.assertEqual(save(2).name, "task2_001.bag")
            task = Path(directory) / "task1"
            (task / "task1_010.bag").write_bytes(b"old")
            (task / "20261114_153012.bag").write_bytes(b"legacy")
            (task / ".task1_999.partial.bag").write_bytes(b"partial")
            self.assertEqual(save(1).name, "task1_011.bag")
            # A second writer takes the candidate after the directory scan.
            link = os.link
            def racing_link(source, destination):
                if Path(destination).name == "task1_012.bag":
                    Path(destination).write_bytes(b"other")
                return link(source, destination)
            with patch("robot_competition.common.collection.os.link", side_effect=racing_link):
                self.assertEqual(save(1).name, "task1_013.bag")
            self.assertEqual((task / "task1_010.bag").read_bytes(), b"old")
            self.assertEqual((task / "task1_012.bag").read_bytes(), b"other")
            (task / "task1_999.bag").write_bytes(b"old999")
            self.assertEqual(save(1).name, "task1_1000.bag")

    def test_failed_and_interrupted_files_removed(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = Recorder(directory, 2, ["/test"], None, None, seed=47)
            recorder.temporary.write_bytes(b"partial")
            Path(str(recorder.temporary) + ".active").write_bytes(b"incomplete")
            recorder.__exit__(None, None, None)
            self.assertEqual(list((Path(directory) / "task2").iterdir()), [])


class Scoring(unittest.TestCase):
    def test_average_overwrite_and_isolation(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ScoreStore(directory, "collect", 1)
            store.prepare(1)
            store.start()
            store.complete(result(20), "success")
            with self.assertRaises(ValueError):
                store.complete(result(20), "duplicate")
            store.prepare(2)
            store.start()
            store.complete(result(0, False), "task_failed")
            store.prepare(3)
            store.start()
            store.invalidate("interrupted")
            average = json.loads((store.directory / "average.json").read_text())
            self.assertEqual((average["average"], average["valid_rounds"]), (10, 2))
            self.assertEqual(len(average["rounds"]), 2)
            self.assertEqual(json.loads((store.directory / "score.json").read_text())["status"], "invalid")
            other = ScoreStore(directory, "eval", 1)
            other.prepare(1)
            other.start()
            other.complete(result(50), "success")
            ScoreStore(directory, "collect", 1)
            self.assertEqual(json.loads((store.directory / "average.json").read_text())["valid_rounds"], 0)
            self.assertEqual(json.loads((other.directory / "average.json").read_text())["average"], 50)
            self.assertEqual(sorted(p.name for p in store.directory.iterdir()),
                             ["average.json", "average.txt", "score.json", "score.txt"])

    def test_invalid_score_does_not_enter_average(self):
        with tempfile.TemporaryDirectory() as directory:
            store = ScoreStore(directory, "action", 1)
            store.prepare(1)
            store.start()
            for value in (float("nan"), float("inf"), True, "10"):
                with self.assertRaises(ValueError):
                    store.update(result(value))
            self.assertEqual(store.records, [])

    def test_final_score_excludes_teardown_time(self):
        class Environment:
            def check(self): pass
            def sample(self, elapsed): return result(100 - elapsed)
        with tempfile.TemporaryDirectory() as directory:
            store = ScoreStore(directory, "collect", 1)
            store.prepare(1)
            episode = Episode(Environment(), store)
            with patch("robot_competition.common.episode.time.monotonic", side_effect=[10, 12]):
                episode.start()
                final_sample = episode.sample()
                episode.finish("success", final_sample)
            self.assertEqual(store.records[0]["total"], 98)

    def test_identical_scorer_and_clock_across_modes(self):
        class Environment:
            def check(self): pass
            def sample(self, elapsed):
                return result(100 - elapsed, elapsed >= 1, elapsed >= 1)
        with tempfile.TemporaryDirectory() as directory:
            finals = []
            for mode in ("action", "collect", "eval"):
                store = ScoreStore(directory, mode, 1)
                store.prepare(1)
                episode = Episode(Environment(), store)
                with patch("robot_competition.common.episode.time.monotonic", side_effect=[10, 10.5, 12]):
                    episode.start()
                    episode.sample()
                    finals.append(episode.finish("done"))
            self.assertEqual(finals[0], finals[1])
            self.assertEqual(finals[1], finals[2])


class Ownership(unittest.TestCase):
    def test_session_lock_and_state(self):
        with Session("action", 1):
            self.assertEqual(active()["pid"], os.getpid())
            with self.assertRaisesRegex(RuntimeError, "已有"):
                with Session("eval", 2):
                    pass
        self.assertIsNone(active())

    def test_stop_releases_session_lock(self):
        code = (
            "import time\n"
            "from robot_competition.common.session import Session\n"
            "from robot_competition.common.lifecycle import ShutdownGuard\n"
            "with Session('eval', 1), ShutdownGuard(1):\n"
            "    time.sleep(60)\n"
        )
        environment = dict(os.environ, PYTHONPATH=str(PACKAGE / "python"))
        child = subprocess.Popen([sys.executable, "-c", code], env=environment,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            deadline = time.monotonic() + 5
            while active() is None and time.monotonic() < deadline:
                time.sleep(.02)
            self.assertEqual(active()["pid"], child.pid)
            # Reap concurrently so /proc does not retain the terminated child as a zombie.
            reaper = threading.Thread(target=child.wait)
            reaper.start()
            with contextlib.redirect_stdout(io.StringIO()):
                stop()
            reaper.join(timeout=5)
            self.assertFalse(reaper.is_alive())
            self.assertIsNone(active())
            with Session("action", 2):
                self.assertEqual(active()["pid"], os.getpid())
        finally:
            if child.poll() is None:
                child.kill()
                child.wait()

    def test_cleanup_reaps_children_without_killing_unrelated_process(self):
        unrelated = subprocess.Popen(["sleep", "60"], start_new_session=True)
        try:
            with tempfile.TemporaryDirectory() as directory:
                pidfile = Path(directory) / "child"
                command = "import subprocess,time,pathlib; p=subprocess.Popen(['sleep','60'],start_new_session=True); pathlib.Path(%r).write_text(str(p.pid)); time.sleep(60)" % str(pidfile)
                with ShutdownGuard(1, log=lambda _: None) as guard:
                    parent = guard.add(subprocess.Popen([sys.executable, "-c", command], start_new_session=True), process_group=True)
                    deadline = time.monotonic() + 5
                    while not pidfile.exists() and time.monotonic() < deadline:
                        time.sleep(.02)
                    child = int(pidfile.read_text())
                self.assertIsNotNone(parent.poll())
                raw = Path("/proc/{}/stat".format(child))
                self.assertTrue(not raw.exists() or raw.read_text().split(") ")[1].startswith("Z"))
                self.assertIsNone(unrelated.poll())
        finally:
            unrelated.terminate()
            unrelated.wait()


class Host(unittest.TestCase):
    def test_mount_validation_and_argument_forwarding(self):
        spec = importlib.util.spec_from_file_location("host", PACKAGE / "scripts/host.py")
        host = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(host)
        info = {"Mounts": [{"Destination": host.WORKSPACE, "Source": str(host.ROOT)},
                          {"Destination": host.COLLECT, "Source": "/tmp/bags"}],
                "Config": {"Image": host.IMAGE}, "HostConfig": {"NetworkMode": "host"}}
        metadata = host.git_metadata()
        if metadata is not None:
            with self.assertRaisesRegex(ValueError, "Git"):
                host.validate(info)
            info["Mounts"].append({"Destination": str(metadata), "Source": str(metadata), "RW": False})
        self.assertEqual(host.validate(info), Path("/tmp/bags"))
        with self.assertRaisesRegex(ValueError, "已有采集挂载"):
            host.validate(info, Path("/tmp/another"))
        args = parse_args(["task", "1", "--collect", "5", "--real", "--seed", "47"])
        self.assertEqual(host.runtime_args(args), ["task", "1", "--collect", "5", "--real", "--seed", "47"])
        args = parse_args(["task", "1", "--collect", "5", "--real", "--seed", "47", "--headless"])
        self.assertEqual(host.runtime_args(args), ["task", "1", "--collect", "5", "--real", "--seed", "47", "--headless"])


if __name__ == "__main__":
    unittest.main()
