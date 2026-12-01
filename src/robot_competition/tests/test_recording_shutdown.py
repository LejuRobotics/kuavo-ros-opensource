"""Writer lifetime, diagnostic retention and bounded recording retries."""
import errno
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import MagicMock, Mock, patch

from robot_competition.common.collection import Recorder, collect_rounds, check_recording_storage
from robot_competition.common.errors import BagRecordingError


class RecordingShutdown(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.diagnostics = self.root / "diagnostics"
        patched = patch("robot_competition.common.collection.RECORDING_DIAGNOSTICS", self.diagnostics)
        patched.start()
        self.addCleanup(patched.stop)

    def recorder(self, seed=47):
        return Recorder(self.root / "bags", 1, ["/test"], None, None, seed)

    def process(self, recorder, code):
        recorder.process = Mock(pid=123, returncode=code)
        recorder.process.poll.return_value = code
        recorder.process.wait.return_value = code
        return recorder.process

    def test_waits_for_actual_writer_to_close_and_rename(self):
        recorder = self.recorder()
        writer = """
import os, pathlib, signal, sys, time
target = pathlib.Path(sys.argv[1])
active = pathlib.Path(str(target) + '.active')
stopping = False
def stop(*_):
    global stopping
    stopping = True
signal.signal(signal.SIGINT, stop)
active.write_bytes(b'bag data')
print('ready', flush=True)
while not stopping:
    time.sleep(.01)
time.sleep(.4)
os.rename(str(active), str(target))
"""
        recorder.process = subprocess.Popen(
            [sys.executable, "-c", writer, str(recorder.temporary)], stdout=subprocess.PIPE,
            text=True, start_new_session=True)
        self.addCleanup(recorder.process.stdout.close)
        try:
            self.assertEqual(recorder.process.stdout.readline().strip(), "ready")
            bag = MagicMock()
            def open_bag(path, *_):
                self.assertEqual(recorder.process.poll(), 0)
                self.assertFalse(Path(str(recorder.temporary) + ".active").exists())
                self.assertEqual(Path(path).read_bytes(), b"bag data")
                return bag
            bag.__enter__.return_value.get_message_count.return_value = 1
            fake_rosbag = Mock(Bag=open_bag)
            began = time.monotonic()
            with patch.dict(sys.modules, {"rosbag": fake_rosbag}):
                self.assertTrue(recorder.finish(True))
            self.assertGreaterEqual(time.monotonic() - began, .35)
            recorder.__exit__()
            self.assertEqual(recorder.final.name, "task1_001.bag")
        finally:
            if recorder.process.poll() is None:
                recorder.process.kill()
            recorder.process.wait(timeout=5)

    def test_failed_close_retains_active_file_exit_code_and_log(self):
        recorder = self.recorder()
        process = self.process(recorder, 7)
        # finish.check() sees a running writer, wait() then exposes its failure.
        process.poll.side_effect = [None, None, 7]
        active = Path(str(recorder.temporary) + ".active")
        active.write_bytes(b"incomplete")
        with (self.root / "session.log").open("a") as log:
            log.write("writer: close failed\n")
            recorder.log = log
            with self.assertRaises(BagRecordingError) as raised:
                recorder.finish(True)
            recorder.__exit__(BagRecordingError, raised.exception, None)
        self.assertTrue(active.exists())
        diagnostic = json.loads(recorder.diagnostic.read_text())
        self.assertEqual(diagnostic["recorder_exit_code"], 7)
        self.assertEqual(diagnostic["seed"], 47)
        self.assertIn("close failed", diagnostic["log_tail"])
        self.assertFalse(list(recorder.directory.glob("task1_*.bag")))

    def test_missing_empty_or_active_bag_cannot_enter_audit(self):
        for case in ("missing", "empty", "active"):
            with self.subTest(case=case):
                recorder = self.recorder()
                self.process(recorder, 0).poll.return_value = None
                if case != "missing":
                    recorder.temporary.write_bytes(b"" if case == "empty" else b"data")
                if case == "active":
                    Path(str(recorder.temporary) + ".active").write_bytes(b"data")
                recorder.task_started_ns = 1
                with patch("robot_competition.common.collection.subprocess.Popen") as audit:
                    with self.assertRaises(BagRecordingError):
                        recorder.finish(True)
                    audit.assert_not_called()

    def test_close_timeout_reaps_writer_and_refuses_bag(self):
        recorder = self.recorder()
        process = self.process(recorder, -9)
        process.poll.return_value = None
        process.wait.side_effect = [subprocess.TimeoutExpired("record", 30), -9]
        with self.assertRaisesRegex(BagRecordingError, "30 秒"):
            recorder.finish(True)
        process.kill.assert_called_once()
        self.assertEqual(process.wait.call_args.kwargs, {"timeout": 5})

    def test_real_retries_failed_recording_without_consuming_success_count(self):
        calls = []
        def attempt(n):
            calls.append(n)
            if n == 1:
                raise BagRecordingError("missing bag", self.root, 47)
            return True
        self.assertEqual(collect_rounds(2, True, attempt), (3, 2))
        self.assertEqual(calls, [1, 2, 3])

    def test_attempt_mode_and_three_consecutive_failures(self):
        def failed(n):
            raise BagRecordingError("writer failed", self.root, 46+n)
        self.assertEqual(collect_rounds(1, False, failed), (1, 0))
        calls = []
        def attempt(n):
            calls.append(n)
            return failed(n)
        with self.assertRaisesRegex(RuntimeError, "连续 3 次"):
            collect_rounds(200, True, attempt)
        self.assertEqual(calls, [1, 2, 3])

    def test_recovered_recording_resets_consecutive_failure_count(self):
        def attempt(n):
            if n in (1, 2, 4, 5):
                raise BagRecordingError("writer failed", self.root, 46+n)
            return True
        self.assertEqual(collect_rounds(2, True, attempt), (6, 2))

    def test_interrupt_is_not_converted_to_retry_when_close_times_out(self):
        recorder = self.recorder()
        self.process(recorder, -9)
        failure = BagRecordingError("close timeout", recorder.directory, recorder.seed)
        with patch.object(recorder, "_stop_writer", side_effect=failure):
            self.assertFalse(recorder.__exit__(KeyboardInterrupt, KeyboardInterrupt(), None))
        self.assertTrue(recorder.diagnostic.exists())

    def test_storage_fault_stops_before_retry(self):
        for error in (PermissionError(errno.EACCES, "read only"),
                      OSError(errno.ENOSPC, "disk full"), OSError(errno.EIO, "I/O error")):
            calls = []
            def attempt(n):
                calls.append(n)
                raise BagRecordingError("writer failed", self.root, 47)
            with self.subTest(error=error), patch(
                    "robot_competition.common.collection.check_recording_storage", side_effect=error):
                with self.assertRaises(OSError):
                    collect_rounds(200, True, attempt)
            self.assertEqual(calls, [1])

    def test_storage_probe_checks_space_write_sync_rename_read_and_cleans_up(self):
        check_recording_storage(self.root)
        self.assertFalse(list(self.root.iterdir()))
        with patch("robot_competition.common.collection.shutil.disk_usage",
                   return_value=Mock(free=1024)):
            with self.assertRaises(OSError) as raised:
                check_recording_storage(self.root)
            self.assertEqual(raised.exception.errno, errno.ENOSPC)
        with patch("robot_competition.common.collection.os.fsync",
                   side_effect=OSError(errno.EIO, "I/O error")):
            with self.assertRaises(OSError):
                check_recording_storage(self.root)
        self.assertFalse(list(self.root.iterdir()))

    def test_unexpected_auditor_error_still_stops_and_keeps_evidence(self):
        recorder = self.recorder()
        process = self.process(recorder, 0)
        process.poll.side_effect = [None, None, 0]
        recorder.temporary.write_bytes(b"bag")
        recorder.task_started_ns = 1
        recorder.guard = Mock()
        audit = Mock(returncode=1)
        audit.communicate.return_value = (b"unexpected auditor crash", None)
        recorder.guard.add.return_value = audit
        with patch("robot_competition.common.collection.subprocess.Popen", return_value=audit):
            with self.assertRaisesRegex(RuntimeError, "检查进程异常") as raised:
                recorder.finish(True)
        recorder.__exit__(RuntimeError, raised.exception, None)
        self.assertTrue(recorder.temporary.exists())
        self.assertTrue(recorder.diagnostic.exists())


if __name__ == "__main__":
    unittest.main()
