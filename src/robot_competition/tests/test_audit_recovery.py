"""Reject incomplete bags without consuming saved numbers or stopping --real."""
import contextlib
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

import rospy
import rosbag
from sensor_msgs.msg import JointState
from rospy.impl.tcpros_pubsub import QueuedConnection
from robot_competition.common.collection import Recorder, collect_rounds, read_bag_seeds
from robot_competition.common.errors import BagAuditError
from robot_competition.common.recording_data import audit_bag


def write_bag(path, gap=False):
    with rosbag.Bag(str(path), "w") as bag:
        for i, stamp in enumerate((10., 10.2, 10.4, 10.6, 10.8)):
            msg = JointState()
            msg.header.stamp = rospy.Time.from_sec(stamp)
            msg.header.seq = i + (2 if gap and i >= 2 else 0)
            msg.name = ["joint"+str(n) for n in range(30)]
            msg.position = msg.velocity = msg.effort = [0.]*30
            bag.write("/joint_states", msg, msg.header.stamp)


class AuditRecovery(unittest.TestCase):
    def recorder(self, root, seed):
        guard = Mock()
        guard.add.side_effect = lambda process, **kwargs: process
        r = Recorder(root, 1, ["/joint_states"], guard, None, seed)
        r.process = Mock()
        r.process.poll.return_value = None
        r.process.wait.return_value = 0
        r.task_started_ns, r.task_ended_ns = int(10.2e9), int(10.8e9)
        return r

    def test_real_replaces_rejection_and_keeps_diagnostics(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            def attempt(n):
                recorder = self.recorder(root/"bags", 217+n)
                write_bag(recorder.temporary, gap=n == 1)
                try:
                    with patch("robot_competition.common.collection.time.sleep"):
                        return recorder.finish(True, dict(diagnostics=str(root/"diagnostics"/str(n)),
                                                           result=dict(total=100)))
                finally:
                    recorder.process.poll.return_value = 0
                    recorder.__exit__(None, None, None)
            attempted, saved = collect_rounds(2, True, attempt)
            self.assertEqual((attempted, saved), (3, 2))
            task = root/"bags/task1"
            self.assertEqual(read_bag_seeds(task), {"task1_001.bag":219, "task1_002.bag":220})
            self.assertEqual(len(list(task.glob("*.bag"))), 2)
            self.assertFalse(list(task.glob("*.partial*")))
            failure = json.loads(next((root/"diagnostics/1").glob("*audit-rejected.json")).read_text())
            self.assertEqual(failure["seed"], 218)
            self.assertEqual(failure["task_result"]["total"], 100)
            details = failure["details"]["topics"]["/joint_states"]
            self.assertEqual(details["sequence_gaps"], 2)
            event = details["gap_examples"][0]
            self.assertEqual((event["previous_seq"], event["next_seq"], event["missing"]), (1, 4, 2))
            self.assertEqual(event["phase"], "task_or_boundary")

    def test_attempt_mode_counts_rejected_attempt(self):
        attempts = []
        self.assertEqual(collect_rounds(2, False, lambda n: attempts.append(n) or n != 1), (2, 1))
        self.assertEqual(attempts, [1, 2])

    def test_unknown_auditor_or_io_failures_still_stop(self):
        for code, output in ((1,b"disk read error"), (-9,b""), (2,b"not json"),
                             (2,b'{"status":"unexpected"}')):
            with self.subTest(code=code, output=output), tempfile.TemporaryDirectory() as directory:
                r = self.recorder(Path(directory), 218)
                write_bag(r.temporary)
                child = Mock(returncode=code)
                child.communicate.return_value = (output, None)
                try:
                    with patch("robot_competition.common.collection.subprocess.Popen", return_value=child), \
                         patch("robot_competition.common.collection.time.sleep"):
                        with self.assertRaises((RuntimeError, ValueError)):
                            r.finish(True)
                    self.assertFalse(list(r.directory.glob("task1_*.bag")))
                finally:
                    r.process.poll.return_value = 0
                    r.__exit__(None,None,None)

    def test_diagnostic_write_failure_is_not_silently_retried(self):
        with tempfile.TemporaryDirectory() as directory:
            r = self.recorder(Path(directory), 218)
            write_bag(r.temporary, gap=True)
            try:
                with patch("robot_competition.common.collection.atomic_write", side_effect=OSError("disk full")), \
                     patch("robot_competition.common.collection.time.sleep"):
                    with self.assertRaisesRegex(OSError, "disk full"):
                        r.finish(True)
            finally:
                r.process.poll.return_value = 0
                r.__exit__(None,None,None)

    def test_ros_queue_buffers_short_stall_without_rewriting_samples(self):
        for size, expected in ((10,[0]+list(range(21,31))), (100,list(range(31)))):
            with self.subTest(queue_size=size):
                entered, release, delivered = threading.Event(), threading.Event(), threading.Event()
                transport = Mock()
                transport.done = False
                received = []
                def write(data):
                    if data == 0:
                        entered.set()
                        release.wait(2)
                    received.append(data)
                    if data == 30:
                        delivered.set()
                transport.write_data.side_effect = write
                queue = QueuedConnection(transport, size)
                try:
                    queue.write_data(0)
                    self.assertTrue(entered.wait(1))
                    for data in range(1,31):
                        queue.write_data(data)
                    release.set()
                    self.assertTrue(delivered.wait(1))
                    self.assertEqual(received, expected)
                finally:
                    transport.done = True
                    release.set()
                    queue._closed_connection_callback(transport)
                    queue._thread.join(2)
                    self.assertFalse(queue._thread.is_alive())


if __name__ == "__main__":
    unittest.main()
