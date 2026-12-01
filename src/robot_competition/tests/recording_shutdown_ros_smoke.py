#!/usr/bin/env python3
"""Real ROS recorder failure/retry on an isolated master and an empty output directory."""
from pathlib import Path
import sys
import threading
import time

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
import rospy
import rosbag
from std_msgs.msg import String
from robot_competition.common.collection import Recorder, collect_rounds, read_bag_seeds
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.model_master import ModelMaster

root = Path(sys.argv[1])
root.mkdir(parents=True, exist_ok=False)
finished = threading.Event()
with ModelMaster():
    rospy.init_node("recording_shutdown_validation", disable_signals=True)
    publisher = rospy.Publisher("/shutdown_probe", String, queue_size=100)
    def publish():
        while not finished.wait(.01):
            publisher.publish(String("real ROS recording shutdown test"))
    thread = threading.Thread(target=publish)
    thread.start()
    try:
        with (root / "children.log").open("a") as log:
            def attempt(n):
                with ShutdownGuard(1) as guard:
                    with Recorder(root / "bags", 1, ["/shutdown_probe"], guard, log, 46+n) as recording:
                        command = Path("/proc/{}/cmdline".format(recording.process.pid)).read_bytes()
                        assert command.split(b"\0")[0].endswith(b"/record"), command
                        time.sleep(.3)
                        if n == 1:
                            recording.process.kill()
                            recording.process.wait(timeout=5)
                        return recording.finish(True)
            assert collect_rounds(2, True, attempt) == (3, 2)
        mapping = read_bag_seeds(root / "bags/task1")
        assert mapping == {"task1_001.bag": 48, "task1_002.bag": 49}, mapping
        for name in mapping:
            with rosbag.Bag(str(root / "bags/task1" / name)) as bag:
                assert bag.get_message_count("/shutdown_probe") > 0
        assert list((root / "bags/task1").glob("*.active")), "failed writer evidence was lost"
        print("PASS actual C++ recorder, failed attempt retry, sequential numbering and readable BAGs", flush=True)
    finally:
        finished.set()
        thread.join(2)
