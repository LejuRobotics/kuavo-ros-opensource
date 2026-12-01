#!/usr/bin/env python3
"""Real task1 evaluation protocol: ready handover, no eval deadline, reset and external policy.
Run with an unused ROS_MASTER_URI port and sourced competition devel environment.
"""
import json
import math
import tempfile
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard


def wait_for(predicate, seconds, message):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.05)
    raise AssertionError(message)


output = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="task1-smoke-"))

if os.environ.get("COMPETITION_TEST_DISPLAY"):
    os.environ["DISPLAY"] = os.environ["COMPETITION_TEST_DISPLAY"]

with ModelMaster(), ShutdownGuard(1) as guard:
    import rospy
    from std_msgs.msg import String, Bool
    from std_srvs.srv import Trigger
    from sensor_msgs.msg import CompressedImage, JointState
    from kuavo_msgs.msg import robotHandPosition
    rospy.init_node("task1_integration_probe", disable_signals=True)
    states, successes, images, accepted, hand_accepted = [], [], {}, [], []
    rospy.Subscriber('/competition/hand_target', robotHandPosition, lambda m: hand_accepted.append(m), queue_size=10)
    rospy.Subscriber("/competition/arm_target", JointState, lambda m: accepted.append(m), queue_size=10)
    rospy.Subscriber("/competition/task1/state", String,
                     lambda m: states.append(json.loads(m.data)), queue_size=1)
    rospy.Subscriber("/simulator/success", Bool, lambda m: successes.append(m.data))
    for topic in ("/cam_h/color/image_raw/compressed", "/cam_l/color/image_raw/compressed", "/cam_r/color/image_raw/compressed"):
        rospy.Subscriber(topic, CompressedImage, lambda m, t=topic: images.update({t: m}), queue_size=1)
    process = guard.add(subprocess.Popen(
        [sys.executable, "-c", "from pathlib import Path; from robot_competition.common import runner; "
         + "runner.OUTPUTS=Path(" + repr(str(output)) + "); import runpy; runpy.run_path("
         + repr(str(PACKAGE / "scripts/competition_entry.py")) + ", run_name='__main__')",
         "task", "1", "--eval", "--seed", "1"] + ([] if os.environ.get("COMPETITION_TEST_DISPLAY") else ["--headless"]),
        start_new_session=True), process_group=True)
    rospy.wait_for_service("/simulator/start", timeout=300)
    rospy.wait_for_service("/simulator/reset", timeout=5)
    start, reset = rospy.ServiceProxy("/simulator/start", Trigger), rospy.ServiceProxy("/simulator/reset", Trigger)
    wait_for(lambda: states and len(images) == 3, 10, "missing initial observations")
    initial = list(states[-1]["arm"])
    pub = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=1)
    time.sleep(.3)
    wait_for(lambda: pub.get_num_connections() > 0, 3, "arm subscriber missing")
    accepted_before = len(accepted)
    desired = list(initial)
    desired[7] += .03
    for _ in range(10):
        pub.publish(JointState(position=[math.degrees(q) for q in desired]))
        time.sleep(.05)
    assert not any(states[-1]["spawned"]), states[-1]
    wait_for(lambda: len(accepted) > accepted_before, 3, "ready handover blocked pre-start arm command")
    wait_for(lambda: abs(states[-1]["arm"][7]-initial[7]) > .01, 5, "pre-start arm did not move")
    import cv2
    import numpy as np
    assert all(m.format == "rgb8; jpeg compressed bgr8" and
               cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR).shape == (480, 640, 3)
               for m in images.values())
    assert start().success
    wait_for(lambda: states[-1]["elapsed"] >= 60, 65, "eval stopped advancing after 45 seconds")
    assert not states[-1]["done"] and states[-1]["reason"] == "running", states[-1]
    assert states[-1]["total"] == 0
    assert process.poll() is None
    assert all((rospy.Time.now() - m.header.stamp).to_sec() < 1 for m in images.values())
    # Commands must still pass the task gate after the former deadline.
    before = list(states[-1]["arm"])
    desired = list(before)
    desired[7] += .03
    received_before = len(accepted)
    pub.publish(JointState(position=[math.degrees(q) for q in desired]))
    wait_for(lambda: len(accepted) > received_before, 3, "arm command blocked after 45s")
    wait_for(lambda: abs(states[-1]["arm"][7] - before[7]) > .01, 5,
             "arm did not move after 45s")
    hand = rospy.Publisher("/control_robot_hand_position", robotHandPosition, queue_size=1)
    wait_for(lambda: hand.get_num_connections() > 0, 3, "hand subscriber missing")
    hand.publish(robotHandPosition(left_hand_position=[100] * 6, right_hand_position=[100] * 6))
    wait_for(lambda: hand_accepted, 3, "gripper command blocked after 45s")
    hand.unregister()
    print("PASS eval beyond 60s: no timeout, cameras active, arm moved and gripper command accepted", flush=True)
    assert reset().success
    # Deliberately start during reset, before readiness; exercise the protocol race.
    assert start().success
    wait_for(lambda: states[-1]["seed"] == 2, 10, "reset did not replace scene")
    assert states[-1]["total"] == 0
    policy = guard.add(subprocess.Popen(
        [sys.executable, str(PACKAGE / "scripts/task1_action.py")], start_new_session=True), process_group=True)
    wait_for(lambda: states[-1]["seed"] == 2 and states[-1]["done"], 46, "external policy did not finish")
    assert states[-1]["total"] == 100 and states[-1]["success"], states[-1]
    wait_for(lambda: True in successes, 2, "success notification missing")
    print("PASS reset/early start/external ROS policy: 100 points at {:.2f}s".format(states[-1]["elapsed"]), flush=True)
    process.send_signal(signal.SIGINT)
    process.wait(timeout=15)
