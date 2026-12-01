#!/usr/bin/env python3
"""Live SDK check against an isolated, running Task3 eval (two rounds).
Run with the LeTools Python and ROS environment; argv[1] is a fresh output JSON.
"""
import json
from pathlib import Path
import sys
import time

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, TriggerResponse
from kuavo_msgs.msg import robotHandPosition

latest, received, checks = {}, {}, []
def remember(key, message):
    latest[key] = message
    received[key] = time.monotonic()
def wait_for(condition, timeout=90):
    deadline = time.monotonic() + timeout
    while not condition():
        if rospy.is_shutdown() or time.monotonic() > deadline:
            raise TimeoutError("SDK hand check timed out: " + str(checks))
        time.sleep(.02)

rospy.init_node("task3_real_sdk_check")
rospy.Subscriber("/model_simulator/ready", Bool, lambda m: remember("ready", m))
rospy.Subscriber("/dexhand/state", JointState, lambda m: remember("state", m))
rospy.Subscriber("/dexhand/commanded_position", JointState, lambda m: remember("target", m))
rospy.Subscriber("/control_robot_hand_position", robotHandPosition,
    lambda m: remember("input", m) if m.header.frame_id != "competition_dexhand_target" else None)
init = rospy.Service("/simulator/init", Trigger, lambda _: TriggerResponse(True, "SDK test ready"))
wait_for(lambda: latest.get("ready") and latest["ready"].data)
assert rospy.get_param("/end_effector_type") == "qiangnao"
from kuavo_humanoid_sdk import KuavoSDK, DexterousHand
assert KuavoSDK().Init(), "real SDK initialization failed"
hand = DexterousHand()
start = rospy.ServiceProxy("/simulator/start", Trigger)
reset = rospy.ServiceProxy("/simulator/reset", Trigger)
try:
    for round_index in range(2):
        wait_for(lambda: latest.get("ready") and latest["ready"].data)
        assert start().success
        for u, fingers in ((0, 0), (50, 26), (100, 45), (0, 0)):
            sent = time.monotonic()
            expected = [u, 100, fingers, fingers, fingers, fingers] * 2
            hand.control(target_positions=[u, 100, u, u, u, u] * 2)
            wait_for(lambda: received.get("input", 0) > sent and
                list(latest["input"].left_hand_position) == [u,100,u,u,u,u], 5)
            wait_for(lambda: received.get("target", 0) > sent and
                max(abs(a-b) for a,b in zip(latest["target"].position, expected)) < 2, 5)
            wait_for(lambda: received.get("state", 0) > sent and
                len(latest["state"].position) == 12 and
                max(abs(a-b) for a,b in zip(latest["state"].position, expected)) < 8, 8)
            checks.append(dict(round=round_index+1, command=u, expected=expected,
                actual=list(latest["state"].position)))
            print(json.dumps(checks[-1]), flush=True)
        before_reset = time.monotonic()
        assert reset().success
        if round_index == 0:
            wait_for(lambda: received.get("ready", 0) > before_reset and not latest["ready"].data, 5)
            wait_for(lambda: latest["ready"].data)
finally:
    Path(sys.argv[1]).write_text(json.dumps(checks, indent=2))
    rospy.signal_shutdown("SDK check finished")
