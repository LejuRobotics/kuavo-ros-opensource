#!/usr/bin/env python3
"""Run against an isolated ROBOT_VERSION=55 MuJoCo instance started with
roslaunch humanoid_controllers load_kuavo_mujoco_sim.launch is_rl_start:=true
"""

import argparse
import json
import math
import time

import rospy
from kuavo_msgs.msg import JoySticks, sensorsData
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String


def main(first):
    rospy.init_node("test_amp_teleop_sim")
    state = {}

    def observe(key, topic, msg_type, extract):
        def callback(msg):
            state[key] = extract(msg)
        rospy.Subscriber(topic, msg_type, callback, queue_size=1)

    observe("base", "/ground_truth/state", Odometry, lambda m: m.pose.pose.position)
    observe("elbow", "/sensors_data_raw", sensorsData, lambda m: m.joint_data.joint_q[16])
    observe("family", "/humanoid_controller/amp_family/status", String, lambda m: json.loads(m.data))
    observe("arm", "/arm_controller/mode", Float64, lambda m: m.data)
    observe("desired", "/humanoid/mpc/arm_control_mode", Float64MultiArray, lambda m: m.data[1])
    joy = rospy.Publisher("/quest_joystick_data", JoySticks, queue_size=1)
    arm = rospy.Publisher("/kuavo_arm_traj", JointState, queue_size=1)
    pose = JointState(name=["joint_%d" % i for i in range(14)],
                      position=[5, 3, 0, -48, 0, 0, 0, 5, -3, 0, -48, 0, 0, 0])
    xa = JoySticks(left_first_button_pressed=True, right_first_button_pressed=True)
    inputs = {"stick": JoySticks(left_y=0.85), "B": JoySticks(right_second_button_pressed=True)}

    def send(duration, buttons=None, follow=False, check=None):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            assert not rospy.is_shutdown()
            joy.publish(buttons or JoySticks())
            if follow:
                pose.header.stamp = rospy.Time.now()
                arm.publish(pose)
            if check:
                check()
            time.sleep(0.025)

    def member():
        return state["family"]["active_member"]

    def stationary():
        base = state["base"]
        assert math.hypot(base.x - start.x, base.y - start.y) < 0.10
        family = state["family"]
        assert family["active_member"] == "amp_controller", family["active_member"]
        return family

    def protected():
        family = stationary()
        assert family["external_control"]
        assert not family["walking_allowed"]
        assert not family["walking_intent"]

    def no_replay():
        family = stationary()
        assert not family["walking_intent"]
        if family["command_fresh"]:
            # Normalized forward, lateral and yaw commands must all be zero.
            assert family["command_ratio"] == [0.0, 0.0, 0.0], family["command_ratio"]

    def held():
        protected()
        assert state["arm"] == 2, "Unexpected arm reset"
        assert abs(state["elbow"] - math.radians(-48)) < 0.12, state["elbow"]

    # Require live simulator feedback before sending any input.
    rospy.wait_for_message("/ground_truth/state", Odometry, timeout=30)
    time.sleep(1)
    assert state["family"]["family_active"] and member() == "amp_wild_controller"
    try:
        send(0.5)
        send(0.25, xa)
        send(2)
        assert state["desired"] == 2
        send(2, follow=True)
        start = state["base"]
        for key in (first, "B" if first == "stick" else "stick"):
            print("Testing", key, flush=True)
            send(2, inputs[key], follow=True, check=held)
            send(0.25, follow=True, check=held)

        if first == "B":
            # X+B freezes the arms but does not end the teleoperation session.
            send(0.25, JoySticks(left_first_button_pressed=True, right_second_button_pressed=True))
            send(1, inputs["stick"], check=protected)
            assert state["desired"] == 0

        reset = time.monotonic()
        send(0.25, xa)
        assert state["desired"] == 1
        send(0.3, inputs["B"], check=protected)
        if first == "stick":
            # Center before expiry so an in-flight stick message isn't a new request.
            send(2.8 - (time.monotonic() - reset), inputs["stick"], check=protected)
            send(3 - (time.monotonic() - reset), check=protected)
            send(1.5, check=no_replay)
            assert not state["family"]["external_control"]
        else:
            # Hold the stick across expiry.
            send(3 - (time.monotonic() - reset), inputs["stick"], check=protected)
        assert state["arm"] == 1
        send(4, inputs["stick"])
        dx = state["base"].x - start.x
        print("Forward displacement %.3f m, member %s" % (dx, member()))
        assert member() == "amp_wild_controller" and state["family"]["walking_allowed"]
        assert dx > 0.35 and state["base"].z > 0.55
    finally:
        send(0.2)
        send(0.3, JoySticks(right_first_button_pressed=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--first", choices=["stick", "B"], default="stick")
    main(parser.parse_args().first)
