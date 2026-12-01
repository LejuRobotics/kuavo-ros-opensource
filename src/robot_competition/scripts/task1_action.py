#!/usr/bin/env python3
"""Publish the standard policy through the same ROS command path as evaluation."""
import json
import time
import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from robot_competition.tasks.push_action import PushAction

rospy.init_node("competition_task1_action")
policy = PushAction()
latest = None

def receive(msg):
    global latest
    latest = (json.loads(msg.data), time.monotonic())

sub = rospy.Subscriber("/competition/task1/state", String, receive, queue_size=1)
pub = rospy.Publisher("/competition/task1/right_target", PoseStamped, queue_size=1)
deadline = time.monotonic() + 10
while not rospy.is_shutdown():
    observation = latest
    if observation is None:
        if time.monotonic() > deadline:
            raise RuntimeError("task1 observation timeout")
    else:
        state, received_at = observation
        if state["done"]:
            break
        phase = policy.phase
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "world"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = policy.command(state, observation_age=min(time.monotonic() - received_at, .05))
        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = policy.quaternion
        pub.publish(msg)
        if policy.phase != phase:
            print("task1 t={:.2f} box={} {} -> {}".format(
                state["elapsed"], policy.box, phase, policy.phase), flush=True)
    time.sleep(.02)
