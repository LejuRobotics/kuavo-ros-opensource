#!/usr/bin/env python3
"""Task 2 policy uses the same Cartesian and gripper command path as model evaluation."""
import json
import time
import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from kuavo_msgs.msg import robotHandPosition
from robot_competition.tasks.nest_action import NestAction

rospy.init_node("competition_task2_action")
policy=NestAction()
latest=None

def receive(msg):
    global latest
    latest=(json.loads(msg.data),time.monotonic())

sub=rospy.Subscriber("/competition/task2/state",String,receive,queue_size=1)
pub=rospy.Publisher("/competition/task2/right_target",PoseStamped,queue_size=1)
gripper=rospy.Publisher("/control_robot_hand_position",robotHandPosition,queue_size=1)
deadline=time.monotonic()+10
while not rospy.is_shutdown():
    observation=latest
    if observation is None:
        if time.monotonic()>deadline:
            raise RuntimeError("task2 observation timeout")
    else:
        state,received=observation
        if state["done"]:break
        phase=policy.phase
        msg=PoseStamped()
        msg.header.stamp,msg.header.frame_id=rospy.Time.now(),"world"
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=policy.command(state,time.monotonic()-received)
        msg.pose.orientation.w,msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z=policy.quaternion
        pub.publish(msg)
        hand=robotHandPosition()
        hand.left_hand_position=[0]
        hand.right_hand_position=[int(round(policy.opening))]
        gripper.publish(hand)
        if phase!=policy.phase:
            print("task2 t={:.2f} {} -> {} src={} dst={} boxes={} gripper={:.3f}".format(
                state["elapsed"],phase,policy.phase,policy.source,policy.destination,state["boxes"],state["gripper"]),flush=True)
            print("tip={} target={}".format(state["right_tip"],policy.last.tolist()),flush=True)
    if policy.phase == "finished":
        break
    time.sleep(.02)
