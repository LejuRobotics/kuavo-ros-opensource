#!/usr/bin/env python3
"""Fixture: real CSV sender, UDP monitor, mapper, production 500 Hz solver and a simulated ROS execution owner."""
import math
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rospy
from std_msgs.msg import Float64MultiArray
from kuavo_msgs.msg import sensorsData
from kuavo_msgs.srv import changeArmCtrlMode,changeArmCtrlModeResponse
from wheel_arm_abs_vel.msg import WholeBodyIkReference,VelocityIkShadow,VrRigidTeleopFrame,RigidTeleopAnchor

w=Path(__file__).resolve().parents[1]
rospy.init_node('csv_plant',anonymous=True,disable_signals=True)
ns='/csv_ik/'
for filename in ('fixed_base_18d','rigid_controller_18d'):
    subprocess.run(['rosparam','load',str(w/'config'/(filename+'.yaml')),ns],check=True)
arm=[-.24,.28,-.55,-1.45,.1,-.2,.1,-.24,-.28,.55,-1.45,-.1,.2,-.1]
q=np.array([.12,-.20,.08,0.]+arm);v=np.zeros(18)
rospy.set_param(ns+'robot_version',int(sys.argv[1]))
rospy.set_param('/vr_ik/enable_velocity_ik_takeover',True)
rospy.set_param(ns+'use_controller_startup_arm_pose',False)
rospy.set_param(ns+'preparation_arm_position',arm)
rospy.set_param(ns+'preparation_lower_position',q[:4].tolist())
rospy.set_param('/whole_body_velocity_ik/reference/transport','ros')
sensor=rospy.Publisher('/sensors_data_raw',sensorsData,queue_size=1)
mode=rospy.Publisher('/humanoid_wheel/arm_control_mode_status',Float64MultiArray,queue_size=1,latch=True)
base='/whole_body_velocity_ik/reference'
owner=rospy.Publisher(base+'/execution_owner',WholeBodyIkReference,queue_size=2)
goal=q.copy()
accepted=[];qp=[];frames=[];anchors=[]
def reference(m):
    global goal
    if not m.producer_instance or len(m.q)!=21:return
    if m.valid and m.takeover_active and m.authority_state==m.AUTHORITY_ACTIVE:
        goal=np.array(m.q[3:])
        accepted.append((m.reference_seq,max(abs(x) for x in m.dq)))
    m.owner_feedback_seq=m.header.seq+1
    m.header.stamp=rospy.Time.now();m.generated_monotonic_ns=time.monotonic_ns()
    m.producer_lease_deadline_ns=m.generated_monotonic_ns+100000000
    m.execution_owner_instance='csv-test-owner'
    m.valid=True;m.authority_state=m.AUTHORITY_ACTIVE
    owner.publish(m)
def solve(m):
    if m.solve_time_us>0 and m.solver_valid:qp.append(m.primary_qp_return_code)
subs=[rospy.Subscriber(base,WholeBodyIkReference,reference,queue_size=5,tcp_nodelay=True),
      rospy.Subscriber('/velocity_ik_shadow/reference',VelocityIkShadow,solve),
      rospy.Subscriber('/wheel_arm/vr_rigid_frame',VrRigidTeleopFrame,lambda f:frames.append(f.frame_seq)),
      rospy.Subscriber('/wheel_arm/rigid_anchor',RigidTeleopAnchor,lambda a:anchors.append(a.generated_monotonic_ns),queue_size=1)]
def grant(req):
    mode.publish(Float64MultiArray(data=[req.control_mode,req.control_mode,0.]))
    return changeArmCtrlModeResponse(result=True)
services=[rospy.Service(name,changeArmCtrlMode,grant) for name in ('/change_arm_ctrl_mode','/wheel_arm_change_arm_ctrl_mode')]
def tick():
    global q,v
    next_q=q+(-math.expm1(-.004/.015))*(goal-q);v=(next_q-q)/.004;q=next_q
    m=sensorsData();m.header.stamp=rospy.Time.now()
    m.joint_data.joint_q=q.tolist();m.joint_data.joint_v=v.tolist()
    sensor.publish(m);time.sleep(.004)
processes=[]
def run(args):
    child=subprocess.Popen(args)
    processes.append(child)
    return child
try:
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',0));port=str(sock.getsockname()[1])
    mode.publish(Float64MultiArray(data=[1.,1.,0.]))
    run(['rosrun','wheel_arm_abs_vel','pinocchio_velocity_ik_node','__name:=csv_ik'])
    run(['rosrun','wheel_arm_abs_vel','rigid_controller_mapper_node'])
    deadline=time.monotonic()+10
    while not anchors and time.monotonic()<deadline:tick()
    assert anchors,'missing live IK FK'
    sender=run([sys.executable,str(w/'scripts/replay_quest_native_csv.py'),str(w/'test/fixtures/rigid_quest_native.csv'),
                '--mode','udp','--port',port,'--preroll','2.0','--engage-at','-1.4'])
    run(['rosrun','wheel_arm_abs_vel','quest_rigid_monitor_node','_peer_ip:=127.0.0.1','_port:='+port])
    deadline=time.monotonic()+12
    while sender.poll() is None and time.monotonic()<deadline:tick()
    for _ in range(10):tick()
    assert sender.poll()==0 and max(frames)==312 and len(frames)>=300,(sender.poll(),len(frames))
    assert len(accepted)>60 and max(v for _,v in accepted)>.005,(len(accepted),accepted[-3:])
    assert qp and set(qp)=={0},set(qp)
finally:
    for proc in processes:
        if proc.poll() is None:proc.terminate()
    for proc in processes:
        try:proc.wait(timeout=4)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
    rospy.signal_shutdown('finished')
