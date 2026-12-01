#!/usr/bin/env python3
"""Both hands use a single open/close request. Routes come only from the scanner."""
import json
import time

import mujoco
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from kuavo_msgs.msg import robotHandPosition
from std_msgs.msg import String
from robot_competition.tasks.parcels import BODY_WRIST, BODY_ANGLES, HAND_POINTS, BODY_OPEN, BODY_CLOSED, can_retry_grasp
from robot_competition.tasks.conveyor import HOME_ROTATIONS as PALM_DOWN
from scipy.spatial.transform import Rotation, Slerp
from robot_competition.tasks.parcels import HOME, HOME_ROTATIONS, SCAN, BINS, BIN_Y, RIM, TABLE, HALF, LIMIT, MAX_GRASP_TILT_DEG, OBSERVATION, OBSERVATION_ROTATIONS

rospy.init_node("competition_parcel_sort")
latest = None


def observe(msg):
    global latest
    latest = json.loads(msg.data)


sub = rospy.Subscriber("/competition/task3/state", String, observe, queue_size=1)
pub = {side: rospy.Publisher("/competition/task3/"+name+"_target",PoseStamped,queue_size=1)
       for side,name in (("l","left"),("r","right"))}
hand = rospy.Publisher("/competition/task3/hand_target",robotHandPosition,queue_size=1)
targets = {s: p.copy() for s,p in HOME.items()}
closure = {"l":[0,100,0,0,0,0],"r":[0,100,0,0,0,0]}
rotations = dict(HOME_ROTATIONS)
rate = rospy.Rate(50)
gripping_side = None
palm_limit = MAX_GRASP_TILT_DEG
active_side = None


def smooth(u):
    return min(1.,max(0.,u*u*u*(10+u*(-15+6*u))))


def tick():
    if rospy.is_shutdown() or latest and latest["done"]:
        raise SystemExit
    if any(value>25. for value in latest["wrist_bend_deg"].values()):
        raise RuntimeError("腕部实际弯曲超过25度："+str(latest["wrist_bend_deg"]))
    if gripping_side and latest["palm_tilt_deg"][gripping_side] > palm_limit:
        raise RuntimeError("正手姿态超限：{} 手掌心偏离向下方向 {:.1f} 度".format(
            gripping_side, latest["palm_tilt_deg"][gripping_side]))
    controlled = [active_side] if active_side else []
    stamp = rospy.Time.now()
    for s in controlled:
        p=targets[s]
        m = PoseStamped()
        m.header.stamp,m.header.frame_id=stamp,"world"
        m.pose.position.x,m.pose.position.y,m.pose.position.z=p
        q=np.zeros(4)
        mujoco.mju_mat2Quat(q,rotations[s].flatten())
        m.pose.orientation.w,m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z=q
        pub[s].publish(m)
    cmd=robotHandPosition()
    cmd.header.stamp=stamp
    cmd.left_hand_position,cmd.right_hand_position=closure["l"],closure["r"]
    hand.publish(cmd)
    rate.sleep()


def wait(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        tick()


def move(side, point, duration, rotation=None, arc=0., stop=None):
    start=targets[side].copy()
    orientation=(Slerp([0,1],Rotation.from_matrix([rotations[side],rotation])) if rotation is not None else None)
    if np.linalg.norm(point-start)<.004 and (rotation is None or np.linalg.norm(rotation-rotations[side])<.02):
        return
    began=time.monotonic()
    while True:
        u=min(1., (time.monotonic()-began)/duration)
        if orientation is not None:
            rotations[side]=orientation(smooth(u)).as_matrix()
        targets[side]=start+(point-start)*(smooth(u))
        targets[side][2]+=arc*np.sin(np.pi*u)**2
        tick()
        if u==1. or (stop is not None and stop()):break


def center(i):
    return np.asarray(latest["boxes"][i])


def grasp_frame(side, i):
    start=center(i)
    object_rot=np.asarray(latest["orientations"][i])
    # Follow the measured short axis while keeping the wrist on the robot side.
    # Derive the cross-bag direction from its long axis. The short axis
    # can point vertically when a bag rests on its side and has no stable yaw.
    axis=np.array([object_rot[1,0],-object_rot[0,0]])
    if axis[0]<0:axis=-axis
    basis=Rotation.from_euler("z",np.arctan2(axis[1],axis[0])).as_matrix()
    rot=basis@Rotation.from_euler("ZYX",BODY_ANGLES[side]).as_matrix()@PALM_DOWN[side]
    wrist=start+basis@np.asarray(BODY_WRIST[side])
    grasp=wrist+rot@HAND_POINTS[side]
    grasp[2]-=.005  # Put both hands' opposing pads on the bag body, below its rounded top.
    return start, rot, grasp


def fixture_point(name, local):
    f=latest["fixtures"][name]
    return np.asarray(f["position"])+np.asarray(f["rotation"])@local


def lowest_point(i):
    return center(i)[2]-np.abs(np.asarray(latest["orientations"][i])[2])@HALF


def bin_clearance():
    heights=[]
    for name in ("floor_red","floor_green"):
        f=latest["fixtures"][name]
        up=np.asarray(f["rotation"])[2]
        heights.append(f["position"][2]+up[2]*(RIM-(TABLE+.0045))
                       +np.abs(up[:2])@np.asarray(f["half"][:2]))
    return max(heights)+.025


def inside_destination(i, destination):
    name=min(("floor_red","floor_green"),key=lambda name:
             np.linalg.norm(np.asarray(latest["fixtures"][name]["position"])[:2]-destination[:2]))
    f=latest["fixtures"][name]
    frame=np.asarray(f["rotation"])
    local=frame.T@(center(i)-np.asarray(f["position"]))
    extent=np.abs(frame.T@np.asarray(latest["orientations"][i]))@HALF
    return bool(np.min(np.asarray(f["half"][:2])-np.abs(local[:2])-extent[:2])>=.015)


def transfer(side,i,destination,remaining):
    destination_source=destination
    destination=np.asarray(destination() if callable(destination) else destination)
    global gripping_side, active_side, palm_limit
    active_side=side
    palm_limit=MAX_GRASP_TILT_DEG
    print("动作阶段", side, "开始取件", i, round(latest["elapsed"],3), flush=True)
    start,rot,grasp=grasp_frame(side,i)
    opened,closed=(np.asarray(preset[side]) for preset in (BODY_OPEN,BODY_CLOSED))
    closure[side]=opened.tolist()
    def fingers(a,b,seconds,lift=0.):
        initial=targets[side].copy()
        began=time.monotonic()
        while True:
            u=min(1.,(time.monotonic()-began)/seconds)
            closure[side]=np.rint(a+(b-a)*(smooth(u))).astype(int).tolist()
            if lift:
                targets[side][2]=initial[2]+lift*smooth(u)
            tick()
            if u==1.:break
    for attempt in range(2):
        # Align the pinch centre above the bag before a vertical descent.
        # A diagonal final approach sweeps the lowered thumb across the bag.
        approach_rot=rot
        # Descend with the open thumb outside the bag envelope, then close
        # sideways at grasp height. Never sweep the thumb down through its top.
        nominal=Rotation.from_euler("ZYX",BODY_ANGLES[side]).as_matrix()@PALM_DOWN[side]
        outside=rot@nominal.T@np.array([-.020,0.,0.])
        approach=grasp+outside+[0,0,.040 if side=="r" else .06]
        turn=np.linalg.norm(rotations[side]-approach_rot)>1.2
        move(side,approach,.35 if attempt else .90 if turn else .70,approach_rot,arc=.065 if side=="r" else .04)
        settle=time.monotonic()+.45
        while np.linalg.norm(approach-np.asarray(latest["tips"][side]))>.012 and time.monotonic()<settle:
            tick()
        if side=="r":
            settle=time.monotonic()+1.2
            while time.monotonic()<settle:
                linear,angular=latest["parcel_speed"][i]
                if latest["scanner_parcel"]==i and linear<.012 and angular<.12:
                    break
                tick()
            start,rot,grasp=grasp_frame(side,i)
            approach_rot=rot
            outside=rot@nominal.T@np.array([-.020,0.,0.])
            aligned=grasp+outside+[0,0,.040]
            if np.linalg.norm(aligned-targets[side])>.004:
                move(side,aligned,.35,approach_rot)
            approach=aligned
        # Finish the approach before the final coordinated grasp motion.
        settle=time.monotonic()+1.0
        approach_angle=np.deg2rad(18. if side=="r" else 6.)
        while time.monotonic()<settle:
            position_error=np.linalg.norm(approach-np.asarray(latest["tips"][side]))
            angle_error=Rotation.from_matrix(approach_rot@np.asarray(latest["tip_rotations"][side]).T).magnitude()
            if position_error<.012 and angle_error<approach_angle:break
            tick()
        print("接近误差",side,round(position_error,4),round(np.rad2deg(angle_error),1),flush=True)
        if position_error>.03 or angle_error>np.deg2rad(20. if side=="r" else 12.):
            raise RuntimeError("抓取上方姿态未到位，停止下降")
        print("动作阶段", side, "垂直下降", i, round(latest["elapsed"],3), flush=True)
        gripping_side=side
        # Transient approach lag is not a calibration offset. Adding it can push
        # an otherwise reachable grasp beyond a wrist limit.
        command=grasp+outside
        move(side,command,.45 if side=="r" else .65,rot)
        settle=time.monotonic()+1.80
        # Use the same accepted error for settling and the safety check below;
        # waiting for a tighter threshold wastes the deadline at wrist limits.
        tolerance=.020
        while np.linalg.norm(command-np.asarray(latest["tips"][side]))>tolerance and time.monotonic()<settle:
            tick()
        if np.linalg.norm(command-np.asarray(latest["tips"][side]))>tolerance:
            # An approach contact may move a free parcel. Withdraw before
            # observing it again; never close against a stale geometric target.
            move(side,approach,.45)
            wait(.25)
            if attempt or not can_retry_grasp(side,center(i),latest["orientations"][i],
                    latest["parcel_speed"][i],latest["scoring_elapsed"],remaining,
                    latest["scanner_parcel"]==i,latest["fixtures"]["scanner"]):
                raise RuntimeError("抓取位置未到位且不满足安全重定位条件，停止闭手")
            print("接近后重新定位",side,i,flush=True)
            start,rot,grasp=grasp_frame(side,i)
            continue
        # Retain the geometric grasp target while fingers close. Freezing an
        # approaching arm at its transient measured pose leaves a shallow grip.
        print("正手握袋身",side,i,"目标/实测",np.round(grasp,3),np.round(latest["tips"][side],3),
              "掌心偏角",round(latest["palm_tilt_deg"][side],1),
              "物体角度",np.round(Rotation.from_matrix(np.asarray(latest["orientations"][i])).as_euler("XYZ",degrees=True),1),flush=True)
        print("动作阶段", side, "闭合夹持", i, round(latest["elapsed"],3), flush=True)
        # Complete the short lateral alignment at fixed height before pinching;
        # closing early would trap a shallow contact and prevent the arm settling.
        move(side,grasp,.35,rot)
        settle=time.monotonic()+.35
        while np.linalg.norm(grasp-np.asarray(latest["tips"][side]))>.016 and time.monotonic()<settle:
            tick()
        fingers(opened,closed,.60)
        targets[side]=np.asarray(latest["tips"][side]).copy()
        command=targets[side].copy()
        clearance=bin_clearance() if side=="r" else None
        lift=max(.08,clearance+np.abs(np.asarray(latest["orientations"][i])[2])@HALF-center(i)[2]+.035) if side=="r" else .08
        move(side,command+[0,0,lift],.60 if side=="r" else .65)
        settle=time.monotonic()+.80
        stable_since=None
        grip_anchor=None
        while time.monotonic()<settle:
            frame=np.asarray(latest["tip_rotations"][side]).T
            relative=frame@(center(i)-np.asarray(latest["tips"][side]))
            attitude=frame@np.asarray(latest["orientations"][i])
            if (center(i)[2]>=start[2]+.035 and latest["body_grip"][i][side]
                    and (clearance is None or lowest_point(i)>=clearance)):
                # Validate the bag against the holding hand, not against world
                # rest: a secure grasp can continue smoothly through a lift.
                steady=(grip_anchor is not None and np.linalg.norm(relative-grip_anchor[0])<.002
                        and Rotation.from_matrix(attitude@grip_anchor[1].T).magnitude()<np.deg2rad(3.))
                if not steady:
                    grip_anchor=(relative,attitude)
                    stable_since=time.monotonic()
                if time.monotonic()-stable_since>.12:break
            else:
                stable_since=None
                grip_anchor=None
            tick()
        print("试提",side,"位移",np.round(center(i)-start,3),"接触",latest["finger_contacts"][i],flush=True)
        if stable_since is not None and time.monotonic()-stable_since>.12:
            break
        fingers(np.asarray(closure[side]),opened,.20)
        move(side,approach,.45)
        if attempt or not can_retry_grasp(side,center(i),latest["orientations"][i],
                latest["parcel_speed"][i],latest["scoring_elapsed"],remaining,latest["scanner_parcel"]==i,latest["fixtures"]["scanner"]):
            raise RuntimeError("袋身未夹稳，位置或剩余时间不允许重试：{} 手，包裹 {}".format(side,i))
        print("重新定位并重试抓取",side,i,"剩余时间",round(LIMIT-latest["scoring_elapsed"],2),flush=True)
        start,rot,grasp=grasp_frame(side,i)
    # A straight wrist can travel with an inclined forearm. The 45° grasp
    # approach rule is not a world-horizontal carrying constraint.
    palm_limit=60.
    if callable(destination_source): destination=np.asarray(destination_source())
    above=destination+np.array([0.,0.,0. if side=="r" else .085])
    # Keep a reachable carrying attitude, independent of slip-induced bag yaw.
    # Rotating the wrist to straighten a tilted bag can trap the loaded arm at
    # a joint limit. The scanner accepts any in-plane parcel orientation.
    measured_rotation=np.asarray(latest["tip_rotations"][side])
    carry_rotation=(Rotation.from_euler("XYZ",[-35.,-15.,5.],degrees=True).as_matrix()@rot
                    if side=="l" else measured_rotation)
    delta=carry_rotation@measured_rotation.T
    if side=="r":
        above[2]=max(above[2],bin_clearance()+np.abs(np.asarray(latest["orientations"][i])[2])@HALF+.020)
    carry=delta@(np.asarray(latest["tips"][side])-center(i))
    # Start at the attained loaded pose, then carry in one continuous arc.
    # The shoulder and elbow follow the path while wrist flexion stays bounded.
    targets[side]=np.asarray(latest["tips"][side]).copy()
    rotations[side]=measured_rotation
    move(side,above+carry,2.15 if side=="r" else 2.0,
         carry_rotation,arc=.025)
    if side=="l":
        # Finish the measured transport before correcting placement. Integrating
        # position corrections while the arm still follows the arc causes swing.
        settle=time.monotonic()+.6
        while time.monotonic()<settle:
            if (np.linalg.norm(targets[side]-np.asarray(latest["tips"][side]))<.020
                    and latest["parcel_speed"][i][0]<.06):break
            tick()
    if side=="r":
        settle=time.monotonic()+2.0
        while (np.linalg.norm(targets[side]-np.asarray(latest["tips"][side]))>.025
               and latest["body_grip"][i][side] and time.monotonic()<settle
               and not (inside_destination(i,destination) and latest["parcel_speed"][i][0]<.04)):
            tick()
    if not latest["body_grip"][i][side]:
        raise RuntimeError("离开支撑面后失去袋身夹持")
    def log_pose(stage):
        print(stage,side,round(latest["elapsed"],2),"袋/指尖/指尖目标",np.round(center(i),3),np.round(latest["tips"][side],3),np.round(targets[side],3),"持有",latest["body_grip"][i][side],flush=True)
    log_pose("搬运到目标上方")
    # Correct the loaded arm against the measured parcel, including its shift
    # in the fingers. Stop integrating when actual contact has been lost.
    def align(goal, seconds):
        began=time.monotonic()
        while time.monotonic()-began<seconds:
            error=goal-center(i)
            if np.max(np.abs(error))<(.015 if side=="l" else .009):break
            if not any(s==side for s,d in latest["finger_contacts"][i]):break
            measured_tip=np.asarray(latest["tips"][side])
            desired=goal+measured_tip-center(i)
            desired+=np.clip(targets[side]-measured_tip,-.010,.010)
            targets[side]+=np.clip(desired-targets[side],-.008,.008)
            wait(.06)
    if callable(destination_source):
        destination=np.asarray(destination_source())
        above=destination+np.array([0.,0.,0. if side=="r" else .085])
        if side=="r":
            above[2]=max(above[2],bin_clearance()+np.abs(np.asarray(latest["orientations"][i])[2])@HALF+.020)
    if side=="l" or not inside_destination(i,destination):
        align(above,.35)
    if side=="l":
        # Lower the actual bag envelope onto the scanner, and stop at contact.
        # Do not drag a tilted bag down to a flat-bag centre height.
        surface=fixture_point("scanner",[0,0,latest["fixtures"]["scanner"]["half"][2]])
        extent=np.abs(np.asarray(latest["orientations"][i])[2])@HALF
        destination[2]=surface[2]+extent-.002
        move(side,destination+np.asarray(latest["tips"][side])-center(i),.65,
             stop=lambda: latest["scanner_parcel"]==i)
        settle=time.monotonic()+.25
        while latest["parcel_speed"][i][0]>.04 and time.monotonic()<settle:
            tick()
    else:
        # Lower onto the live compartment floor/stack instead of dropping from
        # clearance height. A high release can bounce a scored bag back out.
        name=min(("floor_red","floor_green"),key=lambda name:
                 np.linalg.norm(np.asarray(latest["fixtures"][name]["position"])[:2]-destination[:2]))
        f=latest["fixtures"][name]
        surface=fixture_point(name,[0,0,f["half"][2]])[2]
        rotation=np.asarray(f["rotation"])
        for j in range(3):
            local=rotation.T@(center(j)-np.asarray(f["position"]))
            if j!=i and latest["events"][j][3] and np.all(np.abs(local[:2])<np.asarray(f["half"][:2])):
                surface=max(surface,center(j)[2]+np.abs(np.asarray(latest["orientations"][j])[2])@HALF)
        destination[2]=max(bin_clearance(),surface+np.abs(np.asarray(latest["orientations"][i])[2])@HALF+.003)
        move(side,destination+np.asarray(latest["tips"][side])-center(i),.55)
        settle=time.monotonic()+.35
        while latest["parcel_speed"][i][0]>.03 and time.monotonic()<settle:
            tick()
    log_pose("放下")
    # Release the bag and withdraw above the work surface.
    channels=latest["hand_position"]
    feedback=np.asarray(channels[:6] if side=="l" else channels[6:])
    fingers(feedback,np.array([0.,opened[1],0.,0.,0.,0.]),.35)
    settle=time.monotonic()+.55
    # Incidental contact with a resting bag need not disappear before retreat.
    # Wait until the opposed-finger clamp is actually released.
    while latest["body_grip"][i][side] and time.monotonic()<settle:
        tick()
    log_pose("松手")
    if side=="l":
        # Confirm real placement before withdrawing, not just a remembered lamp.
        # Clear the lowered thumb before rotating back toward the table.
        move(side,np.asarray(latest["tips"][side])+[-.035,0,.045],.40)
        settle=time.monotonic()+1.2
        while time.monotonic()<settle:
            linear,angular=latest["parcel_speed"][i]
            if (latest["scanner_parcel"]==i and linear<.035 and angular<.3
                    and not any(s==side for s,_ in latest["finger_contacts"][i])):break
            tick()
        else:
            raise RuntimeError("扫描台上的包裹尚未放稳，不能交接")
    targets[side]=np.asarray(latest["tips"][side]).copy()
    gripping_side=None
    # Strict handover: the other arm cannot begin until this actual empty hand
    # has returned to its separate camera observation pose.
    print("动作阶段", side, "返回观察位", i, round(latest["elapsed"],3), flush=True)
    move(side, OBSERVATION[side], .80, OBSERVATION_ROTATIONS[side], arc=.12 if side=="l" else .04)
    settle=time.monotonic()+1.8
    while time.monotonic()<settle:
        if latest["at_observation"][side]:
            print("动作阶段", side, "观察位到位", i, round(latest["elapsed"],3), flush=True)
            break
        tick()
    else:
        raise RuntimeError(side+" 手未到观察位，不允许另一只手开始取件")
    active_side=None



while latest is None or not any(t.get_num_connections() for t in pub.values()):
    rate.sleep()
# Keep the idle right hand in its natural home pose until it is needed.
# Clear the robot-side slot first: the lowered thumb then approaches through
# empty space rather than the neighbouring parcel. This uses actual geometry.
order_ids=sorted(range(3),key=lambda j: center(j)[0])
for order,i in enumerate(order_ids):
    transfer("l",i,lambda: fixture_point("scanner",[-.010,-.020,latest["fixtures"]["scanner"]["half"][2]+.026]),5-2*order)
    settle=time.monotonic()+.8
    while latest["scanner_parcel"]!=i and time.monotonic()<settle:
        tick()
    if latest["scanner_parcel"]!=i or latest["signal"] not in BINS:
        raise RuntimeError("包裹未在扫描台上触发指示灯: "+str(latest["boxes"][i]))
    color=latest["signal"]
    # Stack inside the reachable central part of the selected compartment.
    # Height above the rim is allowed; actual physical support is required to score.
    transfer("r",i,lambda: fixture_point("floor_"+color,
        [-.010,.060,RIM-(TABLE+.0045)+.090]),4-2*order)
    settle=time.monotonic()+.8
    while not latest["events"][i][4] and time.monotonic()<settle:
        tick()
    if not latest["events"][i][4]:
        raise RuntimeError("包裹未进入扫描结果对应的收纳格，实际位置 "+str(center(i)))

# Keep the standard controller alive until the simulator confirms the final
# settled return (or the unchanged task deadline expires).
while True:
    tick()
