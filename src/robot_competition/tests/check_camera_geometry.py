#!/usr/bin/env python3
"""Compare recorded URDF TF against independent MuJoCo camera kinematics."""
import json
import math
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
import numpy as np
import mujoco
import rospy
import rosbag
import tf2_ros
from geometry_msgs.msg import Vector3, Quaternion
from robot_competition.tasks.conveyor import JOINT_NAMES
bag_path = Path(sys.argv[1])
meta = json.loads(bag_path.with_suffix('.json').read_text())
root = Path(__file__).resolve().parents[3]
m = mujoco.MjModel.from_xml_path(str(root / meta['run']['diagnostics'] / 'scene.xml'))
d = mujoco.MjData(m)
d.qpos[2] = 2.
qids = [m.joint(n).qposadr[0] for n in JOINT_NAMES]
base = m.body('base_link').id
states, images, joint_tf_stamps = {}, {}, set()
with rosbag.Bag(str(bag_path)) as bag:
    buffer = tf2_ros.Buffer(cache_time=rospy.Duration.from_sec(bag.get_end_time()-bag.get_start_time()+2), debug=False)
    for topic, msg, _ in bag.read_messages(topics=['/joint_states','/tf','/tf_static',
              '/cam_h/color/camera_info','/cam_l/color/camera_info','/cam_r/color/camera_info']):
        if topic == '/joint_states':
            assert msg.name == JOINT_NAMES
            states[msg.header.stamp.to_nsec()] = msg.position
        elif topic in ('/tf','/tf_static'):
            for transform in msg.transforms:
                if transform.child_frame_id == 'zarm_r1_link':
                    stamp = transform.header.stamp.to_nsec()
                    if meta['task_start_ros_ns'] <= stamp <= meta['task_end_ros_ns']:
                        joint_tf_stamps.add(stamp)
                p, q = transform.transform.translation, transform.transform.rotation
                transform.transform.translation = Vector3(p.x, p.y, p.z)
                transform.transform.rotation = Quaternion(q.x, q.y, q.z, q.w)
                (buffer.set_transform_static if topic == '/tf_static' else buffer.set_transform)(transform, 'bag')
        elif meta['task_start_ros_ns'] <= msg.header.stamp.to_nsec() <= meta['task_end_ros_ns']:
            images.setdefault(msg.header.stamp.to_nsec(), []).append(msg.header.frame_id)
assert joint_tf_stamps and joint_tf_stamps.issubset(states), 'joint TF must retain actual feedback stamps'
errors = []
for stamp, frames in images.items():
    d.qpos[qids] = states[stamp]
    mujoco.mj_forward(m, d)
    base_rotation = d.xmat[base].reshape(3, 3)
    for frame in frames:
        cam = m.camera(frame[:-len('_optical')]).id
        position = base_rotation.T @ (d.cam_xpos[cam] - d.xpos[base])
        rotation = base_rotation.T @ d.cam_xmat[cam].reshape(3, 3) @ np.diag([1.,-1.,-1.])
        tf = buffer.lookup_transform('base_link', frame, rospy.Time(stamp//10**9, stamp%10**9)).transform
        p, q = tf.translation, tf.rotation
        ros_rotation = np.zeros(9)
        mujoco.mju_quat2Mat(ros_rotation, np.array([q.w, q.x, q.y, q.z]))
        error = dict(stamp_ns=stamp, frame=frame, position_error_xyz=(position-[p.x,p.y,p.z]).tolist(), position_m=float(np.linalg.norm(position-[p.x,p.y,p.z])),
                     angle_deg=math.degrees(math.acos(np.clip((np.trace(rotation.T@ros_rotation.reshape(3,3))-1)/2,-1,1))))
        errors.append(error)
report = dict(samples=len(errors), joint_tf_samples=len(joint_tf_stamps), actual_feedback_stamps=True, position_m_max=max(e['position_m'] for e in errors),
              angle_deg_max=max(e['angle_deg'] for e in errors))
bag_path.with_name(bag_path.stem+'-camera-geometry.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report), flush=True)
print('largest', json.dumps(sorted(errors,key=lambda x:x['position_m'],reverse=True)[:12]), flush=True)
for frame in set(e['frame'] for e in errors):
 values = [e['position_m'] for e in errors if e['frame']==frame]
 print(frame, 'position p50 p95 p99 max',np.percentile(values,[50,95,99,100]),flush=True)
assert report['position_m_max'] <= .002, report
assert report['angle_deg_max'] <= .2, report
