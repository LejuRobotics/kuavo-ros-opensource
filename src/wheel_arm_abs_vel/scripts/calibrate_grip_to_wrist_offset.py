#!/usr/bin/env python3
"""Fit a stationary virtual wrist to a segment of grip poses (metres, robot axes)."""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from rigid_native_csv import BASIS, read_frames


def fit(positions, rotations, max_condition=100.):
    p=np.asarray(positions)
    r=np.asarray(rotations)
    if len(p)<4 or p.shape!=(len(r),3) or r.shape!=(len(p),3,3) or not np.isfinite(p).all() or not np.isfinite(r).all():
        raise ValueError('at least four finite grip poses required')
    # Eliminate the unknown constant pivot by centering. Rank of this design
    # detects both insufficient rotation and rotation about only one axis.
    design=(r-r.mean(axis=0)).reshape(-1,3)
    offset,_,rank,singular=np.linalg.lstsq(design,-(p-p.mean(axis=0)).ravel(),rcond=None)
    if rank!=3 or singular[0]/singular[-1]>max_condition or singular[-1]/math.sqrt(len(p))<.05:
        raise ValueError('insufficient multi-axis rotation excitation; singular values '+str(singular))
    def residual(x):
        radii=np.linalg.norm(x-x.mean(axis=0),axis=1)
        return float(np.max(radii)),float(np.sqrt(np.mean(radii**2)))
    radius,raw=residual(p)
    _,corrected=residual(p+np.einsum('nij,j->ni',r,offset))
    return dict(samples=len(p),grip_radius_m=radius,grip_rms_m=raw,offset=offset.tolist(),
                virtual_wrist_rms_m=corrected,condition_number=float(singular[0]/singular[-1]),
                passed=corrected<.005)


def observations(path, source, start, end, sides):
    data={s:([],[]) for s in sides}
    if source=='csv':
        frames=read_frames(path)
        epoch=None
        for frame in frames:
            if not start <= (frame.ns-frames[0].ns)*1e-9 <= end: continue
            if epoch not in (None,frame.epoch): raise ValueError('calibration crosses tracking epochs')
            epoch=frame.epoch
            for d in sides:
                s=frame.devices[d]
                if s.pose:
                    data[d][0].append(BASIS@s.p)
                    data[d][1].append(BASIS@Rotation.from_quat(s.q).as_matrix()@BASIS.T)
    else:
        import rosbag
        with rosbag.Bag(str(path)) as bag:
            t0=bag.get_start_time()
            epoch=None
            for _,f,t in bag.read_messages(topics=['/wheel_arm/vr_rigid_frame']):
                if not start<=t.to_sec()-t0<=end: continue
                if f.header.frame_id!='vr_tracking_robot_axes' or epoch not in (None,f.tracking_epoch):
                    raise ValueError('mixed tracking frames or tracking epochs')
                epoch=f.tracking_epoch
                for d in sides:
                    i=('left','right').index(d)
                    if not f.pose_valid[i]: continue
                    p=f.pose[i].position; q=f.pose[i].orientation
                    quat=np.array([q.x,q.y,q.z,q.w])
                    if not np.isfinite(quat).all() or abs(quat@quat-1.)>=1e-4:
                        raise ValueError('invalid bag quaternion')
                    data[d][0].append([p.x,p.y,p.z])
                    data[d][1].append(Rotation.from_quat(quat).as_matrix())
    return data


def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument('--bag',type=Path); group.add_argument('--csv',type=Path)
    p.add_argument('--side',choices=['left','right','both'],default='both')
    p.add_argument('--start',type=float,default=0.,help='seconds from recording start')
    p.add_argument('--end',type=float)
    p.add_argument('--max-condition',type=float,default=100.)
    a=p.parse_args()
    if not math.isfinite(a.start) or a.start<0 or a.end is not None and (not math.isfinite(a.end) or a.end<=a.start) or not math.isfinite(a.max_condition) or a.max_condition<1: p.error('invalid interval or condition limit')
    sides=['left','right'] if a.side=='both' else [a.side]
    data=observations(a.csv or a.bag,'csv' if a.csv else 'bag',a.start,math.inf if a.end is None else a.end,sides)
    blocks={}
    success=True
    for d,(pos,rot) in data.items():
        metrics=fit(pos,rot,a.max_condition)
        blocks[d+'_controller_to_wrist_offset']=metrics.pop('offset')
        success &= metrics['passed']
        print('# '+d+' '+str(metrics))
    print(yaml.safe_dump(blocks,default_flow_style=None),end='')
    return 0 if success else 1


if __name__=='__main__':
    raise SystemExit(main())
