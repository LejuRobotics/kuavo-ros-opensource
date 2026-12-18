#!/usr/bin/env python3
"""Identify joint-side friction from bidirectional constant-speed sweeps and URDF gravity."""
import argparse
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import nnls

JOINTS=['knee_joint','leg_joint','waist_pitch_joint','waist_yaw_joint']+[
    'zarm_'+s+str(i)+'_joint' for s in ('l','r') for i in range(1,8)]


def require_range(v,lo,hi,name):
    if not np.isfinite(v) or not lo<=v<=hi:
        raise ValueError('%s outside [%s,%s]' % (name,lo,hi))


def identify(times,dq,residual,v0=.05,eta=.65,min_speed=.02,max_accel=.12,min_dwell=.2):
    for value,lo,hi,name in [(v0,.03,.08,'v0'),(eta,0,.85,'eta')]:
        require_range(value,lo,hi,name)
    if not np.isfinite([min_speed,max_accel,min_dwell]).all() or min(min_speed,max_accel,min_dwell)<=0:
        raise ValueError('steady-state thresholds must be positive')
    t=np.asarray(times); dq=np.asarray(dq); y=np.asarray(residual)
    if (len(t)<4 or dq.shape!=(len(t),18) or y.shape!=dq.shape or
            not all(np.isfinite(v).all() for v in (t,dq,y)) or np.any(np.diff(t)<=0)):
        raise ValueError('expected finite, strictly time-ordered 18-axis sweep')
    dt=np.diff(t)
    accel=np.diff(dq,axis=0)/dt[:,None]
    steady=(np.max(np.abs(accel),axis=1)<max_accel)[:,None]
    mask=(np.abs(dq)>=min_speed)
    mask[1:] &= steady
    mask[:-1] &= steady
    # Never pool a missing telemetry interval into a dwell.
    gaps=np.where(dt>3*np.median(dt))[0]
    mask[gaps]=False; mask[gaps+1]=False
    results=[]
    for j,name in enumerate(JOINTS):
        idx=np.flatnonzero(mask[:,j])
        runs=np.split(idx,np.flatnonzero(np.diff(idx)!=1)+1)
        keep=[run for run in runs if len(run)>1 and t[run[-1]]-t[run[0]]>=min_dwell]
        if not keep: raise ValueError(name+' lacks steady dwells')
        idx=np.concatenate(keep); v=dq[idx,j]
        X=np.column_stack([np.tanh(v/v0),v])
        if not (np.any(v>0) and np.any(v<0)) or np.linalg.cond(X)>1e4:
            raise ValueError(name+' needs independent speed magnitudes and both directions')
        coef,_=nnls(X,y[idx,j])
        obs=y[idx,j]
        total=np.sum((obs-obs.mean())**2)
        results.append(dict(joint=name,tau_c=float(coef[0]),b=float(coef[1]),samples=len(v),
                            r2=float(1-np.sum((obs-X@coef)**2)/total) if total>0 else None))
    profile={k:[r[k] for r in results] for k in ('tau_c','b')}
    profile.update(v0=[v0]*18,friction_comp_scale=[eta]*18)
    return results,profile


def bag_samples(path,topic,urdf):
    import rosbag
    import pinocchio as pin
    model=pin.buildModelFromUrdf(str(urdf))
    data=model.createData()
    def index(name):
        j=model.getJointId(name)
        if j==model.njoints or model.joints[j].nq!=1:
            raise ValueError('expected scalar URDF joint '+name)
        return model.joints[j].idx_q,model.joints[j].idx_v
    ix=np.array([index(n) for n in JOINTS])
    t=[]; speeds=[]; loads=[]
    with rosbag.Bag(str(path)) as bag:
        for _,msg,_ in bag.read_messages(topics=[topic]):
            full=pin.neutral(model)
            if msg._type=='kuavo_msgs/sensorsData':
                q,v,tau=(np.asarray(getattr(msg.joint_data,k)) for k in ('joint_q','joint_v','joint_torque'))
                if len(q) not in (18,20) or len(v)<18 or len(tau)<18:
                    raise ValueError('expected ordered lower4, left7, right7, optional head2')
                for k in range(len(q)-18):
                    full[index('zhead_%d_joint'%(k+1))[0]]=q[18+k]
                q,v,tau=q[:18],v[:18],tau[:18]
            elif msg._type=='sensor_msgs/JointState':
                if len(set(msg.name))!=len(msg.name): raise ValueError('duplicate joint names')
                selected=[msg.name.index(n) for n in JOINTS]
                q,v,tau=(np.asarray(getattr(msg,k))[selected] for k in ('position','velocity','effort'))
                for i,n in enumerate(msg.name):
                    if n not in JOINTS and model.existJointName(n) and model.joints[model.getJointId(n)].nq==1:
                        full[index(n)[0]]=msg.position[i]
            else:
                raise ValueError('expected sensorsData or JointState with measured effort')
            full[ix[:,0]]=q
            if not np.isfinite(full).all(): raise ValueError('nonfinite joint position')
            gravity=pin.computeGeneralizedGravity(model,data,full)[ix[:,1]]
            t.append(msg.header.stamp.to_sec()); speeds.append(v); loads.append(tau-gravity)
    return t,speeds,loads


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag',type=Path); p.add_argument('--robot-version',type=int,required=True)
    p.add_argument('--assets',type=Path,help='kuavo_assets package (default: rospack)')
    p.add_argument('--topic',default='/sensors_data_raw')
    for name,default in [('v0',.05),('eta',.65),('min-speed',.02),('max-accel',.12),('min-dwell',.2)]:
        p.add_argument('--'+name,type=float,default=default)
    a=p.parse_args()
    if a.assets is None:
        import rospkg
        a.assets=Path(rospkg.RosPack().get_path('kuavo_assets'))
    from tools.full_model_contract import full_model_relative_path
    urdf=a.assets/'models'/full_model_relative_path(str(a.robot_version))
    results,profile=identify(*bag_samples(a.bag,a.topic,urdf),a.v0,a.eta,a.min_speed,a.max_accel,a.min_dwell)
    for row in results: print('# '+str(row))
    print(yaml.safe_dump(profile,default_flow_style=None),end='')


if __name__=='__main__':
    main()
