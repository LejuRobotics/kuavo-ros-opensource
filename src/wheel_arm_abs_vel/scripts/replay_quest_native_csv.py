#!/usr/bin/env python3
"""Inspect Quest native frames or act as a loopback Quest peer replying to the monitor's hi."""
from functools import lru_cache
import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation
from rigid_native_csv import DEVICES, read_frames


def agreement(t, direct, derivative, sample_period, segments):
    if len(t) < 8 or np.std(direct) < 1e-10 or np.std(derivative) < 1e-10:
        return {'status':'NOT_TESTED','samples':len(t)}
    slope, _ = np.polyfit(direct,derivative,1)
    corr = float(np.corrcoef(direct,derivative)[0,1])
    # Positive lag means the finite-difference estimate follows the reported velocity.
    scores = []
    for lag in np.linspace(-3*sample_period,3*sample_period,61):
        xs, ys = [], []
        for segment in np.split(np.arange(len(t)),np.flatnonzero(np.diff(segments)!=0)+1):
            shifted = t[segment]-lag
            inside = (shifted>=t[segment[0]]) & (shifted<=t[segment[-1]])
            xs.extend(np.interp(shifted[inside],t[segment],direct[segment]))
            ys.extend(derivative[segment][inside])
        if len(xs)>=8 and np.std(xs)>1e-10 and np.std(ys)>1e-10:
            scores.append((float(np.corrcoef(xs,ys)[0,1]),lag))
    run=max(np.split(np.arange(len(t)),np.flatnonzero(np.diff(segments)!=0)+1), key=len)
    phase=None
    if t[run[-1]]-t[run[0]]>=2.:
        grid=np.arange(t[run[0]],t[run[-1]],sample_period)
        x=np.interp(grid,t[run],direct[run])
        y=np.interp(grid,t[run],derivative[run])
        options=dict(fs=1/sample_period,nperseg=min(len(x)//2,round(4/sample_period)))
        f,xx=signal.welch(x,**options)
        _,yy=signal.welch(y,**options)
        _,xy=signal.csd(x,y,**options)
        band=np.flatnonzero((f>=.5)&(f<=10))
        if len(band):
            j=band[np.argmax(xx[band])]
            if xx[j]>0 and yy[j]>0:
                phase=dict(hz=float(f[j]),deg=float(np.angle(xy[j],deg=True)),
                           coherence=float(abs(xy[j])**2/(xx[j]*yy[j])))
    return dict(samples=len(t),correlation=corr,slope=float(slope),dominant_phase=phase,
                finite_difference_lag_ms=1000*max(scores)[1] if scores else None)


def report(frames, jump_m=.015):
    t=np.array([f.ns-frames[0].ns for f in frames])*1e-9
    dt=np.diff(t)
    out=dict(frames=len(t),duration_s=float(t[-1]),rate_hz=(len(t)-1)/t[-1],
             interval_p99_ms=float(np.percentile(dt,99)*1000),
             jitter_p99_ms=float(np.percentile(abs(dt-1/np.array([f.rate for f in frames[:-1]])),99)*1000),
             dropped_sequence=int(frames[-1].seq-frames[0].seq+1-len(frames)),devices={},optical_jump_candidates=[])
    for d in DEVICES:
        samples=[f.devices[d] for f in frames]
        data=[]; ids=[]
        for i,(a,b) in enumerate(zip(samples,samples[1:])):
            if not (a.pose and b.pose and a.twist and b.twist and frames[i].epoch==frames[i+1].epoch
                    and frames[i+1].seq==frames[i].seq+1):
                continue
            p=b.p-a.p
            direct=np.r_[(a.v+b.v)*.5,(a.w+b.w)*.5]
            delta=(Rotation.from_quat(b.q)*Rotation.from_quat(a.q).inv()).as_rotvec()
            residual=np.linalg.norm(p-direct[:3]*dt[i])
            if residual>jump_m:
                out['optical_jump_candidates'].append(dict(device=d,from_frame=frames[i].seq,
                    to_frame=frames[i+1].seq,displacement_mm=1000*np.linalg.norm(p),residual_mm=1000*residual))
            ids.append(i)
            data.append(np.r_[(t[i]+t[i+1])*.5,direct,p/dt[i],delta/dt[i]])
        errors=[abs(np.linalg.norm(s.q)-1.) for s in samples if s.pose]
        metrics=dict(valid_poses=len(errors),valid_twists=sum(s.twist for s in samples),
                     max_quaternion_norm_error=max(errors) if errors else None,velocities={})
        rows=np.asarray(data).reshape(-1,13)
        segments=np.cumsum(np.r_[0,np.diff(ids)!=1]) if ids else []
        for j,name in enumerate(('vx','vy','vz','wx','wy','wz')):
            metrics['velocities'][name]=agreement(rows[:,0],rows[:,1+j],rows[:,7+j],np.median(dt),segments)
        out['devices'][d]=metrics
    return out


@lru_cache(maxsize=1)
def event_type():
    import rospkg
    sys.path.insert(0,rospkg.RosPack().get_path('noitom_hi5_hand_udp_python'))
    from protos.hand_pose_pb2 import LejuHandPoseEvent
    return LejuHandPoseEvent


def make_event(frame, seq, pose_ns, speed, engage, pause, stationary=False):
    packet=event_type()()
    rigid=packet.rigid_frame
    rigid.pose_time_domain=packet.POSE_TIME_MONOTONIC_NOW
    rigid.pose_space=packet.CONTROLLER_POSE_GRIP
    rigid.frame_seq,rigid.tracking_epoch,rigid.pose_time_ns=seq,frame.epoch,pose_ns
    rigid.nominal_rate_hz=frame.rate*speed
    for d,channel in zip(DEVICES,(rigid.hmd,rigid.left_controller,rigid.right_controller)):
        s=frame.devices[d]
        channel.pose_valid,channel.velocity_valid=s.pose,s.twist and not stationary
        if s.pose:
            channel.pose.position.x,channel.pose.position.y,channel.pose.position.z=s.p
            q=channel.pose.quaternion
            q.x,q.y,q.z,q.w=s.q
        if channel.velocity_valid:
            for dest,value in ((channel.linear_velocity,s.v),(channel.angular_velocity,s.w)):
                dest.x,dest.y,dest.z=value*speed
    packet.left_joystick.trigger=packet.right_joystick.trigger=float(engage)
    packet.left_joystick.firstButtonPressed=packet.right_joystick.secondButtonPressed=pause
    return packet


def udp(frames, port, speed, preroll, engage_at, chords, hello_timeout):
    first=frames[0]
    extra=round(preroll*first.rate)
    def samples():
        for k in range(extra):
            yield first,first.seq+k,(k-extra)/first.rate,True
        for f in frames:
            yield f,f.seq+extra,(f.ns-first.ns)*1e-9,False
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',port))
        sock.settimeout(hello_timeout)
        payload,peer=sock.recvfrom(256)
        if payload!=b'hi' or peer[0]!='127.0.0.1':
            raise ValueError('expected loopback Quest monitor hi')
        event_type()
        origin=time.monotonic_ns()+round(1e9*(extra/first.rate/speed+.04))
        lateness=[]
        for frame,seq,offset,static in samples():
            deadline=origin+round(1e9*offset/speed)
            trigger=engage_at is not None and engage_at<=offset<engage_at+.08
            pause=any(at<=offset<at+.08 for at in chords)
            event=make_event(frame,seq,deadline,speed,trigger,pause,static)
            delay=(deadline-time.monotonic_ns())*1e-9
            if delay>0: time.sleep(delay)
            event.rigid_frame.send_time_ns=time.monotonic_ns()
            sock.sendto(event.SerializeToString(),peer)
            lateness.append((event.rigid_frame.send_time_ns-deadline)*1e-6)
    return dict(native_frames=len(frames),preroll_frames=extra,wire_sequence_offset=extra,
                replay_origin_monotonic_ns=origin,speed=speed,send_lateness_p50_p99_ms=np.percentile(lateness,[50,99]).tolist())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    p.add_argument('--mode',choices=['udp','report'],required=True)
    p.add_argument('--speed',type=float,default=1.)
    p.add_argument('--port',type=int,default=10019)
    p.add_argument('--preroll',type=float,default=0.,help='static lead-in seconds before native frame 1')
    p.add_argument('--engage-at',type=float,help='seconds relative to first native frame, negative during lead-in')
    p.add_argument('--xb-at',type=float,action='append',default=[],help='pause/resume at recorded time in seconds')
    p.add_argument('--hello-timeout',type=float,default=30.)
    p.add_argument('--jump-m',type=float,default=.015,help='position minus integrated optical velocity threshold (m)')
    p.add_argument('--bag',type=Path,help='join native frames with a recorded full-loop replay')
    p.add_argument('--replay-metadata',type=Path,help='JSON emitted by the corresponding UDP run')
    p.add_argument('--rnea-csv',type=Path,help='offline torque CSV from replay_rigid_rnea on this bag')
    p.add_argument('--event-frame',type=int,default=29,help='central native frame in the three-frame event')
    p.add_argument('--response-ms',type=float,default=100.,help='trailing event response after third frame')
    p.add_argument('--output',type=Path)
    a=p.parse_args()
    if not all(math.isfinite(v) for v in [a.speed,a.preroll,a.jump_m,a.hello_timeout]+a.xb_at+([] if a.engage_at is None else [a.engage_at])) or min(a.speed,a.jump_m,a.hello_timeout)<=0 or a.preroll<0 or not 0<a.port<=65535:
        p.error('invalid rate, threshold, time or port')
    if a.rnea_csv and not a.bag: p.error('--rnea-csv requires a replay bag')
    if bool(a.bag)!=bool(a.replay_metadata) or (a.bag and a.mode!='report'):
        p.error('--bag and --replay-metadata require report mode and each other')
    if not math.isfinite(a.response_ms) or a.response_ms<=0:
        p.error('response window must be positive')
    frames=read_frames(a.csv)
    for at in a.xb_at+([] if a.engage_at is None else [a.engage_at]):
        if not -a.preroll<=at<=(frames[-1].ns-frames[0].ns)*1e-9:
            p.error('button time outside replay')
    out=report(frames,a.jump_m) if a.mode=='report' else udp(frames,a.port,a.speed,a.preroll,a.engage_at,a.xb_at,a.hello_timeout)
    if a.mode=='report':
        by_id={f.seq:f for f in frames}
        window=[a.event_frame-1,a.event_frame,a.event_frame+1]
        if all(s in by_id for s in window):
            out['event_grip_mm']={}
            for start,end in [(window[0],window[1]),(window[1],window[2]),(window[0],window[-1])]:
                f,g=by_id[start],by_id[end]
                out.setdefault('event_right_openxr_delta_mm',{})[f'{start}_to_{end}']=(
                    (1000*(g.devices['right'].p-f.devices['right'].p)).tolist()
                    if f.epoch==g.epoch and f.devices['right'].pose and g.devices['right'].pose else None)
                out['event_grip_mm'][f'{start}_to_{end}']={
                    d:float(1000*np.linalg.norm(g.devices[d].p-f.devices[d].p)) for d in DEVICES
                    if f.epoch==g.epoch and f.devices[d].pose and g.devices[d].pose}
        if a.bag:
            from rigid_replay_metrics import closed_loop
            out['closed_loop']=closed_loop(a.bag,json.loads(a.replay_metadata.read_text()),frames,a.event_frame,a.response_ms,a.rnea_csv)
    result=json.dumps(out,indent=2,allow_nan=False)
    if a.output: a.output.write_text(result+'\n')
    else: print(result)


if __name__=='__main__':
    main()
