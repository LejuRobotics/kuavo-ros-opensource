#!/usr/bin/env python3
"""Evaluate V1.2 acceptance windows marked in a ROS bag or a YAML segment manifest."""
import argparse
import bisect
import json
import math
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import rosbag
import yaml
from scipy import signal
from scipy.spatial.transform import Rotation
import rigid_control_state as TeleopTcpTarget
from identify_rnea_friction import JOINTS

TOPICS = dict(target='/wheel_arm/rigid_teleop_target', anchor='/wheel_arm/rigid_anchor',
              frame='/wheel_arm/vr_rigid_frame', ref='/whole_body_velocity_ik/reference/shm_mirror',
              shadow='/velocity_ik_shadow/reference', sensor='/sensors_data_raw',
              torque='/dynamics/applied_torque', limited='/dynamics/torque_limited',
              current='/sensor_data_motor/motor_cur', limits='/wheel_arm/rigid_joint_limits', marker='/rigid_teleop/scenario')
NAMES = ['Stationary takeover','Fixed world hands','Fixed-pivot wrist roll','HMD torso clutch',
         'Wrist frequency response','Creep and reversal','Occlusion and recenter']
ACTIVE, HOLD = TeleopTcpTarget.CONTROL_ACTIVE, TeleopTcpTarget.CONTROL_HOLD


class Missing(Exception):
    """Insufficient recorded evidence for this check."""


def need(condition, reason):
    if not condition: raise Missing(reason)


def xyz(p):
    return np.array([p.x,p.y,p.z])


def rot(p):
    q=p.orientation
    v=np.array([q.x,q.y,q.z,q.w])
    if not np.isfinite(v).all() or abs(v@v-1)>1e-4: raise ValueError('invalid recorded orientation')
    return Rotation.from_quat(v)


def angle(a,b):
    return (rot(a)*rot(b).inv()).magnitude()


def rms(a):
    return float(np.sqrt(np.mean(np.square(a))))


def summarize(v):
    a=np.asarray(v)
    if not np.isfinite(a).all(): raise ValueError('nonfinite metric')
    return dict(p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),peak=float(np.max(a)))


def status(items):
    if any(v['status']=='FAIL' for v in items): return 'FAIL'
    if not items or any(v['status']=='NOT_TESTED' for v in items): return 'NOT_TESTED'
    return 'PASS'


class Checks(dict):
    def test(self,name,compute):
        try:
            value,passed=compute()
            self[name]={'status':'PASS' if passed else 'FAIL','value':value}
        except Missing as exc:
            self[name]={'status':'NOT_TESTED','reason':str(exc)}


class Recording:
    def __init__(self,path,topics):
        self.series=defaultdict(list)
        reverse={v:k for k,v in topics.items()}
        with rosbag.Bag(str(path)) as bag:
            self.start=bag.get_start_time() if bag.get_message_count() else 0.
            self.end=bag.get_end_time()-self.start if bag.get_message_count() else 0.
            for topic,msg,t in bag.read_messages(topics=list(reverse)):
                key=reverse[topic]
                if key=='shadow':
                    msg=SimpleNamespace(**{f:getattr(msg,f) for f in ('solve_time_us','primary_qp_return_code',
                        'joint_pressure','reach_pressure','workspace_projection_applied_to_primary','operational_boundary_brake') if hasattr(msg,f)})
                self.series[key].append((t.to_sec()-self.start,msg))
        self.times={k:[t for t,_ in vals] for k,vals in self.series.items()}
        self.feedback={a.generated_monotonic_ns:a for _,a in self.series['anchor']}
        self.targets=defaultdict(list)
        for _,m in self.series['target']:
            if m.frame_seq:
                self.targets[m.session_id,m.frame_seq].append(m)
        self.frames={f.receive_time_ns:f for _,f in self.series['frame']}

    def rows(self,k,w,min_samples=1):
        times=self.times.get(k,[])
        rows=self.series[k][bisect.bisect_left(times,w['start_s']):bisect.bisect_right(times,w['end_s'])]
        need(len(rows)>=min_samples,'missing or insufficient '+k+' samples')
        return rows

    def paired(self,w,arm):
        pairs=[]
        for _,a in self.rows('anchor',w):
            need(hasattr(a,'source_frame_seq') and hasattr(a,'measured_tcp_pose'),'bag predates paired world FK telemetry')
            candidates=self.targets.get((a.session_id,a.source_frame_seq),[])
            target=next((m for m in reversed(candidates) if m.header.stamp<=a.header.stamp),None)
            if target and target.control_state==ACTIVE and a.error_valid[arm]:
                pairs.append((target,a))
        need(len(pairs)>=2,'need ACTIVE target and same-source-frame world FK')
        return pairs


def stationary(r,w,c):
    def takeover():
        rows=r.rows('target',w)
        for _,t in rows:
            if t.control_state!=ACTIVE: continue
            first=next(m for _,m in r.series['target'] if m.session_id==t.session_id)
            need(first.receive_time_ns==t.receive_time_ns and all(t.arm_pose_valid),'first bilateral takeover sample absent')
            need(hasattr(t,'anchor_monotonic_ns'),'takeover feedback identity absent')
            a=r.feedback.get(t.anchor_monotonic_ns)
            need(a is not None,'exact FK anchor for takeover absent')
            p=max(np.linalg.norm(xyz(t.tcp_pose[i].position)-xyz(a.tcp_pose[i].position)) for i in (0,1))
            q=max(angle(t.tcp_pose[i],a.tcp_pose[i]) for i in (0,1))
            return dict(position_m=p,angle_rad=q),p<1e-9 and q<1e-9
        raise Missing('no ACTIVE transition')
    c.test('takeover',takeover)
    def noise():
        rows=r.rows('anchor',w)
        targets=r.rows('target',w)
        need(all(m.control_state==ACTIVE for _,m in targets) and len({m.session_id for _,m in targets})==1,
             'requires one continuous ACTIVE segment')
        need(rows[-1][0]-rows[0][0]>=30 and targets[-1][0]-targets[0][0]>=30,'requires 30 s of stationary ACTIVE data')
        for side in (0,1):
            commanded=np.array([xyz(t.tcp_pose[side].position) for _,t in targets])
            rotations=Rotation.from_quat([rot(t.tcp_pose[side]).as_quat() for _,t in targets])
            need(np.max(np.linalg.norm(commanded-commanded.mean(0),axis=1))<.005 and
                 np.degrees((rotations*rotations.mean().inv()).magnitude()).max()<3.,
                 'stationary command excitation absent')
        need(max(np.diff([t for t,_ in rows]))<=.15 and max(np.diff([t for t,_ in targets]))<=.15,'tracking gap')
        result=[]
        for i in (0,1):
            need(all(a.error_valid[i] for _,a in rows),'missing measured FK')
            need(hasattr(rows[0][1],'measured_tcp_pose'),'measured world FK absent')
            poses=[a.measured_tcp_pose[i] for _,a in rows]
            p=np.array([xyz(v.position) for v in poses])
            q=Rotation.from_quat([rot(v).as_quat() for v in poses])
            result.append(dict(position_rms_m=rms(np.linalg.norm(p-p.mean(0),axis=1)),
                               rotation_rms_deg=rms(np.degrees((q*q.mean().inv()).magnitude()))))
        return result,all(m['position_rms_m']<.0005 and m['rotation_rms_deg']<.15 for m in result)
    c.test('static_noise',noise)
    def limited():
        rows=r.rows('limited',w)
        need(rows[-1][0]-rows[0][0]>=30,'30 s torque telemetry required')
        values=[m.data for _,m in rows]
        return {'samples':len(values),'limited':sum(v!=0 for v in values)},all(v==0 for v in values)
    c.test('torque_limited',limited)
    def acoustic():
        need(isinstance(w.get('no_squeal_observed'),bool),'operator acoustic observation absent')
        return w['no_squeal_observed'],w['no_squeal_observed']
    c.test('acoustic_observation',acoustic)


def world(r,w,c):
    def travel():
        rows=r.rows('anchor',w,2)
        need(hasattr(rows[0][1],'measured_torso_feature'),'measured torso FK absent')
        f=np.array([a.measured_torso_feature for _,a in rows])
        d=f-f[0]
        x,z,p=np.max(abs(d[:,:3]),axis=0)
        yaw=np.degrees(d[:,3])
        return dict(x_m=x,z_m=z,pitch_deg=np.degrees(p),yaw_min_deg=min(yaw),yaw_max_deg=max(yaw)),(
            x>=.15 and z>=.20 and np.degrees(p)>=20 and min(yaw)<=-35 and max(yaw)>=35)
    c.test('measured_torso_travel',travel)
    for i,side in enumerate(('left','right')):
        def error():
            pairs=r.paired(w,i)
            fixed=xyz(pairs[0][0].tcp_pose[i].position)
            maximum=max(np.linalg.norm(xyz(t.tcp_pose[i].position)-fixed) for t,_ in pairs)
            values={}
            for field in ('tcp_pose','measured_tcp_pose'):
                values[field]=summarize([1000*np.linalg.norm(xyz(getattr(a,field)[i].position)-fixed) for _,a in pairs])
            ref,meas=values.values()
            values['target_drift_mm']=maximum*1000
            return values,(maximum<.004 and ref['p50']<1.5 and ref['p95']<4 and meas['p50']<3 and meas['p95']<8)
        c.test(side+'_world_error_mm',error)


def wrist(r,w,c):
    i=('left','right').index(w['arm'])
    def trajectory():
        pairs=r.paired(w,i)
        first,a=pairs[0]
        lever=xyz(a.control_to_tcp_local[i])
        pivot=xyz(first.tcp_pose[i].position)-rot(first.tcp_pose[i]).apply(lever)
        offsets=[]; angles=[]; elbows=[]
        need(hasattr(a,'measured_elbow'),'measured elbow FK absent')
        for t,a in pairs:
            expected=pivot+rot(t.tcp_pose[i]).apply(lever)
            offsets.append(1000*np.linalg.norm(xyz(a.measured_tcp_pose[i].position)-expected))
            angles.append(math.degrees(angle(t.tcp_pose[i],a.measured_tcp_pose[i])))
            elbows.append(xyz(a.measured_elbow[i]))
        e=summarize(offsets); q=summarize(angles)
        elbow=np.max(np.linalg.norm(np.array(elbows)-elbows[0],axis=1))
        return dict(tcp_mm=e,orientation_deg=q,elbow_excursion_m=elbow,lever_m=np.linalg.norm(lever)),(
            w['variant']=='ratio1' or (e['peak']<5 and q['p95']<3))
    c.test('expected_per_frame',trajectory)
    def wrist_excitation():
        pairs=r.paired(w,i)
        times,quat=temporal_input([(t.header.stamp.to_sec(),rot(t.tcp_pose[i]).as_quat()) for t,_ in pairs])
        need(len(times)>20 and times[-1]-times[0]>=2.,'multi-axis 1 Hz wrist motion required')
        rotations=Rotation.from_quat(quat)
        angles=(rotations*rotations[0].inv()).as_rotvec()
        _,directions,axes=np.linalg.svd(angles-angles.mean(0),full_matrices=False)
        projected=(angles-angles.mean(0))@axes.T
        period=np.median(np.diff(times))
        need(period>0 and np.max(np.diff(times))<4*period,'wrist excitation stream gap')
        grid=np.arange(times[0],times[-1],period)
        hz,power=signal.periodogram(np.interp(grid,times,projected[:,0]),fs=1/period)
        peak=float(hz[np.argmax(power[1:])+1])
        span=np.degrees(np.ptp(projected,axis=0))
        need(directions[1]>.10*directions[0] and max(span)>=80 and .75<=peak<=1.25,
             'requires approximately +/-45 degrees, independent axes and 1 Hz motion')
        return dict(span_deg=span.tolist(),frequency_hz=peak),True
    c.test('wrist_excitation',wrist_excitation)
    proximal(r,w,c)


def proximal(r,w,c):
    i=('left','right').index(w['arm'])
    def statistics():
        speeds=np.array([m.joint_data.joint_v[4+7*i:7+7*i] for _,m in r.rows('sensor',w)])
        need(speeds.shape[1]==3,'three measured proximal velocities required')
        return np.max(abs(speeds),axis=0).tolist(),True
    c.test('J1_J2_J3_peak_rad_s',statistics)


def head(r,w,c):
    def run():
        f=[m for _,m in r.rows('frame',w) if m.pose_valid[2]]
        need(len(f)>=2,'valid HMD samples required')
        angles=np.unwrap(np.array([rot(m.pose[2]).as_euler('ZYX')[:2] for m in f]),axis=0)
        delta=np.degrees(angles-angles[0])
        anchors=r.rows('anchor',w,2)
        need(hasattr(anchors[0][1],'measured_torso_feature'),'measured torso FK absent')
        body=np.array([m.measured_torso_feature for _,m in anchors])
        motion=body-body[0]
        targets=[t for _,t in r.rows('target',w)]
        variant=w['variant']
        if variant=='clutch':
            need(all(t.torso_position_hold and t.control_state==ACTIVE for t in targets),'continuous ACTIVE clutch required')
            need(delta[:,1].max()>=34 and delta[:,0].min()<=-29 and delta[:,0].max()>=29,'35 degree pitch and +/-30 degree HMD yaw required')
            d=np.max(abs(motion),axis=0)
            return dict(x_z_pitch_yaw=d.tolist(),hmd_pitch_deg=delta[:,1].max()),(
                max(d[:3])<=w.get('measurement_tolerance',1e-4) and motion[:,3].min()<-.1 and motion[:,3].max()>.1)
        if variant=='release':
            changes=[j for j in range(1,len(targets)) if targets[j-1].torso_position_hold and not targets[j].torso_position_hold]
            need(bool(changes),'missing clutch release')
            jump=max(max(abs(np.subtract(targets[j].torso_target[:3],targets[j-1].torso_target[:3]))) for j in changes)
            return {'position_pitch_jump':jump},jump<1e-9
        need(all(t.control_state==ACTIVE and not t.torso_position_hold for t in targets),'unclutched ACTIVE window required')
        if variant=='deadband':
            excitation=max(abs(delta[:,1]))
            need(2<excitation<8,'within-deadband nod required')
            return dict(hmd_deg=excitation,torso_deg=max(abs(np.degrees(motion[:,2])))),max(abs(motion[:,2]))<math.radians(1)
        need(delta[:,1].max()>=19,'20 degree forward bend required')
        yaw_deg=float(w['heading_deg'])
        start_yaw=math.degrees(body[0,3])
        rolls=[rot_from_quat(a.measured_torso_orientation).as_euler('ZYX')[2] for _,a in r.rows('anchor',w)]
        roll_cross=float(np.max(abs(np.subtract(rolls,rolls[0]))))
        return dict(start_yaw_deg=start_yaw,pitch_rad=motion[:,2].max(),roll_cross_rad=roll_cross),(
            abs(math.remainder(start_yaw-yaw_deg,360))<5 and motion[:,2].max()>math.radians(3) and roll_cross<math.radians(2))
    c.test(w['variant'],run)


def rot_from_quat(q):
    xyzw=np.array([q.x,q.y,q.z,q.w])
    if not np.isfinite(xyzw).all() or abs(xyzw@xyzw-1)>1e-4: raise ValueError('invalid measured torso rotation')
    return Rotation.from_quat(xyzw)


def temporal_input(rows):
    # Repeated FK evaluations can share the same sensor sample; retain one.
    by_time=dict(rows)
    times=np.array(sorted(by_time))
    return times,np.array([by_time[t] for t in times])


def signals_on_grid(series):
    pairs=[temporal_input(s) for s in series]
    need(all(len(t)>8 for t,_ in pairs),'too few samples for lag or spectra')
    dt=max(np.median(np.diff(t)) for t,_ in pairs)
    need(dt>0 and all(max(np.diff(t))<max(.05,4*dt) for t,_ in pairs),'signal gap in frequency window')
    grid=np.arange(max(t[0] for t,_ in pairs),min(t[-1] for t,_ in pairs),dt)
    need(len(grid)>16,'insufficient common time coverage')
    return dt,[np.interp(grid,t,v) for t,v in pairs]


def lag_ms(x,y,dt):
    need(np.std(x)>1e-7 and np.std(y)>1e-7,'no measurable excitation')
    lags=np.arange(min(len(x)//3,int(.22/dt))+1)
    corr=[np.corrcoef(x[:len(x)-k],y[k:])[0,1] for k in lags]
    return float(1000*dt*lags[np.argmax(corr)])


def spectrum(x,y,dt):
    n=int(round(2./dt))
    need(len(x)>=2*n and n>=16,'at least four seconds of linear sweep required')
    # Evaluate at the requested physical frequencies, including exactly 3.91 Hz.
    tap=signal.windows.hann(n,sym=False)
    freq=np.array([1.,2.,3.,3.91,5.])
    basis=np.exp(-2j*np.pi*freq[:,None]*np.arange(n)*dt)*tap
    def amplitudes(v):
        blocks=np.stack([v[k:k+n] for k in range(0,len(v)-n+1,n//2)])
        return (blocks-blocks.mean(axis=1,keepdims=True))@basis.T
    X,Y=amplitudes(x),amplitudes(y)
    px=np.mean(abs(X)**2,axis=0); py=np.mean(abs(Y)**2,axis=0)
    cross=np.mean(X.conj()*Y,axis=0)
    result=[]
    for j,f in enumerate(freq):
        need(px[j]>max(px)*1e-4 and py[j]>0,'missing excitation near %.2f Hz'%f)
        h=cross[j]/px[j]
        result.append(dict(hz=float(f),gain_db=float(20*np.log10(abs(h))),
                           phase_deg=float(np.angle(h,deg=True)),coherence=float(abs(cross[j])**2/(px[j]*py[j]))))
    return {'bode':result,'lag_ms':lag_ms(x,y,dt)}


def raw_world_rotations(r,pairs,i):
    sessions={t.session_id for t,_ in pairs}
    need(len(sessions)==1,'one uninterrupted session required')
    initial=next(t for _,t in r.series['target'] if t.session_id in sessions and t.control_state==ACTIVE)
    need(hasattr(initial,'anchor_monotonic_ns'),'record exact session anchor')
    a=r.feedback.get(initial.anchor_monotonic_ns)
    f0=r.frames.get(initial.receive_time_ns)
    need(a and f0 and all(f0.pose_valid),'raw HMD/grip and FK at takeover required')
    need(f0.header.frame_id=='vr_tracking_robot_axes','expected incoming robot axes')
    heading=rot(f0.pose[2]).as_euler('ZYX')[0]
    align=Rotation.from_euler('z',a.torso_feature[3]-heading)
    mount=rot(f0.pose[i]).inv()*align.inv()*rot(a.tcp_pose[i])
    values=[]
    for t,_ in pairs:
        f=r.frames.get(t.receive_time_ns)
        if f and f.pose_valid[i]:
            values.append((f.header.stamp.to_sec(),align*rot(f.pose[i])*mount))
    need(values,'raw grip stream absent')
    return values


def frequency(r,w,c):
    i=('left','right').index(w['arm'])
    axis='xyz'.index(w['axis'])
    def bode():
        pairs=r.paired(w,i)
        first=pairs[0][0].tcp_pose[i]
        def coord(p): return (rot(p)*rot(first).inv()).as_rotvec()[axis]
        data=[[(stamp,(q*rot(first).inv()).as_rotvec()[axis]) for stamp,q in raw_world_rotations(r,pairs,i)],
              [(a.header.stamp.to_sec(),coord(a.tcp_pose[i])) for _,a in pairs],
              [(a.measured_stamp.to_sec(),coord(a.measured_tcp_pose[i])) for _,a in pairs]]
        dt,(source,ref,meas)=signals_on_grid(data)
        if w['variant']=='large':
            excursion=np.degrees(np.ptp(source))/2
            need(35<=excursion<=61,'35–60 degree large reversal required')
            freq,power=signal.periodogram(source,fs=1/dt)
            peak_hz=float(freq[np.argmax(power[1:])+1])
            need(1.8<=peak_hz<=4.2,'large reversal needs 2–4 Hz excitation')
            err=[math.degrees(angle(t.tcp_pose[i],a.measured_tcp_pose[i])) for t,a in pairs]
            elbows=np.array([xyz(a.measured_elbow[i]) for _,a in pairs])
            return dict(amplitude_deg=excursion,frequency_hz=peak_hz,orientation_error_p95_deg=np.percentile(err,95),
                        elbow_excursion_m=np.max(np.linalg.norm(elbows-elbows[0],axis=1))),True
        stats=[spectrum(x,meas,dt) for x in (source,ref)]
        return dict(zip(('0_to_4','2e_to_4'),stats)),all(v['bode'][3]['coherence']>.90 for v in stats)
    c.test('rotation_response',bode)
    if w['variant']=='linear':
        def amplitude():
            need(w.get('drive_joint') in range(1,8),'specify the driven wrist joint for amplitude planning')
            bounds=[m.data for t,m in r.series['limits'] if t<=w['end_s']]
            need(bounds,'18-axis resolved limits absent')
            amax=bounds[-1][18+4+7*i+w['drive_joint']-1]
            pairs=r.paired(w,i)
            rotations=raw_world_rotations(r,pairs,i)
            first=rotations[0][1]
            t,x=temporal_input([(stamp,(q*first.inv()).as_rotvec()[axis]) for stamp,q in rotations])
            dt=np.median(np.diff(t))
            need(len(x)>25 and 0<dt<.025 and max(np.diff(t))<4*dt,'continuous wrist sweep required')
            grid=np.arange(t[0],t[-1],dt)
            # Offline extrema detection for the stepped/swept input only.
            y=signal.sosfiltfilt(signal.butter(3,12.,fs=1/dt,output='sos'),np.interp(grid,t,x))
            maxima=signal.find_peaks(y,distance=max(1,int(.12/dt)),prominence=math.radians(.5))[0]
            measured=[]
            for a,b in zip(maxima,maxima[1:]):
                f=1/((b-a)*dt)
                excursion=(.5*(y[a]+y[b])-min(y[a:b]))/2
                measured.append((f,excursion))
            rows=[]
            for frequency_hz in (1.,2.,3.,3.91,5.):
                cycles=[(f,v) for f,v in measured if abs(f-frequency_hz)<=.25]
                need(cycles,'no steady input cycle near %.2f Hz'%frequency_hz)
                ratio=max(v*(2*np.pi*f)**2/amax for f,v in cycles)
                rows.append(dict(hz=frequency_hz,cycles=len(cycles),peak_amplitude_deg=np.degrees(max(v for _,v in cycles)),
                                 fraction_of_acceleration=ratio))
            return rows,all(v['fraction_of_acceleration']<=.8 for v in rows)
        c.test('input_amplitude_80pct',amplitude)
    def limits():
        limits_data=[m for t,m in r.series['limits'] if t<=w['end_s']]
        need(bool(limits_data),'missing latched 18-axis runtime limits')
        bounds=np.asarray(limits_data[-1].data).reshape(2,18)
        rows=[m for _,m in r.rows('ref',w) if m.valid and m.takeover_active]
        need(len(rows)>1,'no admitted formal references')
        qv=np.array([[np.array(m.dq[3:]),np.array(m.ddq[3:])] for m in rows])
        if qv.shape[1:]!=(2,18) or not np.isfinite(qv).all() or not np.isfinite(bounds).all() or np.any(bounds<=0): raise ValueError('invalid formal layout or limits')
        hit=np.mean(abs(qv)>=bounds-1e-7,axis=0)
        return {j:dict(velocity_fraction=hit[0,k],acceleration_fraction=hit[1,k]) for k,j in enumerate(JOINTS)},(
            w['variant']=='large' or not np.any(hit))
    c.test('axis_limit_fractions',limits)
    if w['variant']=='large':
        def j3():
            j=4+7*i+2
            dt,(desired,measured)=signals_on_grid([
                [(m.header.stamp.to_sec(),m.q[j+3]) for _,m in r.rows('ref',w) if m.takeover_active],
                [(m.header.stamp.to_sec(),m.joint_data.joint_q[j]) for _,m in r.rows('sensor',w)]])
            err=np.percentile(abs(np.degrees(desired-measured)),95); lag=lag_ms(desired,measured,dt)
            return dict(lag_ms=lag,error_p95_deg=err),lag<15 and err<2.5
        c.test('J3_large_reversal',j3)
        proximal(r,w,c)


def creep(r,w,c):
    if w['variant'].startswith('static_'):
        def steady():
            i=('left','right').index(w['arm'])
            pairs=r.paired(w,i)
            need(pairs[-1][1].header.stamp.to_sec()-pairs[0][1].header.stamp.to_sec()>=2.,
                 'stationary dwell of at least two seconds required')
            cmd=np.array([xyz(t.tcp_pose[i].position) for t,_ in pairs])
            need(np.max(np.linalg.norm(cmd-cmd[0],axis=1))<.0005,'stationary command required')
            meas=np.array([xyz(a.measured_tcp_pose[i].position) for _,a in pairs])
            pos=rms(np.linalg.norm(meas-meas.mean(0),axis=1))
            return dict(position_rms_m=pos),pos<.0005
        c.test('static_stability',steady)
        return
    i=('left','right').index(w['arm'])
    def reversal():
        pairs=r.paired(w,i)
        need(pairs[-1][1].header.stamp.to_sec()-pairs[0][1].header.stamp.to_sec()>=30,'30 s slow motion required')
        times,positions=temporal_input([(t.header.stamp.to_sec(),xyz(t.tcp_pose[i].position)) for t,_ in pairs])
        velocity=np.diff(positions,axis=0)/np.diff(times)[:,None]
        speed=np.median(np.linalg.norm(velocity,axis=1))
        need(.01<=speed<=.03,'commanded median speed outside 1–3 cm/s')
        rows=r.rows('sensor',w,4)
        j=4+7*i+int(w['joint'])-1
        need(all(len(m.joint_data.joint_v)>j and len(m.joint_data.joint_torque)>j for _,m in rows),
             'measured velocity and joint-side torque required')
        v=np.array([m.joint_data.joint_v[j] for _,m in rows]); ts=np.array([m.header.stamp.to_sec() for _,m in rows])
        tau=np.array([m.joint_data.joint_torque[j] for _,m in rows])
        moving=np.flatnonzero(abs(v)>1e-6)
        changes=moving[1:][np.sign(v[moving[1:]])!=np.sign(v[moving[:-1]])]
        need(np.all(np.diff(ts)>0),'nonmonotonic sensor stamps')
        need(len(changes)>0,'no measured joint reversals')
        near=np.zeros(len(ts),dtype=bool)
        for k in changes: near|=abs(ts-ts[k])<=.04
        error=[1000*np.linalg.norm(xyz(t.tcp_pose[i].position)-xyz(a.measured_tcp_pose[i].position)) for t,a in pairs]
        return dict(position_p95_mm=np.percentile(error,95),median_speed_m_s=speed,reversals=len(changes),
                    reversal_speed_peak_rad_s=np.max(abs(v[near])),torque_peak_nm=np.max(abs(tau[near])),
                    torque_slew_peak_nm_s=np.max(abs(np.diff(tau)/np.diff(ts))[near[1:]])),True
    c.test('creep',reversal)
    def current():
        rows=r.rows('current',w,5)
        j=4+7*i+int(w['joint'])-1
        need(all(len(m.data)>j for _,m in rows),'current channel absent')
        t,x=temporal_input([(t,m.data[j]) for t,m in rows])
        dt=np.median(np.diff(t))
        need(0<dt<.01 and max(np.diff(t))<4*dt,'current bandwidth insufficient for >40 Hz measurement')
        grid=np.arange(t[0],t[-1],dt)
        y=np.interp(grid,t,x)
        hz,psd=signal.welch(y,fs=1/dt,nperseg=min(512,len(y)))
        use=hz>=40
        need(sum(use)>=2,'insufficient high-frequency current bins')
        return {'high_frequency_rms_A':float(np.sqrt(np.trapz(psd[use],hz[use])))},True
    c.test('motor_current',current)


def xb_edge(a,b):
    def pressed(t): return t.buttons.left_first_button_pressed and t.buttons.right_second_button_pressed
    return hasattr(a,'buttons') and hasattr(b,'buttons') and pressed(b) and not pressed(a)


def safety(r,w,c):
    variant=w['variant']
    def qp():
        samples=[m for _,m in r.rows('shadow',w) if m.solve_time_us>0]
        need(bool(samples),'no QP evaluations')
        codes=sorted(set(m.primary_qp_return_code for m in samples))
        return {'codes':codes,'samples':len(samples)},codes==[0]
    c.test('qp_returns',qp)
    def event():
        targets=[t for _,t in r.rows('target',w,2)]
        if variant in ('joint_limit','workspace'):
            shadow=[m for _,m in r.rows('shadow',w) if m.solve_time_us>0]
            if variant=='joint_limit':
                refs=[m for _,m in r.rows('ref',w) if m.valid and m.takeover_active]
                need(refs,'formal reference bounds absent')
                margins=[min(np.min(np.array(m.q[3:])-m.position_lower[3:]),
                             np.min(np.array(m.position_upper[3:])-m.q[3:])) for m in refs]
                need(min(margins)<=w.get('proximity_rad',.05),'joint hard limit not approached')
                return {'min_position_margin_rad':min(margins)},min(margins)>=-1e-7
            need(shadow and hasattr(shadow[0],'reach_pressure'),'workspace evidence absent')
            pressure=max(max(m.reach_pressure) for m in shadow)
            pairs=[r.paired(w,i) for i in (0,1)]
            reach_excursion=max(np.linalg.norm(xyz(t.tcp_pose[i].position)-xyz(pairs[i][0][0].tcp_pose[i].position))
                                for i in (0,1) for t,_ in pairs[i])
            # Models with the legacy pressure logic disabled can document shell contact
            # by providing a measured world centre and that model's physical radius.
            if 'shell_center_m' in w and 'shell_radius_m' in w:
                i=('left','right').index(w['arm'])
                center=np.array(w['shell_center_m']); radius=float(w['shell_radius_m'])
                if center.shape!=(3,) or not np.isfinite(center).all() or not np.isfinite(radius) or radius<=0:
                    raise ValueError('invalid physical workspace shell')
                distances=[np.linalg.norm(xyz(t.tcp_pose[i].position)-center) for t,_ in pairs[i]]
                need(min(abs(x-radius) for x in distances)<=w.get('proximity_m',.02),'configured shell not reached')
            else:
                need(pressure>.8,'recorded reach pressure below .8; specify calibrated shell geometry')
            need(reach_excursion>.02,'no approach motion')
            return dict(peak_reach_pressure=pressure,excursion_m=reach_excursion),True
        if variant in ('recenter','pause_resume'):
            if variant=='recenter':
                pairs=[(a,b) for a,b in zip(targets,targets[1:]) if b.tracking_epoch>a.tracking_epoch]
                need(pairs,'no epoch increment')
                return len(pairs),all(b.control_state==HOLD for _,b in pairs)
            transitions=[(a,b) for a,b in zip(targets,targets[1:]) if a.control_state!=b.control_state and xb_edge(a,b)]
            need(any(b.control_state==HOLD for _,b in transitions) and any(b.control_state==ACTIVE for _,b in transitions),'no pause and resume')
            edges=[b.receive_time_ns for _,b in transitions]
            refs=[m for _,m in r.rows('ref',w,2) if m.valid and m.takeover_active and
                  any(abs(m.generated_monotonic_ns-e)<120_000_000 for e in edges)]
            for edge in edges:
                near=[m.generated_monotonic_ns-edge for m in refs if abs(m.generated_monotonic_ns-edge)<8_000_000]
                need(any(t<0 for t in near) and any(t>=0 for t in near),'missing references on either side of X+B')
            errors=[np.max(abs(np.subtract(b.q,a.q)-.5*(np.array(a.dq)+b.dq)*.002))
                    for a,b in zip(refs,refs[1:]) if b.reference_seq==a.reference_seq+1 and
                    0 < b.generated_monotonic_ns-a.generated_monotonic_ns < 5_000_000]
            need(errors,'no successive formal ticks')
            return dict(transitions=len(transitions),max_integrator_error_rad=max(errors)),max(errors)<1e-7
        channel={'left_loss':0,'right_loss':1,'hmd_loss':2}[variant]
        frames=[f for _,f in r.rows('frame',w) if not f.legacy_quest]
        need(frames,'native validity bits required')
        runs=[]; current=[]
        for f in frames:
            if not f.pose_valid[channel] and sum(f.pose_valid)==2:
                current.append(f)
            elif current:
                runs.append(current); current=[]
        if current:runs.append(current)
        need(runs,'no isolated loss in marked interval')
        f=max(runs,key=len); begin,end=f[0].receive_time_ns,f[-1].receive_time_ns
        need(any(m.pose_valid[channel] and m.receive_time_ns>end for m in frames),'missing recovery')
        all_refs=[m for _,m in r.rows('ref',w) if m.takeover_active]
        held=[m for m in all_refs if begin<=m.generated_monotonic_ns<=end]
        need(len(held)>=4,'short/missing formal braking trace')
        sl=(slice(7,14),slice(14,21),slice(3,7))[channel]
        v=np.array([m.dq[sl] for m in held]); q=np.array([m.q[sl] for m in held])
        bounds=np.array([m.stopping_acceleration[sl] for m in held])
        need(np.max(abs(v[:2]))>1e-5,'held group was stationary before the occlusion')
        stop=np.flatnonzero(np.max(abs(v),axis=1)<1e-8)
        if end-begin<150_000_000:
            need(stop.size>0,'loss segment too short to assess stopping')
        stopped=bool(len(stop)); dt=np.diff([m.reference_seq for m in held])*.002
        need(np.all(dt>0),'formal-reference sequence discontinuity')
        curve=[[(m.generated_monotonic_ns-begin)*1e-9,*m.dq[sl]] for m in held]
        drift=float(np.max(abs(q[stop[0]:]-q[stop[0]]))) if stopped else None
        others=[slice(14,21),slice(7,14)] if channel==2 else [slice(14,21) if channel==0 else slice(7,14),slice(3,7)]
        other_excursions=[float(np.max(np.ptp([m.q[s] for m in held],axis=0))) for s in others]
        recovered=[m for m in all_refs if end<m.generated_monotonic_ns<=end+200_000_000]
        need(len(recovered)>=3 and recovered[-1].generated_monotonic_ns-end>=180_000_000,
             'missing 200 ms recovery trace')
        recover=[held[-1]]+recovered
        rd=np.diff([m.reference_seq for m in recover])*.002
        need(np.all(rd>0),'non-advancing recovery reference')
        delta=np.diff([m.dq[sl] for m in recover],axis=0)
        limits_data=[m for t,m in r.series['limits'] if t<=w['end_s']]
        need(limits_data,'resolved recovery acceleration limits absent')
        recovery_bound=np.asarray(limits_data[-1].data)[18:][slice(sl.start-3,sl.stop-3)]
        smooth=bool(np.all(abs(delta)<=rd[:,None]*recovery_bound+1e-6))
        monotone=bool(np.all(np.diff(abs(v),axis=0)<=1e-7))
        return dict(braking_curve_s_rad_s=curve,stopped_drift_rad=drift,other_excursions_rad=other_excursions,
                    bounded_recovery=smooth,nonincreasing_speed=monotone),(
            smooth and monotone and
            stopped and drift<1e-8 and np.all(abs(np.diff(v,axis=0))<=dt[:,None]*bounds[1:]+1e-7) and min(other_excursions)>.001)
    c.test(variant,event)


HANDLERS=(stationary,world,wrist,head,frequency,creep,safety)
VARIANTS={1:['static'],2:['waist'],3:['ratio0','ratio035','ratio1'],
          4:['clutch','deadband','bend0','bend45','bend90','release'],5:['linear','large'],
          6:['off','on','static_off','static_on'],7:['joint_limit','workspace','left_loss','right_loss','hmd_loss','recenter','pause_resume']}


def evaluate(path,windows=None,topics=None):
    r=Recording(path,{**TOPICS,**(topics or {})})
    if windows is None:
        windows=[]
        open_window=None
        for t,m in r.series['marker']:
            if open_window:
                open_window['end_s']=t
                windows.append(open_window)
            mark=json.loads(m.data)
            open_window=dict(mark,start_s=t,end_s=r.end) if mark.get('case') else None
        if open_window: windows.append(open_window)
        if not windows:
            # Discrete control transitions and native validity bits can be
            # identified without guessing the purpose of continuous motion.
            ts=r.series['target']
            changes=[t for (_,a),(t,b) in zip(ts,ts[1:]) if b.tracking_epoch>a.tracking_epoch]
            if changes: windows.append(dict(case=7,variant='recenter',start_s=max(0,changes[0]-.2),end_s=changes[-1]+.2))
            toggles=[(t,b.control_state) for (_,a),(t,b) in zip(ts,ts[1:]) if xb_edge(a,b) and a.control_state!=b.control_state]
            if {state for _,state in toggles}=={HOLD,ACTIVE}:
                windows.append(dict(case=7,variant='pause_resume',start_s=max(0,toggles[0][0]-.2),
                                    end_s=min(r.end,toggles[-1][0]+.2)))
            fs=r.series['frame']
            for j,v in enumerate(('left_loss','right_loss','hmd_loss')):
                lost=[t for t,f in fs if not f.legacy_quest and not f.pose_valid[j] and sum(f.pose_valid)==2]
                if lost: windows.append(dict(case=7,variant=v,start_s=max(0,lost[0]-.2),end_s=min(r.end,lost[-1]+.4)))
    if not isinstance(windows,list) or any(w.get('case') not in range(1,8) for w in windows):
        raise ValueError('expected windows with case 1..7')
    result={}
    current_path=Path(path).resolve()
    for n,name in enumerate(NAMES,1):
        checks=Checks()
        for w in (v for v in windows if v['case']==n):
            variant=w.get('variant',VARIANTS[n][0]); w=dict(w,variant=variant)
            if variant not in VARIANTS[n] or not 0<=w['start_s']<w['end_s']: raise ValueError('invalid scenario window '+str(w))
            if n in (3,5,6) and w.get('arm') not in ('left','right'): raise ValueError('select left or right arm')
            if n==5 and w.get('axis') not in ('x','y','z'): raise ValueError('select world rotation axis x/y/z')
            if n==6 and not variant.startswith('static_') and w.get('joint') not in range(1,8): raise ValueError('select one recorded arm joint 1..7')
            if n==4 and variant.startswith('bend'): w['heading_deg']=float(variant[4:])
            file=(Path(path).parent/w.get('bag',Path(path).name)).resolve()
            if file!=current_path:
                r=Recording(file,{**TOPICS,**(topics or {})})
                current_path=file
            sub=Checks();HANDLERS[n-1](r,w,sub)
            if variant in checks: raise ValueError('duplicate acceptance window '+variant)
            checks[variant]={'status':status(sub.values()),'metrics':sub}
        for v in VARIANTS[n]:
            checks.setdefault(v,{'status':'NOT_TESTED','reason':'scenario window absent'})
        if n==3 and all('metrics' in checks[v] and all(k['status']!='NOT_TESTED' for k in checks[v]['metrics'].values()) for v in VARIANTS[3]):
            base=checks['ratio1']['metrics']
            def comparison():
                sides={w.get('arm') for w in windows if w['case']==3}
                if len(sides)!=1: raise ValueError('compare ratio variants on the same arm')
                levers=[checks[v]['metrics']['expected_per_frame']['value']['lever_m'] for v in VARIANTS[3]]
                ratios=[levers[0]>.001 and abs(levers[1]/levers[0]-.65)<.01 and levers[2]<.001]
                for v in ('ratio0','ratio035'):
                    m=checks[v]['metrics']
                    ratios.append(all(a<b for a,b in zip(m['J1_J2_J3_peak_rad_s']['value'],base['J1_J2_J3_peak_rad_s']['value'])) and m['expected_per_frame']['value']['elbow_excursion_m']<base['expected_per_frame']['value']['elbow_excursion_m'])
                return ratios,all(ratios)
            checks.test('proximal_and_elbow_reduction',comparison)
        if n==6 and all(checks[v].get('metrics',{}).get('creep',{}).get('status')=='PASS' for v in ('off','on')):
            off,on=[checks[v]['metrics']['creep']['value'] for v in ('off','on')]
            checks.test('friction_AB',lambda: (dict(off=off,on=on),on['position_p95_mm']<off['position_p95_mm'] and on['torque_slew_peak_nm_s']<=off['torque_slew_peak_nm_s'] and on['reversal_speed_peak_rad_s']<=off['reversal_speed_peak_rad_s']))
            current=[checks[v]['metrics']['motor_current'] for v in ('off','on')]
            if all(v['status']=='PASS' for v in current):
                a,b=[v['value']['high_frequency_rms_A'] for v in current]
                checks.test('high_frequency_current_AB',lambda: (dict(off_A=a,on_A=b),b<=a))
        result[str(n)]=dict(name=name,status=status(checks.values()),checks=checks)
    return result


def write_report(result,destination):
    path=Path(destination);path.mkdir(parents=True,exist_ok=True)
    (path/'acceptance.json').write_text(json.dumps(result,indent=2,allow_nan=False,default=lambda x:x.item())+'\n')
    lines=['# Kuavo 5W V1.2 acceptance','', '| Case | Scenario | Result |','| --- | --- | --- |']
    for n,entry in result.items():
        lines.append('| %s | %s | %s |'%(n,entry['name'],entry['status']))
    for n,entry in result.items():
        lines+=['','## '+n+' '+entry['name'],'']
        for name,check in entry['checks'].items():
            lines.append('- **%s** %s %s'%(name,check['status'],check.get('reason','')))
            for key,m in check.get('metrics',{}).items():
                value=m.get('value',m.get('reason'))
                if isinstance(value,dict) and 'braking_curve_s_rad_s' in value:
                    value=dict(value,braking_curve_s_rad_s='%d samples in acceptance.json'%len(value['braking_curve_s_rad_s']))
                lines.append('  - %s · %s · %s'%(key,m['status'],json.dumps(value,default=lambda x:x.item())))
    (path/'acceptance.md').write_text('\n'.join(lines)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag',type=Path);p.add_argument('--output-dir',required=True)
    p.add_argument('--manifest',type=Path,help='YAML windows with bag-relative start_s/end_s and explicit scenario')
    args=p.parse_args()
    cfg=yaml.safe_load(args.manifest.read_text()) if args.manifest else {}
    result=evaluate(args.bag,cfg.get('windows'),cfg.get('topics'))
    write_report(result,args.output_dir)
    return 1 if any(v['status']=='FAIL' for v in result.values()) else 0


if __name__=='__main__':
    raise SystemExit(main())
