"""Join Quest frames, committed IK references and the RNEA controller output from a replay bag."""
import csv
from collections import Counter, defaultdict

import numpy as np

from scipy.spatial.transform import Rotation

from identify_rnea_friction import JOINTS


def percentiles(values):
    if not len(values):
        return None
    return dict(zip(('p50','p95','p99','max'), map(float, np.percentile(values,[50,95,99,100]))))


def counts(values):
    return {str(k): v for k,v in sorted(Counter(int(x) for x in values).items())}


def peaks(values):
    maximum=np.max(abs(values),axis=0)
    i=int(np.argmax(maximum))
    return dict(peak=float(maximum[i]),joint=JOINTS[i],by_joint=dict(zip(JOINTS,map(float,maximum))))


def natural_motion_lag(source, targets, anchors, first, last):
    # Rotation magnitudes relative to each window's initial orientation are
    # invariant to the constant world alignment and tool mounting rotations.
    result=[]
    for side in (0,1):
        for session in sorted({m[2] for m in targets.values()}):
            input_seq=[k for k in sorted(source) if first<=k<=last and k in targets and
                       targets[k][1:3]==(2,session) and source[k][4][side] is not None]
            fk=[a for a in anchors if a[0]==session and a[3][side] and a[2]>0]
            if len(input_seq)<3 or len(fk)<3: continue
            streams=[[(source[k][0]*1e-9,source[k][4][side]) for k in input_seq],
                     [(a[1],a[4][side]) for a in fk],[(a[2],a[5][side]) for a in fk]]
            start=max(stream[0][0] for stream in streams)
            end=min(stream[-1][0] for stream in streams)
            # Disjoint five-second windows, fixed 2 ms xcorr grid. Report the
            # signed delay and correlation so weak natural excitation is visible.
            for begin in np.arange(start,end-5.,5.):
                grid=begin+np.arange(2500)*.002
                timeseries=[]
                for stream in streams:
                    rows={t:q for t,q in stream if begin-.02<=t<=begin+5.02}
                    t=np.array(sorted(rows))
                    if len(t)<4 or t[0]>grid[0]+.012 or t[-1]<grid[-1]-.012 or max(np.diff(t))>.05: break
                    r=Rotation.from_quat([rows[k] for k in t])
                    theta=(r*r[int(np.argmin(abs(t-begin)))].inv()).magnitude()
                    timeseries.append(np.interp(grid,t,theta))
                if len(timeseries)!=3: continue
                line=dict(arm=('left','right')[side],session=session,window_s=5.)
                for key,x in zip(('input_to_simulated_tcp','reference_to_simulated_tcp'),timeseries):
                    y=timeseries[2]
                    if min(np.std(x),np.std(y))<.01: continue
                    lags=np.arange(-50,101)
                    corr=[np.corrcoef(x[100:-101],y[100+k:len(y)-101+k])[0,1] for k in lags]
                    j=int(np.argmax(corr))
                    line[key]=dict(lag_ms=int(lags[j]*2),correlation=float(corr[j]))
                if len(line)>3: result.append(line)
    return result


def closed_loop(path, metadata, frames, event_seq=29, response_ms=100., rnea_csv=None):
    import rosbag
    topics=dict(frame='/wheel_arm/vr_rigid_frame', target='/wheel_arm/rigid_teleop_target',
                layer='/velocity_ik_shadow/phase1_layers_v1', reference='/whole_body_velocity_ik/reference/shm_mirror',
                anchor='/wheel_arm/rigid_anchor',command='/joint_cmd', torque='/dynamics/applied_torque', limited='/dynamics/torque_limited',
                rate_limited='/dynamics/rate_limited',backend='/dynamics/backend_id')
    names={v:k for k,v in topics.items()}
    source={}
    target={}
    references=defaultdict(list)
    layers=[]
    anchors=[]
    def quat(q): return (q.x,q.y,q.z,q.w)
    commands=[]
    torque_times=defaultdict(list)
    flags=defaultdict(list)
    offset=metadata['wire_sequence_offset']
    with rosbag.Bag(str(path)) as bag:
        for topic,m,stamp in bag.read_messages(topics=list(names)):
            key=names[topic]
            t=stamp.to_sec()
            if key=='frame':
                source[m.frame_seq-offset]=(m.header.stamp.to_nsec(),m.receive_time_ns,m.send_time_ns,m.pose_time_ns,
                                             [quat(m.pose[i].orientation) if m.pose_valid[i] else None for i in (0,1)])
            elif key=='target':
                target[m.frame_seq-offset]=(t,m.control_state,m.session_id)
            elif key=='anchor':
                anchors.append((m.session_id,m.header.stamp.to_sec(),m.measured_stamp.to_sec(),m.error_valid,
                                [quat(v.orientation) for v in m.tcp_pose],[quat(v.orientation) for v in m.measured_tcp_pose]))
            elif key=='layer':
                if len(m.data)!=166 or m.data[0]!=1:
                    raise ValueError('unrecognized phase1_layers_v1 layout')
                layers.append((t,m.data))
            elif key=='reference':
                if list(m.dof_names[3:])!=JOINTS:
                    raise ValueError('unexpected formal joint layout')
                references[m.session_id,m.reference_seq].append((t,m.header.stamp.to_sec(),m.generated_monotonic_ns,
                                                                  m.takeover_active and m.valid))
            elif key=='command':
                commands.append((m.header.stamp.to_sec(),m.header.seq,m.tau[:18]))
            elif key=='torque':
                torque_times[m.data].append(t)
            else:
                flags[key].append((t,m.data))
    first,last=frames[0].seq,frames[-1].seq
    for s in (first,last,event_seq-1,event_seq,event_seq+1,event_seq+2):
        if s not in source: raise ValueError('missing received frame %d' % s)
    if source[first][3]!=metadata['replay_origin_monotonic_ns']:
        raise ValueError('bag/metadata replay origin mismatch')
    t0,t1=(source[s][0]*1e-9 for s in (first,last))
    ltime=np.array([t for t,_ in layers])
    data=np.array([v for _,v in layers])
    seq=data[:,13].astype(int)-offset
    lt=np.full(len(data),np.nan)
    recv_to_ref={}
    admitted=np.zeros(len(data),bool)
    for i in np.flatnonzero((seq>=first)&(seq<=last)&(ltime<t1+.02)):
        options=references.get((int(data[i,4]),int(data[i,2])),[])
        if options:
            bag_t,ref_t,mono,active=min(options,key=lambda row:abs(row[0]-ltime[i]))
            if abs(bag_t-ltime[i])<.01:
                lt[i]=ref_t
                admitted[i]=active
                if active and seq[i] in source and seq[i] not in recv_to_ref:
                    recv_to_ref[seq[i]]=(mono-source[seq[i]][1])*1e-6
    valid=(seq>=first)&(seq<=last)&(ltime>=t0)&(ltime<t1)
    active=valid & (data[:,16]==2)
    solving=valid & (data[:,9]>0)
    total=np.diff(ltime[valid])
    native=[source[f.seq] for f in frames if f.seq in source]
    mapper=[(target[s][0]-v[0]*1e-9)*1000 for s,v in source.items() if first<=s<=last and s in target]
    out=dict(native_input=len(frames),received_native=len(native),mapped_native=sum(first<=s<=last for s in target),
             missing_wire_sequences=[f.seq for f in frames if f.seq not in source],
             send_to_receiver_ms=percentiles([(v[1]-v[2])*1e-6 for v in native]),
             pose_deadline_to_receiver_ms=percentiles([(v[1]-v[3])*1e-6 for v in native]),
             receive_to_mapper_bag_observation_ms=percentiles(mapper),
             receive_to_first_admitted_reference_ms=percentiles(list(recv_to_ref.values())),
             frames_with_first_admitted_reference=len(recv_to_ref),native_duration_s=t1-t0,
             ticks=int(valid.sum()),mean_ik_observed_hz=(len(total)/sum(total) if len(total) else None),
             ik_wall_dt_ms=percentiles(1000*data[valid,22]),solve_us=percentiles(data[solving,9]),
             solved_qp_codes=counts(data[solving,21]),ticks_without_solve=int(sum(valid & ~solving)),
             active_solved_qp_codes=counts(data[active & solving,21]),by_control_state=counts(data[valid,16]),
             first_admission_definition='first matched acquired formal reference for each wire frame, shared host CLOCK_MONOTONIC',
             mapper_latency_definition='mapper topic recorder receipt minus frame ROS receipt stamp; includes ROS delivery')
    active_latencies=[v for k,v in recv_to_ref.items() if k in target and target[k][1]==2]
    out['receive_to_first_active_reference_ms']=percentiles(active_latencies)
    out['native_frames_active']=len(active_latencies)
    out['natural_motion_lag_windows']=natural_motion_lag(source,target,anchors,first,last)
    backend_codes=counts(v for t,v in flags['backend'] if t0<=t<t1)
    if not backend_codes or not set(backend_codes)<={'0','1'} or len(backend_codes)!=1:
        raise ValueError('record /dynamics/backend_id with one executing backend')
    out['executing_backend']={'0':'wbc','1':'rnea'}[next(iter(backend_codes))]
    out['backend_id_samples']=backend_codes
    offline=None
    if rnea_csv:
        with open(rnea_csv,newline='') as stream:
            rows=csv.DictReader(stream)
            if rows.fieldnames!=['stamp_ns','cycle','dt','torque_limited','rate_limited']+JOINTS:
                raise ValueError('unexpected offline RNEA CSV layout')
            offline=np.array([[float(row[k]) for k in rows.fieldnames] for row in rows])
        if len(offline)<2 or np.any(np.diff(offline[:,1])!=1) or not np.isfinite(offline).all():
            raise ValueError('non-contiguous or nonfinite offline RNEA recording')
        out['offline_rnea_cycles']=len(offline)
    # The dynamics logger has no header. Match the entire 18-axis torque vector to
    # the exact published joint command near its recorder time, then use the
    # controller stamp and sequence for derivatives. Never differentiate bag time.
    ct=np.array([v[0] for v in commands])
    cs=np.array([v[1] for v in commands])
    cv=np.array([v[2] for v in commands])
    matched=np.array([any(abs(t-c[0])<.015 for t in torque_times.get(c[2],())) for c in commands])
    previous=np.r_[False,matched[:-1]]
    consecutive=(cs[1:]==cs[:-1]+1)&(np.diff(ct)>0)
    torque_dt=np.diff(ct)
    jt=np.r_[False,consecutive] & matched & previous
    slew=np.full_like(cv,np.nan)
    slew[1:][consecutive]=np.diff(cv,axis=0)[consecutive]/torque_dt[consecutive,None]
    out['applied_vector_match']=dict(native_commands=int(sum((ct>=t0)&(ct<t1))),
                                   exact_matches=int(sum(matched&(ct>=t0)&(ct<t1))))
    out['event']={}
    times={s:source[s][0]*1e-9 for s in range(event_seq-1,event_seq+3)}
    windows={'arrival_frame_'+str(s):(times[s],times[s+1]) for s in (event_seq-1,event_seq,event_seq+1)}
    windows['arrival_through_response']=(times[event_seq-1],times[event_seq+1]+response_ms*.001)
    for label,(lo,hi) in windows.items():
        ix=np.flatnonzero((lt>=lo)&(lt<hi)&admitted)
        ci=np.flatnonzero((ct>=lo)&(ct<hi)&matched)
        di=np.flatnonzero((ct>=lo)&(ct<hi)&jt)
        if not len(ix) or not len(ci) or not len(di):
            raise ValueError(label+' missing admitted IK or timestamp-matched controller output')
        ss=ix[data[ix,9]>0]
        ev=dict(ik_ticks=len(ix),qp_codes=counts(data[ss,21]),solver_us=percentiles(data[ss,9]),
                raw_frame_seq=sorted(set(int(s) for s in seq[ix])),controller_samples=len(ci),slew_samples=len(di),
                dq_rad_s=peaks(data[ix,48:66]),ddq_rad_s2=peaks(data[ix,69:87]),
                torque_nm=peaks(cv[ci]),torque_slew_nm_s=peaks(slew[di]))
        pre=np.flatnonzero((ct<times[event_seq-1])&matched)
        if len(pre):
            ev['torque_change_from_pre_event_nm']=peaks(cv[ci]-cv[pre[-1]])
        for start,side in [(108,'left'),(137,'right')]:
            # Reconstruct physical TCP motion from adjacent shaped positions;
            # the published feedforward is also reported independently.
            diffs=np.diff(data[:,start+7:start+10],axis=0)
            dt=data[1:,10]
            velocity=diffs/dt[:,None]
            acceleration=np.diff(velocity,axis=0)/dt[1:,None]
            use=ix[(ix>=2)&(data[ix,1]-data[ix-2,1]==2)]
            if not len(use): raise ValueError(label+' lacks consecutive shaper ticks')
            ev[side+'_shaper']=dict(raw_peak_step_mm=float(1000*np.max(np.linalg.norm(
                data[use,start:start+3]-data[use-1,start:start+3],axis=1))),
                peak_step_mm=float(1000*np.max(np.linalg.norm(diffs[use-1],axis=1))),
                peak_speed_m_s=float(np.max(np.linalg.norm(velocity[use-1],axis=1))),
                peak_accel_m_s2=float(np.max(np.linalg.norm(acceleration[use-2],axis=1))),
                peak_ff_m_s=float(np.max(np.linalg.norm(data[ix,start+14:start+17],axis=1))))
        if offline is not None:
            oi=np.flatnonzero((offline[:,0]*1e-9>=lo)&(offline[:,0]*1e-9<hi))
            if not len(oi) or oi[0]==0: raise ValueError('offline RNEA does not cover the timestamped event')
            tau=offline[:,5:]
            ev['offline_rnea']=dict(samples=len(oi),torque_nm=peaks(tau[oi]),
                                    torque_slew_nm_s=peaks((tau[oi]-tau[oi-1])/offline[oi,2,None]),
                                    torque_limited_ticks=int(sum(offline[oi,3])),rate_limited_ticks=int(sum(offline[oi,4])))
        for key in ('limited','rate_limited'):
            observed=[v for t,v in flags[key] if lo<=t<hi]
            ev[key]=dict(samples=len(observed),asserted=sum(v!=0 for v in observed))
        out['event'][label]=ev
    return out
