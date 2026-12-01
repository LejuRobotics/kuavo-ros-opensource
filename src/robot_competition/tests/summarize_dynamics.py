"""Offline high-frequency residuals; includes intended turns and contacts.
Not an absolute tracking-error or pure-noise metric.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import json,sys
from pathlib import Path
import numpy as np,mujoco
from scipy.signal import butter,sosfiltfilt
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from robot_competition.tasks.conveyor import JOINT_NAMES
for name in sys.argv[1:]:
 p=Path(name); r=json.loads((p/'report.json').read_text())
 a=np.load(str(p/'motion.npz'))['samples']
 m=mujoco.MjModel.from_xml_path(str(p/'scene.xml'));d=mujoco.MjData(m)
 ids=np.array([m.jnt_qposadr[m.joint(n).id] for n in JOINT_NAMES])
 tip=m.site('r_push').id
 t=a[::5,0]; xyz=[]
 for row in a[::5]:
  d.qpos[:7]=row[91:98];d.qpos[ids]=row[1:31]
  mujoco.mj_kinematics(m,d)
  xyz.append(d.site_xpos[tip].copy())
 xyz=np.array(xyz)
 hp=sosfiltfilt(butter(4,5,fs=200,output='sos',btype='highpass'),xyz,axis=0)
 v=a[:,31:61]
 vhp=sosfiltfilt(butter(4,5,fs=1000,output='sos',btype='highpass'),v,axis=0)
 stats={}
 for phase,mask,maskv in [('static',(t>=2)&(t<15),(a[:,0]>=2)&(a[:,0]<15)),('active',t>=18,a[:,0]>=18)]:
  residual=np.linalg.norm(hp[mask],axis=1)*1000
  stats[phase]=dict(tip_rms_mm=float(np.sqrt(np.mean(residual**2))),tip_peak_mm=float(max(residual)),arm_v_rms=float(np.sqrt(np.mean(vhp[maskv,19:26]**2))),base_range_mm=(np.ptp(a[maskv,91:94],axis=0)*1000).tolist())
 stats.update(score=r['result']['total'],elapsed=r['result']['elapsed'],command_hold=r.get('command_hold_steps'),delay=r.get('command_to_state_ms'),head=r.get('head_error_deg_max'),camera=min(r['rates'][n] for n in ('head','left','right')))
 (p/'dynamics.json').write_text(json.dumps(stats,indent=2))
 print(name,json.dumps(stats),flush=True)
