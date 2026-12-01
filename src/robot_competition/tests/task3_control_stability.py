#!/usr/bin/env python3
"""Contact-free Task3 control regression; run alone in the competition container."""
import argparse,json,os,sys,time,traceback
os.environ.setdefault("COMPETITION_HEADLESS","1")
os.environ.setdefault("MUJOCO_GL","egl")
os.environ.setdefault("OPENBLAS_NUM_THREADS","1")
from pathlib import Path
import numpy as np,rospy,mujoco
from scipy.spatial.transform import Rotation,Slerp
from std_msgs.msg import Float64MultiArray
from kuavo_msgs.msg import jointCmd
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from robot_competition.tasks.task3 import prepare
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.model_master import ModelMaster
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mode',choices=('hold','joint','world','air'),default='air')
parser.add_argument('--seconds',type=float,default=90.)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
if args.seconds<=0:parser.error('--seconds must be positive')
mode,out=args.mode,args.output
out.mkdir(parents=True,exist_ok=True)
samples=[];observations=[];commands=[];subs=[];last={}
def record(msg,topic,field):
 now=time.monotonic()
 if now-last.get(topic,0)<.02:return
 last[topic]=now;field.append([now,list(msg.data)])
def command(msg):
 now=time.monotonic()
 if now-last.get('cmd',0)<.02:return
 last['cmd']=now;commands.append([now,msg.header.stamp.to_sec(),msg.joint_q,msg.joint_v,msg.tau])
report={'mode':mode}
try:
 with ModelMaster():
  rospy.init_node('task3_wbc_stability',disable_signals=True)
  for topic in ('/humanoid_controller/measuredRbdState_','/humanoid_controller/wbc_planned_joint_acc'):
   subs.append(rospy.Subscriber(topic,Float64MultiArray,lambda m,t=topic:record(m,t,observations),queue_size=1))
  subs.append(rospy.Subscriber('/joint_cmd',jointCmd,command,queue_size=1,tcp_nodelay=True))
  with ShutdownGuard(3) as guard,prepare(109,guard,mode='action') as env:
   report['run_dir']=str(env.run_dir);env.initialize();s=env.scene
   q0=s.targets[s.arm_act].copy();begin=time.monotonic()
   duration=args.seconds
   while time.monotonic()-begin<duration:
    env.check();t=time.monotonic()-begin
    with env.lock:
     if mode=='joint':
      envelope=min(1.,t/3,(duration-t)/3)
      s.targets[s.arm_act]=q0+envelope*.08*np.sin(2*np.pi*t/4)*np.array([1,.5,-.5,.5,0,0,0]*2)
     if mode=='world':
      from robot_competition.tasks.parcels import HOME,HOME_ROTATIONS
      for side in 'lr':
       s.cartesian[side]=HOME[side].copy()+np.array([.04*np.sin(2*np.pi*t/4),0,.03*np.sin(2*np.pi*t/6)])
       s.cartesian_rotation[side]=HOME_ROTATIONS[side]
     if mode=='air':
      from robot_competition.tasks.parcels import HOME,HOME_ROTATIONS,BODY_ANGLES
      from robot_competition.tasks.conveyor import HOME_ROTATIONS as DOWN
      for k,side in enumerate('lr'):
       phase=(t-5.)*2*np.pi/3+k*np.pi/2
       goal=np.array([.40+.08*np.sin(phase),(.24 if side=='l' else -.24)+.06*np.sin(phase*.7),1.10+.06*np.cos(phase)])
       a=min(1.,t/5);a=a*a*(3-2*a)
       s.cartesian[side]=HOME[side]+a*(goal-HOME[side])
       rot=Rotation.from_euler('ZYX',BODY_ANGLES[side]).as_matrix()@DOWN[side]
       s.cartesian_rotation[side]=Slerp([0,1],Rotation.from_matrix([HOME_ROTATIONS[side],rot]))(a).as_matrix()
     samples.append([t,*s.data.qpos[:7],*s.data.qvel[:6],*s.last_tau])
    time.sleep(.02)
   report['completed']=True
   for sub in subs:sub.unregister()
   subs.clear()
except Exception:
 report['error']=traceback.format_exc()
finally:
 for sub in subs:sub.unregister()
 if samples:
  a=np.array(samples);angles=Rotation.from_quat(np.roll(a[:,4:8],-1,axis=1)).as_euler('xyz',degrees=True)
  report.update(duration=samples[-1][0],max_abs_rpy_deg=np.max(np.abs(angles),axis=0).tolist(),base_z_min=float(a[:,3].min()),base_xy_range=np.ptp(a[:,1:3],axis=0).tolist())
 (out/'report.json').write_text(json.dumps(report,indent=2))
 (out/'observations.json').write_text(json.dumps(observations))
 (out/'commands.json').write_text(json.dumps(commands))
 np.save(out/'samples.npy',np.array(samples))
 if samples and (report['max_abs_rpy_deg'][0]>2. or report['max_abs_rpy_deg'][2]>3. or report['base_z_min']<.78):
  report['error']=report.get('error','excessive base motion in contact-free control test')
  (out/'report.json').write_text(json.dumps(report,indent=2))
 print(json.dumps(report),flush=True)
 if report.get('error'):raise SystemExit(1)
