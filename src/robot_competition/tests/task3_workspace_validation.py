"""Offline Task3 reach checks; no ROS, physics rollout, or grasp-success claim."""
import ast,json,argparse,numpy as np,mujoco
from pathlib import Path
from scipy.spatial.transform import Rotation
from robot_competition.tasks.parcels import Scene,layout,BODY_ANGLES,BODY_WRIST,HAND_POINTS,TABLE,palm_tilt
from robot_competition.tasks.conveyor import HOME_ROTATIONS as PALM_DOWN,rotation_error
parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
root=Path(__file__).resolve().parents[1];s=Scene(47);m,d=s.model,s.data
ready=np.array(json.loads((root/'tests/fixtures/task3_grasp_regressions.json').read_text())['ready_pose']);d.qpos[:]=ready;mujoco.mj_forward(m,d)
latest=dict(boxes=[],orientations=[],fixtures={'scanner':{'half':[.12,.12,.005],'position':d.geom('scanner').xpos.tolist(),'rotation':d.geom('scanner').xmat.reshape(3,3).tolist()}})
ns=dict(np=np,Rotation=Rotation,BODY_ANGLES=BODY_ANGLES,BODY_WRIST=BODY_WRIST,HAND_POINTS=HAND_POINTS,PALM_DOWN=PALM_DOWN,TABLE=TABLE,latest=latest,center=lambda i:np.array(latest['boxes'][i]))
funcs=[n for n in ast.parse((root/'scripts/task3_action.py').read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('grasp_frame','fixture_point')]
exec(compile(ast.Module(body=funcs,type_ignores=[]),'<action-functions>','exec'),ns)
results=[]
def check(side,point,rotation,label):
 sl=slice(0,7) if side=='l' else slice(7,14);ids=s.arm_q[sl];site=m.site(side+'_push').id;answers=[]
 for seed in (ready[ids],np.array([0.,.6 if side=='l' else -.6,-.3 if side=='l' else .3,-1.4,-.5 if side=='l' else .5,0.,0.])):
  d.qpos[:]=ready;s.ik_targets[side]=seed.copy();q=s.ik(side,point,iterations=100,rotation=rotation);d.qpos[ids]=q;mujoco.mj_forward(m,d)
  pos=float(np.linalg.norm(d.site_xpos[site]-point));angle=float(np.rad2deg(np.linalg.norm(rotation_error(d.site_xmat[site].reshape(3,3),rotation))));tilt=palm_tilt(side,d.site_xmat[site].reshape(3,3));answers.append(dict(label=label,side=side,position_error=pos,angle_error=angle,palm_tilt=tilt,q_deg=np.rad2deg(q).tolist()))
 results.append(min(answers,key=lambda a:100*a['position_error']+a['angle_error']/180))
for seed in range(47,167):
 points,_,_=layout(seed);latest['boxes']=[[*xy,TABLE+.024] for xy in points];latest['orientations']=[Rotation.from_euler('z',np.pi/2).as_matrix().tolist()]*3
 for i in range(3):
  _,rot,p=ns['grasp_frame']('l',i);check('l',p,rot,f'seed{seed}-parcel{i}-pick')
# The scanner can retain a small position/yaw offset after a physical placement.
for x in (.39,.415,.44):
 for y in (-.025,0.,.025):
  for yaw in (60.,75.,90.,105.,120.):
   latest['boxes']=[[x,y,.85]];latest['orientations']=[Rotation.from_euler('z',yaw,degrees=True).as_matrix().tolist()]
   _,rot,p=ns['grasp_frame']('r',0);check('r',p,rot,f'scanner-{x}-{y}-{yaw}')
out=args.output;out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(results,indent=2))
for side in 'lr':
 a=[r for r in results if r['side']==side];bad=[r for r in a if r['position_error']>.005 or r['palm_tilt']>45]
 q=np.array([r['q_deg'] for r in a]);print(side,'cases',len(a),'bad',len(bad),'joint min/max',q.min(0),q.max(0),'worst',sorted(a,key=lambda a:a['position_error'],reverse=True)[:2])

assert all(r['position_error']<=.005 and r['palm_tilt']<=45 for r in results), 'grasp workspace is not reachable'
assert all(np.rad2deg(np.arccos(np.cos(np.deg2rad(r['q_deg'][5]))*np.cos(np.deg2rad(r['q_deg'][6]))))<25. for r in results), 'planning wrist limits exceeded'


# Follow continuous command paths with the live 50 Hz IK limiter. These are
# kinematic robot poses, not simulated grasps or proof of task completion.
from scipy.spatial.transform import Slerp
from robot_competition.tasks.parcels import BINS, BIN_Y, HALF, RIM, OBSERVATION, OBSERVATION_ROTATIONS
paths=[]
def path_check(side,waypoints,label):
 sl=slice(0,7) if side=='l' else slice(7,14);ids=s.arm_q[sl];site=m.site(side+'_push').id
 d.qpos[:]=ready;mujoco.mj_forward(m,d)
 s.ik_targets.clear();s.ik_commands.clear();s.ik_steps.clear();s.ik_retry.clear();s.ik_ready[side]=ready[ids].copy()
 previous=d.qpos[ids].copy();s.ik_commands[side]=previous.copy();s.ik_targets[side]=previous.copy()
 point=d.site_xpos[site].copy();orientation=d.site_xmat[site].reshape(3,3).copy();last_step=np.zeros(7)
 peak_speed=peak_accel=peak_wrist=0.;endpoints=[]
 waypoints=[(OBSERVATION[side],OBSERVATION_ROTATIONS[side],2.)]+waypoints
 for index,waypoint in enumerate(waypoints):
  goal,rot,duration=waypoint[:3];arc=waypoint[3] if len(waypoint)>3 else 0.
  start=point.copy();turn=Slerp([0,1],Rotation.from_matrix([orientation,rot]))
  n=max(1,round(duration*50))
  for frame in range(1,n+(101 if (side=="r" and index==5) or np.linalg.norm(goal-OBSERVATION[side])<.001 else 74 if index==1 else 26)):
   u=min(1.,frame/n);blend=min(1.,max(0.,u**3*(10+u*(-15+6*u))))
   point=start+(goal-start)*blend;point[2]+=arc*np.sin(np.pi*u)**2;orientation=turn(blend).as_matrix()
   q=s.ik(side,point,iterations=3,rotation=orientation)
   step=q-previous;peak_speed=max(peak_speed,float(np.abs(step).max())*50)
   peak_accel=max(peak_accel,float(np.abs(step-last_step).max())*2500)
   peak_wrist=max(peak_wrist,float(np.rad2deg(np.abs(q[5:])).max()))
   previous,last_step=q.copy(),step.copy();d.qpos[ids]=q;mujoco.mj_forward(m,d)
   if frame>=n+25 and np.linalg.norm(d.site_xpos[site]-goal)<=.025:break
  endpoints.append(float(np.linalg.norm(d.site_xpos[site]-goal)))
 paths.append(dict(label=label,side=side,endpoint_errors_m=endpoints,max_joint_speed_rad_s=peak_speed,max_joint_acceleration_rad_s2=peak_accel,max_wrist_deg=peak_wrist))
for x in (.197,.340,.483):
 for y in (.388,.400,.412):
  source=np.array([x,y,TABLE+.024]);latest['boxes']=[source.tolist()];latest['orientations']=[Rotation.from_euler('z',90,degrees=True).as_matrix().tolist()]
  _,rot,grasp=ns['grasp_frame']('l',0)
  carry=Rotation.from_euler("XYZ",[-35.,-15.,5.],degrees=True).as_matrix()@rot
  offset=carry@rot.T@(grasp-source);destination=np.array([.415,.005,.852]);above=destination+[0,0,.085]
  high=source+offset;high[0]=max(.42,high[0]);high[2]=above[2]+offset[2]
  path_check('l',[(grasp+[-.020,0,.06],rot,1.10,.04),(grasp+[-.020,0,0],rot,.65),(grasp,rot,.35),(grasp+[0,0,.08],rot,.65),(above+offset,carry,2.0,.025),(destination+offset,carry,.65),(OBSERVATION['l'],OBSERVATION_ROTATIONS['l'],1.0,.12)],f'left-{x}-{y}')
for yaw in (60.,75.,90.,105.,120.):
 source=np.array([.415,.005,.85]);latest['boxes']=[source.tolist()];latest['orientations']=[Rotation.from_euler('z',yaw,degrees=True).as_matrix().tolist()]
 _,rot,grasp=ns['grasp_frame']('r',0);carry=rot
 offset=carry@rot.T@(grasp-source);height=RIM+.090
 for color,x in BINS.items():
  destination=np.array([x-.010,BIN_Y+.060,height]);high=destination+offset+([- .060,.070,0.] if color=='red' else [0.,.150,0.])
  outside=Rotation.from_euler('z',yaw-90,degrees=True).as_matrix()@np.array([-.020,0,0])
  path_check('r',[(grasp+outside+[0,0,.025],rot,1.10,.065),(grasp+outside,rot,.45),(grasp,rot,.35),(grasp+[0,0,height-source[2]+.015],rot,.60),(destination+offset,carry,2.15,.025),(np.array([x-.010,BIN_Y+.060,RIM+.025])+offset,carry,.55),(OBSERVATION['r'],OBSERVATION_ROTATIONS['r'],1.0,.04)],f'right-{yaw}-{color}')
out.write_text(json.dumps(dict(grasp_cases=results,paths=paths),indent=2))
print('paths',json.dumps(paths,indent=2))
assert all(max(p['endpoint_errors_m'])<=.025 for p in paths), 'path has unreachable or unsettled endpoints'
assert all(p['max_joint_speed_rad_s']<=1.400001 and p['max_joint_acceleration_rad_s2']<=5.000001 for p in paths), 'joint rate limit failed'
assert all(p['max_wrist_deg']<=16.01 for p in paths), 'wrist command overshoot is too large'

assert all(p["max_wrist_deg"]<=16.01 for p in paths if p["side"]=="r"), "right wrist bends too far"
