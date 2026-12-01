"""Audit measured Task3 wrists, descent contacts and strict handover from a rollout."""
import argparse,json,re
from pathlib import Path
import mujoco,numpy as np
p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);a=p.parse_args()
r=json.loads((a.folder/'report.json').read_text());rows=json.loads((a.folder/'trace.json').read_text())
m=mujoco.MjModel.from_xml_path(str(Path(r['run_dir'])/'scene.xml'));d=mujoco.MjData(m)
phases=[(side,phase,int(i),float(t)) for side,phase,i,t in
        re.findall(r'动作阶段 ([lr]) (\S+) (\d+) ([0-9.]+)',(a.folder/'action.log').read_text())]
starts=[x for x in phases if x[1]=='开始取件'];sequence=[]
for index,current in enumerate(starts[1:],1):
 previous=starts[index-1];returned=[x for x in phases if x[0]==previous[0] and x[1]=='观察位到位' and x[2]==previous[2] and previous[3]<=x[3]<=current[3]]
 sequence.append(dict(previous=previous,current=current,returned=bool(returned)))
angles={}
combined={}
for side in 'lr':
 ids=[m.joint('zarm_'+side+str(n)+'_joint').qposadr[0] for n in (6,7)]
 values=np.array([row['q'] for row in rows])[:,ids]
 angles[side]=np.max(np.abs(np.rad2deg(values)),axis=0).tolist()
 combined[side]=float(np.rad2deg(np.arccos(np.cos(values[:,0])*np.cos(values[:,1]))).max())
pre_grasp_thumb_contacts=[]
for side,phase,i,start in starts:
 end=next((x[3] for x in phases if x[0]==side and x[1]=='闭合夹持' and x[2]==i and x[3]>start),rows[-1]['time'])
 for row in rows:
  if start<=row['time']<end and any([side,'thumb'] in c for c in row['state']['finger_contacts']):
   pre_grasp_thumb_contacts.append(dict(side=side,parcel=i,time=row['time']))
descents=[]
for side,phase,i,start in phases:
 if phase!='垂直下降':continue
 end=next((x[3] for x in phases if x[0]==side and x[1]=='闭合夹持' and x[2]==i and x[3]>start),rows[-1]['time'])
 selected=[row for row in rows if start<=row['time']<end]
 thumb_rows=[row['time'] for row in selected if any([side,'thumb'] in contacts for contacts in row['state']['finger_contacts'])]
 thumbs=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith(side+'_thumb') and m.geom_contype[g]]
 bags=[m.geom(name+str(j)).id for j in range(3) for name in ('mailer','near','far')]
 gaps=[]
 for row in selected:
  d.qpos[:]=row['q'];mujoco.mj_forward(m,d)
  gaps.append(min(mujoco.mj_geomDistance(m,d,g,b,.10,None) for g in thumbs for b in bags))
 descents.append(dict(side=side,parcel=i,start=start,end=end,frames=len(selected),minimum_thumb_distance_m=min(gaps) if gaps else None,thumb_contact_times=thumb_rows))
collisions=[]
unintended_contacts=[]
parcel_geoms={m.geom(part+str(i)).id:i for i in range(3) for part in ("mailer","near","far")}
for row in rows[::2]:
 d.qpos[:]=row['q'];d.mocap_pos[:]=row['m'];d.mocap_quat[:]=row['mq'];mujoco.mj_forward(m,d)
 for c in d.contact:
  names=[m.body(m.geom_bodyid[g]).name for g in c.geom]
  def side(name):return 'l' if name.startswith(('zarm_l','l_')) else 'r' if name.startswith(('zarm_r','r_')) else ''
  if {side(n) for n in names}=={'l','r'} and c.dist<0:collisions.append(dict(time=row['time'],bodies=names,depth=float(c.dist)))
  current=next((x for x in reversed(starts) if x[3]<=row['time']),None)
  if current and c.dist<0:
   for g,other in ((c.geom1,c.geom2),(c.geom2,c.geom1)):
    arm=side(m.body(m.geom_bodyid[other]).name)
    if g in parcel_geoms and arm and (arm!=current[0] or parcel_geoms[g]!=current[2]):
     unintended_contacts.append(dict(time=row['time'],arm=arm,parcel=parcel_geoms[g],bodies=names))
from robot_competition.tasks.parcels import OBSERVATION,OBSERVATION_ROTATIONS
from scipy.spatial.transform import Rotation
# Validate terminal return even when completion stops the script before its log.
d.qpos[:]=rows[-1]['q'];mujoco.mj_forward(m,d)
final_observation={}
for side in 'lr':
 site=d.site(side+'_push')
 final_observation[side]=bool(np.linalg.norm(site.xpos-OBSERVATION[side])<.022 and
     Rotation.from_matrix(OBSERVATION_ROTATIONS[side]@site.xmat.reshape(3,3).T).magnitude()<np.deg2rad(9.))
views=[]
for side,phase,i,t in phases:
 if phase!='观察位到位':continue
 row=min(rows,key=lambda r:abs(r['time']-t));d.qpos[:]=row['q'];mujoco.mj_forward(m,d)
 if side=='l':
  remaining=[x[2] for x in starts if x[0]=='l' and x[3]>t]
  points=[np.array(row['state']['boxes'][j])+[0,0,.023] for j in remaining]
 else:
  scan=d.geom('scanner');points=[scan.xpos+scan.xmat.reshape(3,3)@np.array([x,y,.006]) for x in (-.06,0,.06) for y in (-.06,0,.06)]
 camera=d.camera(side+'_wrist');fov=np.tan(np.deg2rad(m.camera(side+'_wrist').fovy[0]/2));visible=[]
 for point in points:
  local=camera.xmat.reshape(3,3).T@(point-camera.xpos)
  in_frame=bool(local[2]<0 and np.max(np.abs(local[:2]/(-local[2]))/[fov*4/3,fov])<.98)
  v=point-camera.xpos;distance=np.linalg.norm(v);v/=distance;gid=np.zeros(1,np.int32)
  hit=mujoco.mj_ray(m,d,camera.xpos+v*.012,v,np.array([1,1,1,0,0,0],np.uint8),1,-1,gid)
  visible.append(bool(in_frame and (hit<0 or hit>=distance-.03)))
 views.append(dict(side=side,time=t,targets=len(points),visible=visible))
out=dict(observation_views=views,final_observation=final_observation,seed=r['seed'],success=r['success'],wrist_max_deg=angles,combined_wrist_max_deg=combined,sequence=sequence,descents=descents,inter_arm_contacts=collisions,unintended_parcel_contacts=unintended_contacts,pre_grasp_thumb_contacts=pre_grasp_thumb_contacts)
out['passed']=bool(all(all(v['visible']) for v in views) and all(final_observation.values()) and r['success'] and len(starts)==6 and all(x['returned'] for x in sequence)
   and max(combined.values())<=25. and len(descents)==6
   and all(x['frames'] and not x['thumb_contact_times'] and x['minimum_thumb_distance_m']>=0. for x in descents) and not collisions and not unintended_contacts and not pre_grasp_thumb_contacts)
(a.folder/'sequence-audit.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,ensure_ascii=False,indent=2))
raise SystemExit(0 if out['passed'] else 1)
