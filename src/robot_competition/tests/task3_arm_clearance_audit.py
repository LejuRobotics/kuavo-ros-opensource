"""Check sampled physical arm geometry and right observation clearance; not a per-step contact log."""
import json,sys,re,numpy as np,mujoco
from pathlib import Path
folder=Path(sys.argv[1]);report=json.loads((folder/'report.json').read_text());rows=json.loads((folder/'trace.json').read_text());m=mujoco.MjModel.from_xml_path(str(Path(report['run_dir'])/'scene.xml'));d=mujoco.MjData(m)
arms={s:[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith((s+'_','zarm_'+s))] for s in 'lr'}
scan=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name=='scanner_assembly' and m.geom_contype[g]]
minimum=1.;nearest=None;observed=[];phases=[(s,p,float(t)) for s,p,_,t in re.findall(r'动作阶段 ([lr]) (\S+) (\d+) ([0-9.]+)',(folder/'action.log').read_text())]
for row in rows:
 d.qpos[:]=row['q'];mujoco.mj_forward(m,d)
 for a in arms['l']:
  for b in arms['r']:
   # Bounding spheres skip distant mesh pairs before the convex distance query.
   if np.linalg.norm(d.geom_xpos[a]-d.geom_xpos[b])-m.geom_rbound[a]-m.geom_rbound[b]>=minimum:continue
   distance=mujoco.mj_geomDistance(m,d,a,b,minimum,None)
   if distance<minimum:minimum=float(distance);nearest=dict(time=row['time'],geoms=[m.geom(g).name for g in (a,b)],bodies=[m.body(m.geom_bodyid[g]).name for g in (a,b)])
 for side,phase,t in phases:
  if side=='r' and phase=='观察位到位' and abs(row['time']-t)<.025:
   observed.append(dict(time=row['time'],scanner_gap=min(mujoco.mj_geomDistance(m,d,g,b,1.,None) for g in arms['r'] for b in scan)))
out=dict(minimum_inter_arm_distance=minimum,nearest=nearest,right_observation=observed,physical_samples=len(rows),success=report.get('success'))
out['passed']=bool(rows and minimum>.03 and observed and all(r['scanner_gap']>.10 for r in observed))
(folder/'arm-clearance-audit.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))

raise SystemExit(0 if out["passed"] else 1)
