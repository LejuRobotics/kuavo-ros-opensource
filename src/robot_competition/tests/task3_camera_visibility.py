#!/usr/bin/env python3
"""Offline segmentation audit of thumb visibility; does not run physics."""
import argparse,json,os
os.environ.setdefault("MUJOCO_GL","egl")
from pathlib import Path
import mujoco,numpy as np
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--scene',type=Path,required=True)
p.add_argument('--trace',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
m=mujoco.MjModel.from_xml_path(str(a.scene.resolve()));d=mujoco.MjData(m)
# Avoid multisample blending of integer segmentation ids in MuJoCo 3.1.
m.vis.quality.offsamples=0
renderer=mujoco.Renderer(m,480,640);renderer.enable_segmentation_rendering()
thumbs={s:[i for i in range(m.ngeom) if m.body(m.geom_bodyid[i]).name.startswith(s+'_thumb')] for s in 'lr'}
maximum={s:0 for s in 'lr'};frames=0;worst={}
def check(label):
 global frames
 mujoco.mj_forward(m,d)
 for side in 'lr':
  renderer.update_scene(d,camera=side+'_wrist');image=renderer.render()
  mask=np.isin(image[:,:,0],thumbs[side])&(image[:,:,1]==mujoco.mjtObj.mjOBJ_GEOM)
  pixels=int(mask.sum())
  if pixels>maximum[side]:maximum[side]=pixels;worst[side]=label
  frames+=1
for line in a.trace.read_text().splitlines():
 row=json.loads(line);d.qpos[:]=row['q'];d.mocap_pos[:]=row['m'];check(row['time'])
# Exercise the full two-thumb-joint command range, independent of arm posture.
for x in np.linspace(0,1,5):
 for y in np.linspace(0,1,5):
  for side in 'lr':
   joints=[j for j in range(m.njnt) if m.body(m.jnt_bodyid[j]).name.startswith(side+'_thumb')]
   for j,u in zip(joints,(x,y)):d.qpos[m.jnt_qposadr[j]]=m.jnt_range[j,0]+u*np.ptp(m.jnt_range[j])
  check('thumb-range '+str((x,y)))
renderer.close()
report=dict(frames=frames,max_thumb_pixels=maximum,worst=worst,width=640,height=480,
            passed=not any(maximum.values()))
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)
raise SystemExit(0 if report['passed'] else 1)
