"""Read-only workspace audit using recorded real robot/linkage states.

Run in the competition container:
  python3 src/robot_competition/tests/check_task2_workspace.py FRAMES_JSON OUTPUT_JSON
Checks boundary/interior samples, not a formal continuous-space dynamics proof.
"""
import itertools,json,sys
from pathlib import Path
import mujoco
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from robot_competition.tasks.food_boxes import Scene,GRASP_ROTATION,HEIGHT,TABLE_Z
from robot_competition.tasks.nest_action import GRIP_OFFSET,APPROACH_OFFSET,approach_yaw,yaw_matrix

frames=json.loads(Path(sys.argv[1]).read_text())
scene=Scene(47)
m,d=scene.model,scene.data
ready=np.asarray(frames[0]["qpos"])
assert ready.shape==d.qpos.shape
opened=np.asarray(min(frames,key=lambda f:abs(f["elapsed"]-5))["qpos"])
hand=[g for g in range(m.ngeom) if m.body(int(m.geom_bodyid[g])).name.startswith(
    ("zarm_r4","zarm_r5","zarm_r6","zarm_r7","r_f_","r_b_"))]
torso=int(m.body("base_link").geomadr[0])
table=m.geom("table").id
site=m.site("r_push").id
trace=np.zeros(6)
report={"method":"sampled IK and 5 mm proximity queries; no continuous-space guarantee",
        "samples":0,"max_ik_error_m":0.,"min_torso_m":.005,"min_table_m":.005,
        "violations":[],"cases":[]}
def reset():
 d.qpos[:]=ready
 for j in range(m.njnt):
  if m.joint(j).name.startswith(("r_f_","r_b_")):
   q=m.jnt_qposadr[j];d.qpos[q]=opened[q]
 for q in scene.box_q:d.qpos[q:q+3]=[3,3,3]
 scene.ik_targets.clear()
def check(point,angle,label):
 rotation=yaw_matrix(angle)@GRASP_ROTATION
 q=scene.ik("r",point,iterations=100,rotation=rotation)
 d.qpos[scene.arm_q[7:]]=q
 mujoco.mj_forward(m,d)
 error=float(np.linalg.norm(d.site_xpos[site]-point))
 report["max_ik_error_m"]=max(report["max_ik_error_m"],error)
 report["samples"]+=1
 if error>.003:
  report["violations"].append(dict(case=label,kind="IK",error=error,point=point.tolist()))
 for geom in hand:
  for other,key in ((torso,"min_torso_m"),(table,"min_table_m")):
   # Larger distance cutoffs gave spurious negative mesh distances in this
   # installed MuJoCo build, contradicted by vertices and real contacts.
   distance=float(mujoco.mj_geomDistance(m,d,geom,other,.005,trace))
   report[key]=min(report[key],distance)
   if distance<.002:
    report["violations"].append(dict(case=label,kind=key,distance=distance,
       body=m.body(int(m.geom_bodyid[geom])).name,point=point.tolist()))
points=[np.array([x+dx,y+dy,TABLE_Z]) for x,y in ((.42,-.10),(.56,-.22),(.42,-.40))
        for dx,dy in ((0,0),(-.015,-.015),(-.015,.015),(.015,-.015),(.015,.015))]
# Derive all chosen approach angles from boundary layouts, including a
# completed two-bucket stack at either neighbour before the second pickup.
angles=[set() for _ in points]
for index,p in enumerate(points):
 region=index//5
 others=[i for i in range(3) if i!=region]
 for neighbors in itertools.product(range(5),repeat=2):
  for stacked in (None,*others):
   reset()
   d.qpos[scene.box_q[region]:scene.box_q[region]+3]=p
   for i,k in zip(others,neighbors):
    d.qpos[scene.box_q[i]:scene.box_q[i]+3]=points[i*5+k]
   if stacked is not None:
    donor=next(i for i in others if i!=stacked)
    d.qpos[scene.box_q[donor]:scene.box_q[donor]+3]=d.qpos[scene.box_q[stacked]:scene.box_q[stacked]+3]+[0,0,.027]
   mujoco.mj_forward(m,d)
   try:angles[index].add(approach_yaw(p,scene.state(),{region}))
   except RuntimeError:pass  # Rejected approaches are never executed.
lift_states={}
for index,p in enumerate(points):
 for angle in sorted(angles[index]):
  reset();rotation=yaw_matrix(angle)
  origin=np.array([.4,-.2,1.06])
  check(origin,angle,["orient",index,angle])
  for phase,target in (("approach",p+rotation@(GRIP_OFFSET+APPROACH_OFFSET)),
                       ("lower",p+rotation@(GRIP_OFFSET+[-.08,0,0])),
                       ("reach",p+rotation@GRIP_OFFSET),
                       ("lift",p+rotation@GRIP_OFFSET+[0,0,HEIGHT+.055])):
   for alpha in np.linspace(0,1,16):
    check(origin+alpha*(target-origin),angle,[phase,index,angle])
   origin=target
  lift_states[index,angle]=d.qpos.copy()
for i,j in itertools.permutations(range(len(points)),2):
 if i//5==j//5:continue
 source,destination=points[i].copy(),points[j].copy()
 for a0,a1 in itertools.product(sorted(angles[i]),sorted(angles[j])):
  for height in (TABLE_Z+HEIGHT+.035,TABLE_Z+HEIGHT+.085):
   source[2]=destination[2]=height
   for radial,zoffset in itertools.product((-.015,.015),repeat=2):
    d.qpos[:]=lift_states[i,a0]
    scene.ik_targets.clear()
    local=GRIP_OFFSET+[radial,0,zoffset]
    for alpha in np.linspace(0,1,9):
     angle=a0+(a1-a0)*alpha
     point=source+(destination-source)*alpha+yaw_matrix(angle)@local
     check(point,angle,["transfer",i,j,height,radial,zoffset])
    report["cases"].append([i,j,height,radial,zoffset])
Path(sys.argv[2]).write_text(json.dumps(report,indent=2))
print(json.dumps({k:v for k,v in report.items() if k not in ("violations","cases")}))
print("transfer cases",len(report["cases"]),"violations",len(report["violations"]))
if report["violations"]:sys.exit(1)
