"""Audit boundary layouts and complete low approaches against native geometry.

Run: python3 check_task2_approach.py FRAMES_JSON OUTPUT_JSON
This is sampled verification, not a continuous-space proof.
"""
import json,sys,itertools,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from robot_competition.tasks.food_boxes import Scene,GRASP_ROTATION
from robot_competition.tasks.nest_action import GRIP_OFFSET,APPROACH_OFFSET,approach_yaw,yaw_matrix
frames=json.loads(Path(sys.argv[1]).read_text())
s=Scene(47);xml=ET.fromstring(s.xml)
for b in xml.find("worldbody").iter("body"):
 if b.get("name","").startswith(("zarm_r4","zarm_r5","zarm_r6","zarm_r7")):
  for g in b.findall("geom"):g.set("contype","2");g.set("conaffinity","1")
 if b.get("name","").startswith("box"):
  for g in b.findall("geom"):
   if g.get("contype")!="0":g.set("margin",".005")
s.model=m=mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding="unicode"))
s.data=d=mujoco.MjData(m);s.ikdata=mujoco.MjData(m)
ready=np.array(frames[0]["qpos"]);opened=np.array(min(frames,key=lambda f:abs(f["elapsed"]-5))["qpos"])
boxids={m.body("box"+str(i)).id:i for i in range(3)}
hand={m.body(i).id for i in range(m.nbody) if m.body(i).name.startswith(("zarm_r4","zarm_r5","zarm_r6","zarm_r7","r_f_","r_b_"))}
fingers=set(s.grip_bodies)
centers=np.array([[.42,-.1,.78],[.56,-.22,.78],[.42,-.4,.78]])
offsets=[np.array([x,y,0]) for x,y in [(0,0),(-.015,-.015),(-.015,.015),(.015,-.015),(.015,.015)]]
report={"samples":0,"violations":[],"private_audit_forearm_collision":True}

report["no_path"]=[]
report["layouts"]={}
report["max_ik_error_m"]=0.
report["min_torso_m"]=report["min_table_m"]=.005
trace=np.zeros(6)
torso=int(m.body("base_link").geomadr[0])
table=m.geom("table").id
handgeoms=[g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in hand]
report["angles"]=[]
for source in range(3):
 others=[i for i in range(3) if i!=source]
 for offset,shifts,stacked in itertools.product(offsets,itertools.product(offsets,repeat=2),(None,*others)):
  p=centers[source]+offset
  d.qpos[:]=ready
  for j in range(m.njnt):
   if m.joint(j).name.startswith(("r_f_","r_b_")):
    q=m.jnt_qposadr[j];d.qpos[q]=opened[q]
  d.qpos[s.box_q[source]:s.box_q[source]+3]=p+[0,0,.0005]
  for i,shift in zip(others,shifts):d.qpos[s.box_q[i]:s.box_q[i]+3]=centers[i]+shift+[0,0,.0005]
  if stacked is not None:
   donor=next(i for i in others if i!=stacked)
   d.qpos[s.box_q[donor]:s.box_q[donor]+3]=d.qpos[s.box_q[stacked]:s.box_q[stacked]+3]+[0,0,.027]
  mujoco.mj_fwdPosition(m,d)
  state=s.state()
  key=str(state["boxes"])
  report["layouts"].setdefault(key,[])
  try:angle=approach_yaw(p,state,{source})
  except RuntimeError:
   report["no_path"].append(dict(source=source,stacked=stacked,point=p.tolist(),neighbors=state["boxes"]))
   continue
  report["layouts"][key].append(source)
  report["angles"].append(float(np.rad2deg(angle)))
  if "--quick" in sys.argv:continue
  s.ik_targets.clear();rotation=yaw_matrix(angle)
  origin=np.array([.4,-.2,1.06])
  for phase,target in [("approach",p+rotation@(GRIP_OFFSET+APPROACH_OFFSET)),
                       ("lower",p+rotation@(GRIP_OFFSET+[-.08,0,0])),
                       ("reach",p+rotation@GRIP_OFFSET)]:
   for alpha in np.linspace(0,1,16):
    goal=origin+alpha*(target-origin)
    q=s.ik("r",goal,iterations=100,rotation=rotation@GRASP_ROTATION)
    d.qpos[s.arm_q[7:]]=q
    mujoco.mj_fwdPosition(m,d)
    report["samples"]+=1
    error=float(np.linalg.norm(d.site_xpos[m.site("r_push").id]-goal))
    report["max_ik_error_m"]=max(error,report["max_ik_error_m"])
    if error>.003:report["violations"].append(dict(kind="IK",error=error))
    for geom in handgeoms:
     for other,key in ((torso,"min_torso_m"),(table,"min_table_m")):
      distance=float(mujoco.mj_geomDistance(m,d,geom,other,.005,trace))
      report[key]=min(distance,report[key])
      if distance<.002:report["violations"].append(dict(kind=key,distance=distance))

    for c in d.contact:
     a,b=(int(m.geom_bodyid[g]) for g in (c.geom1,c.geom2))
     if a in boxids and b in hand:a,b=b,a
     if a not in hand or b not in boxids:continue
     intended=boxids[b]==source and a in fingers and phase=="reach" and alpha>.8
     if c.dist < (-.001 if intended else .002):
      report["violations"].append(dict(source=source,point=p.tolist(),phase=phase,alpha=float(alpha),
         hand=m.body(a).name,box=boxids[b],distance=float(c.dist),angle=float(angle),
         neighbors=[(centers[i]+shift).tolist() for i,shift in zip(others,shifts)]))
   origin=target
report["blocked_layouts"]=[key for key,sources in report["layouts"].items() if not sources]
report["layout_count"]=len(report.pop("layouts"))
Path(sys.argv[2]).write_text(json.dumps(report,indent=2))
print("samples",report["samples"],"violations",len(report["violations"]),"no_path",len(report["no_path"]));print("angles",sorted(set(round(x,2) for x in report["angles"])))
if report["violations"] or report["blocked_layouts"]:
 print(json.dumps(report["violations"][:5]));sys.exit(1)
