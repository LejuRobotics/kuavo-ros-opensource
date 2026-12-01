#!/usr/bin/env python3
"""Isolated fixture mechanics: table, 6 kg scanner, 3 kg bin; no robot actions."""
import argparse, json
import xml.etree.ElementTree as ET
from pathlib import Path
import mujoco
import numpy as np
from robot_competition.tasks.parcels import Scene, TABLE, BIN_Y

def model(xml, impact=None):
    root=ET.fromstring(xml)
    for section in ("actuator","sensor","tendon","equality","keyframe"):
        for node in root.findall(section):root.remove(node)
    world=root.find("worldbody")
    for node in list(world):
        if node.get("name") not in ("table","floor","scanner_assembly","sorting_bin"):
            world.remove(node)
    contact=root.find("contact")
    for node in list(contact):
        if node.tag!="pair" or node.get("geom2")!="table":contact.remove(node)
    if impact:
        name,speed=impact
        x,y,direction=(.525,-.210,1.) if name=="scanner_assembly" else (.460,BIN_Y+.245,-1.)
        body=ET.SubElement(world,"body",name="test_pusher",pos=f"{x} {y} {TABLE+.030}")
        ET.SubElement(body,"freejoint",name="test_pusher_free")
        ET.SubElement(body,"geom",name="test_pusher_geom",type="sphere",size=".015",
                      mass="1",friction=".6 .005 .0001",rgba=".8 .2 .2 1")
    return mujoco.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))

def run(xml,name,force=0.,impact_speed=None):
    m=model(xml,(name,impact_speed) if impact_speed is not None else None)
    d=mujoco.MjData(m);bid=m.body(name).id
    # Park the test sphere clear of the table during settling.
    if impact_speed is not None:
        q=m.joint("test_pusher_free").qposadr[0]
        start=d.qpos[q:q+7].copy();d.qpos[q:q+3]=[-2,0,.02]
    mujoco.mj_step(m,d,nstep=2000)
    joint=m.joint("scanner_free" if name=="scanner_assembly" else "bin_free")
    q,v=joint.qposadr[0],joint.dofadr[0]
    initial=d.qpos[q:q+7].copy();max_displacement=0.;collision=False
    if impact_speed is not None:
        j=m.joint("test_pusher_free");a,b=j.qposadr[0],j.dofadr[0]
        d.qpos[a:a+7]=start;d.qvel[b:b+6]=0
        d.qvel[b+1]=impact_speed*(1 if name=="scanner_assembly" else -1)
    steps=10000 if not force and impact_speed is None else 2200
    for k in range(steps):
        d.xfrc_applied[bid,1]=force*(1 if name=="scanner_assembly" else -1) if k<150 else 0.
        mujoco.mj_step(m,d)
        max_displacement=max(max_displacement,float(np.linalg.norm(d.qpos[q:q+3]-initial[:3])))
        if impact_speed is not None:
            sphere=m.geom("test_pusher_geom").id
            collision |= any(sphere in c.geom and any(m.geom_bodyid[g]==bid for g in c.geom)
                             for c in d.contact)
    return dict(max_displacement_m=max_displacement,final_displacement_m=float(np.linalg.norm(d.qpos[q:q+3]-initial[:3])),
                final_speed_m_s=float(np.linalg.norm(d.qvel[v:v+3])),collision=collision,
                final_position=d.qpos[q:q+3].tolist())

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--output",type=Path,required=True);args=p.parse_args()
    scene=Scene(47);report={"setup":"isolated fixture mechanics, no robot or action controller","results":{}}
    for name,small,strong in (("sorting_bin",5.,40.),("scanner_assembly",10.,70.)):
        cases={"rest":run(scene.xml,name),"small_force":run(scene.xml,name,small),
               "strong_force":run(scene.xml,name,strong),"small_collision":run(scene.xml,name,impact_speed=.5),
               "strong_collision":run(scene.xml,name,impact_speed=3.)}
        report["results"][name]=cases
        print(name,json.dumps(cases),flush=True)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2))
    for name,c in report["results"].items():
        assert c["rest"]["max_displacement_m"]<.002,(name,"rest")
        assert c["small_force"]["max_displacement_m"]<.002,(name,"small force")
        assert c["strong_force"]["max_displacement_m"]>.01,(name,"strong force")
        assert c["strong_collision"]["collision"] and c["strong_collision"]["max_displacement_m"]>.005,(name,"collision")
    report["passed"]=True;args.output.write_text(json.dumps(report,indent=2))
