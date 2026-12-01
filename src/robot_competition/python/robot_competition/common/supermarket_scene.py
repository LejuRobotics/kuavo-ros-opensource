"""Lightweight retail scenery. All decoration is static and non-colliding."""
from pathlib import Path
import xml.etree.ElementTree as ET
from .warehouse_scene import WORK_ZONE_X, WORK_ZONE_Y


def add_supermarket(root):
    asset, world = root.find("asset"), root.find("worldbody")
    def add(parent, tag, **attrs):
        return ET.SubElement(parent, tag, {k: str(v) for k,v in attrs.items()})
    def box(name, pos, size, rgba=".8 .82 .80 1", **attrs):
        return add(world, "geom", name="retail_"+name, type="box",
                   pos=" ".join(map(str,pos)), size=" ".join(map(str,size)),
                   rgba=rgba, contype="0", conaffinity="0", group="2", **attrs)
    # Retain the work-zone light's neutral ceiling material and shadow aperture.
    add(asset,"material",name="warehouse_white",rgba=".83 .85 .86 1")
    floor = world.find("geom[@name='floor']")
    floor.attrib.update(size="5 5 .1", rgba=".74 .75 .76 1")
    box("back",(-3.05,.15,1.7),(.05,3.45,1.7),".93 .91 .86 1")
    box("front",(4.05,.15,1.7),(.05,3.45,1.7),".93 .91 .86 1")
    box("side_left",(.5,-3.35,1.7),(3.6,.05,1.7),".86 .87 .88 1")
    box("side_right",(.5,3.65,1.7),(3.6,.05,1.7),".86 .87 .88 1")
    box("ceiling",(.5,.15,3.45),(3.6,3.55,.05))
    for x in WORK_ZONE_X:
        box("zone_x"+str(x),(x,-.05,.0015),(.012,1.10,.0005),"1 1 1 1")
    for y in WORK_ZONE_Y:
        box("zone_y"+str(y),(.30,y,.0015),(1.,.012,.0005),"1 1 1 1")
    directory=Path(__file__).resolve().parents[3]/"assets/supermarket"
    for label in ("products","food","checkout"):
        add(asset,"texture",name="retail_"+label,type="2d",file=str(directory/(label+".png")))
        add(asset,"material",name="retail_"+label,texture="retail_"+label,specular="0",shininess="0")
    # One textured front per bay replaces dozens of individually rendered products.
    for i,y in enumerate((-1.35,1.1)):
        box("shelf"+str(i),(-2.6,y,.95),(.23,.80,.95),".67 .69 .72 1")
        box("goods"+str(i),(-2.365,y,1.02),(.75,.78,.003),"1 1 1 1",material="retail_products",xyaxes="0 1 0 0 0 1")
        for z in (.26,.78,1.30,1.82):
            box("ledge"+str(i)+str(z),(-2.31,y,z),(.08,.80,.018),".86 .87 .88 1")
        box("food_sign"+str(i),(-2.35,y,2.08),(.80,.14,.015),"1 1 1 1",material="retail_food",xyaxes="0 1 0 0 0 1")
    box("counter",(.1,2.4,.44),(.65,.4,.44),".78 .79 .81 1")
    box("counter_top",(.1,2.4,.90),(.69,.44,.025),".94 .94 .92 1")
    box("terminal",(.1,2.45,1.10),(.13,.10,.17),".16 .17 .19 1")
    box("checkout_sign",(.1,3.57,1.85),(.65,.16,.015),"1 1 1 1",material="retail_checkout",xyaxes="1 0 0 0 0 1")
    visual=root.find("visual")
    add(visual,"global",fovy="65")  # Spectator view only; fixed cameras keep their own intrinsics.
    visual.find("headlight").attrib.update(ambient=".50 .50 .50",diffuse=".10 .10 .10",specular=".05 .05 .05")
    add(visual,"quality",shadowsize="4096")
    visual.find("map").set("znear",".005")
    add(root,"statistic",extent="5",center=".3 0 1")
    world.find("light").attrib.update(pos="1 -1 2.85",dir="-.15 .1 -1",diffuse=".25 .25 .25",
        specular=".10 .10 .10",castshadow="true",directional="false",cutoff="75",exponent="2")
    add(world,"light",pos="-2 2 3.1",dir=".2 -.2 -1",diffuse=".25 .25 .25",
        specular="0 0 0",castshadow="false",directional="false",cutoff="85")
