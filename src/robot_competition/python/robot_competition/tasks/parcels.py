"""Task 3. x points away from the robot, positive y is its left."""
import random
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .appearance import choose_light, add_workzone_light
from .conveyor import Scene as BipedScene, JOINT_NAMES, robot_xml, element
from ..common.warehouse_scene import add_warehouse
from .conveyor import HOME_ROTATIONS as PALM_DOWN

FINGERS = ("thumbCMC", "thumbMCP", "indexMCP", "indexPIP", "middleMCP", "middlePIP",
           "ringMCP", "ringPIP", "littleMCP", "littlePIP")
NAMES = JOINT_NAMES[:28] + [s+"_"+j for s in "lr" for j in FINGERS]
LIMIT = 60.
EVAL_LIMIT = 70.
TABLE = .78
SCAN = np.array([.425, .005, TABLE+.046])
BIN_Y = -.530
BINS = {"red": .583, "green": .337}
HALF = np.array([.095, .039, .023])
BIN_HALF = np.array([.117, .204])
FLOOR, RIM = TABLE+.009, TABLE+.120
HOME = {"l": np.array([.37, .27, 1.01]), "r": np.array([.37, -.27, 1.01])}
HOME_ROTATIONS = {s: np.array([[0.,0.,-1.],[0.,1.,0.],[1.,0.,0.]]) for s in "lr"}
COLORS = {"orange": ".98 .38 .07", "lime": ".65 .90 .09", "blue": ".13 .66 .96",
          "violet": ".65 .34 .95", "yellow": ".96 .81 .12", "pink": ".92 .31 .55"}


def layout(seed):
    rng = random.Random("parcel-layout:"+str(seed))
    points = np.array([[.205, .400], [.340, .400], [.475, .400]])
    points += [[rng.uniform(-.008,.008), rng.uniform(-.012,.012)] for _ in points]
    points = points[rng.sample(range(3), 3)]
    colors = random.Random("parcel-colors:"+str(seed)).sample(list(COLORS),3)
    scan = random.Random("parcel-scan:"+str(seed))
    return points, colors, [scan.choice(("red","green")) for _ in points]


MAX_GRASP_TILT_DEG = 45.


def palm_tilt(side, wrist_rotation):
    """Zero when the palmar surface faces the table. Inspire hands are mirrored."""
    sign = -1 if side == "l" else 1
    return float(np.rad2deg(np.arccos(np.clip(-sign*wrist_rotation[2,1], -1., 1.))))


# Wrist offsets from the measured parcel centre, calibrated from opposing pads.
# Euler angles use world ZYX. Finger channels are thumb, opposition and four fingers.
BODY_WRIST = {'l': (-0.123255, 0.041858, 0.128965), 'r': (-0.120853, -0.043628, 0.130841)}
BODY_ANGLES = {'l': (-0.241695, 0.431751, -0.102793), 'r': (0.258639, 0.498402, 0.1258)}
BODY_OPEN = {'l': (1, 100, 7, 7, 7, 7), 'r': (1, 100, 7, 7, 7, 7)}
BODY_CLOSED = {'l': (100, 100, 45, 45, 45, 45), 'r': (100, 100, 45, 45, 45, 45)}
# Position IK must control the actual pinch centre when wrist rotation is limited.
# Keep the same physical home wrist pose despite changing this nonphysical site.
HAND_POINTS = {}
for _side in "lr":
    _grasp_rotation=Rotation.from_euler("ZYX",BODY_ANGLES[_side]).as_matrix()@PALM_DOWN[_side]
    HAND_POINTS[_side]=-_grasp_rotation.T@np.asarray(BODY_WRIST[_side])
    HOME[_side]+=HOME_ROTATIONS[_side]@(HAND_POINTS[_side]-np.array([0.,0.,-.225]))


# Empty-hand observation poses keep the elbows down and near the torso while
# the native wrist cameras see the next parcel / scanner. Angles are world ZYX.
OBSERVATION_ROTATIONS = {
    side: Rotation.from_euler("ZYX", angles, degrees=True).as_matrix()
    for side, angles in {"l": (-81.376346, -5.347487, 65.147042),
                         "r": (152.175641, -36.175623, -103.515914)}.items()}
OBSERVATION = {side: np.array([.10, .44, 1.04] if side=="l" else [.2775, -.3372, 1.0762])
               + OBSERVATION_ROTATIONS[side] @ HAND_POINTS[side] for side in "lr"}


def can_retry_grasp(side, position, rotation, speed, elapsed, remaining, scanner_active, scanner_pose=None):
    """One retry only on a settled, reachable support, within the task time budget."""
    p=np.asarray(position)
    if not np.all(np.isfinite(p)) or LIMIT-elapsed < 5.5+7.*remaining:
        return False
    if speed[0]>.04 or speed[1]>.3 or rotation[2][2]<np.cos(np.deg2rad(15)):
        return False
    if side=="l":
        return bool(.17<p[0]<.52 and .35<p[1]<.45 and abs(p[2]-(TABLE+.024))<.015)
    if scanner_pose is None:
        local=p-SCAN
    else:
        local=(p-np.asarray(scanner_pose["position"]))@np.asarray(scanner_pose["rotation"])
        local[2]-=scanner_pose["half"][2]
    return bool(scanner_active and .28<p[0]<.55 and abs(p[1])<.18 and
                np.all(np.abs(local[:2])<.10) and abs(local[2]-.024)<.015)


def vector(values):
    return " ".join(map(str, values))


def scene_xml(points, colors, light):
    root = robot_xml(100049, NAMES)
    root.set("model", "快递袋分拣")
    for side in "lr":
        root.find(".//site[@name='"+side+"_push']").set("pos",vector(HAND_POINTS[side]))
    # Same sole/ground contact properties as the validated 4pro double-support task.
    contact=dict(condim="4",friction=".6 .005 .0001",solref=".01 1",solimp=".99 .99 .01")
    root.find(".//geom[@name='floor']").attrib.update(contact)
    for side in "lr":
        foot=root.find(".//body[@name='leg_"+side+"6_link']")
        for pad in foot.findall("geom"):
            if pad.get("size")==".005" or pad.get("size")=="0.005":
                pad.attrib.update(contact)
    for j in NAMES[:28]:
        joint=root.find(".//joint[@name='"+j+"']")
        # Reflected motor inertia prevents folded shoulder axes from creating
        # a sub-millisecond damping mode in the sampled final-torque loop.
        # It adds joint inertia, not a pose constraint or an external support.
        if j.startswith("zarm_"):
            joint.set("armature", ".005" if j[-7:] in ("5_joint","6_joint","7_joint") else ".02")
        else:
            joint.set("armature", ".0001")
        if j.startswith("leg_"):
            joint.set("frictionloss",".01")
    for name in NAMES[28:]:
        root.find(".//joint[@name='"+name+"']").attrib.update(damping=".15", armature=".0005", solreflimit=".004 1", solimplimit=".99 .999 .001")
        root.find("actuator/motor[@joint='"+name+"']").attrib.update(ctrlrange="-.9 .9",forcerange="-.9 .9")
    world, asset = root.find("worldbody"), root.find("asset")
    def box(parent, name, pos, half, color, **kw):
        return element(parent,"geom",name=name,type="box",pos=vector(pos),size=vector(half),rgba=color,**kw)
    files = Path(__file__).resolve().parents[3]/"assets/parcel_sort"
    for name in ("roof","green","steel-brushed","scanner-surface",*colors):
        element(asset,"texture",name=name+"_texture",type="2d",file=str(files/(name+".png")))
        element(asset,"material",name=name+"_mat",texture=name+"_texture",specular=".16",shininess=".24")
    white="1 1 1 1"
    box(world,"table",(.525,.005,TABLE-.018),(.375,.955,.018),white,material="roof_mat")
    # Static dark green picking lane, with rails and a white stone centre worktop.
    box(world,"picking_lane",(.485,.598,TABLE+.001),(.323,.324,.001),white,material="green_mat")
    for i,y in enumerate((.274,.921)):
        box(world,"side_rail"+str(i),(.515,y,TABLE),(.296,.002,.005),".78 .80 .81 1")
    for i,(x,y) in enumerate((x,y) for x in (.221,.869) for y in (-.902,.912)):
        box(world,"leg"+str(i),(x,y,(TABLE-.036)/2),(.017,.017,(TABLE-.036)/2),white,material="steel-brushed_mat")
    for i,x in enumerate((.221,.869)):
        box(world,"crossbar"+str(i),(x,0,.27),(.014,.904,.014),white,material="steel-brushed_mat")
    for i,y in enumerate((-.902,.912)):
        box(world,"beam"+str(i),(.545,y,.27),(.324,.014,.014),white,material="steel-brushed_mat")
    # ICRA scene2 weight_plate / surface / hold / top, from the tabletop datum.
    box(world,"scanner_base",(.525,.005,TABLE+.020),(.230,.180,.020),".25 .34 .46 1")
    box(world,"scanner",SCAN-[0,0,.005],(.120,.120,.005),white,material="scanner-surface_mat")
    box(world,"scanner_post",(.725,.005,TABLE+.30),(.015,.06,.30),".92 .90 .85 1")
    box(world,"scanner_hood",(.603,.005,TABLE+.608),(.220,.120,.008),".94 .92 .88 1")
    # The original scanner has a downward-facing circular reader under its hood.
    element(world,"geom",name="reader",type="cylinder",pos=vector((.495,.005,TABLE+.590)),
            size=".060 .006",rgba=".10 .11 .12 1")
    box(world,"panel",(.385,.005,TABLE+.606),(.005,.036,.009),".10 .13 .14 1")
    for signal,rgba in (("red","1 .015 .008 1"),("green",".008 1 .08 1")):
        element(asset,"material",name=signal,rgba=rgba,emission=".85")
        body=element(world,"body",name="lamp_"+signal,mocap="true",pos=".378 .005 -1")
        element(body,"geom",type="ellipsoid",size=".003 .026 .006",material=signal,contype="0",conaffinity="0")
        # Expose the coloured underside of the reader only when scanning.
        element(body,"geom",type="cylinder",size=".053 .002",pos=".117 0 -.021",
                material=signal,contype="0",conaffinity="0")
        # A matching lens in the scanner's base keeps the result visible to wrists.
        element(body,"geom",type="ellipsoid",size=".003 .026 .006",pos="-.084 0 -.590",
                material=signal,contype="0",conaffinity="0")
    grey=".62 .64 .67 1"
    for shade,x in BINS.items():
        box(world,"floor_"+shade,(x,BIN_Y,FLOOR-.0045),(*BIN_HALF,.0045),grey)
    for k,x in enumerate((.214,.460,.706)):
        box(world,"bin_wall_x"+str(k),(x,BIN_Y,(RIM+TABLE)/2),(.006,.216,(RIM-TABLE)/2),grey)
    for k,y in enumerate((BIN_Y-.210,BIN_Y+.210)):
        box(world,"bin_wall_y"+str(k),(.460,y,(RIM+TABLE)/2),(.252,.006,(RIM-TABLE)/2),grey)
    parts=("body","near","far")
    for part in parts:
        element(asset,"mesh",name="mailer_"+part,scale="1 .65 1",file=str(files/("mailer-"+part+".obj")))
    for i,(xy,color) in enumerate(zip(points,colors)):
        b=element(world,"body",name="parcel"+str(i),pos=vector([*xy,TABLE+.024]),quat=".7071067812 0 0 .7071067812")
        element(b,"freejoint",name="parcel_free"+str(i))
        for part,mass in zip(parts,(.079,.003,.003)):
            name="mailer" if part=="body" else part
            element(b,"geom",name=name+str(i),type="mesh",mesh="mailer_"+part,mass=mass,material=color+"_mat",
                    friction="1.15 .008 .0003",condim="6",contype="1",conaffinity="3",priority="2",
                    solref=".006 1",solimp=".96 .995 .0006")
    # Append free bodies after parcels so existing robot/parcel joint addresses stay stable.
    # All pieces of each fixture share one body; the table stays fixed.
    contacts = root.find("contact")
    if contacts is None:
        contacts = element(root, "contact")
    fixtures = (
        ("scanner_assembly", "scanner_free", (.525, .005, TABLE),
         {"scanner_base": 4.5, "scanner": .25, "scanner_post": .7,
          "scanner_hood": .45, "reader": .08, "panel": .02}),
        ("sorting_bin", "bin_free", (.460, BIN_Y, TABLE),
         {"floor_red": .9, "floor_green": .9, "bin_wall_x0": .2,
          "bin_wall_x1": .2, "bin_wall_x2": .2, "bin_wall_y0": .3, "bin_wall_y1": .3}),
    )
    for name, joint, origin, masses in fixtures:
        body = element(world, "body", name=name, pos=vector(origin))
        element(body, "freejoint", name=joint)
        for geom_name, mass in masses.items():
            geom = world.find("geom[@name='"+geom_name+"']")
            world.remove(geom)
            geom.set("pos", vector(np.fromstring(geom.get("pos"), sep=" ") - origin))
            geom.attrib.update(mass=str(mass), friction=".6 .005 .0001", condim="4",
                               solref=".01 1", solimp=".99 .99 .01")
            body.append(geom)
            # Explicit pairing prevents the table's default friction overriding 0.6.
            element(contacts, "pair", geom1=geom_name, geom2="table", condim="4",
                    friction=".6 .6 .005 .0001 .0001", solref=".01 1", solimp=".99 .99 .01")
    element(root.find("visual"),"map",znear=".005")
    add_warehouse(root)
    add_workzone_light(root,light)
    return ET.tostring(root,encoding="unicode")


class Scene(BipedScene):
    joint_names=NAMES
    gripper_kp=4.
    resume_wbc_budget=True
    max_steps_per_command=1
    ready_hand_channels=(0, 100, 0, 0, 0, 0)
    channel_names=[s+"_"+n for s in "lr" for n in ("thumb","thumb_aux","index","middle","ring","pinky")]
    def __init__(self,seed=47,version=100049,time_limit=LIMIT):
        if version!=100049:
            raise ValueError("Task3 requires biped_s100049")
        self.seed,self.version,self.time_limit=seed,version,time_limit
        self.positions,self.colors,self.routes=layout(seed)
        self.spawn_x=self.positions[:,0]
        self.light=choose_light()
        self.xml=scene_xml(self.positions,self.colors,self.light)
        self.model=m=mujoco.MjModel.from_xml_string(self.xml)
        self.data,self.ikdata=mujoco.MjData(m),mujoco.MjData(m)
        self._init_robot_handles()
        self.ik_commands={}
        self.ik_steps={}
        self.ik_retry={}
        self.ik_ready={}
        self.finger_ranges=np.array([m.joint(n).range[1] for n in NAMES[28:]])
        self.ready_hand_q=self.finger_ranges*np.tile([1.,0.,0.,0.,0.,0.,0.,0.,0.,0.],2)
        self.scanner_q=m.joint("scanner_free").qposadr[0]
        self.box_bodies=[m.body("parcel"+str(i)).id for i in range(3)]
        self.parcel_geoms={m.geom(part+str(i)).id:i for i in range(3) for part in ("mailer","near","far")}
        # Use vertices from all three sections for scanner and bin containment.
        points=[]
        for gid,parcel in self.parcel_geoms.items():
            if parcel: continue
            mesh=m.geom_dataid[gid]
            begin,count=m.mesh_vertadr[mesh],m.mesh_vertnum[mesh]
            rotation=np.zeros(9)
            mujoco.mju_quat2Mat(rotation,m.geom_quat[gid])
            points.extend(m.mesh_vert[begin:begin+count]@rotation.reshape(3,3).T+m.geom_pos[gid])
        vertices=np.asarray(points)
        self.hull=vertices[ConvexHull(vertices).vertices]
        self.local_bounds=np.array([self.hull.min(0),self.hull.max(0)])
        self.hand_geoms={}
        for i in range(m.ngeom):
            n=m.body(int(m.geom_bodyid[i])).name
            if n[:2] in ("l_","r_") and any(d in n for d in ("thumb","index","middle","ring","little","palm")):
                self.hand_geoms[i]=(n[0],n.split("_")[1])
        self.spawned=[True]*3
        self.place_initial_parcels=False
        self.elapsed=0.
        self.task_started_at=None
        self.finished_elapsed=None
        self.steps=0
        self.running=self.done=False
        self.finish_at_observation=False
        self.completed_at_observation=False
        self.observation_ready_since=None
        self.events=np.zeros((3,5),dtype=bool)
        self.active=None
        self.took_from_table=[False]*3
        self.took_from_scanner=[False]*3
        self.timing=None
        mujoco.mj_forward(m,self.data)

    def ik(self, side, position, iterations=12, **kwargs):
        from .conveyor import rotation_error, PUSH_ROTATION
        indices=slice(0,7) if side=="l" else slice(7,14)
        qids=self.arm_q[indices]
        previous=self.ik_commands.get(side)
        previous_solution=self.ik_targets.get(side)
        # Planning limits keep wrist flexion moderate; physical joint limits
        # and the external eval joint-control interface remain unchanged.
        limits=self.model.jnt_range[self.arm_joints[indices]].copy()
        # Bound combined wrist bending too; reserve physical tracking margin below 25°.
        limits[5:,0]=np.maximum(limits[5:,0],np.deg2rad(-16.))
        limits[5:,1]=np.minimum(limits[5:,1],np.deg2rad(16.))
        # Exclude the raised-shoulder branch that folds the arm up during a
        # short observation-to-pick rotation; natural task poses remain inside.
        if side=="l":limits[1,1]=min(limits[1,1],np.deg2rad(75.))
        else:limits[1,0]=max(limits[1,0],np.deg2rad(-75.))
        # Keep a bent elbow; a straight-arm IK branch is singular during descent.
        limits[3,1]=min(limits[3,1],np.deg2rad(-35.))
        if side=="l":
            limits[4]=np.maximum(limits[4,0],np.deg2rad(-65.)),min(limits[4,1],np.deg2rad(65.))
        kwargs["joint_limits"]=limits
        position_weight=30. if side=="r" else 20.
        kwargs["position_weight"]=position_weight
        target=super().ik(side,position,iterations=iterations,**kwargs)
        if iterations<=3:
            site=self.model.site(side+"_push").id
            rotation=kwargs.get("rotation",PUSH_ROTATION)
            def residual(q):
                self.ikdata.qpos[qids]=q
                mujoco.mj_kinematics(self.model,self.ikdata)
                return np.linalg.norm(np.r_[position_weight*(self.ikdata.site_xpos[site]-position),
                    rotation_error(self.ikdata.site_xmat[site].reshape(3,3),rotation)])
            error=residual(target)
            retry=max(0,self.ik_retry.get(side,0)-1)
            if error>.025 and retry==0:
                # A loaded arm can also get stuck with a straight elbow. Solve
                # from a neutral seed, but retain the same velocity/acceleration
                # bounds on commands; changing an IK seed never jumps the robot.
                sign=1 if side=="l" else -1
                self.ik_targets[side]=self.ik_ready.get(side,
                    np.array([0.,.6*sign,-.3*sign,-1.4,-.5*sign,0.,0.])).copy()
                alternative=super().ik(side,position,iterations=60,**kwargs)
                if residual(alternative)<error*.95:
                    target=alternative
                retry=10
            self.ik_retry[side]=retry
        # Keep the solver branch separate from the rate-limited command. Feeding
        # the clipped command back into IK repeatedly traps it on the old branch.
        self.ik_targets[side]=target.copy()
        if iterations<=3 and previous is not None:
            delta=target-previous
            # Follow a moving IK goal, but brake relative motion before a stop.
            # A velocity cap alone overshoots the goal and reverses repeatedly.
            goal_step=np.zeros(7) if previous_solution is None else target-previous_solution
            goal_step*=min(1.,.028/max(float(np.max(np.abs(goal_step))),1e-12))
            error=delta-goal_step
            remaining=float(np.max(np.abs(error)))
            n=max(1.,np.ceil((np.sqrt(1+8*remaining/.002)-1)/2))
            approach=remaining/n+.002*(n-1)/2
            desired=goal_step+error*min(1.,approach/max(remaining,1e-12))
            desired*=min(1.,.028/max(float(np.max(np.abs(desired))),1e-12))
            # Brake before a joint boundary. Clipping position at the boundary
            # would stop a moving joint in one tick and violate acceleration.
            distance=np.maximum(0.,np.stack((previous-limits[:,0],limits[:,1]-previous)))
            braking_steps=np.maximum(1.,np.ceil((np.sqrt(1+8*distance/.002)-1)/2))
            braking=distance/braking_steps+.002*(braking_steps-1)/2
            desired=np.clip(desired,-braking[0],braking[1])
            # At the 50 Hz target loop, bound acceleration as well as speed.
            # A branch recovery must not reverse a full-speed joint in one tick.
            step=self.ik_steps.get(side,np.zeros(7))
            step=step+np.clip(desired-step,-.002,.002)
            physical=self.model.jnt_range[self.arm_joints[indices]]
            target=np.clip(previous+step,physical[:,0],physical[:,1])
            self.ik_steps[side]=target-previous
        self.ik_commands[side]=target.copy()
        return target

    def at_observation(self, side):
        site=self.model.site(side+"_push").id
        angle=Rotation.from_matrix(OBSERVATION_ROTATIONS[side] @
                                  self.data.site_xmat[site].reshape(3,3).T).magnitude()
        return bool(np.linalg.norm(self.data.site_xpos[site]-OBSERVATION[side])<.020
                    and angle<np.deg2rad(8.))

    def hand_channels(self,values):
        normalized=(100*np.clip(np.asarray(values)/self.finger_ranges,0,1)).reshape(2,10)
        return [float(x) for v in normalized for x in (v[1],v[0],*v[2:].reshape(4,2).mean(1))]

    def observe_contacts(self):
        contacts=[set() for _ in range(3)]
        for c in self.data.contact:
            if c.dist<=.0001:
                for g,other in ((c.geom1,c.geom2),(c.geom2,c.geom1)):
                    if g in self.parcel_geoms:
                        contacts[self.parcel_geoms[g]].add(int(other))
        return contacts

    def update_lamps(self):
        # Free-joint qpos is post-step; cached geom/body transforms lag integration.
        pose = self.data.qpos[self.scanner_q:self.scanner_q+7]
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, pose[3:])
        position = pose[:3] + rotation.reshape(3, 3) @ [-.147, 0., .604]
        for color in BINS:
            on = self.active is not None and self.routes[self.active] == color
            lamp = self.model.body("lamp_" + color).mocapid[0]
            self.data.mocap_pos[lamp] = position if on else [0., 0., -1.]
            self.data.mocap_quat[lamp] = pose[3:]

    def task_elapsed(self):
        if self.finished_elapsed is not None:
            return self.finished_elapsed
        return self.elapsed if self.task_started_at is None else max(0.,time.monotonic()-self.task_started_at)

    def finish(self):
        if self.finished_elapsed is None:
            self.finished_elapsed=self.task_elapsed()
        self.done,self.running=True,False

    def update_score(self):
        contacts=self.observe_contacts()
        centers=self.data.xpos[self.box_bodies]
        rotations=self.data.xmat[self.box_bodies].reshape(3,3,3)
        vertices=self.hull@rotations.transpose(0,2,1)+centers[:,None,:]
        world_low=vertices[:,:,2].min(axis=1)
        scanner=self.model.geom("scanner").id
        # Measurements are relative to the live surface, including fixture tilt.
        scan_vertices=(vertices-self.data.geom_xpos[scanner])@self.data.geom_xmat[scanner].reshape(3,3)
        scan_low,scan_high=scan_vertices.min(axis=1),scan_vertices.max(axis=1)
        scan_center=(scan_low+scan_high)/2
        scan_top=self.model.geom_size[scanner,2]
        hand=[]
        scanned=[]
        for i,(p,geoms) in enumerate(zip(scan_center,contacts)):
            fingers={self.hand_geoms[g] for g in geoms if g in self.hand_geoms}
            hand.append(fingers)
            if scanner in geoms and np.all(np.abs(p[:2]) <= [.119,.119]) and p[2]>=scan_top:
                scanned.append(i)
        self.active=self.active if self.active in scanned else next(iter(scanned),None)
        # Each compartment keeps its colour identity as the whole bin moves/rotates.
        inside={}
        for color in BINS:
            floor=self.model.geom("floor_"+color).id
            local=(vertices-self.data.geom_xpos[floor])@self.data.geom_xmat[floor].reshape(3,3)
            low,high=local.min(axis=1),local.max(axis=1)
            contained=(np.all(low[:,:2]>=-BIN_HALF-.0005,axis=1)
                       & np.all(high[:,:2]<=BIN_HALF+.0005,axis=1)
                       & (low[:,2]>=self.model.geom_size[floor,2]-.002)
                       & np.array([not fingers for fingers in hand]))
            # Height above the rim is allowed. A parcel must actually rest on
            # this floor or on another unheld parcel supported by that floor.
            support=[set() for _ in self.box_bodies]
            up=self.data.geom_xmat[floor].reshape(3,3)[:,2]
            for contact in self.data.contact:
                if contact.dist>.0001:continue
                for g,other,sign in ((contact.geom1,contact.geom2,-1),
                                     (contact.geom2,contact.geom1,1)):
                    parcel=self.parcel_geoms.get(g)
                    if parcel is None or np.dot(sign*contact.frame[:3],up)<.2:continue
                    if other==floor:
                        support[parcel].add(-1)
                    elif other in self.parcel_geoms:
                        support[parcel].add(self.parcel_geoms[other])
            supported={-1}
            for _ in self.box_bodies:
                supported.update(i for i in range(3) if contained[i] and support[i]&supported)
            inside[color]=contained & np.array([i in supported for i in range(3)])
        for i,geoms in enumerate(contacts):
            flags=self.events[i]
            def grip(side):
                digits={digit for s,digit in hand[i] if s==side}
                return "thumb" in digits and bool(digits & {"index","middle","ring","little"})
            if self.model.geom("picking_lane").id in geoms or self.model.geom("table").id in geoms:
                self.took_from_table[i] = True
            if self.active == i:
                self.took_from_scanner[i] = True
                flags[1]=True
            if grip("l") and self.took_from_table[i] and world_low[i]>TABLE+.006 and scanner not in geoms:
                flags[0]=True
            if self.took_from_scanner[i] and grip("r") and scanner not in geoms and scan_low[i,2]>scan_top+.006:
                flags[2]=True
            if flags[2] and not hand[i]:
                for color in BINS:
                    if inside[color][i]:
                        flags[3]=True
                        if self.routes[i]==color:
                            flags[4]=True
        if self.events.all():
            if not self.finish_at_observation:
                self.finish()
            elif all(self.at_observation(side) for side in "lr"):
                if self.observation_ready_since is None:
                    self.observation_ready_since=self.data.time
                if self.data.time-self.observation_ready_since>=.15:
                    self.completed_at_observation=True
                    self.finish()
            else:
                self.observation_ready_since=None
        self.update_lamps()

    def step(self):
        if self.place_initial_parcels:
            for i,xy in enumerate(self.positions):
                joint=self.model.joint("parcel_free"+str(i))
                q,v=joint.qposadr[0],joint.dofadr[0]
                self.data.qpos[q:q+7]=[*xy,TABLE+.024,np.sqrt(.5),0,0,np.sqrt(.5)]
                self.data.qvel[v:v+6]=0.
            self.place_initial_parcels=False
        self.data.ctrl[self.joint_act]=self.last_tau
        mujoco.mj_step(self.model,self.data)
        self.update_lamps()
        if self.running:
            self.elapsed+=self.model.opt.timestep
            self.steps+=1
            if self.steps%5==0:
                self.update_score()

    def result(self):
        values=self.events.sum(axis=0)*[2,5,3,6,15]
        comp=dict(zip(("left_lift","scan","right_lift","bin","sort"),map(int,values)))
        scored=bool(self.events.all())
        comp["bonus"]=7 if scored else 0
        success=scored and (not self.finish_at_observation or self.completed_at_observation)
        if self.time_limit is None:
            comp["time_penalty"]=-min(20,2*math.floor(max(0.,self.task_elapsed()-EVAL_LIMIT)))
        return dict(total=max(0,sum(comp.values())),components=comp,done=self.done,success=success,
                    scoring_elapsed=self.task_elapsed(),elapsed=self.elapsed,seed=self.seed,reason="success" if success else "timeout" if self.done else "running")

    def state(self):
        angles={s:palm_tilt(s,self.data.site_xmat[self.model.site(s+"_push").id].reshape(3,3))
                for s in "lr"}
        # Opposed surface normals also recognise fingers curled under the bag body.
        sides=[{s:{} for s in "lr"} for _ in self.box_bodies]
        for c in self.data.contact:
            if c.dist>.0001:continue
            for g,other in ((c.geom1,c.geom2),(c.geom2,c.geom1)):
                i=self.parcel_geoms.get(g)
                if i is None or other not in self.hand_geoms:continue
                # All three connected meshes form the same visible bag.
                # Crossing an arbitrary local-x cutoff does not release it.
                side,digit=self.hand_geoms[other]
                normal=c.frame[:3]*(1 if c.geom1==other else -1)
                sides[i][side].setdefault(digit,[]).append(normal.copy())
        holds=[]
        for row in sides:
            held={}
            for side,digits in row.items():
                # A thumb/index pinch can physically support the bag body.
                # Do not label it released merely because a second finger no
                # longer touches; the action also verifies a sustained real lift.
                held[side]=any(np.dot(thumb,n)<-.25 for thumb in digits.get("thumb",())
                               for f in ("index","middle","ring","little") for n in digits.get(f,()))
            holds.append(held)
        speeds=[]
        for i in range(3):
            v=self.model.joint("parcel_free"+str(i)).dofadr[0]
            speeds.append([float(np.linalg.norm(self.data.qvel[v:v+3])),
                           float(np.linalg.norm(self.data.qvel[v+3:v+6]))])
        fixtures={}
        for name in ("scanner","floor_red","floor_green"):
            gid=self.model.geom(name).id
            fixtures[name]=dict(position=self.data.geom_xpos[gid].tolist(),
                                rotation=self.data.geom_xmat[gid].reshape(3,3).tolist(),
                                half=self.model.geom_size[gid].tolist())
        wrist_bend={side:float(np.rad2deg(np.arccos(np.clip(
            np.prod(np.cos(self.data.qpos[self.arm_q[offset:offset+2]])),-1.,1.))))
            for side,offset in (("l",5),("r",12))}
        return dict(self.result(),fixtures=fixtures,at_observation={s:self.at_observation(s) for s in "lr"},wrist_bend_deg=wrist_bend,palm_tilt_deg=angles,body_grip=holds,parcel_speed=speeds,
                    hand_position=self.hand_channels(self.data.qpos[self.joint_q[28:]]),boxes=self.data.xpos[self.box_bodies].tolist(),
                    tips={s:self.data.site_xpos[self.model.site(s+"_push").id].tolist() for s in "lr"},
                    tip_rotations={s:self.data.site_xmat[self.model.site(s+"_push").id].reshape(3,3).tolist() for s in "lr"},
                    orientations=self.data.xmat[self.box_bodies].reshape(3,3,3).tolist(),
                    finger_contacts=[sorted(self.hand_geoms[g] for g in items if g in self.hand_geoms)
                                     for items in self.observe_contacts()],
                    scanner_parcel=self.active,signal=None if self.active is None else self.routes[self.active],
                    events=self.events.tolist())

    def randomization_metadata(self):
        return dict(task=3,initial_positions_m=self.positions.tolist(),parcel_ids=[0,1,2],scan_results=self.routes)
