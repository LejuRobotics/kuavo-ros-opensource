"""Task 2: three physically hollow popcorn buckets, right-hand nesting, shared biped control."""
import math
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .conveyor import Scene as BipedScene, robot_xml, element
from .appearance import choose_light, add_workzone_light
from ..common.supermarket_scene import add_supermarket
from .conveyor import HOME_ROTATIONS as BIPED_HOME_ROTATIONS
from .registry import TASKS

LIMIT = 35.
EVAL_LIMIT = 45.

R_BOTTOM, R_TOP, HEIGHT, WALL = .040, .060, .100, .0015
SEGMENTS = 24
MASS = .03
TABLE_Z = .78
HOME = {"l": np.array([.38, .24, .96]), "r": np.array([.37, -.32, .98])}
# Turn the physical left wrist toward the work area; camera calibration is unchanged.
_yaw = math.radians(-25)
_left_yaw = np.array([[math.cos(_yaw), -math.sin(_yaw), 0],
                      [math.sin(_yaw), math.cos(_yaw), 0], [0, 0, 1]])
# Horizontal approach from the robot-facing edge, jaws closing vertically.
# The lower finger supports the outer rim without entering the nested wall gap.
GRASP_ROTATION = np.array([[0.,0.,-1.], [0.,1.,0.], [1.,0.,0.]])
HOME_ROTATIONS = {"r": GRASP_ROTATION.copy(),
                  "l": _left_yaw @ BIPED_HOME_ROTATIONS["l"]}
# Natural elbow-down IK branch; refined against the actual floating-base pose.
LEFT_READY_JOINTS = np.deg2rad([16.75, 13.66, .115, -109.82, -76.70, .784, -20.56])


def layout(seed):
    """Three separated slots with seed-controlled offsets and a seeded move order."""
    rng = np.random.RandomState(seed)
    points = np.array([[.42, -.10], [.56, -.22], [.42, -.40]])
    points += rng.uniform(-.015, .015, points.shape)
    order = rng.permutation(3).tolist()
    return points, order


def wedge_vertices(a, b, inner_bottom, outer_bottom, inner_top, outer_top, z0=WALL, z1=HEIGHT):
    return " ".join(str(v) for z, ri, ro in ((z0, inner_bottom, outer_bottom), (z1, inner_top, outer_top))
                    for rad in (ri, ro) for angle in (a, b)
                    for v in (rad*math.cos(angle), rad*math.sin(angle), z))


def scene_xml(version=200049, positions=None, light="中性白"):
    root = robot_xml(version)
    root.set("model", TASKS[2][0])
    root.find("size").attrib.clear()
    root.find("size").set("memory", "128M")
    asset, world = root.find("asset"), root.find("worldbody")
    # The closed linkage determines bar 3. Its additional 1:1 mimic overconstrains
    # the original XML and prevents opening. Keep the real loop closure, freeing
    # that passive link and allowing bar 4's required travel for q_driver=-0.4.
    equality = root.find("equality")
    for constraint in list(equality):
        if constraint.tag == "joint" and constraint.get("joint2", "").endswith(("_f_bar_3", "_b_bar_3")):
            equality.remove(constraint)
    for joint in world.iter("joint"):
        if joint.get("name", "").startswith(("l_f_", "l_b_", "r_f_", "r_b_")):
            joint.set("frictionloss", "0")
            joint.set("damping", ".05")
        if joint.get("name", "").endswith(("_f_bar_4_joint", "_b_bar_4_joint")):
            joint.set("range", "-1.2 .698")

    # External linkage contacts are task2-only. Robot masks (2/1) exclude
    # mechanism self-contact while allowing bucket/table contacts (1/3).
    for geom in world.iter("geom"):
        mesh = geom.get("mesh", "")
        if mesh.startswith(("l_f_bar_", "l_b_bar_", "r_f_bar_", "r_b_bar_")):
            geom.set("contype", "2")
            geom.set("conaffinity", "1")

    # Finite rubber-pad contact resists rolling around the two fingertip contacts.
    for geom in world.iter("geom"):
        if "fingers" in geom.get("mesh", ""):
            geom.set("condim", "6")
            geom.set("solref", ".006 1")
            geom.set("solimp", ".95 .99 .001")
            geom.set("friction", ".8 .005 .03")

    element(asset, "mesh", name="food_bottom", vertex=" ".join(str(v)
            for z in (0., WALL) for k in range(SEGMENTS)
            for v in (R_BOTTOM*math.cos(2*math.pi*k/SEGMENTS),
                      R_BOTTOM*math.sin(2*math.pi*k/SEGMENTS), z)))
    # Convex wall sectors preserve the hollow opening; never use one convex bowl hull.
    for k in range(SEGMENTS):
        a, b = 2*math.pi*k/SEGMENTS, 2*math.pi*(k+1)/SEGMENTS
        element(asset, "mesh", name="food_wall_"+str(k),
                vertex=wedge_vertices(a, b, R_BOTTOM-WALL, R_BOTTOM, R_TOP-WALL, R_TOP))
        element(asset, "mesh", name="food_rim_"+str(k),
                vertex=wedge_vertices(a,b,R_TOP-.005,R_TOP+.008,R_TOP-.005,R_TOP+.008,HEIGHT-.003,HEIGHT+.001))
        element(asset, "mesh", name="food_inner_"+str(k),
                vertex=wedge_vertices(a, b, R_BOTTOM-WALL, R_BOTTOM-WALL/2,
                                      R_TOP-WALL, R_TOP-WALL/2))
        element(asset, "mesh", name="food_outer_"+str(k),
                vertex=wedge_vertices(a, b, R_BOTTOM-WALL/2, R_BOTTOM,
                                      R_TOP-WALL/2, R_TOP))
    element(world, "geom", name="table", type="box", pos=f".53 -.12 {TABLE_Z-.025}", size=".30 .60 .025",
            rgba=".055 .23 .13 1", friction=".65 .005 .0001", solref=".006 1", solimp=".95 .99 .001")
    for x in (.27, .79):
        for y in (-.67, .43):
            element(world, "geom", type="box", pos=f"{x} {y} {(TABLE_Z-.05)/2}", size=f".025 .025 {(TABLE_Z-.05)/2}",
                    rgba=".45 .47 .49 1")
    if positions is None:
        positions, _ = layout(47)
    for i, (x, y) in enumerate(positions):
        body = element(world, "body", name="box"+str(i), pos=f"{x} {y} {TABLE_Z+.0005}")
        element(body, "joint", type="free", name="box_free"+str(i), damping=".001", armature="0", frictionloss="0")
        # A full circular bottom plus an interior flat support provides complete
        # coverage and native multi-point table contact without global multi-CCD.
        element(body, "geom", name="box_geom"+str(i), type="box",
                pos=f"0 0 {WALL/2}", size=f"{R_BOTTOM/math.sqrt(2)} {R_BOTTOM/math.sqrt(2)} {WALL/2}",
                mass=str(MASS*.3), rgba="0 0 0 0", group="3",
                friction=".25 .005 .0001", contype="1", conaffinity="3")
        element(body, "geom", name="box_bottom"+str(i), type="mesh", mesh="food_bottom", mass="0",
                rgba=".96 .96 .92 1", friction=".25 .005 .0001",
                contype="1", conaffinity="3", group="2")
        for k in range(SEGMENTS):
            element(body, "geom", type="mesh", mesh="food_wall_"+str(k), mass=str(MASS*.6/SEGMENTS),
                    rgba="0 0 0 0", group="3", friction=".25 .005 .0001",
                    contype="1", conaffinity="3", solref=".008 1", solimp=".95 .99 .001")
            element(body, "geom", type="mesh", mesh="food_rim_"+str(k),
                    mass=str(MASS*.1/SEGMENTS), rgba=".96 .96 .92 1",
                    friction=".25 .005 .0001", contype="1", conaffinity="3")
            element(body, "geom", type="mesh", mesh="food_outer_"+str(k), mass="0",
                    rgba=".93 .70 .08 1", contype="0", conaffinity="0", group="2")
            element(body, "geom", type="mesh", mesh="food_inner_"+str(k), mass="0",
                    rgba=".96 .96 .92 1", contype="0", conaffinity="0", group="2")
    for body in world.findall("body"):
        if body.get("name", "").startswith("box"):
            for geom in body.findall("geom"):
                if geom.get("contype") != "0":
                    geom.set("solref", ".006 1")
                    geom.set("solimp", ".95 .99 .001")
    add_supermarket(root)
    add_workzone_light(root, light)
    return ET.tostring(root, encoding="unicode")


class Scene(BipedScene):
    gripper_kp = 80.
    ready_gripper_q = -.4
    def __init__(self, seed=47, version=200049, time_limit=LIMIT):
        self.seed, self.version, self.time_limit = seed, version, time_limit
        self.timing = None
        self.colors = ("yellow",)*3
        self.light = choose_light()
        self.positions, self.order = layout(seed)
        self.spawn_x = self.positions[:, 0].copy()
        self.xml = scene_xml(version, self.positions, self.light)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data, self.ikdata = mujoco.MjData(self.model), mujoco.MjData(self.model)
        self._init_robot_handles()
        self.home_rotations = {side: value.copy() for side, value in HOME_ROTATIONS.items()}
        self.finish_standard_action = False
        self.action_finished = False
        self.box_bodies = [self.model.body("box"+str(i)).id for i in range(3)]
        self.box_collision_geoms = [
            np.flatnonzero((self.model.geom_bodyid == body) &
                           ((self.model.geom_contype | self.model.geom_conaffinity) != 0))
            for body in self.box_bodies]
        root = self.model.body("zarm_r7_link").id
        self.hand_geom_ids = []
        for geom in range(self.model.ngeom):
            body = int(self.model.geom_bodyid[geom])
            while body and body != root:
                body = int(self.model.body_parentid[body])
            if body == root:
                self.hand_geom_ids.append(geom)
        self.grip_bodies = [self.model.body("r_"+side+"_fingers").id for side in ("f","b")]
        self.box_geoms = [self.model.geom("box_geom"+str(i)).id for i in range(3)]
        self.box_q = [int(self.model.joint("box_free"+str(i)).qposadr[0]) for i in range(3)]
        self.box_v = [int(self.model.joint("box_free"+str(i)).dofadr[0]) for i in range(3)]
        self.spawned = [True]*3
        self.elapsed = 0.
        self.task_started_at = None
        self.finished_elapsed = None
        self.running = self.done = self.success = False
        self.lifted, self.above_sources = set(), set()
        self.nest_count = 0
        self.parents = [-1]*3
        self._score_steps = 0
        mujoco.mj_forward(self.model, self.data)

    def nested_parents(self):
        poses = self.data.xpos[self.box_bodies]
        rotations = self.data.xmat[self.box_bodies].reshape(3, 3, 3)
        parents = [-1]*3
        for i in range(3):
            candidates = []
            for j in range(3):
                if i == j:
                    continue
                delta = rotations[j].T @ (poses[i]-poses[j])
                relative = rotations[j].T @ rotations[i]
                # Check real cross-sections in the receiving bucket's frame.
                # A tilted bucket can lean back into the opening: adding its tilt
                # to the bottom offset falsely rejects that valid insertion.
                if not (WALL-.001 <= delta[2] <= HEIGHT*.55 and relative[2,2] > .98):
                    continue
                angles = np.arange(SEGMENTS)*2*math.pi/SEGMENTS
                circle = np.stack((np.cos(angles),np.sin(angles)),axis=1)
                slope = (R_TOP-R_BOTTOM)/(HEIGHT-WALL)
                bottom = np.column_stack((R_BOTTOM*circle,np.full(SEGMENTS,WALL)))
                bottom = bottom @ relative.T + delta
                inner_radius = R_BOTTOM-WALL+slope*(bottom[:,2]-WALL)
                if (np.min(bottom[:,2]) < WALL-.001
                        or np.any(np.linalg.norm(bottom[:,:2],axis=1)>inner_radius+.001)):
                    continue
                # The rolled lip is narrower than the conical wall.
                vertical = circle @ relative[2,:2]
                height = (HEIGHT-.003-delta[2]-(R_BOTTOM-slope*WALL)*vertical)/(relative[2,2]+slope*vertical)
                radius = R_BOTTOM+slope*(height-WALL)
                opening = np.column_stack((radius[:,None]*circle,height)) @ relative.T + delta
                if (np.all((height>=WALL)&(height<HEIGHT))
                        and np.all(np.linalg.norm(opening[:,:2],axis=1)<=R_TOP-.005+.001)):
                    candidates.append((delta[2], j))
            if candidates:
                parents[i] = min(candidates)[1]
        return parents

    def task_elapsed(self):
        if self.finished_elapsed is not None:
            return self.finished_elapsed
        return self.elapsed if self.task_started_at is None else max(0., time.monotonic()-self.task_started_at)

    def finish(self):
        if self.finished_elapsed is None:
            self.finished_elapsed = self.task_elapsed()
        self.done, self.running = True, False

    def update_score(self):
        if self.done:
            return
        # Reject events first observed after the action/collect deadline.
        if self.time_limit is not None and self.task_elapsed() >= self.time_limit:
            self.finish()
            return
        positions = self.data.xpos[self.box_bodies]
        rotations = self.data.xmat[self.box_bodies].reshape(3, 3, 3)
        self.parents = self.nested_parents()
        # Inner bowls carried by an outer bowl do not create additional lift events.
        for i in range(3):
            if self.parents[i] != -1:
                continue
            low = positions[i, 2] - R_TOP*np.linalg.norm(rotations[i, 2, :2])
            if low > TABLE_Z+.003:
                self.lifted.add(i)
                for j in range(3):
                    if i != j:
                        delta = rotations[j].T @ (positions[i]-positions[j])
                        if HEIGHT <= delta[2] <= HEIGHT+.20 and np.linalg.norm(delta[:2]) < .018:
                            self.above_sources.add(i)
        # A parent link always points down the insertion axis; require one connected nesting chain.
        edges = [(i, p) for i,p in enumerate(self.parents) if p != -1]
        self.nest_count = max(self.nest_count, len(edges))
        self.success = self.success or len(edges) == 2 and len({index for edge in edges for index in edge}) == 3
        if self.success and (not self.finish_standard_action or self.action_finished):
            self.finish()

    def step(self):
        self.data.ctrl[self.joint_act] = self.last_tau
        mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        if self.running:
            self.elapsed += self.model.opt.timestep
            self._score_steps += 1
            if self.time_limit is not None and self.task_elapsed() >= self.time_limit:
                self.finish()
            elif self._score_steps % 10 == 0:
                if not self.success:
                    self.update_score()
                else:
                    self.parents = self.nested_parents()
                    if not self.finish_standard_action or self.action_finished:
                        self.finish()

    def result(self):
        components = dict(lift=10*min(2,len(self.lifted)),
                          above=15*min(2,len(self.above_sources)),
                          nest=20*min(2,self.nest_count), bonus=10 if self.success else 0)
        if self.time_limit is None:
            components["time_penalty"] = -min(20, math.floor(max(0., self.task_elapsed()-EVAL_LIMIT)))
        return dict(total=max(0,sum(components.values())), components=components, done=self.done,
                    scoring_elapsed=self.task_elapsed(),
                    success=self.success, elapsed=self.elapsed, seed=self.seed,
                    reason="success" if self.success else "timeout" if self.done else "running")

    def supported_buckets(self):
        # Only table/bucket contacts transmit support here; a grasp is not support.
        table = self.model.geom("table").id
        supported, pairs = set(), []
        ids = {body: i for i,body in enumerate(self.box_bodies)}
        for contact in self.data.contact:
            a,b = int(contact.geom1),int(contact.geom2)
            ia,ib = ids.get(int(self.model.geom_bodyid[a])),ids.get(int(self.model.geom_bodyid[b]))
            if a == table and ib is not None:
                supported.add(ib)
            elif b == table and ia is not None:
                supported.add(ia)
            elif ia is not None and ib is not None and ia != ib:
                pairs.append((ia,ib))
        for _ in range(2):
            for a,b in pairs:
                if a in supported or b in supported:
                    supported.update((a,b))
        return [i in supported for i in range(3)]

    def object_bounds(self):
        bounds = []
        for ids in self.box_collision_geoms:
            rotation = self.data.geom_xmat[ids].reshape(-1,3,3)
            local = self.model.geom_aabb[ids]
            centers = self.data.geom_xpos[ids] + np.einsum("nij,nj->ni", rotation, local[:,:3])
            half = np.einsum("nij,nj->ni", np.abs(rotation), local[:,3:])
            bounds.append([np.min(centers-half,axis=0), np.max(centers+half,axis=0)])
        return np.asarray(bounds)

    def grip_geometry(self):
        # Conservative per-part boxes in the nominal grasp frame. Keeping parts
        # separate avoids filling the empty space around fingers and cameras.
        ids = self.hand_geom_ids
        site = self.model.site("r_push").id
        frame = GRASP_ROTATION @ self.data.site_xmat[site].reshape(3,3).T
        rotation = np.einsum("ij,njk->nik", frame, self.data.geom_xmat[ids].reshape(-1,3,3))
        local = self.model.geom_aabb[ids]
        centers = (self.data.geom_xpos[ids]-self.data.site_xpos[site]) @ frame.T
        centers += np.einsum("nij,nj->ni",rotation,local[:,:3])
        half = np.einsum("nij,nj->ni",np.abs(rotation),local[:,3:])
        return np.stack((centers-half,centers+half),axis=1)

    def grip_contacts(self):
        contacts = [set(), set()]
        boxes = {body: i for i,body in enumerate(self.box_bodies)}
        fingers = {body: i for i,body in enumerate(self.grip_bodies)}
        for c in self.data.contact:
            if c.dist > 0:
                continue
            a,b = (int(self.model.geom_bodyid[g]) for g in (c.geom1,c.geom2))
            if a in fingers and b in boxes:
                contacts[fingers[a]].add(boxes[b])
            if b in fingers and a in boxes:
                contacts[fingers[b]].add(boxes[a])
        return [sorted(group) for group in contacts]

    def state(self):
        return dict(self.result(), spawned=list(self.spawned), boxes=self.data.xpos[self.box_bodies].tolist(),
                    parents=list(self.parents), order=list(self.order),
                    supported=self.supported_buckets(),
                    box_bounds=self.object_bounds().tolist(), grip_contacts=self.grip_contacts(),
                    grip_geometry=self.grip_geometry().tolist(),
                    box_velocity=[self.data.qvel[v:v+6].tolist() for v in self.box_v],
                    box_up=self.data.xmat[self.box_bodies].reshape(3,3,3)[:,:,2].tolist(),
                    right_tip=self.data.site_xpos[self.model.site("r_push").id].tolist(),
                    right_rotation=self.data.site_xmat[self.model.site("r_push").id].reshape(3,3).tolist(),
                    gripper=float(self.data.qpos[self.joint_q[29]]),
                    arm=self.data.qpos[self.arm_q].tolist(), qpos=self.data.qpos.tolist())

    def randomization_metadata(self):
        return dict(task=2, box_colors=list(self.colors), initial_positions_m=self.positions.tolist(),
                    standard_action_order=list(self.order))
