"""Task 1 physics and scoring. Coordinates: x forward, y left, z up (metres)."""
import math
import os
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from ..common.warehouse_scene import add_warehouse
from .appearance import add_workzone_light, switch_colors, choose_light
from .registry import TASKS

ASSETS = Path(os.environ.get("COMPETITION_SOURCE_ROOT", Path(__file__).resolve().parents[4])) / "kuavo_assets" / "models"
ARM_NAMES = ["zarm_{}{}_joint".format(side, i) for side in ("l", "r") for i in range(1, 8)]
JOINT_NAMES = (["leg_{}{}_joint".format(side, i) for side in ("l", "r") for i in range(1, 7)]
               + ARM_NAMES + ["zhead_1_joint", "zhead_2_joint"]
               + ["l_f_bar_1_joint", "r_f_bar_1_joint"])
LIMIT = 45.0
BOX_HALF = .02
SWITCH_HALF = np.array([.02, .03, .02])
TABLE_Z = .775
BELT_X = (.275, .605)
BELT_Y = (-.51, .51)
BELT_LENGTH = BELT_Y[1] - BELT_Y[0]
STRIPE_COUNT = 26
BELT_Z = 1.00
BELT_ORIGIN = np.array([.44, 0., BELT_Z - .03])
BELT_SPEED = .038
SPAWN_Y = BELT_Y[1] - SWITCH_HALF[1] - .02
SPAWN_GAP = .15
# Bin at the right (-y) outlet, aligned with the far (+x) edge lane.
# Its outer far wall extends 45 mm beyond the belt, not across its full width.
BIN_HIGH = np.array([BELT_X[1] + 2 * BOX_HALF + .005 - .01, BELT_Y[0] - .011, TABLE_Z + .16])
BIN_LOW = np.array([BELT_X[1] - 2 * BOX_HALF - .005, BIN_HIGH[1] - .22, TABLE_Z + .01])
BIN_FLOOR_TOLERANCE = .001  # Allow soft contact penetration only at the floor.
HOME = {"l": np.array([.24, .30, BELT_Z + .08]), "r": np.array([.24, -.30, BELT_Z + .08])}
# Finger separation is local X. Roll wrists oppositely so jaws open in the
# tabletop plane and both physical camera housings remain above the hands.
PUSH_ROTATION = np.array([[0., 0., -1.], [1., 0., 0.], [0., -1., 0.]])
HOME_ROTATIONS = {"r": PUSH_ROTATION,
                  "l": np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])}


def rotation_error(rotation, goal=PUSH_ROTATION):
    quaternion = np.zeros(4)
    mujoco.mju_mat2Quat(quaternion, (goal @ rotation.T).ravel())
    if quaternion[0] < 0:
        quaternion *= -1
    norm = np.linalg.norm(quaternion[1:])
    return quaternion[1:] * (2 * math.atan2(norm, quaternion[0]) / max(norm, 1e-12))


def element(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def robot_xml(version, joint_names=JOINT_NAMES):
    """Reuse dev meshes/kinematics; task-specific changes stay in this package."""
    source = ASSETS / ("biped_s" + str(version))
    root = ET.parse(str(source / "xml" / ("biped_s{}.xml".format(version)))).getroot()
    root.find("compiler").set("meshdir", str(source / "meshes"))
    for tag in ("keyframe",):
        for node in root.findall(tag):
            root.remove(node)
    option = root.find("option")
    if option is None:
        option = element(root, "option")
    option.attrib.update(timestep=".001", integrator="implicitfast", cone="elliptic")
    root.find("size").attrib.update(njmax="4000", nconmax="500")
    element(root.find("asset"), "texture", type="skybox", builtin="gradient",
            rgb1=".45 .55 .65", rgb2=".8 .85 .9", width="512", height="512")
    visual = root.find("visual")
    if visual is None:
        visual = element(root, "visual")
    element(visual, "headlight", ambient=".4 .4 .4", diffuse=".6 .6 .6", specular=".1 .1 .1")
    world = root.find("worldbody")
    base = world.find("body")
    if version not in (200049, 100049):
        raise ValueError("MPC/WBC competition currently validates only biped_s200049")
    # Floating base, native gravity and foot contacts. No fixed-base assistance.
    urdf = ET.parse(str(source / "urdf" / ("biped_s{}.urdf".format(version)))).getroot()
    for side in ("l", "r"):
        hand = base.find(".//body[@name='zarm_{}7_link']".format(side))
        # Remove only the legacy 5 mm hand sphere; real finger collisions remain.
        sphere_position = [0., -.03 if side == "l" else .03, -.17]
        for geom in list(hand.findall("geom")):
            if (geom.get("type", "sphere") == "sphere" and geom.get("size") == "0.005"
                    and np.allclose([float(v) for v in geom.get("pos", "0 0 0").split()],
                                    sphere_position, rtol=0., atol=1e-9)):
                hand.remove(geom)
        element(hand, "site", name=side + "_push", pos="0 0 -0.225", size=".003", rgba="0 0 0 0")
        # Collision uses the actual fingers/hand meshes, not an invisible pusher.
        for body in hand.iter("body"):
            for geom in body.findall("geom"):
                mesh = geom.get("mesh", "")
                if any(s in mesh for s in ("fingers", "hand_pitch", "thumb", "index", "middle", "ring", "little")):
                    geom.attrib.update(contype="2", conaffinity="1", friction=".6 .005 .0001")
        mount_name = "camera_" + side + "_base"
        if version == 100049:
            # MJCF flattens this fixed URDF camera mount into the wrist.
            housing = hand.find("geom[@mesh='" + mount_name + "']")
            mount = element(hand, "body", name=mount_name, pos=housing.get("pos"), quat=housing.get("quat"))
            # Replace the coarse closed-fist proxy with articulated finger/palm meshes.
            for proxy in list(hand.findall("geom")):
                if proxy.get("class") in ("collision-left", "collision-right"):
                    hand.remove(proxy)
            for geom in hand.iter("geom"):
                mesh = geom.get("mesh", "")
                if any(d in mesh for d in ("thumb", "index", "middle", "ring", "little", "palm")):
                    geom.attrib.update(contype="2", conaffinity="1", friction="1.3 .006 .0002", condim="4")
        else:
            mount = hand.find("body[@name='" + mount_name + "']")
        origin = urdf.find("joint[@name='camera_to_realcam_" + side + "_frame']/origin")
        element(mount, "camera", name=side + "_wrist", pos=origin.get("xyz"),
                xyaxes="0 -1 0 0 0 1", fovy="95")
    head = base.find(".//body[@name='zhead_2_link']")
    element(head, "camera", name="head", pos=".11 0 .10", xyaxes="0 -1 0 0 0 1", fovy="85")
    for actuator in root.findall("actuator"):
        root.remove(actuator)
    actuator = element(root, "actuator")
    for name in joint_names:
        joint = base.find(".//joint[@name='" + name + "']")
        force = joint.get("actuatorfrcrange", "-5 5")
        element(actuator, "motor", name=name + "_motor", joint=name, gear="1",
                ctrllimited="true", ctrlrange=force, forcelimited="true", forcerange=force)
    # Preserve the previous scene's arm/head dry-friction setting. Viscous
    # damping and all rigid-body/contact dynamics remain in the physical model.
    for joint in base.iter("joint"):
        if joint.get("name", "").startswith(("zarm_", "zhead_")):
            joint.set("frictionloss", "0")
    # Stable contact defaults for small, light boxes.
    for geom in root.findall("default/geom"):
        geom.attrib.update(friction=".6 .005 .0001", solref=".01 1")
    element(world, "light", pos="0 -1 3", dir="0 0 -1", diffuse=".8 .8 .8")
    element(world, "geom", name="floor", type="plane", size="3 3 .1", rgba=".22 .25 .28 1",
            contype="5", conaffinity="5")
    element(world, "camera", name="overview", pos="1.8 -2.0 1.8",
            xyaxes=".75 .66 0 -.25 .29 .92", fovy="50")
    return root


def scene_xml(version, colors=("white", "black", "white"), light="中性白"):
    root = robot_xml(version)
    root.set("model", TASKS[1][0])
    world = root.find("worldbody")
    element(world, "geom", name="table", type="box", pos=".53 -.12 .75",
            size=".30 .67 .025", rgba=".94 .94 .93 1")
    for x in (.27, .79):
        for y in (-.74, .50):
            element(world, "geom", type="box", pos="{} {} .3625".format(x, y),
                    size=".025 .025 .3625", rgba=".45 .47 .49 1")
    # One freely moving assembly; its four rubber feet rest on the tabletop.
    belt = element(world, "body", name="conveyor", pos=" ".join(map(str, BELT_ORIGIN)))
    element(belt, "freejoint", name="conveyor_free")
    element(belt, "geom", name="belt", type="box", size=".165 .51 .03",
            mass="3", rgba=".08 .19 .20 1", friction=".12 .005 .0001")
    for x in (-.170, .170):
        element(belt, "geom", type="box", pos="{} 0 -.018".format(x),
                size=".005 .51 .022", mass=".15", rgba=".27 .29 .31 1")
    for i, (x, y) in enumerate(((-.145, -.47), (-.145, .47), (.145, -.47), (.145, .47))):
        element(belt, "geom", name="belt_leg" + str(i), type="box",
                pos="{} {} -.1075".format(x, y), size=".016 .018 .0675",
                mass=".15", rgba=".3 .32 .34 1")
        element(belt, "geom", name="belt_foot" + str(i), type="box",
                pos="{} {} -.185".format(x, y), size=".025 .027 .01",
                mass=".025", friction=".45 .005 .0001", rgba=".12 .13 .14 1")
    # Visual stripes follow the free assembly; their poses carry no collision.
    for i in range(STRIPE_COUNT):
        b = element(world, "body", name="stripe" + str(i), mocap="true",
                    pos="{} {} {}".format(BELT_ORIGIN[0], BELT_Y[0] + i * BELT_LENGTH / STRIPE_COUNT, BELT_Z + .0002))
        element(b, "geom", type="box", size=".163 .001 .0002",
                contype="0", conaffinity="0", rgba=".24 .34 .35 1")
    center = (BIN_LOW + BIN_HIGH) / 2
    size = (BIN_HIGH - BIN_LOW) / 2
    def box(name, p, s):
        element(world, "geom", name=name, type="box",
                pos=" ".join(map(str, p)), size=" ".join(map(str, s)), rgba=".2 .45 .75 1")
    box("bin_floor", [center[0], center[1], BIN_LOW[2] - .005], [size[0]+.005, size[1]+.005, .005])
    for axis in (0, 1):
        for end in (BIN_LOW, BIN_HIGH):
            p, s = center.copy(), size.copy()
            p[axis] = end[axis] + (-.005 if end is BIN_LOW else .005)
            s[axis] = .005
            box("bin_wall_{}_{}".format(axis, "low" if end is BIN_LOW else "high"), p, s)
    for i in range(3):
        b = element(world, "body", name="box" + str(i), pos="0 0 -10")
        element(b, "freejoint", name="box_free" + str(i))
        element(b, "geom", name="box_geom" + str(i), type="box", size=".02 .03 .02",
                mass=".06", friction=".25 .005 .0001", rgba=".055 .06 .065 1" if colors[i] == "black" else ".9 .9 .88 1")
        # Rocker/button details are visual only; the rectangular housing collides.
        element(b, "geom", type="box", pos="0 0 .0205", size=".014 .021 .0005",
                mass="0", contype="0", conaffinity="0",
                rgba=".9 .65 .08 1" if colors[i] == "black" else ".35 .37 .38 1")
        for j, y in enumerate((-.010, .010)):
            element(b, "geom", type="box", pos="0 {} .022".format(y),
                    size=".010 .008 .0015", mass="0", contype="0", conaffinity="0",
                    rgba=((".75 .08 .06 1", ".08 .5 .22 1")[j] if colors[i] == "black" else
                          (".12 .13 .14 1", ".75 .76 .74 1")[j]))
        for y in (-.015, .015):
            element(b, "geom", type="box", pos=".0201 {} -.007".format(y),
                    size=".0001 .003 .003", mass="0", contype="0", conaffinity="0",
                    rgba=".08 .09 .1 1")
    contact = root.find("contact")
    if contact is None:
        contact = element(root, "contact")
    # The moving-surface force drives translation; native torsion damps yaw.
    # Zero sliding friction with nonzero torsion makes the elliptic cone
    # ill-conditioned in MuJoCo 3.2.3 (non-convex linesearch warnings). Keep
    # a small positive sliding coefficient to regularize this contact cone.
    for i in range(3):
        element(contact, "pair", geom1="belt", geom2="box_geom" + str(i),
                condim="4", friction=".005 .005 .005 0 0")
    add_warehouse(root)
    add_workzone_light(root, light)
    return ET.tostring(root, encoding="unicode")


class Scene:
    def __init__(self, seed=1, version=200049, time_limit=LIMIT):
        self.time_limit = time_limit
        self.timing = None
        self._belt_velocity = np.zeros(6)
        self._belt_cross = np.zeros(3)
        self._stripe_offsets = np.zeros((STRIPE_COUNT, 3))
        self._stripe_offsets[:, 2] = BELT_Z + .0002 - BELT_ORIGIN[2]
        self._stripe_y = np.arange(STRIPE_COUNT) * BELT_LENGTH / STRIPE_COUNT
        self.version = version
        self.colors = switch_colors(seed)
        self.light = choose_light()
        self.xml = scene_xml(version, self.colors, self.light)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.ikdata = mujoco.MjData(self.model)
        self.rng = np.random.RandomState(seed)
        self.seed = seed
        self.spawn_x = self.rng.uniform(BELT_X[0] + .02 + BOX_HALF,
                                        BELT_X[1] - .02 - BOX_HALF, 3)
        self.spawned = [False] * 3
        self.edge = [False] * 3
        self.inside = [False] * 3
        self.elapsed = 0.
        self.running = False
        self.done = False
        self._init_robot_handles()
        self.box_bodies = [self.model.body("box" + str(i)).id for i in range(3)]
        self.box_geoms = [self.model.geom("box_geom" + str(i)).id for i in range(3)]
        self.box_q = [self.model.joint("box_free" + str(i)).qposadr[0] for i in range(3)]
        self.box_v = [self.model.joint("box_free" + str(i)).dofadr[0] for i in range(3)]
        self.belt_id = self.model.geom("belt").id
        self.belt_body = self.model.body("conveyor").id
        self.belt_q = self.model.joint("conveyor_free").qposadr[0]
        self.belt_v = self.model.joint("conveyor_free").dofadr[0]
        for i in range(3):
            self.data.qpos[self.box_q[i]:self.box_q[i]+3] = [i, 0, -10]
        for i in range(3):
            self.model.geom_contype[self.box_geoms[i]] = 0
            self.model.geom_conaffinity[self.box_geoms[i]] = 0
        mujoco.mj_forward(self.model, self.data)

    joint_names = JOINT_NAMES

    def _init_robot_handles(self):
        self.arm_joints = [self.model.joint(n).id for n in ARM_NAMES]
        self.arm_q = self.model.jnt_qposadr[self.arm_joints]
        self.arm_v = self.model.jnt_dofadr[self.arm_joints]
        self.arm_act = [self.model.actuator(n + "_motor").id for n in ARM_NAMES]
        self.targets = np.zeros(self.model.nu)
        self.cartesian = {}
        self.cartesian_rotation = {}
        self.ik_targets = {}
        self.head_q = self.model.joint("zhead_2_joint").qposadr[0]
        self.home_rotations = {side: value.copy() for side, value in HOME_ROTATIONS.items()}
        self.joint_q = np.array([self.model.joint(n).qposadr[0] for n in self.joint_names])
        self.joint_v = np.array([self.model.joint(n).dofadr[0] for n in self.joint_names])
        self.joint_act = np.array([self.model.actuator(n + "_motor").id for n in self.joint_names])
        self.torque_limits = self.model.actuator_ctrlrange[self.joint_act, 1].copy()
        self.last_tau = np.zeros(len(self.joint_names))

    def head_first_moments(self):
        """kg*m about coincident head pivots, in each zero-angle head link frame."""
        m = self.model
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        yaw, pitch = [m.body(n).id for n in ("zhead_1_link", "zhead_2_link")]
        base = m.body("base_link").id
        imu = m.site("imu").id
        # This compact formula deliberately supports only the validated 200049 chain.
        if (m.body_parentid[yaw] != base or m.body_parentid[pitch] != yaw or
                m.site_bodyid[imu] != base):
            raise ValueError("unsupported head/IMU topology")
        for name, axis in (("zhead_1_joint", [0, 0, 1]), ("zhead_2_joint", [0, 1, 0])):
            j = m.joint(name).id
            if not (np.allclose(m.jnt_axis[j], axis) and np.allclose(m.jnt_pos[j], 0)):
                raise ValueError("unsupported head joint axis/pivot")
        if not (np.allclose(m.body_pos[pitch], 0) and
                np.allclose(m.body_quat[[yaw, pitch]], [1, 0, 0, 0]) and
                np.allclose(m.site_quat[imu], [1, 0, 0, 0])):
            raise ValueError("unsupported head/IMU fixed rotation")
        origin = d.xpos[yaw]
        second = m.body_subtreemass[pitch] * (d.subtree_com[pitch] - origin)
        first = m.body_subtreemass[yaw] * (d.subtree_com[yaw] - origin) - second
        return np.r_[first, second].tolist()

    def ik(self, side, position, iterations=12, rotation=PUSH_ROTATION, joint_limits=None, position_weight=1.):
        """Damped Jacobian IK for the requested hand position and orientation."""
        goal_rotation = rotation
        d = self.ikdata
        d.qpos[:] = self.data.qpos
        indices = slice(0, 7) if side == "l" else slice(7, 14)
        qids, vids = self.arm_q[indices], self.arm_v[indices]
        if side in self.ik_targets:
            d.qpos[qids] = self.ik_targets[side]
        site = self.model.site(side + "_push").id
        jp, jr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        limits = (self.model.jnt_range[np.asarray(self.arm_joints)[indices]]
                  if joint_limits is None else np.asarray(joint_limits))
        if joint_limits is not None:
            d.qpos[qids] = np.clip(d.qpos[qids], limits[:, 0], limits[:, 1])
        for _ in range(iterations):
            mujoco.mj_kinematics(self.model, d)
            mujoco.mj_comPos(self.model, d)
            rot = d.site_xmat[site].reshape(3, 3)
            # Position and orientation are solved together within joint limits.
            error = np.r_[position_weight * (np.asarray(position) - d.site_xpos[site]),
                          rotation_error(rot, goal_rotation)]
            if np.linalg.norm(error) < .0005:
                break
            mujoco.mj_jacSite(self.model, d, jp, jr, site)
            jac = np.vstack((position_weight * jp[:, vids], jr[:, vids]))
            # Re-solve with saturated joints fixed; clipping an unconstrained
            # step can stall the other joints after the wrist is rolled flat.
            delta = np.zeros(7)
            free = np.ones(7, dtype=bool)
            lower, upper = limits[:, 0] - d.qpos[qids], limits[:, 1] - d.qpos[qids]
            for _ in range(8):
                jf = jac[:, free]
                residual = error - jac[:, ~free] @ delta[~free]
                delta[free] = jf.T @ np.linalg.solve(jf @ jf.T + np.eye(6) * .002, residual)
                outside = free & ((delta < lower) | (delta > upper))
                if not outside.any():
                    break
                delta[outside] = np.clip(delta[outside], lower[outside], upper[outside])
                free[outside] = False
            delta *= min(1., .12 / max(np.abs(delta).max(), 1e-12))
            original = d.qpos[qids].copy()
            cost = np.dot(error, error)
            for scale in (1., .5, .25, .125, .0625):
                d.qpos[qids] = np.clip(original + scale * delta, limits[:, 0], limits[:, 1])
                mujoco.mj_kinematics(self.model, d)
                mujoco.mj_comPos(self.model, d)
                rotation = d.site_xmat[site].reshape(3, 3)
                residual = np.r_[position_weight * (np.asarray(position) - d.site_xpos[site]),
                    rotation_error(rotation, goal_rotation)]
                if np.dot(residual, residual) < cost:
                    break
            else:
                d.qpos[qids] = original
                break
        self.ik_targets[side] = d.qpos[qids].copy()
        return self.ik_targets[side]

    def initialize_robot(self, q):
        """Apply controller-derived initial state once, while physics is paused."""
        q = np.asarray(q, dtype=float)
        if q.ndim != 1 or len(q) not in (19, 33, 35) or not np.all(np.isfinite(q)):
            raise ValueError("invalid controller initial state: " + repr(q))
        self.data.qpos[:7] = q[:7]
        n = min(28, len(q) - 7)
        self.data.qpos[self.joint_q[:n]] = q[7:7+n]
        self.data.qpos[self.joint_q[28:]] = 0.
        self.data.qvel[:] = 0
        self.targets[self.arm_act] = self.data.qpos[self.arm_q]
        mujoco.mj_forward(self.model, self.data)

    def command_torque(self, tau):
        tau = np.asarray(tau, dtype=float)
        if tau.shape != self.last_tau.shape or not np.all(np.isfinite(tau)):
            raise ValueError("joint_cmd has invalid final torque dimensions/values")
        if np.any(np.abs(tau) > self.torque_limits):
            raise ValueError("final torque exceeds model limit; receiver never clips")
        self.last_tau[:] = tau

    def command_arm(self, angles, both=False):
        if len(angles) != 14 or not np.all(np.isfinite(angles)):
            raise ValueError("arm command must contain 14 finite radians")
        limits = self.model.jnt_range[self.arm_joints]
        selected = slice(None) if both else slice(7, None)
        self.targets[self.arm_act[selected]] = np.clip(angles, limits[:, 0], limits[:, 1])[selected]
        self.cartesian.clear()
        self.cartesian_rotation.clear()
        self.ik_targets.clear()

    def command_pose(self, position, quaternion, side="r"):
        position, quaternion = np.asarray(position), np.asarray(quaternion, dtype=float)
        if position.shape != (3,) or quaternion.shape != (4,) or not np.all(np.isfinite(np.r_[position, quaternion])):
            raise ValueError("pose must contain a finite position and wxyz quaternion")
        if np.any(np.abs(position) > 2):
            raise ValueError("pose position exceeds world workspace +/-2 m")
        norm = np.linalg.norm(quaternion)
        rotation = PUSH_ROTATION.ravel().copy()
        if norm >= 1e-8:
            mujoco.mju_quat2Mat(rotation, quaternion / norm)
        # An omitted (all-zero) quaternion preserves the old position-only API.
        self.cartesian[side] = position.copy()
        self.cartesian_rotation[side] = rotation.reshape(3, 3)

    def start(self):
        if not self.running and not self.done:
            self.running = True

    def spawn(self, i):
        q = self.box_q[i]
        self.data.qpos[q:q+3] = self.from_belt([self.spawn_x[i], SPAWN_Y, BELT_Z + .10 + BOX_HALF])
        self.data.qpos[q+3:q+7] = self.data.xquat[self.belt_body]
        self.data.qvel[self.box_v[i]:self.box_v[i]+6] = 0
        self.model.geom_contype[self.box_geoms[i]] = 1
        self.model.geom_conaffinity[self.box_geoms[i]] = 3
        self.spawned[i] = True
        mujoco.mj_forward(self.model, self.data)

    def from_belt(self, position):
        return self.data.xpos[self.belt_body] + self.data.xmat[self.belt_body].reshape(3, 3) @ (np.asarray(position) - BELT_ORIGIN)

    def to_belt(self, position):
        return BELT_ORIGIN + self.data.xmat[self.belt_body].reshape(3, 3).T @ (np.asarray(position) - self.data.xpos[self.belt_body])

    def box_pose(self, i, belt=False):
        center = self.data.geom_xpos[self.box_geoms[i]]
        rotation = self.data.geom_xmat[self.box_geoms[i]].reshape(3, 3)
        if belt:
            center = self.to_belt(center)
            rotation = self.data.xmat[self.belt_body].reshape(3, 3).T @ rotation
        return center, rotation

    def bounds(self, i, belt=False):
        center, rotation = self.box_pose(i, belt)
        extent = np.abs(rotation) @ SWITCH_HALF
        return center - extent, center + extent

    def overlaps(self, i, low, high, touch=False, belt=False, pose=None):
        """Exact oriented rectangular housing vs AABB, optionally in belt frame."""
        center, rotation = self.box_pose(i, belt) if pose is None else pose
        half = (np.asarray(high) - low) / 2
        delta = center - (np.asarray(high) + low) / 2
        axes = np.concatenate((np.eye(3), rotation.T,
            np.cross(np.eye(3)[:, None, :], rotation.T[None, :, :]).reshape(9, 3)))
        axes = axes[np.einsum("ij,ij->i", axes, axes) >= 1e-12]
        radius = np.abs(axes) @ half + np.abs(axes @ rotation) @ SWITCH_HALF
        distance = np.abs(axes @ delta)
        return bool(np.all(distance <= radius + 1e-9) if touch else np.all(distance < radius))

    def update_score(self):
        # All geometry below is local to this call: never cache across physics steps.
        centers = self.data.geom_xpos[self.box_geoms]
        rotations = self.data.geom_xmat[self.box_geoms].reshape(3, 3, 3)
        extents = np.abs(rotations) @ SWITCH_HALF
        world_low, world_high = centers - extents, centers + extents
        belt_rotation = self.data.xmat[self.belt_body].reshape(3, 3)
        belt_centers = BELT_ORIGIN + (centers - self.data.xpos[self.belt_body]) @ belt_rotation
        belt_rotations = belt_rotation.T @ rotations
        belt_extents = np.abs(belt_rotations) @ SWITCH_HALF
        belt_low, belt_high = belt_centers - belt_extents, belt_centers + belt_extents
        # Full rotated housing must fit inside the bin, below its rim.
        bin_low = BIN_LOW - np.array([0., 0., BIN_FLOOR_TOLERANCE])
        contained = (np.all(world_low >= bin_low - 1e-9, axis=1)
                     & np.all(world_high <= BIN_HIGH + 1e-9, axis=1))
        for i in range(3):
            if not self.spawned[i]:
                continue
            # Keep the same broad phase and exact overlap test for each score.
            if (not self.edge[i] and belt_high[i, 0] >= BELT_X[1] - .005 - 1e-9
                    and belt_low[i, 0] <= BELT_X[1] + 1e-9 and self.overlaps(
                    i, np.array([BELT_X[1] - .005, BELT_Y[0], BELT_Z]),
                    np.array([BELT_X[1], BELT_Y[1], BELT_Z + .04]),
                    touch=True, belt=True, pose=(belt_centers[i], belt_rotations[i]))):
                self.edge[i] = True
            if not self.inside[i] and contained[i]:
                self.inside[i] = True
        self.done = (all(self.edge) and all(self.inside)) or (self.time_limit is not None and self.elapsed >= self.time_limit)
        if self.done:
            self.running = False

    def step(self):
        began = time.monotonic() if self.timing is not None else 0.
        if self.running:
            if not self.spawned[0]:
                self.spawn(0)
            for i in (1, 2):
                if self.spawned[i-1] and not self.spawned[i]:
                    # 15 cm net gap, evaluated from actual previous-box extent.
                    _, prev_high = self.bounds(i-1, belt=True)
                    if prev_high[1] <= SPAWN_Y - SWITCH_HALF[1] - SPAWN_GAP:
                        self.spawn(i)
            self.data.xfrc_applied[:] = 0
            # Belt surface velocity: bounded tangential friction only in contact.
            # Read MuJoCo's contact arrays directly instead of constructing
            # one Python contact wrapper per contact at every 1 kHz step.
            geom1 = self.data.contact.geom1[:self.data.ncon]
            geom2 = self.data.contact.geom2[:self.data.ncon]
            touching = set(geom2[geom1 == self.belt_id])
            touching.update(geom1[geom2 == self.belt_id])
            rotation = self.data.xmat[self.belt_body].reshape(3, 3)
            spatial = self._belt_velocity
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                    self.belt_body, spatial, 0)
            normal = rotation[:, 2]
            for i, geom in enumerate(self.box_geoms):
                if self.spawned[i] and geom in touching:
                    point = self.data.xpos[self.box_bodies[i]] - normal * BOX_HALF
                    lever = point - self.data.xipos[self.belt_body]
                    mujoco.mju_cross(self._belt_cross, spatial[:3], lever)
                    surface = spatial[3:] + self._belt_cross - BELT_SPEED * rotation[:, 1]
                    velocity = self.data.qvel[self.box_v[i]:self.box_v[i]+3]
                    relative = surface - velocity
                    relative -= normal * np.dot(normal, relative)
                    force = .06 * relative / .025
                    force *= min(1., .25 * .06 * 9.81 / max(np.linalg.norm(force), 1e-9))
                    self.data.xfrc_applied[self.box_bodies[i], :3] += force
                    self.data.xfrc_applied[self.belt_body, :3] -= force
                    mujoco.mju_cross(self._belt_cross, lever, force)
                    self.data.xfrc_applied[self.belt_body, 3:] -= self._belt_cross
            self.elapsed += self.model.opt.timestep
        for i in range(3):
            if not self.spawned[i]:
                self.data.qpos[self.box_q[i]:self.box_q[i]+3] = [i, 0, -10]
                self.data.qvel[self.box_v[i]:self.box_v[i]+6] = 0
        # Only /joint_cmd's final tau reaches these unity-gear motors.
        self.data.ctrl[self.joint_act] = self.last_tau
        if self.timing is not None:
            physical_begin = time.monotonic()
            self.timing.record("belt_and_spawn", physical_begin - began)
        mujoco.mj_step(self.model, self.data)
        # mj_step integrates q/v but leaves sensors/kinematics at the pre-step
        # state. Recompute so all observations describe the same acquired state.
        mujoco.mj_forward(self.model, self.data)
        if self.timing is not None:
            score_begin = time.monotonic()
            self.timing.record("mujoco_step_forward", score_begin - physical_begin)
        # Reuse visual stripe storage; keep the same positions at every physics step.
        stripe_offsets = self._stripe_offsets
        stripe_offsets[:, 1] = BELT_Y[0] + ((self._stripe_y
            - self.data.time * BELT_SPEED) % BELT_LENGTH) - BELT_ORIGIN[1]
        self.data.mocap_pos[:] = self.data.xpos[self.belt_body] + stripe_offsets @ self.data.xmat[self.belt_body].reshape(3, 3).T
        self.data.mocap_quat[:] = self.data.xquat[self.belt_body]
        if self.running:
            self.update_score()
        if self.timing is not None:
            self.timing.record("stripes_and_score", time.monotonic() - score_begin)

    def result(self):
        success = all(self.edge) and all(self.inside)
        return dict(total=20 * sum(self.edge) + 10 * sum(self.inside) + (10 if success else 0),
                    components=dict(edge=20 * sum(self.edge), bin=10 * sum(self.inside),
                                    bonus=10 if success else 0),
                    done=self.done, success=success, elapsed=self.elapsed,
                    reason="success" if success else "timeout" if self.done else "running",
                    seed=self.seed, edge=list(self.edge), inside=list(self.inside))

    def state(self):
        home_quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(home_quaternion, self.home_rotations["r"].ravel())
        rotation = self.data.xmat[self.belt_body].reshape(3, 3)
        return dict(self.result(), spawned=list(self.spawned),
                    box_colors=list(self.colors), light=self.light,
                    belt_position=self.data.xpos[self.belt_body].tolist(),
                    belt_rotation=rotation.tolist(),
                    belt_boxes=[self.box_pose(i, belt=True)[0].tolist() for i in range(3)],
                    belt_box_high=[self.bounds(i, belt=True)[1].tolist() for i in range(3)],
                    belt_box_velocity=[(rotation.T @ (self.data.qvel[v:v+3] -
                        self.data.qvel[self.belt_v:self.belt_v+3])).tolist() for v in self.box_v],
                    belt_right_tip=self.to_belt(self.data.site_xpos[self.model.site("r_push").id]).tolist(),
                    boxes=[self.data.xpos[b].tolist() for b in self.box_bodies],
                    box_high=[self.bounds(i)[1].tolist() for i in range(3)],
                    box_velocity=[self.data.qvel[v:v+3].tolist() for v in self.box_v],
                    right_home_quaternion=home_quaternion.tolist(),
                    right_tip=self.data.site_xpos[self.model.site("r_push").id].tolist(),
                    arm=self.data.qpos[self.arm_q].tolist())
