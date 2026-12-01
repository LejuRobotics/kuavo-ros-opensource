"""Task 2 contract checks: real hollow geometry, repeatable scenes and geometry-only completion."""
import math
import copy
import unittest
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from robot_competition.tasks.food_boxes import Scene, layout, HEIGHT, TABLE_Z, R_TOP, GRASP_ROTATION
from robot_competition.tasks.nest_action import GRIP_OFFSET


class FoodBoxes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Scene(47)

    def setUp(self):
        s = self.scene
        mujoco.mj_resetData(s.model,s.data)
        mujoco.mj_forward(s.model,s.data)
        s.lifted.clear()
        s.above_sources.clear()
        s.nest_count = 0
        s.elapsed = 0.
        s.task_started_at = s.finished_elapsed = None
        s.time_limit = 35.
        s.done = s.success = False
        s.finish_standard_action = s.action_finished = False
        s.running = True

    def place(self, positions, quaternion=(1,0,0,0)):
        for q, pos in zip(self.scene.box_q,positions):
            self.scene.data.qpos[q:q+3] = pos
            self.scene.data.qpos[q+3:q+7] = quaternion
        mujoco.mj_forward(self.scene.model,self.scene.data)
        self.scene.update_score()

    def test_seed_positions_have_clearance(self):
        seen=set()
        for seed in range(47,167):
            positions, order = layout(seed)
            np.testing.assert_array_equal(positions,layout(seed)[0])
            self.assertEqual(sorted(order),[0,1,2])
            seen.add(tuple(positions.ravel()))
            for i in range(3):
                for j in range(i):
                    self.assertGreater(np.linalg.norm(positions[i]-positions[j]),2*R_TOP+.02)
        self.assertEqual(len(seen),120)

    def test_seed_changes_actual_mujoco_initial_positions(self):
        other = Scene(48)
        for scene in (self.scene, other):
            actual = scene.data.qpos[[q+axis for q in scene.box_q for axis in (0,1)]].reshape(3,2)
            np.testing.assert_array_equal(actual, layout(scene.seed)[0])
        self.assertGreater(np.linalg.norm(self.scene.positions-other.positions), .001)

    def test_representatives_cover_all_first_moves_and_reach_extremes(self):
        from select_food_scene_seeds import classify
        groups = classify()
        self.assertEqual(sum(group["count"] for group in groups["classes"]), 120)
        self.assertEqual(len(groups["classes"]), 6)
        self.assertEqual(len(set(groups["validation_seeds"])), 12)
        for group in groups["classes"]:
            reaches={seed:max(float(x*x+(y+.2)**2) for x,y in layout(seed)[0])
                     for seed in group["seeds"]}
            self.assertEqual(group["selected"],[min(reaches,key=reaches.get),max(reaches,key=reaches.get)])
            for seed in group["selected"]:
                self.assertEqual(layout(seed)[1][:2], [group["source"],group["destination"]])

    def test_hovering_or_rim_contact_is_not_nesting(self):
        self.place([[.4,-.3,TABLE_Z],[.4,-.3,TABLE_Z+HEIGHT],[.4,-.3,TABLE_Z+2*HEIGHT]])
        self.assertFalse(self.scene.success)
        self.assertEqual(self.scene.result()["components"]["nest"],0)

    def test_nested_chain_completes_in_air_without_release_or_prior_score(self):
        self.place([[.4,-.3,1.1],[.4,-.3,1.14],[.4,-.3,1.18]])
        self.assertTrue(self.scene.success)
        self.assertTrue(self.scene.done)
        self.assertEqual(self.scene.result()["components"]["bonus"],10)
        self.assertLess(self.scene.result()["total"],100)

    def test_standard_action_keeps_control_for_release_but_eval_does_not(self):
        s=self.scene
        s.finish_standard_action=True
        self.place([[.4,-.3,1.1],[.4,-.3,1.14],[.4,-.3,1.18]])
        self.assertTrue(s.success)
        self.assertFalse(s.done)
        self.assertTrue(s.running)
        s.action_finished=True
        s.update_score()
        self.assertTrue(s.done)
        self.assertFalse(s.running)

    def test_finishing_does_not_extend_deadline(self):
        s=self.scene
        s.finish_standard_action=True
        s.elapsed=35.
        self.place([[.4,-.3,1.1],[.4,-.3,1.14],[.4,-.3,1.18]])
        self.assertTrue(s.done)
        self.assertFalse(s.success)

    def test_supermarket_background_is_lightweight_and_noncolliding(self):
        from robot_competition.tasks.conveyor import scene_xml as task1_xml
        root=ET.fromstring(self.scene.xml)
        retail=[g for g in root.iter("geom") if g.get("name","").startswith("retail_")]
        old=[g for g in ET.fromstring(task1_xml(200049)).iter("geom") if g.get("name","").startswith("warehouse_")]
        self.assertLess(len(retail),len(old))
        self.assertTrue(all(g.get("contype")=="0" and g.get("conaffinity")=="0" for g in retail))
        self.assertFalse(any("warehouse_rack" in g.get("name","") for g in root.iter("geom")))

    def test_sideways_overlap_and_inverted_bowl_rejected(self):
        self.place([[.4,-.3,.8],[.45,-.3,.84],[.6,-.3,.8]])
        self.assertFalse(self.scene.success)
        self.assertEqual(self.scene.nest_count,0)
        self.place([[.4,-.3,.8],[.4,-.3,.84],[.4,-.3,.88]])
        q=self.scene.box_q[1]
        self.scene.data.qpos[q+3:q+7]=[0,1,0,0]
        self.scene.success=False  # Independent invalid configuration, not an already completed round.
        mujoco.mj_forward(self.scene.model,self.scene.data)
        self.scene.update_score()
        self.assertFalse(self.scene.success)

    def test_stage_scores_are_bounded_and_idempotent(self):
        s=self.scene
        s.lifted.update((0,1,2))
        s.above_sources.update((0,1,2))
        self.place([[.4,-.3,.8],[.4,-.3,.84],[.4,-.3,.88]])
        self.assertEqual(s.result()["total"],100)
        for _ in range(10):s.update_score()
        self.assertEqual(s.result()["total"],100)

    def test_three_real_bowls_fall_into_one_another(self):
        # Isolated object physics uses exactly the generated collision geometry.
        src=ET.fromstring(self.scene.xml)
        root=ET.Element("mujoco")
        root.append(src.find("default"))
        root.append(src.find("size"))
        root.append(copy.deepcopy(src.find("option")))
        asset=ET.SubElement(root,"asset")
        for mesh in src.findall("asset/mesh"):
            if mesh.get("name","").startswith("food_"):asset.append(mesh)
        world=ET.SubElement(root,"worldbody")
        world.append(src.find("worldbody/geom[@name='table']"))
        for i in range(3):
            b=src.find("worldbody/body[@name='box"+str(i)+"']")
            b.set("pos",f".4 -.3 {TABLE_Z+i*.10+.001}")
            world.append(b)
        m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
        d=mujoco.MjData(m)
        for _ in range(2500):mujoco.mj_step(m,d)
        heights=[float(d.xpos[m.body("box"+str(i)).id,2]) for i in range(3)]
        self.assertAlmostEqual(heights[0],TABLE_Z,delta=.002)
        self.assertTrue(all(.003<heights[i+1]-heights[i]<HEIGHT*.55 for i in (0,1)),heights)
        for i,q in enumerate(self.scene.box_q):
            self.scene.data.qpos[q:q+7] = d.qpos[i*7:i*7+7]
        mujoco.mj_forward(self.scene.model,self.scene.data)
        self.scene.update_score()
        self.assertTrue(self.scene.success)


    def test_untouched_buckets_rest_without_visible_rocking(self):
        src = ET.fromstring(self.scene.xml)
        root = ET.Element("mujoco")
        for tag in ("compiler", "option", "default", "asset", "size"):
            root.append(copy.deepcopy(src.find(tag)))
        world = ET.SubElement(root, "worldbody")
        world.append(copy.deepcopy(src.find("worldbody/geom[@name='table']")))
        for i in range(3):
            world.append(copy.deepcopy(src.find("worldbody/body[@name='box"+str(i)+"']")))
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mujoco.MjData(model)
        samples = []
        for step in range(10000):
            mujoco.mj_step(model, data)
            if step >= 2000:
                samples.append(data.qpos.copy())
        samples = np.array(samples)
        for i in range(3):
            self.assertLess(np.ptp(samples[:, i*7:i*7+3], axis=0).max(), .00005)
            # Sub-pixel residual motion: less than 0.1 degree after settling.
            quaternions = samples[:, i*7+3:i*7+7]
            angles = 2*np.arccos(np.clip(np.abs(quaternions @ quaternions[0]),0,1))
            self.assertLess(float(np.max(angles)), math.radians(.1))

    def test_closing_waits_for_both_finger_contacts(self):
        from robot_competition.tasks.nest_action import NestAction
        policy=NestAction()
        policy.source,policy.destination=0,1
        policy.carried_group={0}
        state=self.scene.state()
        policy.last=np.array(state["right_tip"])
        policy.transition("close",0.,policy.last,.65)
        state.update(elapsed=.8,grip_contacts=[[],[]])
        policy.command(state)
        self.assertEqual(policy.phase,"close")
        state.update(elapsed=1.,grip_contacts=[[0],[0]])
        policy.command(state)
        self.assertEqual(policy.phase,"close")
        state["elapsed"]=1.12
        policy.command(state)
        self.assertEqual(policy.phase,"lift")

    def test_held_bucket_finishes_lifting_instead_of_being_dropped(self):
        from robot_competition.tasks.nest_action import NestAction
        policy=NestAction()
        state=self.scene.state()
        policy.source,policy.destination=0,1
        policy.carried_group={0}
        policy.clearance=1.
        actual=np.array([.4,-.2,1.])
        policy.last=actual+[0,0,.01]
        state.update(right_tip=actual.tolist(),elapsed=2.,grip_contacts=[[0],[0]])
        state["boxes"][0]=(actual-GRIP_OFFSET).tolist()
        state["box_bounds"][0][0][2]=.99
        mujoco.mju_mat2Quat(policy.quaternion,np.asarray(state["right_rotation"]).ravel())
        policy.grasp_q=policy.quaternion.copy()
        policy.opening=100
        policy.transition("lift",0.,policy.last,.3)
        before=policy.last.copy()
        policy.command(state)
        np.testing.assert_allclose(policy.command(state),before,atol=1e-10)
        self.assertEqual(policy.phase,"lift")
        self.assertEqual(policy.opening,100)
        self.assertGreater(policy.target[2],actual[2])

    def test_release_opens_fully_only_after_leaving_the_stack(self):
        from robot_competition.tasks.nest_action import NestAction
        policy=NestAction()
        policy.source,policy.destination=0,1
        state=self.scene.state()
        state.update(right_rotation=GRASP_ROTATION.tolist(),parents=[1,-1,0])
        policy.quaternion=policy.grasp_q.copy()
        policy.last=np.array(state["right_tip"])
        policy.transition("release",0.,policy.last,.4)
        state.update(elapsed=1.,gripper=0.)
        policy.command(state)
        self.assertEqual(policy.phase,"release")
        state.update(elapsed=1.1,gripper=-.06)
        policy.command(state)
        self.assertEqual(policy.phase,"retreat")
        self.assertEqual(policy.opening,85)
        state.update(elapsed=policy.begin+policy.duration+.1,right_tip=policy.target.tolist())
        policy.command(state)
        self.assertEqual(policy.phase,"open")
        self.assertEqual(policy.opening,85)
        state["elapsed"]=policy.begin+policy.duration+.1
        policy.command(state)
        self.assertEqual(policy.phase,"open")
        state["gripper"]=-.4
        policy.command(state)
        self.assertEqual(policy.phase,"settle")

    def test_grasp_parameters_follow_actual_stack_not_seed(self):
        from robot_competition.tasks.nest_action import NestAction
        state=self.scene.state()
        state["parents"]=[-1,0,-1]
        policy=NestAction()
        policy.source=0
        state["seed"]=47
        policy.select_grasp(state)
        first=(policy.grasp_yaw,policy.closure,policy.grip_offset.copy())
        state["seed"]=150
        policy.select_grasp(state)
        self.assertEqual((policy.grasp_yaw,policy.closure),first[:2])
        np.testing.assert_allclose(policy.grip_offset,first[2])
        self.assertEqual(policy.carried_group,{0,1})
        self.assertEqual(policy.closure,92)
        policy.source=2
        policy.select_grasp(state)
        self.assertEqual(policy.carried_group,{2})
        self.assertEqual(policy.closure,100)

    def test_readiness_checks_task_specific_actual_gripper_opening(self):
        from robot_competition.tasks.task1 import Environment
        from robot_competition.tasks.food_boxes import HOME, HOME_ROTATIONS
        from robot_competition.tasks.conveyor import Scene as ConveyorScene
        env = object.__new__(Environment)
        env.home, env.home_rotations = HOME, HOME_ROTATIONS
        env.ready_limits = {"gripper_error_rad": .03}
        for scene, expected in ((self.scene, -.4), (ConveyorScene(47), 0.)):
            env.scene = scene
            for actual, accepted in ((expected, True), (-.4-expected, False)):
                scene.data.qpos[scene.joint_q[28:]] = actual
                self.assertEqual(env.readiness()[0], accepted)

    def test_ready_right_wrist_matches_rim_grasp(self):
        from robot_competition.tasks.food_boxes import HOME_ROTATIONS
        np.testing.assert_allclose(HOME_ROTATIONS["r"],GRASP_ROTATION)

    def test_lift_transfer_keeps_command_continuous_despite_tracking_lag(self):
        from robot_competition.tasks.nest_action import NestAction,GRIP_OFFSET
        policy=NestAction()
        policy.source,policy.destination=0,1
        policy.carried_group={0}
        policy.clearance=.92
        policy.last=np.array([.4,-.3,1.05])
        policy.quaternion=policy.grasp_q.copy()
        policy.transition("lift",0.,policy.last,.3)
        state=self.scene.state()
        state.update(elapsed=1.,right_tip=[.4,-.3,1.04],
                     right_rotation=GRASP_ROTATION.tolist(),grip_contacts=[[0],[0]])
        state["boxes"][0]=(np.array(state["right_tip"])-GRIP_OFFSET).tolist()
        state["box_bounds"][0][0][2]=.93
        before=np.array(policy.command(state))
        self.assertEqual(policy.phase,"transfer")
        after=np.array(policy.command(state))
        np.testing.assert_allclose(after,before,atol=1e-9)
        self.assertAlmostEqual(policy.target[2],before[2])

    def test_alignment_does_not_accumulate_unbounded_position_corrections(self):
        from robot_competition.tasks.nest_action import NestAction
        policy = NestAction()
        policy.source, policy.destination = 0, 1
        policy.last = np.array([.5, -.2, 1.])
        policy.transition("align", 0., policy.last, .4)
        state = self.scene.state()
        state.update(right_tip=[.52,-.2,1.],
                     boxes=[[.405,-.3,.95],[.4,-.3,.78],[.6,-.4,.78]])
        for t in np.linspace(1.,5.,120):
            state["elapsed"] = t
            policy.command(state)
        self.assertEqual(policy.phase, "align")
        np.testing.assert_allclose(policy.target, [.5,-.2,1.])

    def test_actual_nested_stack_releases_even_before_planned_insertion(self):
        from robot_competition.tasks.nest_action import NestAction
        policy = NestAction()
        policy.source, policy.destination = 0, 1
        policy.last = np.array([.5,-.2,1.])
        policy.transition("align", 0., policy.last, .4)
        state = self.scene.state()
        state.update(elapsed=1., right_tip=[.51,-.2,1.],
                     boxes=[[.405,-.3,.81],[.4,-.3,.78],[.6,-.4,.78]],
                     parents=[1,-1,-1], supported=[True]*3,
                     box_velocity=[[0.]*6]*3, box_up=[[0.,0.,1.]]*3)
        policy.command(state)
        state["elapsed"] = 1.2
        policy.command(state)
        self.assertEqual(policy.phase, "release")
        np.testing.assert_allclose(policy.target, state["right_tip"])

    def test_bottom_edge_blocks_contact_outside_old_square_support(self):
        # Probe under the circular edge, outside the old square collision area.
        src = ET.fromstring(self.scene.xml)
        root = ET.Element("mujoco")
        for tag in ("compiler", "option", "default", "asset", "size"):
            root.append(copy.deepcopy(src.find(tag)))
        world = ET.SubElement(root, "worldbody")
        bucket = copy.deepcopy(src.find("worldbody/body[@name='box0']"))
        bucket.set("pos", "0 0 1")
        world.append(bucket)
        ET.SubElement(world, "geom", name="edge_probe", type="sphere",
                      pos=".036 0 .9995", size=".001", contype="2", conaffinity="1")
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        probe = model.geom("edge_probe").id
        contacts = [c for c in data.contact if probe in (c.geom1, c.geom2)]
        self.assertTrue(contacts, "Circular bottom edge must block objects")
        self.assertTrue(any(c.dist < 0 for c in contacts))

    def test_real_gripper_opens_and_transports_bowl_without_attachment(self):
        for paired in (False, True):
            with self.subTest(paired=paired):
                self.check_rim_transport(paired)

    def check_rim_transport(self, paired):
        # A driven test stand moves the wrist; only finger contacts hold the bowl.
        # Production keeps the full floating-base MPC/WBC robot.
        import copy
        src = ET.fromstring(self.scene.xml)
        root = ET.Element("mujoco")
        for tag in ("compiler", "option", "default", "asset", "size"):
            root.append(copy.deepcopy(src.find(tag)))
        world = ET.SubElement(root, "worldbody")
        world.append(copy.deepcopy(src.find("worldbody/geom[@name='table']")))
        bowl = copy.deepcopy(src.find("worldbody/body[@name='box0']"))
        bowl.set("pos", f".4 -.3 {TABLE_Z+.001}")
        world.append(bowl)
        if paired:
            inner = copy.deepcopy(src.find("worldbody/body[@name='box1']"))
            inner.set("pos", f".4 -.3 {TABLE_Z+.029}")
            world.append(inner)
        rotation = GRASP_ROTATION
        offset = GRIP_OFFSET
        initial_opening = -.4
        hand = copy.deepcopy(src.find(".//body[@name='zarm_r7_link']"))
        hand.remove(hand.find("joint"))
        ET.SubElement(hand, "freejoint")
        hand.set("pos", "0 0 1")
        world.append(hand)
        ET.SubElement(world, "body", name="stand", mocap="true", pos="0 0 1")
        equality = ET.SubElement(root, "equality")
        ET.SubElement(equality, "weld", body1="zarm_r7_link", body2="stand", solref=".003 1")
        for constraint in src.find("equality"):
            if any(value.startswith("r_") for value in constraint.attrib.values()):
                equality.append(copy.deepcopy(constraint))
        actuator = ET.SubElement(root, "actuator")
        ET.SubElement(actuator, "motor", joint="r_f_bar_1_joint", ctrlrange="-5 5")
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mujoco.MjData(model)
        joint = model.joint("r_f_bar_1_joint")
        def blend(t):
            a = np.clip(t, 0., 1.)
            return a**3*(10-15*a+6*a*a)
        close_at, lift_at, transfer_at = 3.2, 4., 5.5
        for step in range(9000):
            t = step*.001
            z = TABLE_Z+offset[2] + .18*blend((t-lift_at)/1.5)
            z += .10*(1-blend((t-.5)/1.5))
            mujoco.mju_mat2Quat(data.mocap_quat[0], rotation.ravel())
            data.mocap_pos[0] = [.4+offset[0]-.08*(1-blend(t-2.))+.13*blend((t-transfer_at)/2),
                                 -.3+offset[1]+.18*blend((t-transfer_at)/2), z]
            data.mocap_pos[0] += rotation @ np.array([0,0,.225])
            if step == 0:
                q = model.jnt_qposadr[model.body_jntadr[model.body("zarm_r7_link").id]]
                data.qpos[q:q+3] = data.mocap_pos[0]
                data.qpos[q+3:q+7] = data.mocap_quat[0]
                mujoco.mj_forward(model,data)
            close_blend = blend((t-close_at)/.65)
            target = initial_opening*(1-close_blend) + (-.032 if paired else 0.)*close_blend
            data.ctrl[0] = Scene.gripper_kp*(target-data.qpos[joint.qposadr[0]])-.5*data.qvel[joint.dofadr[0]]
            mujoco.mj_step(model, data)
            if step == int(transfer_at*1000):
                bucket_id = model.body("box0").id
                lifted_position = data.xpos[bucket_id].copy()
                # A rim grasp can rotate the bucket about the contact. Check
                # that contact point follows the hand, not its moving centroid.
                grip_anchor = data.xmat[bucket_id].reshape(3,3).T @ (
                    data.site_xpos[model.site("r_push").id]-lifted_position)
            if step == 1200:
                self.assertLess(data.qpos[joint.qposadr[0]], -.35)
        position = data.xpos[model.body("box0").id]
        self.assertGreater(position[2], TABLE_Z+.08)
        self.assertGreater(position[0]-lifted_position[0], .08)
        self.assertGreater(position[1]-lifted_position[1], .12)
        carried_anchor = position+data.xmat[bucket_id].reshape(3,3) @ grip_anchor
        np.testing.assert_allclose(carried_anchor, data.site_xpos[model.site("r_push").id], atol=.015)

        if paired:
            inner_id = model.body("box1").id
            self.assertGreater(data.xpos[inner_id,2], TABLE_Z+.10)
            self.assertLess(np.linalg.norm(data.xpos[inner_id,:2]-position[:2]), .02)
            self.assertGreater(data.xmat[inner_id,8], .96)


if __name__=="__main__":
    unittest.main()
