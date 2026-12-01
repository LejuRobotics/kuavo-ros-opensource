"""Contact/containment regression fixtures, independent of the sorting policy."""
import unittest
import json
from pathlib import Path
import yaml
import mujoco
import numpy as np
from robot_competition.tasks.parcels import Scene, layout, TABLE, SCAN, FLOOR, RIM, BINS, BIN_Y


class Parcels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=Scene(seed=47)

    def setUp(self):
        self.s=self.scene
        mujoco.mj_resetData(self.s.model,self.s.data)
        self.s.events[:]=False
        self.s.took_from_scanner[:]=[False]*3
        self.s.took_from_table[:]=[False]*3
        self.s.done=self.s.running=False
        self.s.routes=layout(self.s.seed)[2]
        self.s.active=None
        mujoco.mj_forward(self.s.model,self.s.data)

    def place(self,i,x,y,z):
        q=self.s.model.joint("parcel_free"+str(i)).qposadr[0]
        self.s.data.qpos[q:q+7]=[x,y,z,1,0,0,0]
        mujoco.mj_forward(self.s.model,self.s.data)
        self.s.update_score()

    def test_action_blend_stays_in_slerp_interval(self):
        import ast
        source=(Path(__file__).resolve().parents[1]/'scripts/task3_action.py').read_text()
        function=next(n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=='smooth')
        namespace={}
        exec(compile(ast.Module(body=[function],type_ignores=[]),'<action-blend>','exec'),namespace)
        values=[namespace['smooth'](u) for u in np.r_[np.linspace(0,1,10001),1.-np.logspace(-16,-3,100)]]
        self.assertGreaterEqual(min(values),0.)
        self.assertLessEqual(max(values),1.)
        self.assertEqual((values[0],values[10000]),(0.,1.))

    def test_grasp_frame_stays_stable_when_bag_rests_on_its_side(self):
        import ast
        from scipy.spatial.transform import Rotation
        from robot_competition.tasks.parcels import BODY_ANGLES, BODY_WRIST, HAND_POINTS
        from robot_competition.tasks.conveyor import HOME_ROTATIONS as PALM_DOWN
        source=(Path(__file__).resolve().parents[1]/'scripts/task3_action.py').read_text()
        function=next(n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=='grasp_frame')
        latest={'fixtures': {'scanner': {'half': [0.12,0.12,.005]}}}
        namespace=dict(np=np,Rotation=Rotation,BODY_ANGLES=BODY_ANGLES,BODY_WRIST=BODY_WRIST,HAND_POINTS=HAND_POINTS,
                       PALM_DOWN=PALM_DOWN,TABLE=TABLE,latest=latest,
                       center=lambda i: np.array([.42,0.,.865]),
                       fixture_point=lambda name,local: np.array([.425,.005,.826]))
        exec(compile(ast.Module(body=[function],type_ignores=[]),'<grasp-frame>','exec'),namespace)
        poses=[]
        for roll in (0.,89.9,90.,90.1,180.):
            latest['orientations']=[Rotation.from_euler('ZX',[94.,roll],degrees=True).as_matrix()]
            poses.append(namespace['grasp_frame']('r',0)[1:])
        np.testing.assert_allclose(poses[0][1],[.42,0.,.860],atol=1e-10)
        for rotation,position in poses[1:]:
            np.testing.assert_allclose(rotation,poses[0][0],atol=1e-10)
            np.testing.assert_allclose(position,poses[0][1],atol=1e-10)
        namespace['center']=lambda i:np.array([.42,0.,.885])
        raised=namespace['grasp_frame']('r',0)[2]
        np.testing.assert_allclose(raised-poses[-1][1],[0.,0.,.020],atol=1e-10)

    def test_action_retry_uses_wall_budget_when_physics_lags(self):
        import ast
        from robot_competition.tasks.parcels import can_retry_grasp
        source=(Path(__file__).resolve().parents[1]/'scripts/task3_action.py').read_text()
        calls=[node for node in ast.walk(ast.parse(source)) if isinstance(node,ast.Call)
               and isinstance(node.func,ast.Name) and node.func.id=='can_retry_grasp']
        self.assertEqual(len(calls),2)
        latest={'elapsed':10.,'scoring_elapsed':59.,'orientations':[np.eye(3)],
                'parcel_speed':[[0.,0.]],'scanner_parcel':0,'fixtures':{'scanner':None}}
        namespace=dict(can_retry_grasp=can_retry_grasp,side='l',i=0,remaining=0,
                       center=lambda i:np.array([.3,.4,TABLE+.024]),latest=latest)
        for call in calls:
            expression=compile(ast.Expression(call),'<retry-budget>','eval')
            self.assertFalse(eval(expression,namespace))
            latest['scoring_elapsed']=10.
            self.assertTrue(eval(expression,namespace))
            latest['scoring_elapsed']=59.

    def test_palm_orientation_uses_each_visible_hand_frame(self):
        from robot_competition.tasks.conveyor import HOME_ROTATIONS as down
        from robot_competition.tasks.parcels import palm_tilt
        for side in "lr":
            self.assertAlmostEqual(palm_tilt(side,down[side]),0.)
            flipped=down[side]@np.diag([1,-1,-1])
            self.assertAlmostEqual(palm_tilt(side,flipped),180.)

    def test_mailer_has_only_connected_body_and_flat_ends(self):
        body=self.s.model.body("parcel0").id
        ids=np.flatnonzero(self.s.model.geom_bodyid==body)
        self.assertEqual({self.s.model.geom(g).name for g in ids},{"mailer0","near0","far0"})
        self.assertTrue(all(self.s.model.geom(g).contype[0] for g in ids))
        np.testing.assert_allclose(np.diff(self.s.local_bounds,axis=0)[0],[.19,.078,.047],atol=.003)

    def test_arm_damping_remains_resolved_at_one_khz(self):
        # A folded shoulder can have much less effective inertia than a single
        # link suggests. Include coupling to the floating base and other joints.
        model, data = self.s.model, self.s.data
        mass = np.empty((model.nv, model.nv))
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/torque_control.yaml").read_text())
        kd = np.asarray(config["competition"]["tracking_kd"][12:26])
        rng = np.random.RandomState(47)
        limits = model.jnt_range[self.s.arm_joints]
        for _ in range(24):
            data.qpos[self.s.arm_q] = rng.uniform(limits[:, 0], limits[:, 1])
            mujoco.mj_forward(model, data)
            mujoco.mj_fullM(model, mass, data.qM)
            inverse = np.linalg.inv(mass)[np.ix_(self.s.arm_v, self.s.arm_v)]
            rate = np.linalg.eigvalsh(np.sqrt(kd)[:, None] * inverse * np.sqrt(kd)[None, :])[-1]
            self.assertLess(rate * model.opt.timestep, .4)

    def test_all_48_actuators_execute_published_torque(self):
        self.s.data.qpos[2] = 1.5
        tau = np.linspace(-.2, .2, 48)
        self.s.command_torque(tau)
        self.s.step()
        np.testing.assert_array_equal(self.s.data.ctrl[self.s.joint_act], tau)
        np.testing.assert_allclose(self.s.data.qfrc_actuator[self.s.joint_v], tau, atol=1e-12)
        np.testing.assert_array_equal(self.s.model.body_gravcomp, 0.)

    def test_body_contact_across_mesh_seam_is_still_a_grip(self):
        poses=json.loads((Path(__file__).parent/'fixtures/task3_grasp_regressions.json').read_text())
        self.s.data.qpos[:self.s.model.joint('scanner_free').qposadr[0]]=poses['body_seam']
        mujoco.mj_forward(self.s.model,self.s.data)
        self.assertTrue(self.s.state()['body_grip'][1]['r'])

    def test_ik_recovers_from_far_bin_branch_without_command_jump(self):
        from scipy.spatial.transform import Rotation
        from robot_competition.tasks.parcels import BODY_ANGLES
        from robot_competition.tasks.conveyor import HOME_ROTATIONS as down
        poses=json.loads((Path(__file__).parent/'fixtures/task3_grasp_regressions.json').read_text())
        s=self.s
        s.data.qpos[:s.model.joint('scanner_free').qposadr[0]]=poses['coiled_arm']
        s.ik_targets.clear();s.ik_commands.clear();s.ik_steps.clear();s.ik_retry.clear()
        mujoco.mj_forward(s.model,s.data)
        rotation=Rotation.from_euler('ZYX',BODY_ANGLES['r']).as_matrix()@down['r']
        previous=None
        previous_step=np.zeros(7)
        for goal in ([.48,-.25,1.0],[.452,.011,.987],[.44,.005,.837]):
            for _ in range(150):
                q=s.ik('r',goal,iterations=3,rotation=rotation)
                if previous is not None:
                    step=q-previous
                    self.assertLessEqual(np.max(np.abs(step)),.028000001)
                    self.assertLessEqual(np.max(np.abs(step-previous_step)),.002000001)
                    previous_step=step
                previous=q.copy()
                s.data.qpos[s.arm_q[7:]]=q
                mujoco.mj_forward(s.model,s.data)
            self.assertLess(np.linalg.norm(s.data.site('r_push').xpos-goal),.005)
            self.assertLessEqual(abs(q[5]),np.deg2rad(16.)+1e-6)
            self.assertLessEqual(abs(q[6]),np.deg2rad(16.)+1e-6)
            limits=s.model.jnt_range[s.arm_joints[7:]]
            self.assertTrue(np.all(q>=limits[:,0]-1e-6))
            self.assertTrue(np.all(q<=limits[:,1]+1e-6))

    def test_ik_stops_at_goal_without_ringing(self):
        from unittest.mock import patch
        from robot_competition.tasks.conveyor import Scene as BipedScene
        s=self.s
        initial=np.array([.2,.3,-.2,-1.4,-.4,0.,0.])
        destination=initial.copy();destination[0]+=.5
        previous=initial.copy();s.ik_commands={'l':previous.copy()};s.ik_steps={}
        s.ik_targets={'l':previous.copy()};s.ik_retry={}
        with patch.object(BipedScene,'ik',return_value=destination):
            for _ in range(100):
                q=s.ik('l',[.4,.4,.9],iterations=3,rotation=np.eye(3))
                self.assertLessEqual(q[0],destination[0]+1e-8)
                self.assertGreaterEqual(q[0],previous[0]-1e-8)
                previous=q.copy()
        np.testing.assert_allclose(previous,destination,atol=1e-6)

    def test_ik_brakes_before_joint_boundary(self):
        from unittest.mock import patch
        from robot_competition.tasks.conveyor import Scene as BipedScene
        s=self.s
        destination=s.data.qpos[s.arm_q[:7]].copy()
        destination[1]=min(s.model.jnt_range[s.arm_joints[1],1],np.deg2rad(75.))
        previous=destination.copy();previous[1]-=.05
        s.ik_commands={'l':previous.copy()};s.ik_steps={};s.ik_retry={}
        last_step=np.zeros(7)
        with patch.object(BipedScene,'ik',return_value=destination):
            for _ in range(40):
                q=s.ik('l',[.4,.4,.9],iterations=3,rotation=np.eye(3))
                step=q-previous
                self.assertLessEqual(float(np.abs(step).max()),.028000001)
                self.assertLessEqual(float(np.abs(step-last_step).max()),.002000001)
                self.assertLessEqual(q[1],destination[1]+1e-10)
                previous,last_step=q.copy(),step.copy()
        np.testing.assert_allclose(previous,destination,atol=1e-8)

    def test_real_thumb_index_body_pinch_is_not_misreported_as_release(self):
        pose=json.loads((Path(__file__).parent/'fixtures/task3_grasp_regressions.json').read_text())['thumb_index_carry']
        self.s.data.qpos[:]=pose
        mujoco.mj_forward(self.s.model,self.s.data)
        state=self.s.state()
        self.assertEqual(state['finger_contacts'][2],[('r','index'),('r','thumb')])
        self.assertTrue(state['body_grip'][2]['r'])
        q=self.s.model.joint('parcel_free2').qposadr[0]
        self.s.data.qpos[q:q+3]=[1.5,1.5,1.5]
        mujoco.mj_forward(self.s.model,self.s.data)
        self.assertFalse(self.s.state()['body_grip'][2]['r'])

    def test_loaded_arm_can_recover_from_straight_elbow(self):
        pose=json.loads((Path(__file__).parent/'fixtures/task3_grasp_regressions.json').read_text())['loaded_straight_arm']
        s=self.s
        s.data.qpos[:]=pose['q']
        s.ik_targets.clear();s.ik_commands.clear();s.ik_steps.clear();s.ik_retry.clear()
        mujoco.mj_forward(s.model,s.data)
        self.assertTrue(any(item['l'] for item in s.state()['body_grip']))
        goal=np.array(pose['cartesian']['l'])
        rotation=np.array(pose['cartesian_rotation']['l'])
        # This captured regression used the former virtual fingertip site.
        # Preserve its physical wrist target after moving the IK reference point.
        from robot_competition.tasks.parcels import HAND_POINTS
        goal+=rotation@(HAND_POINTS['l']-[0.,0.,-.225])
        previous=s.data.qpos[s.arm_q[:7]].copy()
        s.ik_commands['l']=previous.copy()
        previous_step=np.zeros(7)
        for _ in range(150):
            q=s.ik('l',goal,iterations=3,rotation=rotation)
            step=q-previous
            self.assertLessEqual(np.max(np.abs(step)),.028000001)
            self.assertLessEqual(np.max(np.abs(step-previous_step)),.002000001)
            previous,previous_step=q.copy(),step.copy()
            s.data.qpos[s.arm_q[:7]]=q
            mujoco.mj_forward(s.model,s.data)
        self.assertLess(np.linalg.norm(s.data.site('l_push').xpos-goal),.005)

    def test_task3_deadline_does_not_change_other_tasks(self):
        from robot_competition.tasks.parcels import LIMIT
        from robot_competition.tasks.conveyor import LIMIT as task1_limit
        from robot_competition.tasks.food_boxes import LIMIT as task2_limit
        self.assertEqual((LIMIT, task1_limit, task2_limit), (60.,45.,35.))
        self.assertEqual(Scene(47).time_limit,60.)
        self.assertIsNone(Scene(47,time_limit=None).time_limit)

    def test_seed_layout_and_all_scan_distributions(self):
        red=set()
        footprint=np.diff(self.scene.local_bounds[:,:2],axis=0)[0][::-1]
        for seed in range(47,167):
            a,c,route=layout(seed)
            self.assertTrue(np.array_equal(a,layout(seed)[0]))
            red.add(route.count("red"))
            for i in range(3):
                for j in range(i):
                    self.assertTrue(np.any(np.abs(a[i]-a[j])>footprint))
        self.assertEqual(red,{0,1,2,3})

    def test_seeded_parcels_clear_scanner_and_rails(self):
        model,data=self.s.model,self.s.data
        obstacles={model.geom(name).id for name in ("scanner_base","scanner","side_rail0","side_rail1")}
        for seed in range(47,167):
            mujoco.mj_resetData(model,data)
            for i,xy in enumerate(layout(seed)[0]):
                q=model.joint("parcel_free"+str(i)).qposadr[0]
                data.qpos[q:q+7]=[*xy,TABLE+.024,np.sqrt(.5),0,0,np.sqrt(.5)]
            mujoco.mj_forward(model,data)
            self.assertFalse(any(c.dist<0 and any(g in obstacles for g in c.geom)
                                 and any(g in self.s.parcel_geoms for g in c.geom)
                                 for c in data.contact),seed)

    def test_scanner_requires_contact_tracks_identity_and_clears(self):
        x,y,z=SCAN
        self.place(0,x,y,z+.035)
        self.assertIsNone(self.s.active)
        self.place(0,x,y,z+.0213)
        self.assertEqual(self.s.active,0)
        self.assertEqual(self.s.result()["total"],5)
        self.assertEqual(self.s.state()["signal"],self.s.routes[0])
        self.place(0,x,y,z+.08)
        self.assertIsNone(self.s.active)
        self.place(0,x,y,z+.0213)
        self.assertEqual(self.s.result()["total"],5)

    def test_low_box_accepts_supported_stack_above_rim(self):
        for color,x in BINS.items():
            self.setUp()
            self.s.routes=[color]*3
            for i,angle in enumerate((25,40,55) if color=="red" else (87,94,105)):
                offset=.020
                q=self.s.model.joint("parcel_free"+str(i)).qposadr[0]
                t=np.deg2rad(angle)/2
                self.s.data.qpos[q:q+7]=[x if color=="red" else x-.020,BIN_Y+offset,RIM+.090,np.cos(t),0,0,np.sin(t)]
                mujoco.mj_step(self.s.model,self.s.data,nstep=650)
            self.s.events[:,:3]=True
            self.s.update_score()
            self.assertTrue(self.s.events[:,4].all())
            high=max((self.s.hull@self.s.data.xmat[b].reshape(3,3).T+self.s.data.xpos[b])[:,2].max()
                     for b in self.s.box_bodies)
            self.assertGreater(high,RIM)

    def test_wrong_bin_correction_and_full_bonus(self):
        good=self.s.routes[0]
        other="green" if good=="red" else "red"
        self.s.events[0,:3]=True
        self.place(0,BINS[good],BIN_Y,RIM+.03)
        self.assertFalse(self.s.events[0,3])
        self.place(0,BINS[other],BIN_Y,FLOOR+.0213)
        self.assertEqual(self.s.result()["total"],16)
        self.place(0,BINS[good],BIN_Y,FLOOR+.0213)
        self.assertEqual(self.s.result()["total"],31)
        self.s.events[1:]=True
        self.s.update_score()
        self.assertTrue(self.s.result()["success"])
        self.assertEqual(self.s.result()["total"],100)
