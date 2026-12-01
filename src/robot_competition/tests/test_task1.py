"""Scene geometry and isolated belt physics. Full robot control: live_mpc_wbc.py."""
import unittest
import numpy as np
import mujoco
from robot_competition.tasks.conveyor import Scene, BOX_HALF, BELT_X, BELT_Y, BELT_Z, BIN_LOW, BIN_HIGH, HOME, TABLE_Z, SWITCH_HALF, BELT_ORIGIN, HOME_ROTATIONS, PUSH_ROTATION, rotation_error, SPAWN_Y, STRIPE_COUNT
from robot_competition.tasks.push_action import PushAction


class Conveyor(unittest.TestCase):
    def test_lower_has_no_initial_sideways_jump(self):
        action = PushAction()
        action.phase, action.box = "lower", 0
        action.origin = np.array([.4, -.25, BELT_Z + .09])
        action.last = action.origin.copy()
        action.target = np.array([.4, -.3, BELT_Z + .04])
        state = dict(elapsed=0., boxes=[[.45, -.3, BELT_Z + .02]],
                     right_tip=action.origin.tolist())
        np.testing.assert_allclose(action.local_command(state), action.origin)

    def test_retract_preserves_incoming_velocity(self):
        action = PushAction()
        action.phase = "retract"
        action.origin = np.array([.55, -.3, BELT_Z + .04])
        action.last = action.origin.copy()
        action.target = action.origin + [-.04, 0., 0.]
        action.origin_velocity = np.array([.01, -.038, 0.])
        position = action.local_command(dict(
            elapsed=.0001, right_tip=action.origin.tolist()))
        np.testing.assert_allclose(
            (position - action.origin) / .0001,
            action.origin_velocity, atol=1e-5)

    def test_observation_prediction_never_completes_edge_early(self):
        action = PushAction()
        action.phase, action.box = "push", 0
        action.last = np.array([.57, -.3, BELT_Z + .04])
        state = dict(elapsed=1., spawned=[True],
                     belt_boxes=[[.58, -.3, BELT_Z + .02]],
                     belt_box_high=[[BELT_X[1] - .006, -.27, BELT_Z + .04]],
                     belt_box_velocity=[[.12, -.038, 0.]],
                     belt_right_tip=action.last.tolist(),
                     belt_position=BELT_ORIGIN.tolist(), belt_rotation=np.eye(3).tolist())
        action.command(state, observation_age=.05)
        self.assertEqual(action.phase, "push")
        # Prediction must not mutate the ROS observation reused by the next call.
        self.assertEqual(state["belt_boxes"][0][1], -.3)
        previous_time = action.previous_time
        state["elapsed"] = previous_time - .02
        action.command(state)
        self.assertEqual(action.previous_time, previous_time)

    def test_near_body_approach_is_reachable_with_flat_wrist(self):
        scene = self.ready_kinematics()
        for x in (.315, .334):
            action = PushAction()
            action.local_command(dict(elapsed=1., spawned=[True],
                                      boxes=[[x, -.17, BELT_Z + .02]],
                                      right_tip=HOME["r"].tolist()))
            self.assertEqual(action.phase, "approach")
            scene.ik_targets.clear()
            scene.ik("r", action.target, iterations=240)
            mujoco.mj_forward(scene.model, scene.ikdata)
            actual = scene.ikdata.site_xpos[scene.model.site("r_push").id]
            self.assertLess(np.linalg.norm(actual - action.target), .02)
            self.assertGreater(actual[2], BELT_Z + .055)

    def test_working_corridor_covers_spawn_extremes(self):
        scene = self.ready_kinematics()
        for x in np.linspace(.26, .565, 9):
            for y in np.linspace(-.40, -.28, 7):
                scene.ik_targets.clear()
                goal = [x, y, BELT_Z + .04]
                scene.ik("r", goal, iterations=240)
                mujoco.mj_forward(scene.model, scene.ikdata)
                site = scene.model.site("r_push").id
                self.assertLess(np.linalg.norm(scene.ikdata.site_xpos[site] - goal), .005)

    def test_stalled_approach_replans_without_bypassing_clearance(self):
        action = PushAction()
        action.phase, action.box = "approach", 0
        action.target = np.array([.5, -.21, BELT_Z + .09])
        action.local_command(dict(
            elapsed=3., right_tip=HOME["r"].tolist(),
            boxes=[[.334, -.29, BELT_Z + .02]]))
        self.assertEqual(action.phase, "approach")
        self.assertEqual(action.begin, 3.)
        self.assertLessEqual(action.target[1], -.28)
        self.assertGreater(action.target[2], BELT_Z + .055)

    def ready_kinematics(self):
        scene = Scene()
        scene.data.qpos[:7] = [.007, 0, .821, .99955, 0, .03, 0]
        scene.data.qpos[3:7] /= np.linalg.norm(scene.data.qpos[3:7])
        scene.data.qpos[scene.arm_q] = [.15, 0, 0, -.4, 0, 0, 0] * 2
        scene.data.qpos[scene.head_q] = np.deg2rad(25)
        scene.data.qpos[scene.joint_q[28:]] = 0.
        for side, ids in (("l", scene.arm_q[:7]), ("r", scene.arm_q[7:])):
            scene.data.qpos[ids] = scene.ik(side, HOME[side], iterations=1000,
                                          rotation=HOME_ROTATIONS[side])
        mujoco.mj_forward(scene.model, scene.data)
        return scene

    def park_robot(self, scene):
        # Belt-only tests keep the uncontrolled floating robot away from the table.
        scene.data.qpos[0] = -10
        mujoco.mj_forward(scene.model, scene.data)

    def place(self, scene, i, position, quaternion=(1, 0, 0, 0)):
        scene.spawned[i] = True
        q = scene.box_q[i]
        scene.data.qpos[q:q+7] = [*position, *quaternion]
        mujoco.mj_forward(scene.model, scene.data)

    def test_layout_initialization_and_seed(self):
        a, b, c = Scene(7), Scene(7), Scene(8)
        np.testing.assert_equal(a.spawn_x, b.spawn_x)
        self.assertFalse(np.array_equal(a.spawn_x, c.spawn_x))
        left = c.targets[c.arm_act[:7]].copy()
        c.command_arm(np.zeros(14))
        np.testing.assert_equal(c.targets[c.arm_act[:7]], left)
        self.assertTrue(np.all(a.spawn_x - BOX_HALF >= BELT_X[0] + .02))
        self.assertTrue(np.all(a.spawn_x + BOX_HALF <= BELT_X[1] - .02))
        self.assertAlmostEqual(BIN_HIGH[0] + .01 - BELT_X[1], .005 + 2 * BOX_HALF)
        self.assertAlmostEqual(BELT_X[1] - BIN_LOW[0], .045)
        self.assertAlmostEqual(BIN_HIGH[0] - BIN_LOW[0], .08)
        self.assertLess(BIN_HIGH[1] + .01, BELT_Y[0])
        self.assertLess(BIN_HIGH[0] - BIN_LOW[0], BELT_X[1] - BELT_X[0])
        table = a.model.geom("table").id
        self.assertLess(a.model.geom_pos[table, 1] - a.model.geom_size[table, 1], BIN_LOW[1] - .01)
        self.assertAlmostEqual(a.model.geom_pos[table, 0], .53)
        self.assertAlmostEqual(2 * a.model.geom_size[table, 0], .60)
        self.assertAlmostEqual(2 * a.model.geom_size[a.belt_id, 0], .33)
        self.assertAlmostEqual(2 * a.model.geom_size[table, 1], 1.34)
        self.assertAlmostEqual(2 * a.model.geom_size[a.belt_id, 1], 1.02)
        self.assertAlmostEqual(a.data.xpos[a.belt_body, 1], 0.)
        self.assertAlmostEqual(sum(BELT_Y) / 2, 0.)
        self.assertAlmostEqual(a.model.geom_pos[table, 2] + a.model.geom_size[table, 2], TABLE_Z)
        floor = a.model.geom("bin_floor").id
        self.assertAlmostEqual(a.model.geom_pos[floor, 2] - a.model.geom_size[floor, 2], TABLE_Z)
        self.assertLess(BIN_HIGH[2], BELT_Z - .04)
        np.testing.assert_allclose(a.model.geom_size[a.box_geoms[0]], SWITCH_HALF)
        self.park_robot(a)
        a.start()
        a.step()
        self.assertEqual(a.spawned, [True, False, False])
        for _ in range(16000):
            before = list(a.spawned)
            a.step()
            for i in (1, 2):
                if a.spawned[i] and not before[i]:
                    _, high = a.bounds(i-1, belt=True)
                    low, _ = a.bounds(i, belt=True)
                    self.assertGreaterEqual(low[1] - high[1], .15 - .0001)
                    self.assertLess(low[1] - high[1], .151)
            if all(a.spawned):
                break
        self.assertTrue(all(a.spawned))

    def test_gripper_home_and_cameras(self):
        s = self.ready_kinematics()
        for side in ("l", "r"):
            site = s.model.site(side + "_push").id
            rotation = s.data.site_xmat[site].reshape(3, 3)
            np.testing.assert_allclose(-rotation[:, 2], [1., 0., 0.], atol=np.sin(np.deg2rad(1)))
            np.testing.assert_allclose(rotation, HOME_ROTATIONS[side], atol=np.sin(np.deg2rad(1)))
            # Actual finger meshes must be side-by-side, not stacked vertically.
            fingers = [s.model.body(side + suffix).id for suffix in ("_f_fingers", "_b_fingers")]
            separation = s.data.xpos[fingers[0]] - s.data.xpos[fingers[1]]
            self.assertLess(abs(separation[2]), .001)
            self.assertGreater(abs(separation[1]), .02)
            # Whole finger meshes, not just the reference point, stay behind
            # the robot-side belt edge in the initial waiting pose.
            for gid in range(s.model.ngeom):
                if s.model.geom_bodyid[gid] not in fingers or s.model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                mid = s.model.geom_dataid[gid]
                start, count = s.model.mesh_vertadr[mid], s.model.mesh_vertnum[mid]
                vertices = (s.model.mesh_vert[start:start+count] @
                            s.data.geom_xmat[gid].reshape(3, 3).T + s.data.geom_xpos[gid])
                self.assertLess(vertices[:, 0].max(), BELT_X[0] - .02)
            np.testing.assert_allclose(s.data.site_xpos[site], HOME[side], atol=.025)
            # Sensor mounting follows the real wrist, without rotating the hand
            # merely to make the camera image upright.
            cid = s.model.camera(side + "_wrist").id
            bid = s.model.body("camera_" + side + "_base").id
            expected = s.data.xpos[bid] + s.data.xmat[bid].reshape(3, 3) @ np.array([.0146, 0., .021])
            np.testing.assert_allclose(s.data.cam_xpos[cid], expected, atol=1e-6)
            camera_rotation = s.data.cam_xmat[cid].reshape(3, 3)
            focal = 240 / np.tan(np.deg2rad(s.model.cam_fovy[cid] / 2))
            target = np.array([.43, .10 if side == "l" else -.14, BELT_Z + BOX_HALF])
            local = camera_rotation.T @ (target - s.data.cam_xpos[cid])
            self.assertLess(local[2], 0)
            u = 320 + focal * local[0] / -local[2]
            v = 240 - focal * local[1] / -local[2]
            self.assertTrue(0 <= u < 640 and 0 <= v < 480, (side, u, v))
        self.assertFalse(any(s.spawned))
        self.assertTrue(np.all(s.data.qpos[s.arm_q] >= s.model.jnt_range[s.arm_joints, 0]))
        self.assertTrue(np.all(s.data.qpos[s.arm_q] <= s.model.jnt_range[s.arm_joints, 1]))

    def test_warehouse_is_static_and_visual_only(self):
        s = Scene()
        decorations = [i for i in range(s.model.ngeom) if s.model.geom(i).name.startswith("warehouse_")]
        self.assertGreater(len(decorations), 100)
        self.assertTrue(np.all(s.model.geom_contype[decorations] == 0))
        self.assertTrue(np.all(s.model.geom_conaffinity[decorations] == 0))
        self.assertTrue(np.all(s.model.geom_bodyid[decorations] == 0))
        self.assertEqual(s.model.nmocap, STRIPE_COUNT)
        self.assertEqual(s.model.ncam, 4)
        self.assertEqual(s.model.geom_contype[s.model.geom("floor").id], 5)
        for name in ("back_wall", "door", "rack_post_0_0", "pallet_base", "zone_x-0.7"):
            self.assertGreaterEqual(s.model.geom("warehouse_" + name).id, 0)
        left = s.data.qpos[s.arm_q[:7]].copy()
        s.command_pose(HOME["r"], s.state()["right_home_quaternion"])
        np.testing.assert_array_equal(s.data.qpos[s.arm_q[:7]], left)

    def test_pose_orientation_and_legacy_position_command(self):
        s = Scene()
        s.command_pose([.43, -.14, .93], [0, 0, 0, 0])
        np.testing.assert_allclose(s.cartesian_rotation["r"], PUSH_ROTATION)
        s.command_pose(HOME["r"], np.array(s.state()["right_home_quaternion"]) * 2)
        np.testing.assert_allclose(s.cartesian_rotation["r"], s.home_rotations["r"], atol=1e-7)
        with self.assertRaises(ValueError):
            s.command_pose(HOME["r"], [float("nan"), 0, 0, 0])
        np.testing.assert_allclose(s.cartesian_rotation["r"], s.home_rotations["r"], atol=1e-7)

    def test_scoring_geometry_once_and_timeout(self):
        s = Scene()
        self.place(s, 0, [BELT_X[1] - .005 - BOX_HALF - .0001, -.14, BELT_Z + BOX_HALF])
        s.update_score()
        self.assertEqual(s.result()["total"], 0)
        self.place(s, 0, [BELT_X[1] - .005 - BOX_HALF, -.14, BELT_Z + BOX_HALF])
        s.update_score()
        s.update_score()
        self.assertEqual(s.result()["total"], 20)
        # A rotated box's AABB crosses the bin corner; actual box does not.
        self.place(s, 0, [BIN_LOW[0] - .03, BIN_LOW[1] - .03, (BIN_LOW[2]+BIN_HIGH[2])/2],
                   [np.cos(np.pi/8), 0, 0, np.sin(np.pi/8)])
        s.update_score()
        self.assertFalse(s.inside[0])
        # Passing above the rim is not entry.
        self.place(s, 0, [(BIN_LOW[0]+BIN_HIGH[0])/2, (BIN_LOW[1]+BIN_HIGH[1])/2, BIN_HIGH[2]+BOX_HALF+.001])
        s.update_score()
        self.assertFalse(s.inside[0])
        # Partial entry must not score; the full housing must be inside.
        self.place(s, 0, [BIN_LOW[0] - BOX_HALF + .0001, (BIN_LOW[1]+BIN_HIGH[1])/2, (BIN_LOW[2]+BIN_HIGH[2])/2])
        s.update_score()
        self.assertEqual(s.result()["total"], 20)
        self.place(s, 0, (BIN_LOW + BIN_HIGH) / 2)
        s.update_score()
        self.assertEqual(s.result()["total"], 30)
        self.place(s, 0, [0, 0, .02])
        s.elapsed = 44.99
        s.update_score()
        self.assertFalse(s.done)
        self.assertEqual(s.result()["total"], 30)
        s.elapsed = 45
        s.update_score()
        self.assertTrue(s.done)
        self.assertFalse(s.result()["success"])
        self.assertEqual(s.result()["reason"], "timeout")

    def test_success_requires_all_ninety_base_points(self):
        for limit in (45., None):
            with self.subTest(time_limit=limit):
                scene = Scene(time_limit=limit)
                for i in range(3):
                    self.place(scene, i, (BIN_LOW + BIN_HIGH) / 2)
                scene.update_score()
                self.assertEqual(scene.result()["total"], 30)
                self.assertFalse(scene.result()["success"])
                self.assertFalse(scene.done)
                # Missing even one edge score must not award the completion bonus.
                for i in range(2):
                    self.place(scene, i, [BELT_X[1] - .004 - BOX_HALF, -.14, BELT_Z + BOX_HALF])
                    scene.update_score()
                self.assertEqual(scene.result()["total"], 70)
                self.assertFalse(scene.result()["success"])
                self.assertFalse(scene.done)
                if limit is not None:
                    scene.elapsed = 45.
                    scene.update_score()
                    self.assertTrue(scene.done)
                    self.assertFalse(scene.result()["success"])
                    self.assertEqual(scene.result()["reason"], "timeout")
                    self.assertEqual(scene.result()["components"]["bonus"], 0)
                else:
                    scene.elapsed = 60.
                    scene.update_score()
                    self.assertFalse(scene.done)
                    self.place(scene, 2, [BELT_X[1] - .004 - BOX_HALF, -.14, BELT_Z + BOX_HALF])
                    scene.update_score()
                    self.assertTrue(scene.done)
                    self.assertTrue(scene.result()["success"])
                    self.assertEqual(scene.result()["components"], dict(edge=60, bin=30, bonus=10))
                    self.assertEqual(scene.result()["total"], 100)

    def test_eval_has_no_physics_or_wall_deadline(self):
        import threading
        from robot_competition.tasks.task1 import Environment
        for limit in (45., None):
            with self.subTest(time_limit=limit):
                scene = Scene(time_limit=limit)
                scene.start()
                scene.elapsed = 60.
                scene.update_score()
                self.assertEqual(scene.done, limit is not None)
                # Test the wall-clock path independently of physics termination.
                scene.done, scene.running = False, True
                env = Environment.__new__(Environment)
                env.scene, env.lock, env.reported = scene, threading.RLock(), True
                env.eval_timeout_reported = False
                result = env.sample(60.)
                self.assertEqual(result["done"], limit is not None)
                self.assertEqual(scene.running, limit is None)
                if limit is None:
                    # Scoring still works beyond 45s; a later success can finish.
                    for i in range(3):
                        self.place(scene, i, [BELT_X[1] - .004 - BOX_HALF, -.14, BELT_Z + BOX_HALF])
                        scene.update_score()
                        self.place(scene, i, (BIN_LOW + BIN_HIGH) / 2)
                        scene.update_score()
                    self.assertTrue(scene.result()["success"])
                    self.assertEqual(scene.result()["total"], 100)

    def test_conveyor_support_mobility_and_frame(self):
        s = Scene()
        self.park_robot(s)
        self.assertAlmostEqual(s.model.body_mass[s.belt_body], 4.)
        for _ in range(500):
            s.step()
        origin = s.data.xpos[s.belt_body].copy()
        feet = {s.model.geom("belt_foot" + str(i)).id for i in range(4)}
        table = s.model.geom("table").id
        contacts = {c.geom1 if c.geom2 == table else c.geom2
                    for c in s.data.contact[:s.data.ncon] if table in (c.geom1, c.geom2)}
        self.assertTrue(feet <= contacts)
        self.assertLess(abs(origin[2] - BELT_ORIGIN[2]), .001)
        # No task is running: externally applied forces remain untouched.
        s.data.xfrc_applied[s.belt_body, 0] = 2.
        for _ in range(250):
            s.step()
        self.assertLess(np.linalg.norm(s.data.xpos[s.belt_body][:2] - origin[:2]), .001)
        s.data.xfrc_applied[s.belt_body, 0] = 80.
        for _ in range(100):
            s.step()
        self.assertGreater(s.data.xpos[s.belt_body, 0] - origin[0], .01)
        # Relocate and yaw the conveyor: spawning/edge strip/stripes follow it.
        s.data.xfrc_applied[:] = 0
        q = s.belt_q
        s.data.qpos[q:q+3] = BELT_ORIGIN + [.015, .01, 0]
        s.data.qpos[q+3:q+7] = [np.cos(.1), 0, 0, np.sin(.1)]
        s.data.qvel[:] = 0
        mujoco.mj_forward(s.model, s.data)
        s.spawn(0)
        np.testing.assert_allclose(s.to_belt(s.data.xpos[s.box_bodies[0]]),
                                   [s.spawn_x[0], SPAWN_Y, BELT_Z + .12], atol=1e-7)
        target = s.from_belt([BELT_X[1] - BOX_HALF - .004, -.14, BELT_Z + BOX_HALF])
        self.place(s, 0, target, s.data.xquat[s.belt_body].copy())
        s.update_score()
        self.assertTrue(s.edge[0])
        self.assertFalse(s.inside[0])
        s.step()
        local = s.to_belt(s.data.mocap_pos[0])
        self.assertAlmostEqual(local[0], BELT_ORIGIN[0])
        self.assertAlmostEqual(local[2], BELT_Z + .0002)

    def test_flat_gripper_working_range(self):
        s = self.ready_kinematics()
        # The floating-base stance reaches the nearest approach at y=-.30.
        # Covers the nearest spawn's approach and far-edge release after rolling
        # the wrist, including configurations formerly stalled at joint limits.
        for x, y in ((.26, -.30), (.32, -.25), (.45, -.28), (.585, -.32)):
            target = np.array([x, y, BELT_Z + .04])
            s.ik_targets.pop("r", None)
            s.ik("r", target, iterations=240)
            mujoco.mj_forward(s.model, s.ikdata)
            sid = s.model.site("r_push").id
            np.testing.assert_allclose(s.ikdata.site_xpos[sid], target, atol=.001)
            self.assertLess(np.linalg.norm(rotation_error(
                s.ikdata.site_xmat[sid].reshape(3, 3))), np.deg2rad(1))
            # A flat palm must clear the belt; otherwise lowering injects an
            # impact into the switch instead of producing a controlled push.
            bid = s.model.body("zarm_r7_link").id
            for gid in range(s.model.ngeom):
                if s.model.geom_bodyid[gid] != bid or s.model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                mid = s.model.geom_dataid[gid]
                start, count = s.model.mesh_vertadr[mid], s.model.mesh_vertnum[mid]
                vertices = (s.model.mesh_vert[start:start+count] @
                            s.ikdata.geom_xmat[gid].reshape(3, 3).T + s.ikdata.geom_xpos[gid])
                self.assertGreater(vertices[:, 2].min(), BELT_Z + .002)

    def test_action_waits_for_actual_clearance(self):
        # Elapsed trajectory time alone must not send a lagging hand down or
        # across the belt. This reproduced a collision after the second push.
        for phase in ("approach", "retract", "lift", "return_home"):
            with self.subTest(phase=phase):
                action = PushAction()
                action.phase, action.box = phase, 0
                action.target = np.array([.4, -.3, BELT_Z + .12])
                action.origin = action.target - [0., 0., .08]
                state = dict(elapsed=2., right_tip=action.origin.tolist(),
                             spawned=[True, True, True],
                             boxes=[[.45, -.3, BELT_Z + BOX_HALF]])
                action.local_command(state)
                self.assertEqual(action.phase, phase)
                state["elapsed"] += .02
                state["right_tip"] = action.target.tolist()
                action.local_command(state)
                self.assertNotEqual(action.phase, phase)

    def test_jpeg_preserves_resolution_and_rgb_channels(self):
        import cv2
        from robot_competition.tasks.task1 import jpeg_image, CAMERA_WIDTH, CAMERA_HEIGHT
        rgb = np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8)
        rgb[:, :200] = [255, 0, 0]
        rgb[:, 200:400] = [0, 255, 0]
        rgb[:, 400:] = [0, 0, 255]
        payload = jpeg_image(rgb)
        self.assertEqual(payload[:2], b"\xff\xd8")
        restored = cv2.cvtColor(cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR),
                               cv2.COLOR_BGR2RGB)
        self.assertEqual(restored.shape, (480, 640, 3))
        for x, expected in ((100, [255, 0, 0]), (300, [0, 255, 0]), (500, [0, 0, 255])):
            np.testing.assert_allclose(restored[240, x], expected, atol=3)

    def test_unsupported_robot_is_rejected(self):
        with self.assertRaises(ValueError):
            Scene(version=49)


if __name__ == "__main__":
    unittest.main()
