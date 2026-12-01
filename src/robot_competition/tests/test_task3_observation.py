"""Task3 return completion uses measured poses; eval retains immediate full-score completion."""
import json,unittest
from pathlib import Path
import mujoco,numpy as np
from robot_competition.tasks.parcels import Scene,OBSERVATION,OBSERVATION_ROTATIONS

class Task3Observation(unittest.TestCase):
    def test_full_score_does_not_hide_an_unfinished_standard_return(self):
        scene=Scene(47)
        scene.events[:]=True
        scene.finish_at_observation=True
        scene.done=True  # The action/collect deadline expired before return.
        result=scene.result()
        self.assertEqual(result['total'],100)
        self.assertFalse(result['success'])
        scene.completed_at_observation=True
        self.assertTrue(scene.result()['success'])  # Completion is latched, not rescored on later sway.
        scene.finish_at_observation=False
        self.assertTrue(scene.result()['success'])  # eval's scoring contract is unchanged.

    def test_final_return_requires_continuous_settling(self):
        from unittest.mock import patch
        scene=Scene(47);scene.events[:]=True;scene.finish_at_observation=True
        with patch.object(scene,'at_observation',return_value=True):
            for t in (.05,.14):
                scene.data.time=t;scene.update_score()
                self.assertFalse(scene.done)
            scene.data.time=.21;scene.update_score()
            self.assertTrue(scene.done)
            self.assertTrue(scene.result()['success'])

    def test_observation_uses_actual_state_and_combined_wrist_bend_is_bounded(self):
        scene=Scene(47);m,d=scene.model,scene.data
        d.qpos[:]=json.loads((Path(__file__).parent/'fixtures/task3_grasp_regressions.json').read_text())['ready_pose']
        mujoco.mj_forward(m,d)
        for side in 'lr':
            ids=scene.arm_q[:7] if side=='l' else scene.arm_q[7:]
            # Exercise the runtime solver, including its bounded branch recovery.
            for _ in range(200):
                q=scene.ik(side,OBSERVATION[side],iterations=3,rotation=OBSERVATION_ROTATIONS[side])
            self.assertFalse(scene.at_observation(side))
            d.qpos[ids]=q;mujoco.mj_forward(m,d)
            self.assertTrue(scene.at_observation(side))
            elbow=d.body('zarm_'+side+'4_link').xpos
            shoulder=d.body('zarm_'+side+'2_link').xpos
            self.assertLess(abs(elbow[1]-shoulder[1]),.20)
            self.assertLess(elbow[2],shoulder[2]-.16)
            if side=='r':
                arm=[g for g in range(m.ngeom) if m.geom_contype[g] and
                     m.body(m.geom_bodyid[g]).name.startswith(('r_','zarm_r'))]
                scanner=[g for g in range(m.ngeom) if m.geom_contype[g] and
                         m.body(m.geom_bodyid[g]).name=='scanner_assembly']
                self.assertGreater(min(mujoco.mj_geomDistance(m,d,g,b,1.,None)
                                       for g in arm for b in scanner),.10)
            velocity_ids=scene.arm_v[:7] if side=='l' else scene.arm_v[7:]
            d.qvel[velocity_ids[0]]=.3
            self.assertTrue(scene.at_observation(side))  # Joint compensation does not change the measured pose.
            d.qvel[velocity_ids[0]]=0.
            self.assertLess(np.rad2deg(np.arccos(np.cos(q[5])*np.cos(q[6]))),25.)
            d.qpos[ids[0]]+=.2;mujoco.mj_forward(m,d)
            self.assertFalse(scene.at_observation(side))

if __name__=='__main__':unittest.main()
