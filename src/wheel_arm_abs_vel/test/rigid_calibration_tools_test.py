#!/usr/bin/env python3
import csv
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
import pinocchio as pin
import rosbag
import rospy
import rospkg
from sensor_msgs.msg import JointState
from wheel_arm_abs_vel.msg import RigidDynamicsSample
from scipy.spatial.transform import Rotation

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'scripts'))
from calibrate_grip_to_wrist_offset import fit
from identify_rnea_friction import JOINTS,bag_samples,identify
from replay_quest_native_csv import report,read_frames


class Calibration(unittest.TestCase):
    def test_grip(self):
        rng=np.random.RandomState(123)
        r=Rotation.random(80,random_state=rng).as_matrix()
        offset=np.array([-.065,.025,-.012])
        grip=[.32,.25,.92]-r@offset
        for noise in (0.,.0008):
            result=fit(grip+rng.normal(0,noise,grip.shape),r)
            np.testing.assert_allclose(result['offset'],offset,atol=1e-6 if noise==0 else .0005)
            self.assertLess(result['virtual_wrist_rms_m'],.005)
        with self.assertRaises(ValueError): fit(grip,Rotation.from_euler('z',np.linspace(-1,1,80)).as_matrix())

    def test_sweep_bag(self):
        model_path=Path(rospkg.RosPack().get_path('kuavo_assets'))/'models/biped_s62/urdf/biped_s62.urdf'
        model=pin.buildModelFromUrdf(str(model_path));data=model.createData()
        idx=[model.joints[model.getJointId(j)] for j in JOINTS]
        k=np.linspace(.12,.46,18);b=np.linspace(.02,.18,18)
        q=pin.neutral(model); qidx=[j.idx_q for j in idx];vidx=[j.idx_v for j in idx]
        with tempfile.TemporaryDirectory() as d:
            bag=Path(d)/'sweep.bag'
            with rosbag.Bag(str(bag),'w') as out:
                for i,speed in enumerate(np.repeat([.05,-.05,.16,-.16,.35,-.35],36)):
                    q[qidx]+=.01*speed
                    gravity=pin.computeGeneralizedGravity(model,data,q)[vidx]
                    msg=JointState(name=JOINTS,position=q[qidx].tolist(),velocity=[speed]*18,
                                   effort=(gravity+k*np.tanh(speed/.05)+b*speed).tolist())
                    msg.header.stamp=rospy.Time.from_sec(100+i*.01)
                    out.write('/sweep',msg,msg.header.stamp)
            series=bag_samples(bag,'/sweep',model_path)
            rows,profile=identify(*series)
            np.testing.assert_allclose(profile['tau_c'],k,atol=1e-8)
            np.testing.assert_allclose(profile['b'],b,atol=1e-8)
            self.assertTrue(all(v['r2']>.999999 and v['samples']>=100 for v in rows))
            for options in ({'eta':.86},{'v0':.029},{'min_dwell':2}):
                with self.assertRaises(ValueError):identify(*series,**options)

    def test_recorded_wbc_inputs_to_offline_rnea(self):
        with tempfile.TemporaryDirectory() as d:
            bag=Path(d)/'input.bag'
            with rosbag.Bag(str(bag),'w') as writer:
                for cycle in range(1,51):
                    m=RigidDynamicsSample(cycle=cycle,dt=.002)
                    m.header.stamp=rospy.Time.from_sec(75.+cycle*.002)
                    writer.write('/dynamics/rigid_replay_input',m,m.header.stamp)
            out=Path(d)/'rnea.csv'
            subprocess.run(['rosrun','wheel_arm_abs_vel','replay_rigid_rnea',str(bag),'62',str(out)],check=True)
            with out.open() as stream: rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),50)
            self.assertEqual(list(rows[0])[5:],JOINTS)
            tau=np.array([[float(row[j]) for j in JOINTS] for row in rows])
            self.assertTrue(np.isfinite(tau).all())
            self.assertGreater(np.max(abs(tau)),1.)
            np.testing.assert_allclose(tau[0],tau[-1],atol=1e-10)

    def test_native_csv(self):
        path=PACKAGE/'test/fixtures/rigid_quest_native.csv'
        data=read_frames(path)
        result=report(data)
        self.assertEqual(result['frames'],72)
        self.assertAlmostEqual(result['rate_hz'],120,places=4)
        self.assertGreater(result['devices']['left']['velocities']['vz']['correlation'],.9999)
        self.assertEqual(result['devices']['left']['velocities']['vy']['status'],'NOT_TESTED')
        with tempfile.TemporaryDirectory() as d:
            bad=Path(d)/'bad.csv'
            bad.write_text(path.read_text().replace('LOCAL_FLOOR','UNKNOWN',1))
            with self.assertRaises(ValueError): read_frames(bad)

if __name__=='__main__':
    unittest.main()
