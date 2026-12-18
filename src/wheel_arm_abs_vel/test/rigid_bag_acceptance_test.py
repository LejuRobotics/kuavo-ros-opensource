#!/usr/bin/env python3
import sys as _sys, pathlib as _pathlib
_scripts_dir = str(_pathlib.Path(__file__).resolve().parents[1] / "scripts")
if _scripts_dir not in _sys.path: _sys.path.insert(0, _scripts_dir)
import rigid_control_state as TeleopTcpTarget
import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
import rosbag
import rospy
from std_msgs.msg import String, Float64
from wheel_arm_abs_vel.msg import RigidTeleopAnchor,RigidTeleopTarget

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from evaluate_rigid_teleop_bag import evaluate,write_report,TOPICS,spectrum,lag_ms


class Assessment(unittest.TestCase):
    def test_marked_bag(self):
        with tempfile.TemporaryDirectory() as directory:
            for limited in (False,True):
                bag=Path(directory)/'test.bag'
                with rosbag.Bag(str(bag),'w') as writer:
                    def put(key,obj,t): writer.write(TOPICS[key],obj,rospy.Time.from_sec(100+t))
                    put('marker',String(data='{"case":1,"variant":"static","no_squeal_observed":true}'),0.)
                    for i in range(311):
                        t=.1*i
                        a=RigidTeleopAnchor(generated_monotonic_ns=i+1)
                        a.error_valid=[True,True]
                        cmd=RigidTeleopTarget(session_id=1,anchor_monotonic_ns=i+1,receive_time_ns=i+1,
                                              control_state=TeleopTcpTarget.CONTROL_ACTIVE)
                        cmd.arm_pose_valid=[True,True]
                        for side in (0,1):
                            for poses in (a.tcp_pose,a.measured_tcp_pose,cmd.tcp_pose):
                                poses[side].orientation.w=1.
                        put('anchor',a,t);put('target',cmd,t);put('limited',Float64(data=float(limited)),t)
                    put('marker',String(data='{"case":0}'),31.1)
                result=evaluate(bag)
                self.assertEqual(result['1']['status'],'FAIL' if limited else 'PASS')
                self.assertTrue(all(result[str(k)]['status']=='NOT_TESTED' for k in range(2,8)))
                write_report(result,directory)
                self.assertEqual(json.loads((Path(directory)/'acceptance.json').read_text())['1']['status'],result['1']['status'])
                self.assertIn('Fixed world hands',(Path(directory)/'acceptance.md').read_text())

    def test_world_reference_and_measured_are_independent(self):
        with tempfile.TemporaryDirectory() as d:
            file=Path(d)/'world.bag'
            window=[dict(case=2,variant='waist',start_s=0.,end_s=1.)]
            for error,expected in ((.001,'PASS'),(.010,'FAIL')):
                with rosbag.Bag(str(file),'w') as bag:
                    for n,yaw in enumerate((0.,-.65,.65)):
                        stamp=rospy.Time.from_sec(10.+n*.1)
                        t=RigidTeleopTarget(frame_seq=n+1,session_id=1,control_state=TeleopTcpTarget.CONTROL_ACTIVE)
                        t.header.stamp=stamp
                        a=RigidTeleopAnchor(session_id=1,source_frame_seq=n+1,error_valid=[True,True])
                        a.header.stamp=stamp
                        a.measured_torso_feature=[.16*n,.21*n,.37*n,yaw]
                        for i in (0,1):
                            a.measured_tcp_pose[i].position.x=error
                        bag.write(TOPICS['target'],t,stamp)
                        bag.write(TOPICS['anchor'],a,stamp)
                case=evaluate(file,window)['2']
                self.assertEqual(case['status'],expected)
                m=case['checks']['waist']['metrics']['left_world_error_mm']['value']
                self.assertEqual(m['tcp_pose']['p95'],0.)
                self.assertAlmostEqual(m['measured_tcp_pose']['p95'],1000*error)

    def test_frequency(self):
        t=np.arange(0,12,.002)
        def wave(t):return sum(np.sin(2*np.pi*f*t+.2*f) for f in (1.,2.,3.,3.91,5.))
        x=wave(t);y=.7*wave(t-.024)
        report=spectrum(x,y,.002)
        self.assertAlmostEqual(lag_ms(x,y,.002),24,delta=2)
        self.assertGreater(report['bode'][3]['coherence'],.95)
        self.assertAlmostEqual(report['bode'][3]['gain_db'],20*np.log10(.7),delta=.5)

if __name__=='__main__':
    unittest.main()
