#!/usr/bin/env python3
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from kuavo_msgs.msg import JoySticks
from rigid_end_effector_bridge import HandBridge, RigidTeleopTarget, TeleopTcpTarget
from rigid_head_follow_node import HeadFollow, VrRigidTeleopFrame, Rotation
import numpy as np


class Peripherals(unittest.TestCase):
    @patch('rigid_end_effector_bridge.rospy.Publisher')
    def test_triggers(self, advertise):
        for kind in ('qiangnao','qiangnao_touch','revo2','linker_hand','heiman','lejuclaw','none'):
            advertise.return_value = Mock()
            bridge = HandBridge(kind,True,True)
            if kind == 'none':
                self.assertIsNone(bridge.pub)
                continue
            target = RigidTeleopTarget(session_id=3,control_state=TeleopTcpTarget.CONTROL_ACTIVE)
            def frame(left,right,age_ns=0,hold=(False,False)):
                target.buttons = JoySticks(left_trigger=left,right_trigger=right)
                target.arm_release_hold = list(hold)
                target.receive_time_ns = time.monotonic_ns()-age_ns
                bridge.control(target)
            frame(1.,1.)
            frame(0.,0.)
            advertise.return_value.publish.assert_not_called()
            frame(.75,.25,age_ns=200_000_000)  # stale accepted target: no command
            advertise.return_value.publish.assert_not_called()
            frame(.75,.25)
            cmd = advertise.return_value.publish.call_args[0][0]
            if kind=='heiman':
                self.assertEqual((cmd.vector.x,cmd.vector.y,cmd.vector.z),(.75,.25,1.))
            elif kind=='lejuclaw':
                self.assertEqual(cmd.data.name,['left_claw','right_claw'])
                self.assertEqual(cmd.data.position,[75.,25.])
                self.assertEqual(cmd.data.velocity,[90.,90.])
                self.assertEqual(cmd.data.effort,[1.,1.])
                frame(0.,.60,hold=(True,False))
                cmd_hold = advertise.return_value.publish.call_args[0][0]
                self.assertEqual(cmd_hold.data.position,[75.,60.])
            else:
                self.assertEqual(cmd.left_hand_position,[75]*6)
                self.assertEqual(cmd.right_hand_position,[25]*6)
            expected_calls = 2 if kind=='lejuclaw' else 1
            target.control_state=TeleopTcpTarget.CONTROL_HOLD
            frame(.9,.2)
            self.assertEqual(advertise.return_value.publish.call_count,expected_calls)
            # A new session requires releasing the takeover chord again.
            target.control_state=TeleopTcpTarget.CONTROL_ACTIVE
            target.session_id=4
            frame(.9,.9)
            self.assertEqual(advertise.return_value.publish.call_count,expected_calls)

    @patch('rigid_end_effector_bridge.rospy.Time.now', return_value=0)
    @patch('rigid_end_effector_bridge.rospy.Publisher')
    def test_release_hold_preserves_grasp_and_gesture_step(self, advertise, _now):
        hand_pub = Mock()
        haptic_pub = Mock()
        advertise.side_effect = [hand_pub, haptic_pub]
        bridge = HandBridge('qiangnao', True, True)
        target = RigidTeleopTarget(session_id=7, control_state=TeleopTcpTarget.CONTROL_ACTIVE)
        def send(lt, rt, hold=(False, False), gstep=0):
            target.buttons = JoySticks(left_trigger=lt, right_trigger=rt)
            target.arm_release_hold = list(hold)
            target.gesture_step_request = gstep
            target.receive_time_ns = time.monotonic_ns()
            bridge.control(target)
        # Release takeover triggers first
        send(0.0, 0.0)
        # Close left hand to 80%, right hand to 30%
        send(0.8, 0.3, hold=(False, False))
        cmd = hand_pub.publish.call_args[0][0]
        self.assertEqual(cmd.left_hand_position, [80]*6)
        self.assertEqual(cmd.right_hand_position, [30]*6)
        # Release LEFT side grip (arm_release_hold[0]=True) and relax left front trigger to 0.0:
        # Left hand MUST preserve its 80% grasp while right hand freely tracks 0.6!
        send(0.0, 0.6, hold=(True, False))
        cmd = hand_pub.publish.call_args[0][0]
        self.assertEqual(cmd.left_hand_position, [80]*6)
        self.assertEqual(cmd.right_hand_position, [60]*6)
        # Step dexhand gesture forward (+1 -> pinch) and verify haptic confirmation on RIGHT hand!
        send(0.0, 1.0, hold=(True, False), gstep=1)
        cmd = hand_pub.publish.call_args[0][0]
        self.assertEqual(bridge.gesture_index, 1)
        self.assertEqual(cmd.right_hand_position[2], 100)  # index closed in pinch
        self.assertEqual(cmd.right_hand_position[5], 10)   # pinky stays open in pinch
        ev = haptic_pub.publish.call_args[0][0]
        self.assertEqual(ev.hand_mask, ev.HAND_RIGHT)
        self.assertEqual(ev.pattern, ev.PATTERN_WEAK_SHORT_1)
        self.assertEqual(ev.reason, 'gesture_next')

    def test_head(self):
        head=HeadFollow('vr_follow',[[-1,1,.5],[-.4,.4,.5]])
        f=VrRigidTeleopFrame(receive_time_ns=1)
        f.pose_valid=[True]*3
        def pose(torso,yaw,pitch):
            rot=torso*Rotation.from_euler('ZY',[yaw,pitch])
            q=f.pose[2].orientation
            q.x,q.y,q.z,q.w=rot.as_quat()
            f.receive_time_ns+=100000000
            return np.radians(head.step(f,torso))
        neutral=Rotation.identity()
        pose(neutral,0,0)
        shoulder=Rotation.from_euler('ZY',[.2,.1])
        np.testing.assert_allclose(pose(shoulder,.7,.6),[.05,.05],atol=1e-12)
        for _ in range(30): final=pose(shoulder,1.5,np.radians(35))
        np.testing.assert_allclose(final,[1.,.4],atol=1e-12)
        f.pose_valid=[True,True,False]
        f.receive_time_ns+=10000000
        self.assertIsNone(head.step(f,shoulder))
        np.testing.assert_allclose(head.angles,final)
        head.set_mode('fixed')
        f.pose_valid=[True]*3
        np.testing.assert_allclose(pose(shoulder,1.5,.6),[.95,.35])
        head.set_mode('vr_follow')
        np.testing.assert_allclose(pose(shoulder,1.5,.6),[1.,.4])

    def test_head_realigns_on_new_takeover(self):
        head=HeadFollow('vr_follow',[[-1,1,10.],[-.4,.4,10.]])
        f=VrRigidTeleopFrame(receive_time_ns=1)
        f.pose_valid=[True]*3
        torso=Rotation.identity()
        def step(yaw):
            q=f.pose[2].orientation
            q.x,q.y,q.z,q.w=Rotation.from_euler('Z',yaw).as_quat()
            f.receive_time_ns+=100000000
            return np.radians(head.step(f,torso))
        head.observe_session(1)
        step(0.)
        np.testing.assert_allclose(step(.5)[0],.5,atol=1e-12)
        head.observe_session(1)                 # same session keeps the alignment
        np.testing.assert_allclose(step(.5)[0],.5,atol=1e-12)
        head.observe_session(2)                 # new takeover: current heading becomes straight ahead
        for _ in range(3): angles=step(.5)
        np.testing.assert_allclose(angles[0],0.,atol=1e-12)
        np.testing.assert_allclose(step(.9)[0],.4,atol=1e-12)
        head.observe_session(2, base_realign_seq=1)  # ManualTransit settle realigns heading on same session
        for _ in range(3): angles=step(.9)
        np.testing.assert_allclose(angles[0],0.,atol=1e-12)

if __name__=='__main__':
    unittest.main()
