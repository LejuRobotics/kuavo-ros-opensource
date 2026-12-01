"""Task3 recording compatibility and bounded retry regression."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
import rospy
from kuavo_msgs.msg import robotHandPosition
from robot_competition.common.gripper import DEXHAND_FRAME
from robot_competition.common.recording_data import validate_message
from robot_competition.tasks.task3 import Environment
from robot_competition.tasks.torque_bridge import TorqueBridge
from robot_competition.tasks.parcels import Scene, can_retry_grasp, TABLE, SCAN

class Task3Finish(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=Scene(47)

    def test_recording_target_comes_from_accepted_joint_target(self):
        b=TorqueBridge.__new__(TorqueBridge)
        b.scene=self.scene;b.last_hand_target_ns=0;b.hand_target_pub=Mock()
        values=self.scene.finger_ranges*np.linspace(0,1,20)
        b.publish_hand_target(rospy.Time(10),values)
        msg=b.hand_target_pub.publish.call_args[0][0]
        self.assertEqual(msg.header.frame_id,DEXHAND_FRAME)
        self.assertEqual(msg.left_hand_position+msg.right_hand_position,
                         np.rint(self.scene.hand_channels(values)).astype(int).tolist())
        validate_message('/control_robot_hand_position',msg,48)
        b.publish_hand_target(rospy.Time(10,1_000_000),values)
        self.assertEqual(b.hand_target_pub.publish.call_count,1)

    def test_recorded_targets_cannot_feed_back_but_external_commands_work(self):
        e=Environment.__new__(Environment)
        e.lock=threading.RLock();e.hand_pub=Mock();e.accepts_commands=lambda:True;e.mode="eval"
        msg=robotHandPosition(left_hand_position=[100]*6,right_hand_position=[100]*6)
        msg.header.frame_id=DEXHAND_FRAME
        e.hand_command(msg);e.hand_pub.publish.assert_not_called()
        msg.header.frame_id=''
        e.hand_command(msg);e.hand_pub.publish.assert_called_once()

    def test_recording_rejects_scalar_or_unaccepted_target(self):
        msg=robotHandPosition(left_hand_position=[50],right_hand_position=[50])
        msg.header.stamp=rospy.Time(10);msg.header.frame_id=DEXHAND_FRAME
        with self.assertRaises(ValueError):validate_message('/control_robot_hand_position',msg,48)
        msg.left_hand_position=msg.right_hand_position=[50]*6;msg.header.frame_id=''
        with self.assertRaises(ValueError):validate_message('/control_robot_hand_position',msg,48)

    def test_retry_requires_time_settled_support_and_reach(self):
        p=[.34,.40,TABLE+.024];r=np.eye(3)
        self.assertTrue(can_retry_grasp('l',p,r,[0,0],2,5,False))
        for pos,rot,speed,t in ((p,r,[0,0],44),([.8,.32,p[2]],r,[0,0],2),
                                ([.34,.40,.5],r,[0,0],2),([.34,.30,p[2]],r,[0,0],2),(p,r,[.2,0],2),
                                (p,np.diag([1,-1,-1]),[0,0],2)):
            self.assertFalse(can_retry_grasp('l',pos,rot,speed,t,5,False))
        p=[.39,0,SCAN[2]+.024]
        self.assertTrue(can_retry_grasp('r',p,r,[0,0],30,0,True))
        self.assertFalse(can_retry_grasp('r',p,r,[0,0],30,0,False))

    def test_letools_scalar_expansion_matches_open_close_interface(self):
        e=Environment.__new__(Environment)
        e.lock=threading.RLock();e.hand_pub=Mock();e.accepts_commands=lambda:True;e.mode="eval"
        for value in (0,1,24,50,100):
            e.hand_command(robotHandPosition(left_hand_position=[value],right_hand_position=[value]))
            scalar=e.hand_pub.publish.call_args[0][0]
            e.hand_command(robotHandPosition(left_hand_position=[value,100]+[value]*4,
                                            right_hand_position=[value,100]+[value]*4))
            sdk=e.hand_pub.publish.call_args[0][0]
            self.assertEqual(scalar.left_hand_position,sdk.left_hand_position)
            self.assertEqual(scalar.right_hand_position,sdk.right_hand_position)
            self.assertEqual(sdk.left_hand_position[1],100)
            self.assertEqual(sdk.right_hand_position[1],100)
            self.assertEqual(sdk.left_hand_position[0],value)
            if value in (1,100):
                from robot_competition.tasks.parcels import BODY_OPEN, BODY_CLOSED
                self.assertEqual(sdk.left_hand_position,list((BODY_OPEN if value==1 else BODY_CLOSED)['l']))
