#!/usr/bin/env python3
"""Resolve public mode selection and dual-input ownership without starting nodes."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
import roslaunch.config
ROOT=Path(__file__).resolve().parents[2]
LAUNCH=ROOT/'launch'
class IncrementalLaunchTest(unittest.TestCase):
 def load(self,name,args=()):
  return roslaunch.config.load_config_default([(str(LAUNCH/name),['robot_version:=62','ee_type:=none']+list(args))],None,verbose=False)
 def test_quest_and_pico_select_one_solver(self):
  for source in ('quest','pico'):
   for mode in (None,'absolute','incremental'):
    cfg=self.load(source+'_velocity_ik.launch',['teleop_mode:='+mode] if mode else [])
    kinds=[n.type for n in cfg.nodes]
    self.assertEqual(kinds.count('pinocchio_incremental_velocity_ik_node'),int(mode=='incremental'))
    self.assertEqual(kinds.count('pinocchio_velocity_ik_node'),int(mode!='incremental'))
    if mode=='incremental':
     self.assertEqual(cfg.params['/ik_ros_uni/teleop_mode'].value,'incremental')
     self.assertEqual(cfg.params['/ik_ros_uni/velocity_tcp_forearm_length'].value,.45)
     self.assertIn('UNCALIBRATED',cfg.params['/ik_ros_uni/velocity_tcp_geometry_id'].value)
     self.assertAlmostEqual(cfg.params['/absolute_velocity_ik/torso_workspace_x_upper_offset'].value, .53)
     self.assertAlmostEqual(cfg.params['/absolute_velocity_ik/torso_workspace_pitch_upper_offset'].value, 1.1344640137963142)
     self.assertEqual(cfg.params['/absolute_velocity_ik/elbow_position_weight'].value, .6)
 def test_knee_leg_lock_reaches_each_mapper(self):
  for source in ('quest', 'pico'):
   for mode, key in (('absolute', '/ik_ros_uni/lock_knee_leg'),
                     ('incremental', '/ik_ros_uni_cpp_node/quest3/lock_knee_leg')):
    for enabled in (False, True):
     with self.subTest(source=source, mode=mode, enabled=enabled):
      args = ['teleop_mode:=' + mode] + (['lock_knee_leg:=true'] if enabled else [])
      cfg = self.load(source + '_velocity_ik.launch', args)
      locks = {k: v.value for k, v in cfg.params.items() if k.endswith('/lock_knee_leg')}
      self.assertEqual(locks, {key: enabled})

 def test_waist_limit_mode_forwarding_and_contract(self):
  for source in ('quest', 'pico'):
   for mode in (None, 'default', 'extended', 'mechanical'):
    with self.subTest(source=source, mode=mode):
     args = ['teleop_mode:=absolute'] + (['waist_limit_mode:=' + mode] if mode else [])
     cfg = self.load(source + '_velocity_ik.launch', args)
     self.assertEqual(cfg.params['/absolute_velocity_ik/waist_limit_mode'].value, mode or 'default')
   inc_default = self.load(source + '_velocity_ik.launch', ['teleop_mode:=incremental'])
   self.assertNotIn('/absolute_velocity_ik/waist_limit_mode', inc_default.params)
   for rejected in ('extended', 'mechanical', 'bogus'):
    with self.subTest(source=source, rejected_inc=rejected):
     with self.assertRaises(Exception):
      self.load(source + '_velocity_ik.launch', ['teleop_mode:=incremental', 'waist_limit_mode:=' + rejected])
   with self.subTest(source=source, rejected_abs='bogus'):
    with self.assertRaises(Exception):
     self.load(source + '_velocity_ik.launch', ['teleop_mode:=absolute', 'waist_limit_mode:=bogus'])

 def test_wrist_profile_and_rollback(self):
  for entry in ('quest_velocity_ik.launch','pico_velocity_ik.launch'):
   for args,cutoff,delay,j3,j5 in (([],4.10,.010,4.,7.5),
       (['incremental_wrist_ik_profile:=none'],4.,.020,2.2,4.5),
       (['use_d4_profile:=false'],4.,.020,2.2,4.5),
       (['hand_orientation_cutoff_hz:=3.6'],3.6,.010,4.,7.5)):
    with self.subTest(entry=entry,args=args):
     params=self.load(entry,['teleop_mode:=incremental']+args).params
     ik='/absolute_velocity_ik/'
     self.assertEqual(params[ik+'hand_orientation_cutoff_hz'].value,cutoff)
     self.assertEqual(params['/ik_ros_uni/hand_orientation_cutoff_hz'].value,cutoff)
     self.assertEqual(params[ik+'arm_boundary_execution_delay_wrist'].value,delay)
     self.assertEqual(params[ik+'s6_motion_profile/j3/velocity'].value,j3)
     self.assertEqual(params[ik+'s6_motion_profile/j5/velocity'].value,j5)
     self.assertTrue(params['/j3_overshoot_profile/enabled'].value)
     if j3==4.:
      self.assertTrue(params[ik+'s6_motion_profile/supersede_j3_overshoot_limits'].value)
      self.assertTrue(params[ik+'forearm_roll_decoupling/enabled'].value)
     else:
      self.assertNotIn(ik+'s6_motion_profile/supersede_j3_overshoot_limits',params)
      self.assertNotIn(ik+'forearm_roll_decoupling/enabled',params)
 def test_prediction_config_overrides_wrist_profile_and_cli_wins(self):
  import tempfile
  with tempfile.NamedTemporaryFile('w', suffix='.yaml') as pred, tempfile.NamedTemporaryFile('w', suffix='.yaml') as pred_other:
   pred.write('hand_orientation_cutoff_hz: 3.0\n')
   pred.flush()
   pred_other.write('hand_position_cutoff_hz: 6.0\n')
   pred_other.flush()
   for entry in ('quest_velocity_ik.launch', 'pico_velocity_ik.launch'):
    for extra, expected in (
        (['hand_prediction_config:=' + pred.name], 3.0),
        (['use_d4_profile:=false', 'hand_prediction_config:=' + pred.name], 3.0),
        (['incremental_wrist_ik_profile:=none', 'hand_prediction_config:=' + pred.name], 3.0),
        (['hand_prediction_config:=' + pred.name, 'hand_orientation_cutoff_hz:=3.6'], 3.6),
        (['hand_prediction_config:=' + pred_other.name], 4.10),
        (['use_d4_profile:=false', 'hand_prediction_config:=' + pred_other.name], 4.0),
    ):
     with self.subTest(entry=entry, extra=extra):
      params = self.load(entry, ['teleop_mode:=incremental'] + extra).params
      self.assertEqual(params['/absolute_velocity_ik/hand_orientation_cutoff_hz'].value, expected)
      self.assertEqual(params['/ik_ros_uni/hand_orientation_cutoff_hz'].value, expected)
 def test_single_quest_incremental_enables_chest_sample_hold(self):
  for extra, expected in (([], .05), (['vr_kalman_sample_hold_seconds:=0.0'], 0.)):
   cfg=self.load('quest_velocity_ik.launch',['teleop_mode:=incremental','ee_type:=heiman']+extra)
   self.assertEqual(cfg.params['/ik_ros_uni/vr_kalman_chest_sample_hold_seconds'].value,expected)
   self.assertEqual(cfg.params['/ik_ros_uni/vr_kalman_position_sample_hold_seconds'].value,0.)
  pico=self.load('pico_velocity_ik.launch',['teleop_mode:=incremental'])
  self.assertEqual(pico.params['/ik_ros_uni/vr_kalman_chest_sample_hold_seconds'].value,0.)
 def test_dagger_uses_candidate_io_and_leaves_reference_transport_to_bridge(self):
  cfg=self.load('quest_velocity_ik.launch',['teleop_mode:=incremental','dagger_candidate_only:=true'])
  kinds={n.type for n in cfg.nodes}
  self.assertTrue({'dagger_quest_input_adapter.py','pinocchio_incremental_velocity_ik_node'} <= kinds)
  self.assertTrue({'humanoid_quest_absolute_control','run_incremental_velocity.py',
                   'terminal_initial_start.py','absolute_end_effector.py'}.isdisjoint(kinds))
  self.assertTrue(cfg.params['/quest3/dagger_candidate_only'].value)
  self.assertFalse(cfg.params['/absolute_velocity_ik/enable_takeover'].value)
  self.assertNotIn('/whole_body_velocity_ik/reference/transport',cfg.params)
  self.assertNotIn('/vr_ik/enable_velocity_ik_takeover',cfg.params)
  for mode in ('teleop_mode:=absolute','input_source:=pico','single_hand_mode:=true'):
   args=['teleop_mode:=incremental','dagger_candidate_only:=true']
   if mode.startswith('teleop_mode'): args.pop(0)
   with self.assertRaises(Exception): self.load('quest_velocity_ik.launch',args+[mode])
 def test_dual_owner_and_shared_parameter_forwarding(self):
  for side in ('left','right'):
   cfg=self.load('dual_quest_incremental_velocity_ik.launch',['left_ip:=192.0.2.1','right_ip:=192.0.2.2','torso_control_side:='+side,'reference_transport:=ros','reference_shm_key:=454321','owner_shm_key:=454322'])
   nodes=[n for n in cfg.nodes if n.type=='monitor_quest3_velocity.py']
   self.assertEqual(len(nodes),2)
   self.assertEqual(sum(cfg.params['/'+n.name+'/start_state_server'].value for n in nodes),1)
   owner=next(n for n in nodes if n.name=='monitor_quest3')
   self.assertIn(['/leju_quest_bone_poses','/vr_'+side+'/leju_quest_bone_poses'],[list(r) for r in owner.remap_args])
   secondary=next(n for n in nodes if n.name!='monitor_quest3')
   remaps=dict(secondary.remap_args)
   for topic in ('/tf','/robot_head_motion_data','/quest3/set_head_control_mode'):
    self.assertNotEqual(remaps[topic],topic)
   self.assertFalse(cfg.params['/'+secondary.name+'/publish_quest3_globals'].value)
   self.assertEqual(cfg.params['/ik_ros_uni/torso_control_side'].value,side)
   self.assertEqual(cfg.params['/ik_ros_uni/vr_kalman_chest_sample_hold_seconds'].value,0.)
   self.assertEqual(cfg.params['/whole_body_velocity_ik/reference/transport'].value,'ros')
   self.assertEqual(cfg.params['/whole_body_velocity_ik/reference/shm_reference_key'].value,454321)
 def test_conflicting_modes_and_same_device_rejected(self):
  cases=[('quest_velocity_ik.launch',['teleop_mode:=incremental','use_cpp_incremental_ik:=true']),('quest_velocity_ik.launch',['teleop_mode:=incremental','wheel_ik:=false']),('dual_quest_incremental_velocity_ik.launch',['left_ip:=192.0.2.1','right_ip:=192.0.2.1'])]
  for launch,args in cases:
   with self.assertRaises(Exception):self.load(launch,args)
 def test_secondary_disconnect_does_not_revoke_global_connection(self):
  source=(ROOT/'scripts/monitor_quest3_velocity.py').read_text()
  cls=next(n for n in ast.parse(source).body if getattr(n,'name','')=='Quest3BoneFramePublisher')
  setter=next(n for n in cls.body if getattr(n,'name','')=='_set_connected')
  writes={};scope={'rospy':SimpleNamespace(set_param=lambda k,v:writes.update({k:v}))}
  exec(compile(ast.Module(body=[setter],type_ignores=[]),'<monitor connection>','exec'),scope)
  for primary in (True,False):
   writes.clear();scope['_set_connected'](SimpleNamespace(connected_param='/vr_right/connected',publish_quest3_globals=primary),False)
   self.assertEqual(writes,{'/vr_right/connected':False,**({'/quest3/connected':False} if primary else {})})
if __name__=='__main__':unittest.main()
