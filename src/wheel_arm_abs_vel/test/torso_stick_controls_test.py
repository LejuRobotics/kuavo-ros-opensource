#!/usr/bin/env python3
"""Quest torso selections, permission ordering and Mapper integration."""
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch
from types import SimpleNamespace as NS
from torso_controls_test import TorsoControls, joy
import fixed_follow_operation_test as fixed


class TorsoStickTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.p = TorsoControls('quest')
        self.sample()
        self.sample()

    def sample(self, ready=True, **kw):
        self.now += .01
        raw = joy(**kw)
        return self.p.update(raw, raw, self.now, ready)

    def hold(self, y, master=False, count=101, **kw):
        for _ in range(count):
            self.sample(right_y=y, left_first_button_pressed=master, **kw)

    def test_position_off_preserves_yaw_and_up_restores(self):
        self.hold(-1.)
        self.assertTrue(self.p.enabled)
        self.assertFalse(self.p.position_enabled)
        seq = self.p.operation_seq
        self.hold(-1.)
        self.assertEqual(self.p.operation_seq, seq)
        self.sample()
        self.hold(1.)
        self.assertTrue(self.p.enabled and self.p.position_enabled)
        self.assertGreater(self.p.operation_seq, seq)

    def test_master_unlock_clears_previous_position_lock(self):
        self.hold(-1.)
        self.sample()
        self.hold(-1., master=True)
        self.assertFalse(self.p.enabled)
        self.assertFalse(self.p.selected_enabled)
        self.sample()
        self.hold(1., master=True)
        self.assertTrue(self.p.enabled)
        self.assertTrue(self.p.position_enabled)

    def test_short_hold_threshold_and_neutral_rearm(self):
        self.hold(-1., count=100)
        self.assertTrue(self.p.position_enabled)
        self.sample(right_y=-1.)
        self.assertFalse(self.p.position_enabled)
        self.hold(1.)  # no neutral: do not rearm
        self.assertFalse(self.p.position_enabled)
        self.sample()
        self.hold(.8)
        self.assertFalse(self.p.position_enabled)
        self.hold(1.)
        self.assertTrue(self.p.position_enabled)

    def test_standalone_down_selects_yaw_and_up_unlocks_from_all_locked(self):
        self.hold(-1., master=True)
        self.sample()
        self.hold(-1.)
        self.assertFalse(self.p.position_enabled)
        self.assertTrue(self.p.enabled)
        self.sample()
        self.hold(-1., master=True)
        self.sample()
        self.hold(1.)
        self.assertTrue(self.p.position_enabled)
        self.assertTrue(self.p.enabled)

    def test_all_four_commands_are_explicit_from_every_stored_mode(self):
        for enabled, position in ((False, False), (False, True), (True, False), (True, True)):
            for master, y, expected in ((True, -1., (False, False)),
                                        (True, 1., (True, True)),
                                        (False, -1., (True, False)),
                                        (False, 1., (True, True))):
                with self.subTest(initial=(enabled,position), master=master, y=y):
                    self.setUp()
                    self.p.enabled = self.p.selected_enabled = enabled
                    self.p.position_enabled = position
                    self.sample()
                    seq = self.p.operation_seq
                    self.hold(y, master=master)
                    self.assertEqual((self.p.enabled,self.p.position_enabled),expected)
                    self.assertEqual(self.p.selected_enabled,expected[0])
                    self.assertEqual(self.p.operation_seq,seq + ((enabled,position) != expected))
                    self.hold(y, master=master, count=250)
                    self.assertEqual((self.p.enabled,self.p.position_enabled),expected)

    def test_hand_buttons_cannot_form_extra_torso_shortcuts(self):
        for button in ('left_second_button_pressed','right_first_button_pressed','right_second_button_pressed'):
            for master in (False, True):
                self.setUp()
                for _ in range(150):
                    self.sample(right_y=-1.,left_first_button_pressed=master,**{button:True})
                if master and button != 'right_second_button_pressed':
                    self.assertFalse(self.p.enabled)  # Existing stop / X+A inhibition.
                else:
                    self.assertTrue(self.p.enabled)
                self.assertTrue(self.p.position_enabled)

    def test_stale_or_fault_cannot_finish_a_partial_enable(self):
        for event in ('stale', 'not_ready', 'nan', 'stop', 'prepare', 'arm_hold'):
            with self.subTest(event=event):
                self.setUp()
                self.hold(-1., master=True)
                self.sample()
                self.hold(1., master=True, count=90)
                if event == 'stale':
                    self.now += 1.
                    self.p.authorized(self.now, True)
                elif event == 'not_ready': self.sample(ready=False, right_y=1.)
                elif event == 'nan': self.sample(right_y=float('nan'))
                else:
                    button = {'stop':'left_second_button_pressed',
                              'prepare':'right_first_button_pressed',
                              'arm_hold':'right_second_button_pressed'}[event]
                    self.sample(left_first_button_pressed=True, right_y=1., **{button:True})
                self.hold(1., master=True, count=150)
                self.assertFalse(self.p.enabled)
                self.sample()
                self.hold(1., master=True)
                self.assertTrue(self.p.enabled)

    def test_startup_held_stick_cannot_enable_and_selected_mode_survives_prepare(self):
        self.p = TorsoControls('quest', enable_on_first_follow=False)
        self.hold(1., master=True, count=150)
        self.assertFalse(self.p.enabled)
        self.sample()
        self.hold(1., master=True)
        self.sample()
        self.hold(-1.)
        self.p.reset()
        self.sample(ready=False)
        self.p.request_follow()
        self.sample()
        self.assertTrue(self.p.enabled)
        self.assertFalse(self.p.position_enabled)

    def test_mapper_exports_ordered_permission_metadata_without_arm_pause(self):
        fixture = fixed.FixedFollowTest()
        fixture.setUp()
        n = fixture.n
        n._absolute_state = fixed.State.ACTIVE
        n._torso_controls = self.p
        n._torso_controls.last_time = fixed.clock.now
        fixture.ack()
        msg = NS()
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        initial_seq = msg.torso_operation_seq
        self.hold(-1.)
        n._torso_controls.last_time = fixed.clock.now
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        self.assertTrue(msg.torso_control_enabled and msg.torso_position_hold)
        self.assertFalse(msg.arm_hold)
        self.assertGreater(msg.torso_operation_seq, initial_seq)
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        seq = msg.torso_operation_seq
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        self.assertEqual(msg.torso_operation_seq, seq)

    def test_knee_leg_setting_normalizes_to_bool(self):
        for value, expected in ((2, True), (None, False)):
            self.p.set_knee_leg_hold(value)
            self.assertIs(self.p.knee_leg_hold, expected)

    def test_knee_leg_service_orders_target_without_toggling_torso_or_arms(self):
        fixture = fixed.FixedFollowTest()
        fixture.setUp()
        n = fixture.n
        n._absolute_state = fixed.State.ACTIVE
        n._torso_controls = self.p
        fixture.ack()
        self.p.last_time = fixed.clock.now
        msg = NS()
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        self.assertFalse(msg.knee_leg_hold)
        previous = msg.torso_operation_seq
        ros = fixed.ns['rospy']
        with patch.object(ros, 'loginfo') as log:
            for value, lock, increment in ((2, True, 1), (True, True, 0), (0, False, 1)):
                count = n._torso_state_pub.publish.call_count
                self.assertTrue(n._set_knee_leg_lock(NS(data=value)).success)
                # The callback updates the param, latched topics and log without another hand frame.
                ros.set_param.assert_called_with('~lock_knee_leg', lock)
                self.assertIs(ros.set_param.call_args[0][1], lock)
                self.assertIs(self.p.knee_leg_hold, lock)
                self.assertEqual(n._torso_last_published, (True, False, lock))
                self.assertEqual(n._torso_state_pub.publish.call_count, count + increment)
                self.assertTrue(n._torso_state_pub.publish.call_args[0][0].data)
                self.assertFalse(n._torso_position_state_pub.publish.call_args[0][0].data)
                self.assertEqual(log.call_args[0][1], 'knee/leg locked, waist pitch and yaw follow'
                                 if lock else 'full torso follows')
                n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
                self.assertEqual((msg.knee_leg_hold, msg.torso_operation_seq), (lock, previous + increment))
                self.assertTrue(msg.torso_control_enabled)
                self.assertFalse(msg.torso_position_hold or msg.arm_hold)
                previous = msg.torso_operation_seq
        n._set_knee_leg_lock(NS(data=True))
        self.p.clear_operator_mode()
        self.p.request_follow()
        n._fill_subsystem_permissions_locked(msg, fixed.clock.now)
        self.assertTrue(msg.knee_leg_hold)

    def test_concurrent_service_calls_keep_param_order_and_leave_pose_lock_available(self):
        fixture = fixed.FixedFollowTest()
        fixture.setUp()
        n = fixture.n
        writing, release, unlocking = (threading.Event() for _ in range(3))
        writes = []

        def set_param(name, value):
            if value:
                writing.set()
                self.assertTrue(release.wait(3.))
            writes.append((name, value))

        def unlock():
            unlocking.set()
            return n._set_knee_leg_lock(NS(data=False))

        with patch.object(fixed.ns['rospy'], 'set_param', side_effect=set_param), ThreadPoolExecutor(2) as pool:
            first = pool.submit(n._set_knee_leg_lock, NS(data=True))
            try:
                self.assertTrue(writing.wait(2.))
                self.assertTrue(n._absolute_lock.acquire(timeout=1.))
                n._absolute_lock.release()
                second = pool.submit(unlock)
                self.assertTrue(unlocking.wait(2.))
            finally:
                release.set()
            self.assertTrue(first.result(timeout=2.).success and second.result(timeout=2.).success)
        self.assertEqual(writes, [('~lock_knee_leg', True), ('~lock_knee_leg', False)])
        self.assertIs(n._torso_controls.knee_leg_hold, False)
        self.assertIs(n._torso_last_published[2], False)

    def test_mapper_exports_all_modes_without_changing_arm_pause(self):
        for arm_hold in (False, True):
            fixture = fixed.FixedFollowTest()
            fixture.setUp()
            n = fixture.n
            n._absolute_state = fixed.State.ACTIVE
            n._fixed_arm_hold = arm_hold
            n._torso_controls = self.p
            fixture.ack()
            for master, y, expected in ((True,-1.,(False,True)),
                                        (False,-1.,(True,True)),
                                        (True,1.,(True,False)),
                                        (True,-1.,(False,True)),
                                        (False,1.,(True,False))):
                self.sample()
                self.hold(y,master=master)
                self.p.last_time = fixed.clock.now
                msg = NS()
                n._fill_subsystem_permissions_locked(msg,fixed.clock.now)
                self.assertEqual((msg.torso_control_enabled,msg.torso_position_hold),expected)
                self.assertEqual(msg.arm_hold,arm_hold)
                self.p.last_time = self.now


if __name__ == '__main__':
    unittest.main()
