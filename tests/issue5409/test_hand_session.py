"""Behavioral tests for lease, bounded RPC, and the actual G12 handover helper."""
import importlib.util
from pathlib import Path
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/kuavo_msgs/src'))
from kuavo_msgs.vr_hand_session import HandInputLease, SessionClient


class HandSessionTests(unittest.TestCase):
    def test_publish_and_close_are_serialized(self):
        lease = HandInputLease(.2)
        lease.update('joystick')
        entered, release = threading.Event(), threading.Event()
        published = []
        def publish(message):
            entered.set()
            release.wait(1)
            published.append(message)
        sender = threading.Thread(
            target=lambda: lease.publish_if_fresh('joystick', publish, 'old'))
        sender.start()
        self.assertTrue(entered.wait(1))
        closed = threading.Event()
        closer = threading.Thread(target=lambda: (lease.close(), closed.set()))
        closer.start()
        time.sleep(.02)
        self.assertFalse(closed.is_set())
        release.set()
        sender.join(1)
        closer.join(1)
        self.assertTrue(closed.is_set())
        self.assertFalse(lease.publish_if_fresh('joystick', published.append, 'late'))
        self.assertEqual(published, ['old'])

    def test_independent_freshness_and_irreversible_close(self):
        now = [10.0]
        lease = HandInputLease(.2, lambda: now[0])
        self.assertFalse(lease.fresh('finger'))
        lease.update('finger')
        lease.update('joystick')
        now[0] += .15
        lease.update('joystick')
        now[0] += .1
        self.assertFalse(lease.fresh('finger'))
        self.assertTrue(lease.fresh('joystick'))
        lease.update('finger', now[0] - .3)  # Late computation of an old frame.
        self.assertFalse(lease.fresh('finger'))
        lease.update('finger')
        self.assertTrue(lease.fresh('finger'))
        lease.close()
        lease.update('finger')
        lease.update('joystick')
        self.assertFalse(lease.fresh('finger'))
        self.assertFalse(lease.fresh('joystick'))

    def fake_ros(self, call):
        proxy = types.SimpleNamespace(close=lambda: None)
        class Proxy:
            def __call__(self, *args): return call(*args)
            def close(self): pass
        ros = types.SimpleNamespace(wait_for_service=lambda *a, **k: None,
                                    ServiceProxy=lambda *a: Proxy())
        srv = types.ModuleType('kuavo_msgs.srv')
        srv.SetVrHandSession = object
        srv.CloseVrHandSession = object
        return patch.dict(sys.modules, {'rospy': ros, 'kuavo_msgs.srv': srv})

    def test_rpc_timeout_and_ordered_retry(self):
        entered, release = threading.Event(), threading.Event()
        calls = []
        def call(session, enabled):
            calls.append((session, enabled))
            if enabled:
                entered.set()
                release.wait(2)
            return types.SimpleNamespace(success=True, message='ok')
        client = SessionClient()
        with self.fake_ros(call):
            start = time.monotonic()
            with self.assertRaises(TimeoutError): client.set('S1', True, .05)
            self.assertLess(time.monotonic() - start, .3)
            self.assertTrue(entered.is_set())
            with self.assertRaises(TimeoutError): client.set('S1', False, .03)
            self.assertEqual(calls, [('S1', True)])
            release.set()
            client.set('S1', False, .5)
            self.assertEqual(calls, [('S1', True), ('S1', False)])

    def test_ik_publisher_close_service_is_acknowledged(self):
        calls = []
        def close(session):
            calls.append(session)
            return types.SimpleNamespace(success=True, message='stopped')
        with self.fake_ros(close):
            response = SessionClient().close_publisher('S1', .5)
        self.assertTrue(response.success)
        self.assertEqual(calls, ['S1'])

    def test_discovery_and_negative_ack_fail_closed(self):
        def call(*args): return types.SimpleNamespace(success=False, message='mismatch')
        with self.fake_ros(call):
            with self.assertRaisesRegex(RuntimeError, 'mismatch'):
                SessionClient().set('S', False, .2)

    def load_handover(self):
        ros = types.ModuleType('rospy')
        ros.get_param = lambda key, default=None: default
        ros.delete_param = lambda key: None
        ros.logerr = lambda *a: None
        ros.logwarn = lambda *a: None
        ros.is_shutdown = lambda: False
        ros.Publisher = lambda *a, **k: types.SimpleNamespace(publish=lambda *a: None)
        std = types.ModuleType('std_msgs.msg')
        std.String = lambda **kwargs: types.SimpleNamespace(**kwargs)
        p = ROOT/'src/humanoid-control/h12pro_controller_node/utils/vr_hand_handover.py'
        with patch.dict(sys.modules, {'rospy': ros, 'std_msgs.msg': std}):
            spec = importlib.util.spec_from_file_location('handover_under_test', p)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        return module, ros

    def test_exit_failure_keeps_session_and_retry_can_finish(self):
        mod, _ = self.load_handover()
        hand = mod.VrHandHandover()
        hand.session, hand.gated = 'S1', True
        cleaned, stance = [], []
        def fail(*args): raise TimeoutError('no ACK')
        hand.client = types.SimpleNamespace(set=fail, close_publisher=lambda *args: None)
        @hand.guard_stop(lambda: cleaned.append(1))
        def stop(): stance.append(1)
        with self.assertRaises(TimeoutError): stop()
        self.assertEqual(stance, [])
        self.assertEqual(cleaned, [1])
        self.assertEqual(hand.session, 'S1')
        hand.client.set = lambda *args: None
        stop()
        self.assertEqual(stance, [1])
        self.assertEqual(hand.session, '')

    def test_exit_opens_driver_gate_before_waiting_for_ik_stop(self):
        mod, ros = self.load_handover()
        hand = mod.VrHandHandover()
        hand.session, hand.gated = 'S1', True
        events = []
        hand.client = types.SimpleNamespace(
            set=lambda session, enabled, timeout: events.append(('driver', enabled)),
            close_publisher=lambda session, timeout: events.append(('ik', session)))
        @hand.guard_stop(lambda: events.append(('cleanup', None)))
        def stop(): events.append(('stance', None))
        stop()
        self.assertEqual(events, [
            ('driver', False), ('ik', 'S1'), ('stance', None)])
        self.assertEqual(hand.session, '')

    def test_missing_ik_stop_ack_does_not_keep_g12_actions_gated(self):
        mod, _ = self.load_handover()
        hand = mod.VrHandHandover()
        hand.session, hand.gated = 'S1', True
        events = []
        def close(*args):
            events.append('ik-stop')
            raise TimeoutError('IK already gone')
        hand.client = types.SimpleNamespace(
            set=lambda session, enabled, timeout: events.append(('driver-revoke', enabled)),
            close_publisher=close)
        @hand.guard_stop(lambda: events.append('cleanup'))
        def stop(): events.append('stance')
        stop()
        self.assertEqual(events, [('driver-revoke', False), 'ik-stop', 'stance'])
        self.assertEqual(hand.session, '')

    def test_activation_readiness_and_failure_cleanup(self):
        mod, ros = self.load_handover()
        hand = mod.VrHandHandover()
        command = hand.prepare('roslaunch p launch_quest3_ik.launch')
        self.assertIn('vr_hand_session_id:=' + hand.session, command)
        ros.get_param = lambda key, default=None: ('six_finger' if '/hand_sessions/' in key else default)
        calls = []
        hand.client = types.SimpleNamespace(set=lambda *args: calls.append(args))
        hand.activate()
        self.assertEqual(calls[0][:2], (hand.session, True))
        hand.revoke()
        self.assertFalse(calls[-1][1])
        cleaned = []
        @hand.guard_start(lambda: cleaned.append(1))
        def start():
            hand.prepare('roslaunch p launch_quest3_ik.launch')
            raise RuntimeError('launch failure')
        with self.assertRaisesRegex(RuntimeError, 'launch failure'): start()
        self.assertEqual(cleaned, [1])
        self.assertEqual(hand.session, '')
        self.assertEqual(hand.prepare('roslaunch p launch_quest3_ik.launch use_cpp_incremental_ik:=true'),
                         'roslaunch p launch_quest3_ik.launch use_cpp_incremental_ik:=true')


if __name__ == '__main__':
    unittest.main()
