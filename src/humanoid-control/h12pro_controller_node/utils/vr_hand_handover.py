"""G12 hand ownership: commit entry/exit only after the receiver acknowledges it."""
import functools
import re
import threading
import time
import uuid

import rospy
from std_msgs.msg import String
from kuavo_msgs.vr_hand_session import SessionClient


class VrHandHandover:
    def __init__(self):
        self.session = ''
        self.gated = False
        self.client = SessionClient()
        self._transition = threading.Lock()
        self._close_pub = None

    def _budget(self):
        return max(0.01, float(rospy.get_param('~vr_hand_service_timeout_s', 1.0)))

    def prepare(self, launch_cmd):
        if self.session:
            self.revoke()  # Resolve any previous timed-out activation first.
        # Unknown launchers and C++ incremental IK use different hand protocols.
        if ('launch_quest3_ik' not in launch_cmd
                or re.search(r'use_cpp_incremental_ik:=(true|1)(?:\s|$)', launch_cmd)):
            return launch_cmd
        self.session = uuid.uuid4().hex
        self.gated = False
        return (launch_cmd + ' vr_hand_session_id:=' + self.session
                + ' vr_hand_session_managed:=true')

    def activate(self):
        if not self.session:
            return
        deadline = time.monotonic() + self._budget()
        key = '/quest3/hand_sessions/' + self.session
        while not rospy.is_shutdown():
            mode = rospy.get_param(key, '')
            if mode:
                if mode == 'six_finger':
                    self.gated = True  # Retain session even if the RPC times out.
                    self.client.set(self.session, True,
                                    max(0.01, deadline - time.monotonic()))
                return
            if time.monotonic() >= deadline:
                raise TimeoutError('this VR IK instance did not confirm hand readiness')
            time.sleep(0.01)
        raise RuntimeError('ROS shutting down during VR entry')

    def revoke(self):
        if not self.session:
            return
        if self._close_pub is None:
            self._close_pub = rospy.Publisher('/quest3/close_hand_session', String,
                                             queue_size=1, latch=True)
        session = self.session
        revoke_error = None
        if self.gated:
            try:
                # Open the G12 action path first. The driver gate atomically
                # rejects VR and accepts ordinary commands as soon as this ACKs.
                self.client.set(session, False, self._budget())
            except Exception as error:
                revoke_error = error
        try:
            self.client.close_publisher(
                session, max(0.01, float(rospy.get_param('~vr_hand_producer_stop_timeout_s', 0.25))))
        except Exception as error:
            # The IK may already be gone. Driver revoke remains authoritative;
            # a missing producer ACK must not keep G12 actions behind the gate.
            rospy.logwarn('Could not confirm IK hand publisher stop for %s: %s', session, error)
        self._close_pub.publish(String(data=session))  # Latched fallback for an in-flight/restarting IK.
        if revoke_error is not None:
            raise revoke_error
        # Keep the ID on errors: repeated B must retry the same revocation.
        try:
            rospy.delete_param('/quest3/hand_sessions/' + self.session)
        except KeyError:
            pass
        self.session = ''
        self.gated = False

    def guard_start(self, cleanup):
        def decorate(fn):
            @functools.wraps(fn)
            def guarded(*args, **kwargs):
                with self._transition:
                    try:
                        return fn(*args, **kwargs)
                    except Exception:
                        try:
                            self.revoke()
                        except Exception as error:
                            rospy.logerr('VR entry cleanup has unacknowledged hand session: %s', error)
                        finally:
                            cleanup()
                        raise
            return guarded
        return decorate

    def guard_stop(self, cleanup):
        def decorate(fn):
            @functools.wraps(fn)
            def guarded(*args, **kwargs):
                with self._transition:
                    try:
                        self.revoke()
                    except Exception:
                        cleanup()  # Stop publisher even when receiver is unreachable.
                        raise      # Never report stance/allow actions without ACK.
                    return fn(*args, **kwargs)
            return guarded
        return decorate
