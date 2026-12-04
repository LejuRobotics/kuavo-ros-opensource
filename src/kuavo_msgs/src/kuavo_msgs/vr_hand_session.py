"""Session-qualified VR hand handover. Calls and discovery share a wall-clock budget."""
import threading
import time
import uuid

SERVICE = '/dexhand/set_vr_hand_session'
IK_CLOSE_SERVICE = '/quest3/ik_ros_uni/close_hand_session'


class SessionClient:
    """At most one outstanding RPC per client; a timeout never means success.

    Retrying the same operation waits for its result. An opposite operation waits
    for the old call first, so a late activation cannot overtake our revocation.
    """
    def __init__(self):
        self._lock = threading.RLock()
        self._pending = None

    def set(self, session, enabled, timeout=1.0):
        import rospy
        from kuavo_msgs.srv import SetVrHandSession
        if not session:
            raise RuntimeError('empty VR hand session')
        deadline = time.monotonic() + timeout
        key = (session, enabled)
        if not self._lock.acquire(timeout=max(0, deadline - time.monotonic())):
            raise TimeoutError("another VR hand RPC caller holds the client")
        try:
            pending = self._pending
            if pending is not None:
                if not pending[1].wait(max(0, deadline - time.monotonic())):
                    raise TimeoutError('previous VR hand RPC still pending')
                if pending[0] == key:
                    self._pending = None
                    return self._result(pending)
                self._pending = None
            done, result = threading.Event(), []
            pending = (key, done, result)
            self._pending = pending

            def invoke():
                try:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('VR hand discovery budget exhausted')
                    rospy.wait_for_service(SERVICE, timeout=remaining)
                    proxy = rospy.ServiceProxy(SERVICE, SetVrHandSession)
                    try:
                        result.append(proxy(session, enabled))
                    finally:
                        proxy.close()
                except Exception as error:
                    result.append(error)
                finally:
                    done.set()

            threading.Thread(target=invoke, daemon=True).start()
            if not done.wait(max(0, deadline - time.monotonic())):
                raise TimeoutError('VR hand service acknowledgement timed out')
            self._pending = None
            return self._result(pending)
        finally:
            self._lock.release()

    def close_publisher(self, session, timeout=0.25):
        """Ask the owning IK process to stop and ACK all future hand publishes.

        Discovery and the actual service call share the same bounded budget.
        A timed-out call can finish later, but session matching makes it harmless
        to a subsequently started IK process.
        """
        import rospy
        from kuavo_msgs.srv import CloseVrHandSession
        if not session:
            raise RuntimeError('empty VR hand session')
        deadline = time.monotonic() + timeout
        done, result = threading.Event(), []

        def invoke():
            try:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('IK close service discovery budget exhausted')
                rospy.wait_for_service(IK_CLOSE_SERVICE, timeout=remaining)
                proxy = rospy.ServiceProxy(IK_CLOSE_SERVICE, CloseVrHandSession)
                try:
                    result.append(proxy(session))
                finally:
                    proxy.close()
            except Exception as error:
                result.append(error)
            finally:
                done.set()

        threading.Thread(target=invoke, daemon=True).start()
        if not done.wait(max(0, deadline - time.monotonic())):
            raise TimeoutError('IK hand-publisher stop acknowledgement timed out')
        response = result[0]
        if isinstance(response, Exception):
            raise response
        if not response.success:
            raise RuntimeError(response.message)
        return response

    @staticmethod
    def _result(pending):
        response = pending[2][0]
        if isinstance(response, Exception):
            raise response
        if not response.success:
            raise RuntimeError(response.message)
        return response


class HandInputLease:
    """Freshness is independent for each real input; close is irreversible."""
    def __init__(self, timeout=0.2, clock=time.monotonic):
        if timeout <= 0:
            raise ValueError('hand_input_timeout_s must be positive')
        self.timeout, self.clock = timeout, clock
        self._lock = threading.Lock()
        self._times = {}
        self._closed = False

    def update(self, source, received=None):
        with self._lock:
            if not self._closed:
                self._times[source] = self.clock() if received is None else received

    def fresh(self, source):
        with self._lock:
            stamp = self._times.get(source)
            return (not self._closed and stamp is not None
                    and 0 <= self.clock() - stamp <= self.timeout)

    def publish_if_fresh(self, source, publish, message):
        """Serialize the final freshness check and publish with close().

        Once close() returns (and therefore its service can ACK), no publisher
        call from this lease can still be in flight or start afterward.
        """
        with self._lock:
            stamp = self._times.get(source)
            if (self._closed or stamp is None
                    or not 0 <= self.clock() - stamp <= self.timeout):
                return False
            publish(message)
            return True

    def close(self):
        with self._lock:
            self._closed = True


class HandSessionLifecycle:
    """Session ownership shared by direct IK launches and G12-managed launches.

    A direct launch owns its generated/provided session and activates it after
    its IK interfaces are ready. G12 marks its launch as externally managed and
    performs activation/revocation during state transitions.
    """
    def __init__(self, session_id='', supports_six_finger=False,
                 externally_managed=False, client=None, session_factory=None):
        requested = str(session_id or '')
        self.session_id = requested or (
            (session_factory or (lambda: uuid.uuid4().hex))()
            if supports_six_finger else '')
        self.owned = bool(supports_six_finger and not externally_managed
                          and self.session_id)
        self.client = client or SessionClient()
        self._lock = threading.Lock()
        self._activation_attempted = False
        self._closed = False

    @property
    def activation_attempted(self):
        with self._lock:
            return self._activation_attempted

    def activate(self, timeout=1.0):
        if not self.owned:
            return False
        with self._lock:
            if self._closed:
                raise RuntimeError('VR hand session is already closed')
            self._activation_attempted = True
            self.client.set(self.session_id, True, timeout)
            return True

    def revoke(self, timeout=1.0):
        if not self.owned:
            return False
        with self._lock:
            self._closed = True
            if not self._activation_attempted:
                return False
            # Preserve state on failure so shutdown can retry the same ID.
            self.client.set(self.session_id, False, timeout)
            self._activation_attempted = False
            return True
