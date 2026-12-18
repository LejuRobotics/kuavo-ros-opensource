#!/usr/bin/env python3
"""Drive the selected hand from the joystick sample the rigid mapper accepted with each target.

Supports:
  - Per-arm deadman release hold (arm_release_hold[i]): releasing a side grip freezes that
    side's grasp aperture so held objects are never dropped automatically.
  - Edge-triggered dexhand gesture step (gesture_step_request = +1 / -1) for both SG100
    (via /sg100/vr_step_gesture) and Qiangnao/Revo2 (built-in preset hand shapes), emitting
    standardized VrHapticEvent confirmations/rejections on /wheel_arm/vr_haptic_event.
"""
import rigid_control_state as TeleopTcpTarget
import json
import math
import queue
import threading
import time
from pathlib import Path

import rospy
from geometry_msgs.msg import Vector3Stamped
from kuavo_msgs.msg import lejuClawCommand, robotHandPosition
from wheel_arm_abs_vel.msg import RigidTeleopTarget, VrHapticEvent
from absolute_end_effector import resolve_runtime


# Built-in 6-DOF dexhand gesture closure masks [thumb_bend, thumb_rot, index, middle, ring, pinky].
DEXHAND_GESTURES = (
    ("power_grasp", (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)),
    ("pinch",       (0.85, 0.90, 1.0, 0.15, 0.10, 0.10)),
    ("tripod",      (0.90, 0.90, 1.0, 1.0,  0.15, 0.10)),
    ("point",       (0.85, 0.70, 0.0, 1.0,  1.0,  1.0)),
)


class HandBridge:
    def __init__(self, kind, sg100, dexhand, lejuclaw=True):
        self.session = None
        self.released = False
        self.held_values = [0.0, 0.0]
        self.gesture_index = 0
        self.haptic_seq = 0
        self.sg100 = kind == 'heiman' and sg100
        self.lejuclaw = (not self.sg100) and lejuclaw and kind == 'lejuclaw'
        self.dexhand = ((not self.sg100) and (not self.lejuclaw) and dexhand
                        and kind in ('qiangnao', 'qiangnao_touch', 'revo2', 'linker_hand'))
        if self.sg100:
            self.pub = rospy.Publisher('/sg100/mapper_triggers', Vector3Stamped, queue_size=1)
        elif self.lejuclaw:
            self.pub = rospy.Publisher('/leju_claw_command', lejuClawCommand, queue_size=1)
        elif self.dexhand:
            self.pub = rospy.Publisher('/control_robot_hand_position', robotHandPosition, queue_size=1)
        else:
            self.pub = None
        self.haptic_pub = rospy.Publisher('/wheel_arm/vr_haptic_event', VrHapticEvent, queue_size=4) if self.pub is not None else None
        self._sg100_queue = None
        self._sg100_thread = None

    def _ensure_sg100_worker(self):
        if self._sg100_queue is None:
            self._sg100_queue = queue.Queue(maxsize=2)
            self._sg100_thread = threading.Thread(target=self._sg100_gesture_worker, daemon=True)
            self._sg100_thread.start()

    def _emit_haptic(self, success, direction):
        if self.haptic_pub is None:
            return
        self.haptic_seq += 1
        ev = VrHapticEvent()
        ev.header.stamp = rospy.Time.now()
        ev.event_seq = self.haptic_seq
        ev.generated_monotonic_ns = time.monotonic_ns()
        ev.hand_mask = VrHapticEvent.HAND_RIGHT
        if success:
            ev.pattern = VrHapticEvent.PATTERN_WEAK_SHORT_1
            ev.amplitude = 0.35
            ev.pulse_ms = 50
            ev.gap_ms = 0
            ev.pulse_count = 1
            ev.priority = VrHapticEvent.PRIORITY_CONFIRM
            ev.reason = 'gesture_next' if direction > 0 else 'gesture_prev'
        else:
            ev.pattern = VrHapticEvent.PATTERN_STRONG_SHORT_2
            ev.amplitude = 0.78
            ev.pulse_ms = 65
            ev.gap_ms = 60
            ev.pulse_count = 2
            ev.priority = VrHapticEvent.PRIORITY_WARN
            ev.reason = 'gesture_rejected'
        self.haptic_pub.publish(ev)

    def _sg100_gesture_worker(self):
        from kuavo_msgs.srv import SG100StepGesture
        client = rospy.ServiceProxy('/sg100/vr_step_gesture', SG100StepGesture)
        while not rospy.is_shutdown():
            try:
                direction, stamp = self._sg100_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            if time.monotonic() - stamp > 0.25:
                continue
            try:
                res = client(direction=int(direction), hand_side=2)
                self._emit_haptic(bool(res.success), direction)
            except Exception as exc:
                rospy.logwarn_throttle(2., 'SG100 gesture step failed: %s', exc)
                self._emit_haptic(False, direction)

    def _handle_gesture_step(self, step):
        if step == 0:
            return
        direction = 1 if step > 0 else -1
        if self.sg100:
            self._ensure_sg100_worker()
            try:
                self._sg100_queue.put_nowait((direction, time.monotonic()))
            except queue.Full:
                pass
        elif self.dexhand:
            self.gesture_index = (self.gesture_index + direction) % len(DEXHAND_GESTURES)
            rospy.loginfo('[RigidEE] Dexhand gesture -> %s (%d/%d)',
                          DEXHAND_GESTURES[self.gesture_index][0],
                          self.gesture_index + 1, len(DEXHAND_GESTURES))
            self._emit_haptic(True, direction)
        else:
            self._emit_haptic(False, direction)

    def control(self, target):
        if not target.session_id or target.control_state != TeleopTcpTarget.CONTROL_ACTIVE:
            self.session = None
            self.released = False
            return
        if self.session != target.session_id:
            self.session = target.session_id
            self.released = False
        # target.buttons is the exact joystick sample of this accepted ACTIVE frame.
        if not 0 <= time.monotonic_ns() - target.receive_time_ns <= 150_000_000:
            return
        values = (target.buttons.left_trigger, target.buttons.right_trigger)
        if not all(math.isfinite(v) and 0 <= v <= 1 for v in values):
            rospy.logwarn_throttle(2., 'Rejected invalid rigid trigger value')
            return
        if not self.released:
            # The takeover chord is not a grasp command; wait for both triggers to be released.
            self.released = max(values) <= .5
            return
        step = getattr(target, 'gesture_step_request', 0)
        if step:
            self._handle_gesture_step(step)
        release_hold = getattr(target, 'arm_release_hold', (False, False))
        # Update only authorized arms; releasing a side grip freezes that hand's grasp aperture!
        for side in (0, 1):
            if not release_hold[side]:
                self.held_values[side] = values[side]
        if self.sg100:
            cmd = Vector3Stamped()
            cmd.vector.x, cmd.vector.y = self.held_values[0], self.held_values[1]
            cmd.vector.z = 1.
        elif self.lejuclaw:
            cmd = lejuClawCommand()
            cmd.data.name = ['left_claw', 'right_claw']
            cmd.data.position = [float(int(round(100. * self.held_values[0]))),
                                 float(int(round(100. * self.held_values[1])))]
            cmd.data.velocity = [90., 90.]
            cmd.data.effort = [1., 1.]
        else:
            cmd = robotHandPosition()
            mask = DEXHAND_GESTURES[self.gesture_index][1]
            cmd.left_hand_position = [int(round(100 * self.held_values[0] * m)) for m in mask]
            cmd.right_hand_position = [int(round(100 * self.held_values[1] * m)) for m in mask]
        cmd.header.stamp = target.header.stamp
        self.pub.publish(cmd)


def main():
    rospy.init_node('rigid_end_effector')
    kind = resolve_runtime(json.loads(Path(rospy.get_param('~config')).read_text()), rospy.get_param('~ee_type'))
    bridge = HandBridge(kind, rospy.get_param('~sg100_enabled', True), rospy.get_param('~dexhand_front_trigger', True))
    if bridge.pub is not None:
        rospy.Subscriber('/wheel_arm/rigid_teleop_target', RigidTeleopTarget, bridge.control, queue_size=1, tcp_nodelay=True)
        rospy.spin()


if __name__ == '__main__':
    main()
