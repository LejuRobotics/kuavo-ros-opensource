"""Place the shared initialization chassis without driving its wheels."""

import math
import time

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from task2_base_motion import ChassisMotion
from utils.object_randomizer import ObjectRandomizer


class ModelInitializationChassis(ChassisMotion):
    """Adapt the shared arm preparation sequence to direct simulator placement."""

    def move_open_loop(self, target_x, target_y):
        """Keep the initialization API, but place the base instead of driving it."""
        self.wait_until_ready()
        self.stop()
        start = tuple(self.pose())
        base = rospy.wait_for_message('/mujoco/base_link/pose', PoseStamped, timeout=5.0)
        rospy.wait_for_service('/enable_control', timeout=5.0)
        enable = rospy.ServiceProxy('/enable_control', SetBool)
        response = enable(False)
        if not response.success:
            raise RuntimeError('Cannot pause controller for base placement: ' + response.message)
        try:
            # The controller freezes joints over 250 cycles (0.5 s at 500 Hz).
            rospy.sleep(0.6)
            result = ObjectRandomizer().set_object_position(
                'base_link',
                position={'x': float(target_x), 'y': float(target_y),
                          'z': base.pose.position.z},
                orientation={'w': 1.0, 'x': 0.0, 'y': 0.0, 'z': 0.0})
            if not result['success']:
                raise RuntimeError('Model base placement failed: ' + result['message'])
            # Let odometry observe the new base before resume resets MPC from it.
            self._wait_for_placement(target_x, target_y)
        finally:
            deadline = time.monotonic() + 10.0
            while not enable(True).success:
                if rospy.is_shutdown() or time.monotonic() >= deadline:
                    raise RuntimeError('Cannot resume controller after base placement')
                rospy.sleep(0.05)
            while not rospy.wait_for_message('/enable_control_state', Bool, timeout=5.0).data:
                if rospy.is_shutdown() or time.monotonic() >= deadline:
                    raise RuntimeError('Controller did not become ready after base placement')
                rospy.sleep(0.05)
        self.stop()
        measured = self._wait_for_placement(target_x, target_y)
        rospy.loginfo('MODEL_BASE_PLACED target=(%.6f, %.6f) measured=%s; no nonzero velocity command',
                      target_x, target_y, measured)
        return {'start': start, 'target': (float(target_x), float(target_y)),
                'distance': math.hypot(target_x-start[0], target_y-start[1]),
                'command': (0.0, 0.0), 'duration': 0.0, 'cut_pose': measured}

    def _wait_for_placement(self, x, y):
        deadline = time.monotonic() + 5.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            pose, velocity = self.pose(), self.velocity()
            if (pose is not None and velocity is not None
                    and math.hypot(x-pose[0], y-pose[1]) <= 0.01
                    and abs(math.atan2(math.sin(pose[2]), math.cos(pose[2]))) <= math.radians(1.0)
                    and math.hypot(velocity[0], velocity[1]) < 0.01
                    and abs(velocity[5]) < 0.01):
                return tuple(pose)
            rospy.sleep(0.02)
        raise RuntimeError('Model base placement did not settle within 1 cm / 1 degree')
