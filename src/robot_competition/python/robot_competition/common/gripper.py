"""LeTools rq2f85 compatibility encoding; these messages never drive physics."""
import math

GRIPPER_NAMES = ['left_gripper', 'right_gripper']
GRIPPER_FRAME = 'competition_gripper_rq2f85_v1'


def gripper_message(stamp, angles, scale):
    """Encode physical angles (-0.4 open, 0 closed), retaining acquisition time.

    position is a compatibility value, not the model joint angle. LeTools divides
    feedback by 0.8 and commands by 255 to obtain closure in [0, 1].
    Original position/velocity/effort remain available in /joint_states.
    """
    from sensor_msgs.msg import JointState
    if len(angles) != 2 or not all(math.isfinite(q) for q in angles):
        raise ValueError('expected two finite gripper angles, left then right')
    msg = JointState()
    msg.header.stamp = stamp
    msg.header.frame_id = GRIPPER_FRAME
    msg.name = list(GRIPPER_NAMES)
    msg.position = [scale * min(1., max(0., (q + .4) / .4)) for q in angles]
    return msg

# Validated Task3 controller targets; the public command subscriber ignores echoes.
DEXHAND_FRAME = "competition_dexhand_target"
