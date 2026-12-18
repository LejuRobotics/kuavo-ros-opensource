std_msgs/Header header
uint8 TORSO_RELATIVE=0
uint8 WORLD_ALIGNED=1
uint8 FLEXIBLE=0
uint8 STABLE=1
uint8 target_frame_mode
uint8 stiffness_mode
uint32 tracking_epoch
uint64 session_id
uint64 generation
uint8 control_state
int64 receive_time_ns
uint64 frame_seq
# Clock meaning of the source pose, copied from the VR frame (hand_pose.proto values).
uint8 POSE_TIME_DOMAIN_UNKNOWN=0
uint8 POSE_TIME_PREDICTED_DISPLAY=1
uint8 POSE_TIME_MONOTONIC_NOW=2
uint8 pose_time_domain
# Physical TCP at the tool tip. All twists are expressed in header.frame_id.
geometry_msgs/Pose[2] tcp_pose
geometry_msgs/Twist[2] tcp_twist
bool[2] arm_pose_valid
bool[2] arm_twist_valid
# World X, Z (metres), pitch and unwrapped yaw (radians).
float64[4] torso_target
float64[4] torso_velocity
bool torso_pose_valid
bool torso_twist_valid
bool torso_control_enabled
bool torso_position_hold
# Same accepted input as this control state, for matching the headerless joystick topic.
kuavo_msgs/JoySticks buttons
# Host monotonic identity of the FK feedback used for this input.
int64 anchor_monotonic_ns
# Mobile base assist mode for 21-DOF demand-driven base control.
uint8 BASE_MODE_LOCKED=0
uint8 BASE_MODE_AUTO_ASSIST=1
uint8 BASE_MODE_MANUAL_TRANSIT=2
uint8 base_control_mode
# Explicit body-frame planar velocity [vx, vy, wz] active in BASE_MODE_MANUAL_TRANSIT.
geometry_msgs/Vector3 manual_base_twist_body
# Incremented when ManualTransit completes so downstream head follow can realign.
uint64 base_realign_seq
# High-level teleop operation mode (0=Work default, 1=Move transit).
uint8 OPERATION_MODE_WORK=0
uint8 OPERATION_MODE_MOVE=1
uint8 operation_mode
# Per-arm deadman release hold: when true, the operator intentionally released that
# side's grip trigger so the arm brakes/holds posture and keeps its current grasp
# without triggering an optical-occlusion timeout.
bool[2] arm_release_hold
# Edge-triggered dexhand gesture step request on this frame (+1 next, -1 prev, 0 none).
int8 gesture_step_request
# Live HMD body-posture intent relative to upright engage baseline (world-aligned XY/Z metres, rad).
# Populated whenever HMD pose is valid, independent of torso_control_enabled, to gate auto base assist.
bool hmd_intent_valid
geometry_msgs/Vector3 hmd_chest_delta_world
float64 hmd_pitch_delta
float64 hmd_yaw_world
