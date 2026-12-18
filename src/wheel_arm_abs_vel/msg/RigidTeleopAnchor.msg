# One FK(q_ref) sample from the IK model, including its exact tool geometry.
std_msgs/Header header
int64 generated_monotonic_ns
geometry_msgs/Pose[2] tcp_pose
geometry_msgs/Vector3[2] control_to_tcp_local
float64[4] torso_feature
# Distances in metres to the unfiltered physical world target, left then right.
bool[2] error_valid
float64[2] reference_position_error
float64[2] measured_position_error
# Measured torso attitude in header.frame_id, for the external VR head follower.
geometry_msgs/Quaternion measured_torso_orientation
# Same IK tick and world frame as tcp_pose. FK of measured joint positions.
geometry_msgs/Pose[2] measured_tcp_pose
geometry_msgs/Point[2] measured_elbow
float64[4] measured_torso_feature
uint64 source_frame_seq
uint64 session_id
# Source sensor stamp for measured FK. header.stamp belongs to the reference tick.
time measured_stamp
# Current planar base pose [x, y, yaw] and velocity [vx, vy, wz] in header.frame_id.
float64[3] base_pose
float64[3] base_velocity
bool base_moving
# Echo of RigidTeleopTarget.base_realign_seq for downstream head-follow alignment.
uint64 base_realign_seq
