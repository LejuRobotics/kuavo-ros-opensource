# All poses and twists use robot axes (+X forward, +Y left, +Z up) in tracking space.
# receive_time_ns is host CLOCK_MONOTONIC. Device clocks are never subtracted from it.
std_msgs/Header header
int64 receive_time_ns
int64 pose_time_ns
int64 send_time_ns
uint8 pose_time_domain
uint64 frame_seq
uint32 tracking_epoch
float32 nominal_rate_hz
bool legacy_quest
uint8 LEFT=0
uint8 RIGHT=1
uint8 HMD=2
geometry_msgs/Pose[3] pose
geometry_msgs/Twist[3] twist
bool[3] pose_valid
bool[3] twist_valid
kuavo_msgs/JoySticks buttons
uint64 gateway_session_id
