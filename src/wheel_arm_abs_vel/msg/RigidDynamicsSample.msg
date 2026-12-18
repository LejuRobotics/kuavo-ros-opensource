# Single controller cycle for offline dynamics comparison. Coordinate order is
# world base X/Y/yaw, lower4, left7, right7. Acceleration is already gain-scaled.
std_msgs/Header header
uint64 cycle
float64 dt
bool acceleration_valid
bool velocity_admitted
float64[21] reference_q
float64[21] reference_dq
float64[18] admitted_acceleration
float64[21] measured_q
float64[21] measured_dq
