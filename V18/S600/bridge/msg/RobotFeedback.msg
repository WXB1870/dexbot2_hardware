# One RT cycle. Joints are empty when measurement is unavailable.
# The header carries the projected ROS time of the RT sample.
# Position is in rad. Missing entries in the rad/s velocity vector are NaN.
string runtime_mode "real"
sensor_msgs/JointState joints
uint64 rt_ns
uint64 session
uint64 writer
bool alive
bool ready
bool hand_reset
bool hand_pose
uint64 hand_held_mask
uint64 state
uint64 error
bool write_enable
uint64 arm_mode
uint64 arm_csp_mask
uint64 accepted
uint64 upstream_sample
uint64 upstream_stamp_ns
float64[] csp_reference
float64[] drive_csp_kp
uint64[3] right_hand
uint64 wkc
uint64 expected_wkc
