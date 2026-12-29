# A full, atomic 48-position + 14-arm-gain command; no partial updates.
# header.stamp must be current and strictly increasing; use_sim_time is forbidden.
std_msgs/Header header
string[] name
float64[] position
uint8 ZERO_FORCE=0
uint8 SOFT_POSITION=1
uint8 DRIVE_CSP=2
uint8 arm_mode
# Always L1..L7,R1..R7, independent of the ordering in name/position.
# Mode 1: software gains in Nm/rad and Nm*s/rad.
# Mode 2 (opt-in RT candidate only): arm_kp is integer raw drive 0x60FB:01
# in [1,300], arm_kd must be all zero. Production RT rejects mode 2.
float64[14] arm_kp
float64[14] arm_kd
## Finite hand poses (left/right), only with RT --hand-position-poses.
## Start each session at zero; increase one ID per new immutable hand target.
## Repeat the same IDs during 50 Hz publishing. Never retry automatically.
uint64[2] hand_action
# Absolute ROS wall-clock cutoff in nanoseconds. Zero uses the header's 200 ms lifetime.
uint64 valid_until_ns
