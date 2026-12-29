# Seven arm_r_joint_1 through arm_r_joint_7 channels sampled in the same S600 PDO cycle.
std_msgs/Header header                    # S600 ROS time at bridge publication
uint64 session                            # main RT shared-memory session
uint64 rt_timestamp_ns                    # S600 CLOCK_MONOTONIC
uint64 rt_age_ns                          # sample age on S600 when published
uint64 cycle
uint64 accepted_sample
uint32 wkc
uint32 expected_wkc
uint8 valid_mask                          # bit i corresponds to array index i
uint16[7] statusword
int16[7] torque_raw                       # signed 0x6077, device units
float64[7] position_rad
float64[7] velocity_rad_s
# Position context from the same PDO cycle. Order follows RobotCommand for each group.
# Unavailable context (including held finger feedback) is NaN.
float64[7] left_arm_position_rad
float64[4] body_position_rad
float64[15] right_hand_position_rad
