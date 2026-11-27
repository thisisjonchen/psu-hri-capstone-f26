# Diagnostic comparison at the original published odometry timestamp.
# Velocities and increments are world-Z up in m/s. Heights are in m.
std_msgs/Header header
time fusion_stamp
float64 fusion_velocity
float64 projected_velocity
# From fusion_stamp to header.stamp, with gravity removed and bias reported separately.
float64 projection_imu_delta_velocity
float64 projection_accel_bias_delta_velocity
# Fresh ranges considered during projection, in application order.
time[] range_stamps
bool[] range_accepted
float64[] range_delta_velocities
# Bias-corrected IMU increment shared by both output smoothers since the previous output.
float64 output_imu_delta_velocity
float64 output_height_100ms
float64 output_velocity_100ms
float64 output_height_50ms
float64 output_velocity_50ms
