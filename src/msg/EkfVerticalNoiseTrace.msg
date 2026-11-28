# Both projections start from the same delayed EKF state. Height uses 100 ms and climb rate uses 50 ms.
# Heights are in m. Velocities and increments are world-Z up in m/s.
std_msgs/Header header
time fusion_stamp
# Acceleration process-noise standard deviations in m/s^2/sqrt(Hz).
float64 active_vertical_accel_noise_stddev
float64 shadow_vertical_accel_noise_stddev
float64 active_projected_velocity
float64 shadow_projected_velocity
float64 active_output_height
float64 active_output_velocity
float64 shadow_output_height
float64 shadow_output_velocity
time[] range_stamps
bool[] active_range_accepted
bool[] shadow_range_accepted
float64[] active_range_delta_velocities
float64[] shadow_range_delta_velocities
# Wall time spent computing the 0.60 projection and smoother.
float64 shadow_compute_s
