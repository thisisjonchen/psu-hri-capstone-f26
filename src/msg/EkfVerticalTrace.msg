# Heights and velocities are room-frame Z (up), in m and m/s; biases are m/s^2.
# Header stamp matches the published odometry. Fusion stamp is the delayed state.
std_msgs/Header header
time fusion_stamp

# Last range correction in the delayed filter. Sequence zero indicates no correction yet.
time range_stamp
# Deduplicate cached updates by sequence; gaps identify updates missed between snapshots.
uint64 range_sequence
bool range_accepted
bool range_ground_reset
# Innovation is measured minus predicted slant range; NaN for invalid geometry.
float64 range_innovation
float64 range_height_before
float64 range_height_after
float64 range_velocity_before
float64 range_velocity_after
float64 range_bias_up_before
float64 range_bias_up_after
float64 fusion_height
float64 fusion_velocity
float64 accel_bias_up
float64 projected_height
float64 projected_velocity
# Published height uses 100 ms smoothing and climb rate uses 50 ms.
float64 output_height
float64 output_velocity

# Contributions from the delayed state to the active IMU-time projection.
float64 projection_imu_delta_velocity
float64 projection_accel_bias_delta_velocity
time[] projection_range_stamps
bool[] projection_range_accepted
float64[] projection_range_delta_velocities
# IMU increment shared by both output smoothers since the preceding output.
float64 output_imu_delta_velocity
float64 output_height_50ms
float64 output_velocity_100ms

# Vertical acceleration process-noise standard deviations in m/s^2/sqrt(Hz).
float64 active_vertical_accel_noise_stddev
# Shadow fields are valid only when a noise comparison is available.
bool shadow_available
float64 shadow_vertical_accel_noise_stddev
float64 shadow_projected_velocity
float64 shadow_output_height
float64 shadow_output_velocity
# Same timestamps and order as projection_range_stamps.
bool[] shadow_range_accepted
float64[] shadow_range_delta_velocities
# Compute time of the higher-noise projection, whichever projection is active.
float64 high_noise_compute_s
