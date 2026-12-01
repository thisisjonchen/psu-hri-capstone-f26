# Integrated Betaflight gyro inputs and feedback in FC roll, pitch, yaw order.
# Header and sequence match IntegratedImu, which contains the pre-filter rotation.
std_msgs/Header header
uint32 sequence
float32 attitude_interval_s
float32 block_interval_s
float32[3] gyro_delta_rad
float32[3] accel_feedback_delta_rad
float32[3] total_feedback_delta_rad
float32[3] selected_delta_rad
float32[3] mean_delta_rad
