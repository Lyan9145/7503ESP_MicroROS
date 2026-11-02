# IMU + wheel EKF state of base_footprint (FLU), 100 Hz.
# The frame starts at the boot pose; after the first accepted SLAM pose it is the SLAM frame.
std_msgs/Header header

float32 x    # m
float32 y    # m
float32 yaw  # rad, [-pi, pi]
float32 vx   # m/s, body frame
float32 vy   # m/s, body frame
float32 wz   # rad/s, gyro minus estimated bias

float32 gyro_bias     # rad/s
float32 accel_bias_x  # m/s^2, body frame
float32 accel_bias_y  # m/s^2, body frame

# Diagonal of the state covariance:
# x, y, yaw, vx, vy, gyro_bias, accel_bias_x, accel_bias_y
float32[8] variance

bool stationary           # standstill detected; gyro bias is being re-estimated

# Heading-hold controller
bool heading_hold_active
float32 heading_ref       # rad, integrated cmd_vel angular.z
float32 wz_correction     # rad/s added to cmd_vel angular.z

uint32 slam_accepted
uint32 slam_rejected
