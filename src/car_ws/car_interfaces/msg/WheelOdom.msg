# Encoder-only dead reckoning of base_footprint (FLU), integrated on the MCU at 100 Hz.
# header.frame_id is the odometry frame; the pose starts at the origin on boot.
std_msgs/Header header

float32 x    # m
float32 y    # m
float32 yaw  # rad, [-pi, pi]

float32 vx   # m/s, body frame
float32 vy   # m/s, body frame
float32 wz   # rad/s
