# car_interfaces

Compact messages published at 100 Hz by the ESP32-S3 chassis firmware. They replace
`nav_msgs/Odometry`, which is too large for the 921600-baud serial link at that rate.
Topic usage, QoS, frames and the SLAM input are described in
[`docs/ros_interface.md`](../../../docs/ros_interface.md).

The same package is compiled into the firmware through `extra_ros_packages/car_interfaces`
(a symlink to this directory). **Any change here must be rebuilt on both sides**: rebuild the
micro-ROS library (see the main README) and `colcon build` this package on every host. If the two
sides disagree, messages fail to match or decode as garbage.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd src/car_ws
colcon build --packages-select car_interfaces
source install/setup.bash
```

## `WheelOdom` (topic `/wheel_odom`)

Encoder-only dead reckoning of `base_footprint`. Never corrected by IMU or SLAM.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `header.stamp` | time | – | Sample time (agent clock) |
| `header.frame_id` | string | – | `odom_frame` |
| `x`, `y` | float32 | m | Position in `odom_frame` (origin = boot pose) |
| `yaw` | float32 | rad | Heading, wrapped to [−π, π], CCW positive |
| `vx`, `vy` | float32 | m/s | Body-frame velocity (forward, left) from the last 10 ms |
| `wz` | float32 | rad/s | Yaw rate from wheel kinematics (wrong when wheels slip) |

## `EkfState` (topic `/ekf_state`)

IMU + wheel EKF state of `base_footprint`, plus heading-hold diagnostics.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `header.stamp` | time | – | Time of the IMU sample (agent clock) |
| `header.frame_id` | string | – | `odom_frame`; after the first accepted `/slam_pose` the values are in the SLAM frame |
| `x`, `y` | float32 | m | Position |
| `yaw` | float32 | rad | Heading, wrapped to [−π, π], CCW positive |
| `vx`, `vy` | float32 | m/s | Body-frame velocity |
| `wz` | float32 | rad/s | Gyro yaw rate minus estimated bias |
| `gyro_bias` | float32 | rad/s | Estimated gyro z bias |
| `accel_bias_x`, `accel_bias_y` | float32 | m/s² | Estimated body-frame accelerometer bias (also absorbs floor tilt) |
| `variance[8]` | float32[8] | SI² | Diagonal of the covariance in order x, y, yaw, vx, vy, gyro_bias, accel_bias_x, accel_bias_y |
| `stationary` | bool | – | Robot detected at rest (encoders still 0.2 s, no command, gyro < 0.03 rad/s); gyro bias is being refined |
| `heading_hold_active` | bool | – | Heading controller is correcting (non-zero `cmd_vel` and hold enabled) |
| `heading_ref` | float32 | rad | Reference heading (integrated `cmd_vel.angular.z`), valid while active |
| `wz_correction` | float32 | rad/s | Correction added to `cmd_vel.angular.z` (limited to ±0.8) |
| `slam_accepted` | uint32 | – | `/slam_pose` messages fused or used for a frame reset since boot |
| `slam_rejected` | uint32 | – | `/slam_pose` messages rejected by the outlier gate since boot |

Variances grow without bound for x, y while there is no SLAM input; that is expected (pure
dead reckoning has no absolute position reference).

## Examples

```bash
ros2 topic echo /ekf_state --field yaw
ros2 topic echo /wheel_odom --once
```

```python
from rclpy.qos import qos_profile_sensor_data   # publishers are best effort
from car_interfaces.msg import EkfState
node.create_subscription(EkfState, 'ekf_state', lambda m: print(m.x, m.y, m.yaw), qos_profile_sensor_data)
```

## `MotorState` (topic `/motor_state`, debug)

Wheel speed loop snapshot, published only while the `debug.motor_hz` parameter is non-zero.
Arrays are in motor order M1 front-left, M2 rear-left, M3 front-right, M4 rear-right.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `target` | float32[4] | m/s | Wheel target after the speed limit and reach scaling |
| `speed` | float32[4] | m/s | Measured over the last 10 ms PID period |
| `output` | float32[4] | PWM ticks | Feedforward + PID, ±200, before the driver's 200-tick dead zone |
| `feedforward` | float32[4] | PWM ticks | Feedforward part of `output` |
| `battery_voltage` | float32 | V | Low-pass filtered battery voltage |
| `speed_scale` | float32 | – | Common scale applied so every wheel stays within reach (1 = none) |
