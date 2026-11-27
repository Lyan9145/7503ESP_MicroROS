# Chassis ROS 2 interface (for the navigation team)

This page describes every topic the ESP32-S3 chassis firmware exposes over micro-ROS, what each
field means, and how to use them from a navigation / SLAM stack. Message field definitions are in
[`src/car_ws/car_interfaces/README.md`](../src/car_ws/car_interfaces/README.md).

## Quick start

```bash
# 1. micro-ROS agent (serial, 921600 baud). Stop it before flashing the board.
source /opt/ros/jazzy/setup.bash
source ~/HKU/workshop3_7503_ws/agent_ws/install/setup.bash
ROS_DOMAIN_ID=20 ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600

# 2. Build the custom messages once per machine (needed to decode wheel_odom / ekf_state)
source /opt/ros/jazzy/setup.bash
cd src/car_ws && colcon build --packages-select car_interfaces
source install/setup.bash

# 3. Check that data is flowing
export ROS_DOMAIN_ID=20
ros2 topic hz /ekf_state          # ~100 Hz
ros2 topic echo /ekf_state --once
```

Keep the robot still for about 1 s after power-up: the firmware calibrates the gyro bias and the
IMU tilt during that time.

- ROS 2 distro: Jazzy
- Domain ID: `20`
- Parameters: `/car_node` runs a ROS 2 parameter server (`ros2 param list /car_node`) for the
  chassis calibration; values persist in flash. See [`calibration.md`](calibration.md).
- Node: `/car_node`, no namespace (set `CONFIG_MICRO_ROS_NAMESPACE` in menuconfig to add one;
  frame ids are then prefixed with it too)

## Topic summary

| Dir | Topic | Type | Rate | QoS | Frame |
| --- | --- | --- | --- | --- | --- |
| out | `/imu_raw` | `sensor_msgs/msg/Imu` | 100 Hz | best effort | `imu_frame` |
| out | `/wheel_odom` | `car_interfaces/msg/WheelOdom` | 100 Hz | best effort | `odom_frame` |
| out | `/ekf_state` | `car_interfaces/msg/EkfState` | 100 Hz | best effort | `odom_frame` (see SLAM) |
| out | `/battery_state` | `sensor_msgs/msg/BatteryState` | 1 Hz | best effort | – |
| out | `/motor_state` | `car_interfaces/msg/MotorState` | `debug.motor_hz` (default off) | best effort | `base_footprint` |
| in | `/cmd_vel` | `geometry_msgs/msg/Twist` | any | reliable | `base_footprint` |
| in | `/slam_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | any (≤ 20 Hz suggested) | reliable | SLAM map frame |
| in | `/heading_hold` | `std_msgs/msg/Bool` | on change | reliable | – |
| in | `/servo_s1`, `/servo_s2` | `std_msgs/msg/Int32` | on change | reliable | – |

### QoS: read this before writing a subscriber

All published topics are **best effort**. A subscriber created with the default (reliable) QoS is
*incompatible* and silently receives nothing. Use the sensor-data profile:

```python
from rclpy.qos import qos_profile_sensor_data
node.create_subscription(EkfState, 'ekf_state', cb, qos_profile_sensor_data)
```

```cpp
node->create_subscription<car_interfaces::msg::EkfState>("ekf_state", rclcpp::SensorDataQoS(), cb);
```

`ros2 topic echo` / `hz` pick a compatible QoS automatically.

The firmware's subscriptions are **reliable**, so publishers to `cmd_vel`, `slam_pose` and
`heading_hold` must use reliable QoS (the ROS 2 default). A best-effort publisher will not match.

### Why custom messages

The board talks to the agent over a 921600-baud serial link (~90 KB/s). `nav_msgs/Odometry` is
~728 B because of its two 6×6 covariance matrices; `Imu` plus two `Odometry` at 100 Hz would need
about twice the link capacity. `WheelOdom` (~50 B) and `EkfState` (~110 B) keep the link at about
60 % load. If your stack needs `nav_msgs/Odometry` and TF, run the relay node shown below on the
host.

## Coordinate frames

All body quantities are for `base_footprint` in ROS FLU convention (x forward, y left, z up,
yaw counter-clockwise positive).

| Frame | Meaning |
| --- | --- |
| `odom_frame` | Odometry frame. Origin = robot pose at boot. |
| `base_footprint` | Robot centre on the ground (the kinematic centre of the mecanum chassis). |
| `imu_frame` | IMU sensor frame. Axes are aligned with `base_footprint`; origin at **x = −0.047 m** (behind the centre). |

The firmware publishes **no TF**. Publish the static IMU transform yourself:

```bash
ros2 run tf2_ros static_transform_publisher --x -0.047 --frame-id base_footprint --child-frame-id imu_frame
```

(z of the IMU above the ground has not been measured; add `--z` if your stack needs it.)

## Published topics in detail

### `/ekf_state` — fused estimate (use this for navigation)

The EKF runs on the MCU at 100 Hz and fuses:

- gyro z (heading),
- accelerometer x/y with lever-arm compensation for the −47 mm IMU offset,
- wheel-encoder body velocity,
- a zero-rate update whenever the robot is stationary (re-estimates the gyro bias online),
- optional SLAM poses from `/slam_pose`.

Heading comes from the gyro, so it stays correct when wheels slip (on the floor, pushing against
an obstacle produced −56° of fake encoder rotation while the EKF heading stayed within 0.5°).
Long-run heading drift without SLAM has not been measured yet; it is bounded by the residual gyro
bias error times the driving time (the bias is re-estimated every time the robot stands still).
Position drift is dominated by wheel slip.

Use `variance[]` (diagonal of the state covariance) for downstream weighting. `stationary == true`
means the firmware currently considers the robot at rest.

### `/wheel_odom` — encoder-only dead reckoning

Independent integration of the four wheel encoders through the mecanum kinematics, with the
kinematics calibration (`kin.*` parameters) applied. Never corrected by the IMU or SLAM, so it is continuous and smooth but drifts in heading (≈4–5° per metre of
straight driving on our floor, much more when wheels slip). Use it as the odometry input to a SLAM
package that does its own scan matching, or for comparison.

### `/imu_raw` — raw IMU

ICM-42670-P sampled at 100 Hz: ±4 g, ±500 dps, 34 Hz on-chip low-pass. Values are raw (no bias
removed, no tilt correction), in `imu_frame`, units m/s² and rad/s. Orientation is not estimated
(`orientation_covariance[0] = -1`); covariances are zero (unknown). Not published when the IMU
failed to initialise.

### `/battery_state` — 1 Hz

Only `voltage` (V, battery terminals, low-pass filtered with a 0.5 s time constant) is valid; other numeric fields are NaN. The test pack read
about 8.0 V.

### Timestamps

`header.stamp` is the time the IMU sample was taken, converted to the agent's clock. The firmware
syncs with the agent at start-up and then every 10 s, but only slews the offset by at most 5 ms per
sync so stamps are always monotonic (the WSL2 host clock jitters by ~1 %). Expect stamp spacing of
10 ms ± 5 ms around a resync.

## Subscribed topics in detail

### `/cmd_vel`

`linear.x` (m/s forward), `linear.y` (m/s left, mecanum strafe), `angular.z` (rad/s CCW). Other
fields are ignored. Wheel speeds are limited to `motor.max_speed` (default 1.0 m/s) and to what
the motors can reach at the present battery voltage; when a wheel would exceed the limit, all
four are scaled down together so the direction of motion is kept. The command passes through
the kinematics calibration (`kin.*`), so after calibration a pure `linear.x` drives straight
instead of drifting sideways. `motion.accel_limit` (default off) ramps the linear command.

**There is no command timeout**: the robot keeps executing the last command until it receives a
new one. Your controller must send an explicit zero Twist to stop, and should do so on shutdown.

With heading hold on (default), the firmware integrates `angular.z` into a reference heading and
adds a PI correction (≤ 0.8 rad/s) from the EKF heading, so a `cmd_vel` with `angular.z = 0`
drives straight instead of veering. Measured on the floor: 1 m straight run drift fell from
−4.5° / +4.4° to +0.6° / −1.2°. The correction is released as soon as the command is all zeros.
Known limitation: after a fast spin the wheels coast for 0.1–0.15 s, so a 1 rad/s turn ends
5–6° past the integrated command. Close the loop on the final heading in your planner if you need
precise turns.

### `/heading_hold`

`std_msgs/Bool`. `false` disables the heading correction (raw `cmd_vel` passthrough), `true`
re-enables it. Default after boot: enabled. Disable it if your local planner already closes a
heading loop on `/ekf_state` and the two controllers fight.

### `/slam_pose` — optional absolute pose input

Send the robot pose from lidar SLAM / localisation (e.g. slam_toolbox `/pose`, AMCL `/amcl_pose`;
remap to `/slam_pose`).

- `header.stamp`: time of the scan the pose belongs to. Up to **1.28 s** of latency is compensated
  (the firmware keeps a pose history and propagates the measurement to the current time). A zero
  stamp is treated as "now".
- `pose.pose.position.x/y` and the yaw of `pose.pose.orientation` are used; z, roll and pitch are
  ignored.
- `pose.covariance[0]`, `[7]`, `[35]` (x, y, yaw variance) set the weight. They are floored at
  (0.02 m)² and (0.01 rad)². Sending zeros is fine but then the floor applies.
- `header.frame_id` is not checked; all poses must be in one consistent frame.

Behaviour:

1. **First pose**: the EKF pose is reset to it. From then on `/ekf_state` is expressed in the SLAM
   frame (`header.frame_id` still says `odom_frame`). The heading-hold reference is shifted by the
   same amount, so the robot does **not** turn to chase the jump.
2. **Later poses**: fused if the Mahalanobis distance passes a χ² gate (3 DOF, 99.9 %);
   `slam_accepted` increments. Outliers increment `slam_rejected`.
3. **5 consecutive rejections**: treated as relocalisation, the frame is reset again as in step 1.

Verified on the robot: first fix (1, 2, 30°) reset the frame; a consistent (1.03, 1.98, 31°) was
fused to (1.015, 1.990, 30.5°); a 3 m outlier was rejected.

**Avoid feedback loops**: if `/ekf_state` (after SLAM fusion) is also fed back into SLAM as its
odometry input, SLAM corrections loop back into themselves. Give SLAM `/wheel_odom` (or the
EKF without `/slam_pose`), not a SLAM-corrected `/ekf_state`.

## Relay to `nav_msgs/Odometry` + TF

Nav2, slam_toolbox, robot_localization etc. expect `nav_msgs/Odometry` and an `odom → base_footprint`
transform. A minimal host-side relay:

```python
#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from car_interfaces.msg import EkfState


class EkfRelay(Node):
    def __init__(self):
        super().__init__('ekf_relay')
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(EkfState, 'ekf_state', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        qz, qw = math.sin(m.yaw / 2), math.cos(m.yaw / 2)
        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = float(m.x), float(m.y)
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        v = m.variance  # x y yaw vx vy bg bax bay
        o.pose.covariance[0], o.pose.covariance[7], o.pose.covariance[35] = v[0], v[1], v[2]
        o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e6  # z, roll, pitch unknown
        o.twist.twist.linear.x, o.twist.twist.linear.y = float(m.vx), float(m.vy)
        o.twist.twist.angular.z = float(m.wz)
        o.twist.covariance[0], o.twist.covariance[7] = v[3], v[4]
        o.twist.covariance[35] = 1e-4
        self.pub.publish(o)

        t = TransformStamped()
        t.header = o.header
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y = float(m.x), float(m.y)
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(EkfRelay())


if __name__ == '__main__':
    main()
```

The same pattern works for `/wheel_odom` (no `variance` field; use fixed covariances). Publish TF
from only one of them.

## Bandwidth budget

If you add topics to the firmware, keep the serial link below ~80 % of 92 KB/s. Current load:

| Topic | Approx. bytes/msg incl. framing | Rate | KB/s |
| --- | --- | --- | --- |
| `imu_raw` | 350 | 100 Hz | 35 |
| `ekf_state` | 140 | 100 Hz | 14 |
| `wheel_odom` | 80 | 100 Hz | 8 |
| `battery_state` | 130 | 1 Hz | 0.1 |
| `motor_state` (debug only) | 120 | `debug.motor_hz`, ≤ 100 Hz | ≤ 12 |

Incoming topics (`cmd_vel`, `slam_pose`) use the other direction of the full-duplex link.

## Testing tools

```bash
python3 scripts/chassis_test.py rates 10              # rates, gaps, stamp jitter, battery, EKF snapshot
python3 scripts/chassis_test.py imu 2                 # mean raw IMU while still
python3 scripts/chassis_test.py drive 0.25 0 0 4 on   # drive VX VY WZ SECONDS [on|off], report heading change
```

`drive` moves the robot: keep the path clear and supervise it. Measured results are in
[`docs/notes/2026-11-02-ekf-heading-hold.md`](notes/2026-11-02-ekf-heading-hold.md).
