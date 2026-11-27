# Chassis calibration and runtime parameters

Target: 2 m straight runs forward and sideways ending within ±1 cm, using odometry only (no
lidar). Achieved on 2026-11-27, see the [calibration record](notes/2026-11-27-calibration.md);
the measured parameter set is in [`config/chassis_params.yaml`](../config/chassis_params.yaml)
(`ros2 param load /car_node config/chassis_params.yaml` restores it after a flash erase).

Before calibrating, check the mechanics: the wheel constant in `components/motor/motor.h` must
match the real wheel (63 mm; `scripts/count_wheel.py` checks counts per revolution by hand),
the wheels must be in the right positions (top rollers form an X seen from above), and no
wheel may rub (the in-air test shows a rubbing wheel as a doubled friction offset).

## Runtime parameters (`ros2 param`, stored in flash)

The firmware node `/car_node` runs a micro-ROS parameter server. Every accepted change takes
effect immediately and is written to NVS flash about 0.5 s later, once the robot is not being
driven. (A flash write pauses both CPU cores for a few ms, so it is held back during motion.)
Stored values are loaded at boot, before the motors start.

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=20
ros2 param list /car_node
ros2 param get /car_node kin.scale_x
ros2 param set /car_node kin.scale_x 1.0120     # doubles MUST have a decimal point
ros2 param dump /car_node > chassis.yaml        # backup
ros2 param load /car_node chassis.yaml          # restore (saved once after the burst)
ros2 param set /car_node params.reset true      # all defaults + erase the stored set
ros2 param get /car_node params.from_nvs        # true if stored values were loaded at boot
```

`ros2 param set /car_node kin.scale_x 1` fails with a type mismatch: `1` is an integer. Use
`1.0`. Out-of-range values are rejected (`Setting parameter failed`), and the old value stays.

| Parameter | Default | Range | Meaning |
| --- | --- | --- | --- |
| `motor.kp`, `motor.ki`, `motor.kd` | 1.0, 0.2, 0.2 | 0–20 | Wheel speed PID (incremental, error in encoder counts per 10 ms, output in PWM ticks) |
| `motor.ff_gain_m1..m4` | 0 | 0–2000 | Per-wheel feedforward gain, PWM ticks per m/s. 0 = off |
| `motor.ff_offset_m1..m4` | 0 | −100–150 | Per-wheel feedforward offset, PWM ticks (on top of the driver's fixed 200-tick dead zone) |
| `motor.max_speed` | 1.0 | 0.05–1.5 | Per-wheel speed limit, m/s. If any wheel would exceed it, all four are scaled by the same factor |
| `battery.v_nominal` | 0 | 0–13 | Voltage at which the feedforward was measured. Feedforward is scaled by `v_nominal / v_battery`. 0 = off |
| `kin.scale_x` | 1.0 | 0.8–1.2 | True / encoder forward distance |
| `kin.scale_y` | 1.0 | 0.6–1.2 | True / encoder sideways distance (mecanum rollers slip more sideways) |
| `kin.y_per_x` | 0 | ±0.1 | True leftward drift per encoder-metre forward |
| `kin.x_per_y` | 0 | ±0.1 | True forward drift per encoder-metre left |
| `kin.scale_yaw` | 1.0 | 0.5–1.5 | True / encoder yaw rate (wheel odometry heading and the fallback when there is no IMU) |
| `motion.accel_limit` | 0 | 0–10 | Acceleration limit on the linear `cmd_vel`, m/s². 0 = off |
| `heading.kp`, `heading.ki` | 3.0, 0.8 | 0–20 | Heading-hold PI gains |
| `imu.gyro_scale` | 1.0 | 0.9–1.1 | Gyro z scale factor (matters for turns, not for straight runs) |
| `debug.motor_hz` | 0 | 0–100 | Publish rate of `/motor_state`. 0 = off |

### How the kinematics calibration is applied

With `M = [[scale_x, x_per_y], [y_per_x, scale_y]]`:

- odometry: true body velocity = `M ×` encoder body velocity. This applies to `/wheel_odom`
  and to the wheel measurement inside the EKF, so `/ekf_state` uses it too;
- commands: encoder velocity command = `M⁻¹ × cmd_vel`. A pure forward `cmd_vel` therefore
  also commands a small sideways component that cancels the measured drift.

The two are consistent: with a correct `M`, `cmd_vel` produces the commanded true motion,
and odometry reports the true motion.

### Why a robot with speed-controlled wheels still drifts sideways

Each wheel has a closed speed loop on its encoder, so the motors turn at the commanded rate.
Differences between motors then only matter during transients. The steady drift comes from
things the encoders cannot see:

- **Effective rolling radius per wheel and roller slip.** If one diagonal pair (FL+RR or FR+RL)
  rolls slightly further per encoder count than the other, the forward motion picks up a
  sideways component. The firmware's heading hold uses the gyro, so it corrects yaw but not
  this lateral motion. `kin.y_per_x` and `kin.x_per_y` capture it.
- **Start/stop transients.** Wheels that accelerate at different rates produce a short yaw
  and slip burst. Per-wheel feedforward (in-air calibration) and `motion.accel_limit` reduce
  it.
- **Saturation at low battery.** Previously each wheel was clamped on its own, so a saturated
  wheel fell behind while the others kept going, and the robot veered. Now all wheels are
  scaled by a common factor, from `motor.max_speed` and, once feedforward is calibrated,
  from the speed each motor can reach at the present battery voltage.
  `/motor_state.speed_scale < 1` shows when this is active.

## Procedure

Start the agent and build `car_interfaces` as in [`ros_interface.md`](ros_interface.md).
Keep the robot still for 1 s after power-up.

### 1. Wheels, robot lifted (in-air)

```bash
python3 scripts/calib_wheels.py --yes-lifted            # report only, restores old values
python3 scripts/calib_wheels.py --yes-lifted --apply    # keep the fitted feedforward
```

This measures each motor's steady PWM over speed, fits `|pwm| = offset + gain·|v|` per wheel,
and compares step responses with the feedforward off and on: 90 % rise time per wheel, and the
distance each wheel covers in the first 0.5 s. The spread between wheels in the first 0.5 s is
what turns into heading and lateral error at the start of a run. It also sets
`battery.v_nominal` to the present voltage.

### 2. IMU

```bash
python3 scripts/calib_imu.py 60      # robot still; does not move it
```

Reports gyro noise and bias, the EKF's online bias estimate, heading drift at rest, and
mounting tilt. The firmware estimates the gyro bias at boot and re-estimates it every time the
robot stands still for 0.2 s. A residual bias error e (rad/s) gives about `e · T / 2 · 2 m` of
lateral error on a 2 m run lasting T seconds: 1e-4 rad/s over 10 s is 0.1 cm.

### 3. Ground runs

Tape a straight line on the floor along the robot's start heading and mark a reference point
on the robot. Then:

```bash
python3 scripts/calib_drive.py run x 2.0 --yes-move       # 2 m forward, cross axis free
python3 scripts/calib_drive.py truth <id> <dx_m> <dy_m>    # measured, start frame (y = left)
python3 scripts/calib_drive.py run y 2.0 --yes-move       # 2 m left
python3 scripts/calib_drive.py truth <id> <dx_m> <dy_m>
python3 scripts/calib_drive.py solve --apply
python3 scripts/calib_drive.py run x 2.0 --yes-move       # verify
python3 scripts/calib_drive.py list
```

`run` drives closed loop on `/ekf_state` to the target, with a trapezoidal profile
(`--vmax` default 0.2 m/s, `--accel` 0.25 m/s²). It records the encoder-only displacement (with
the active `M` removed, rotated by the gyro heading) in `~/chassis_calib_runs.json`. `solve`
fits `M` by least squares over all runs that have a measured truth, so repeat runs and
backward/rightward runs only improve it. Use `--hold-line` to also close the loop on the cross
axis, which is what a planner using `/ekf_state` would do.

### 4. Battery

Repeat a verification run at a lower battery voltage (e.g. 7.4 V). With the feedforward
calibrated, the battery compensation keeps the start transients the same. Check that
`/motor_state.speed_scale` stays 1 at the speeds the planner uses. If it drops below 1, the
motors cannot reach the commanded speed at that voltage: lower the planner's speed or
`motor.max_speed`.
