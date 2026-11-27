# Chassis calibration record (2026-11-27)

Goal: 2 m runs forward and sideways ending within ±1 cm on odometry alone (lidar unavailable).
Battery 8.0–8.2 V throughout. Procedure and parameter reference: [`../calibration.md`](../calibration.md).
Final parameter set: [`config/chassis_params.yaml`](../../config/chassis_params.yaml).
Raw runs incl. 20 Hz traces: `~/chassis_calib_runs.json` on the laptop.

## Findings

1. **Wrong wheel constant (biggest error).** `MOTOR_WHEEL_CIRCLE` was 150.8 mm (48 mm wheel);
   the wheels are 63 mm. A commanded 2 m forward run went 2.64 m; every distance and speed
   reported or followed by the chassis was 31 % short (0.2 m/s commanded = 0.26 m/s real).
   Encoder counts per wheel revolution checked by hand-turning one wheel 10 turns:
   10 629 counts, i.e. the assumed 1040 (2 % = hand-count error). Fixed to 197.92 mm
   (π × 63). **Anything the navigation team measured before this fix is 31 % off.**
2. **Wheels mounted in the wrong positions.** With the firmware's kinematics the top
   rollers must form an X seen from above (FL/RR parallel to the FL–RR diagonal). Mixed
   positions do not affect forward driving or turning but make the wheels fight when
   strafing: a 2 m right command went left, FL stalled at full PWM. Remounted.
3. **Rubbing.** In-air tests found a screw scratching a wheel (M2, later M1 after a refit):
   friction offset doubled and low-speed tracking failed. Fixed mechanically.
4. **IMU is fine.** At rest: gyro z noise 0.7 mrad/s, EKF bias estimate within 3e-5 rad/s
   of the raw mean, bias wander 9e-5 rad/s per minute, heading drift 0.000° / 60 s, tilt
   0.78° (levelled at boot). Bias error contributes ~0.1 cm on a 2 m run.
5. **Mecanum slip.** After the wheel fix: forward odometry within 0.3 %; sideways the robot
   travels 2.8 % further than the encoders say and creeps forward ~1.3–2 cm per 2 m
   strafed right. The creep varies ±0.7 cm run to run, which bounds the open-loop accuracy.

## Wheel feedforward (in air, 8.13 V, after the rubbing fix)

Steady PWM vs wheel speed fitted per motor; values below are in the corrected (63 mm) units.

| Motor | gain PWM/(m/s) | offset PWM |
| --- | --- | --- |
| M1 FL | 107.5 | 7.1 |
| M2 RL | 108.6 | 8.4 |
| M3 FR | 112.1 | 9.0 |
| M4 RR | 112.2 | 7.1 |

Gain spread 4.3 %. Step 0 → 0.3 m/s (in air): 90 % rise 209–243 ms → 45–56 ms, rise spread
34 → 11 ms. A PID gain sweep with feedforward showed no set clearly better than the existing
kp 1.0 / ki 0.2 / kd 0.2 (differences within run-to-run noise; overshoot figures are
quantised at one encoder count per 10 ms), so those were kept.

## Kinematics calibration

Solved from runs 9 (2 m right: truth 2.06 m right, +4 cm forward), 10 (2 m forward: truth
2.000 m, 0 sideways) and 11 (2 m right with a first calibration: 2.000 m, −2 cm):

| Parameter | Value |
| --- | --- |
| `kin.scale_x` | 0.99722 |
| `kin.scale_y` | 1.02758 |
| `kin.x_per_y` | −0.01612 |
| `kin.y_per_x` | 0.00145 |

Fit residuals ±0.7 cm (forward creep while strafing), 0.0 cm forward.

## Verification (2 m, closed loop on /ekf_state, cross axis not controlled), tape measured

| Run | Direction, speed | Before calibration | After |
| --- | --- | --- | --- |
| 12 | forward, 0.2 m/s | 2.64 m (wheel constant), then +1 cm | 2.00 m, no sideways drift |
| 13 | forward, 0.4 m/s | – | +1 cm |
| 14 | right, 0.4 m/s | +6 cm, +4 cm forward creep | −1 cm, forward/back within tolerance |
| 15 | left, 0.4 m/s back to start | – | at the start point |

All within ±1 cm at 0.2 and 0.4 m/s.

## Not yet done

- Battery: verify at a low battery (≈ 7.4 V). The feedforward is scaled by
  `battery.v_nominal / v_battery` and wheels are scaled together when one would saturate
  (`/motor_state.speed_scale`); at 0.4 m/s the wheels used < 45 % of the PWM range.
- Turns: `imu.gyro_scale` and `kin.scale_yaw` are uncalibrated (1.0); straight runs do not
  depend on them.
- The calibration is specific to this floor; re-run `calib_drive.py` on the competition floor.
