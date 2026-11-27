#!/usr/bin/env python3
"""IMU bias / mounting check with the robot standing still (does not move the robot).

    python3 scripts/calib_imu.py [seconds]      # default 60

Reports
 - raw gyro mean and noise per axis, and the EKF's online gyro-z bias estimate vs the raw mean
 - EKF heading drift while standing still (should be ~0: zero-rate updates hold the bias)
 - how far the bias wandered during the window (sets how often the robot should stand still)
 - accelerometer tilt (the firmware levels roll/pitch at boot) and the lateral-error budget
   that a residual bias would cause on a 2 m run
"""
import math
import statistics
import sys

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

import chassis_common as cc


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    cc.init()
    node = cc.Chassis('calib_imu')
    imu = []
    node.create_subscription(Imu, 'imu_raw', imu.append, qos_profile_sensor_data)
    try:
        node.spin_for(1.0)
        node.clear()
        imu.clear()
        print(f'recording {seconds:.0f} s, keep the robot still...')
        node.spin_for(seconds)
        if len(imu) < 100 or len(node.ekf) < 100:
            print('not enough data (imu_raw / ekf_state)')
            return 1
        stationary = sum(m.stationary for m in node.ekf) / len(node.ekf)
        g = {a: [getattr(m.angular_velocity, a) for m in imu] for a in 'xyz'}
        acc = {a: statistics.fmean(getattr(m.linear_acceleration, a) for m in imu) for a in 'xyz'}
        print(f'{len(imu)} IMU samples, stationary flag {stationary * 100:.0f} % of the time')
        for a in 'xyz':
            print(f'  gyro {a}: mean {statistics.fmean(g[a]):+.5f} rad/s  '
                  f'std {statistics.pstdev(g[a]):.5f} rad/s')
        # bias wander: mean of first vs last 10 s of raw gyro z
        n10 = min(len(imu) // 3, 1000)
        wander = statistics.fmean(g['z'][-n10:]) - statistics.fmean(g['z'][:n10])
        bg = [m.gyro_bias for m in node.ekf]
        raw_mean = statistics.fmean(g['z'])
        print(f'  EKF gyro bias {bg[-1]:+.5f} rad/s (raw z mean {raw_mean:+.5f}, '
              f'diff {abs(bg[-1] - raw_mean):.1e}), bias change over window {wander:+.1e} rad/s')
        yaw_drift = math.degrees(cc.wrap(node.ekf[-1].yaw - node.ekf[0].yaw))
        print(f'  EKF heading drift {yaw_drift:+.3f} deg in {seconds:.0f} s')
        tilt = math.degrees(math.acos(acc['z'] / math.sqrt(sum(v * v for v in acc.values()))))
        print(f'  accel ({acc["x"]:+.3f}, {acc["y"]:+.3f}, {acc["z"]:+.3f}) m/s^2, '
              f'tilt {tilt:.2f} deg (levelled by the firmware at boot)')
        # Lateral error on a 2 m run at 0.2 m/s (10 s) from a constant bias error e:
        # heading error grows linearly to e*T, mean e*T/2, lateral ~ 2 m * e*T/2.
        for e in (1e-4, 5e-4, 1e-3):
            print(f'  residual bias {e:.0e} rad/s -> ~{2.0 * e * 10 / 2 * 100:.2f} cm lateral '
                  f'on a 2 m / 10 s run')
    finally:
        cc.shutdown(node, stop=False)
    return 0


if __name__ == '__main__':
    sys.exit(main())
