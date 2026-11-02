#!/usr/bin/env python3
"""Hardware checks for the micro-ROS chassis firmware.

Needs ROS 2 Jazzy and the built car_interfaces package:
    source /opt/ros/jazzy/setup.bash
    source src/car_ws/install/setup.bash
    export ROS_DOMAIN_ID=20

Modes:
    rates [seconds]                  topic rates, gaps and stamp jitter
    imu [seconds]                    mean raw accel / gyro (IMU axis check)
    drive VX VY WZ SECONDS [on|off]  drive a cmd_vel step with heading hold on/off,
                                     then stop and report EKF vs wheel heading
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool

from car_interfaces.msg import EkfState, WheelOdom


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Recorder(Node):
    def __init__(self):
        super().__init__('chassis_test')
        self.data = {'imu_raw': [], 'wheel_odom': [], 'ekf_state': [], 'battery_state': []}
        for name, typ in (('imu_raw', Imu), ('wheel_odom', WheelOdom),
                          ('ekf_state', EkfState), ('battery_state', BatteryState)):
            self.create_subscription(typ, name, lambda m, n=name: self.data[n].append(
                (time.monotonic(), m)), qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.hold_pub = self.create_publisher(Bool, 'heading_hold', 10)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for_firmware(self, timeout=5.0):
        # Messages published before discovery completes are lost.
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.cmd_pub.get_subscription_count() and self.hold_pub.get_subscription_count():
                return True
            self.spin_for(0.05)
        return False

    def clear(self):
        for v in self.data.values():
            v.clear()


def report_rates(node, seconds):
    for name, samples in node.data.items():
        if len(samples) < 2:
            print(f'{name:14s} {len(samples)} msgs')
            continue
        stamps = [stamp_s(m) for _, m in samples]
        dts = [b - a for a, b in zip(stamps, stamps[1:])]
        mean_dt = sum(dts) / len(dts)
        gaps = sum(1 for d in dts if d > 1.5 * mean_dt)
        print(f'{name:14s} {len(samples) / seconds:7.2f} Hz recv, stamp dt mean '
              f'{mean_dt * 1e3:6.2f} ms min {min(dts) * 1e3:6.2f} max {max(dts) * 1e3:7.2f}, '
              f'gaps {gaps}')
    if node.data['battery_state']:
        print(f"battery voltage {node.data['battery_state'][-1][1].voltage:.2f} V")
    if node.data['ekf_state']:
        e = node.data['ekf_state'][-1][1]
        print(f'ekf: yaw {math.degrees(e.yaw):.2f} deg, gyro_bias {e.gyro_bias:.5f} rad/s, '
              f'stationary {e.stationary}, var {[f"{v:.2e}" for v in e.variance]}')


def report_imu(node):
    s = node.data['imu_raw']
    if not s:
        print('no imu_raw')
        return
    n = len(s)
    acc = [sum(getattr(m.linear_acceleration, a) for _, m in s) / n for a in 'xyz']
    gyr = [sum(getattr(m.angular_velocity, a) for _, m in s) / n for a in 'xyz']
    print(f'{n} samples  accel m/s^2 x {acc[0]:+.3f} y {acc[1]:+.3f} z {acc[2]:+.3f}')
    print(f'             gyro rad/s  x {gyr[0]:+.4f} y {gyr[1]:+.4f} z {gyr[2]:+.4f}')


def unwrap_delta(samples, field):
    total = 0.0
    prev = None
    for _, m in samples:
        v = getattr(m, field)
        if prev is not None:
            d = v - prev
            d = (d + math.pi) % (2 * math.pi) - math.pi
            total += d
        prev = v
    return total


def drive(node, vx, vy, wz, seconds, hold):
    if not node.wait_for_firmware():
        print('firmware cmd_vel / heading_hold subscriptions not discovered')
        return
    node.hold_pub.publish(Bool(data=hold))
    node.spin_for(0.5)
    node.clear()
    cmd = Twist()
    cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        node.cmd_pub.publish(cmd)
        node.spin_for(0.1)
    node.cmd_pub.publish(Twist())
    node.spin_for(1.0)
    node.cmd_pub.publish(Twist())
    node.spin_for(0.2)

    e = node.data['ekf_state']
    w = node.data['wheel_odom']
    if not e or not w:
        print('missing ekf_state / wheel_odom')
        return
    ekf_turn = math.degrees(unwrap_delta(e, 'yaw'))
    wheel_turn = math.degrees(unwrap_delta(w, 'yaw'))
    corr = [m.wz_correction for _, m in e if m.heading_hold_active]
    active = sum(1 for _, m in e if m.heading_hold_active)
    if hold != (active > 0):
        print(f'WARNING: heading hold requested {"on" if hold else "off"} but active in '
              f'{active} samples')
    print(f'heading hold {"on" if hold else "off"}: commanded turn '
          f'{math.degrees(wz * seconds):+.1f} deg')
    refs = [m.heading_ref for _, m in e if m.heading_hold_active]
    if refs:
        ref_turn = math.degrees(math.remainder(refs[-1] - e[0][1].yaw, 2 * math.pi))
        print(f'  firmware reference turn     {ref_turn:+.2f} deg')
    print(f'  EKF (gyro) heading change   {ekf_turn:+.2f} deg')
    print(f'  wheel-only heading change   {wheel_turn:+.2f} deg')
    print(f'  EKF distance {math.hypot(e[-1][1].x - e[0][1].x, e[-1][1].y - e[0][1].y):.3f} m, '
          f'wheel distance {math.hypot(w[-1][1].x - w[0][1].x, w[-1][1].y - w[0][1].y):.3f} m')
    if corr:
        print(f'  wz_correction mean {sum(corr) / len(corr):+.4f} rad/s, '
              f'max |.| {max(abs(c) for c in corr):.4f} rad/s')


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    rclpy.init()
    node = Recorder()
    mode = sys.argv[1]
    try:
        if mode == 'rates':
            seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
            node.spin_for(1.0)
            node.clear()
            node.spin_for(seconds)
            report_rates(node, seconds)
        elif mode == 'imu':
            seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
            node.spin_for(0.5)
            node.clear()
            node.spin_for(seconds)
            report_imu(node)
        elif mode == 'drive':
            vx, vy, wz, seconds = (float(a) for a in sys.argv[2:6])
            hold = len(sys.argv) < 7 or sys.argv[6] != 'off'
            node.spin_for(1.0)
            drive(node, vx, vy, wz, seconds, hold)
        else:
            print(__doc__)
            return 1
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
