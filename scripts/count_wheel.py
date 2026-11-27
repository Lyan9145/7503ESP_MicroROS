#!/usr/bin/env python3
"""Measure encoder counts per wheel revolution by turning ONE wheel by hand (read-only).

Does not command the motors. The speed loop must be idle so the wheel turns freely:
power-cycle the robot first (after boot the motors stay off until the first cmd_vel).

    python3 scripts/count_wheel.py [seconds]      # default 60; turn one wheel N full turns

Turning a single wheel changes the encoder-only yaw in /wheel_odom by d / (4 * ROBOT_APB)
(d = that wheel's distance in firmware units), whichever wheel it is, so the unwrapped yaw
change gives d without needing per-wheel topics. The MCU integrates every 10 ms, so dropped
messages do not matter.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from car_interfaces.msg import WheelOdom

ROBOT_APB = 0.115              # m, components/car_motion/car_motion.h
WHEEL_CIRCLE_MM = 197.92       # components/motor/motor.h
ENCODER_COUNTS = 1040          # components/motor/motor.h
M_PER_COUNT = WHEEL_CIRCLE_MM / 1000.0 / ENCODER_COUNTS


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    node = Node('count_wheel')
    state = {'prev': None, 'turn': 0.0, 'x0': None, 'y0': None, 'last': None}

    def cb(m):
        if state['prev'] is not None:
            state['turn'] += math.remainder(m.yaw - state['prev'], 2 * math.pi)
        else:
            state['x0'], state['y0'] = m.x, m.y
        state['prev'] = m.yaw
        state['last'] = m

    node.create_subscription(WheelOdom, 'wheel_odom', cb, qos_profile_sensor_data)
    print(f'turn ONE wheel by hand a whole number of turns within {seconds:.0f} s '
          f'(firmware assumes {ENCODER_COUNTS} counts/rev)')
    end = time.monotonic() + seconds
    next_print = 0.0
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= next_print and state['last'] is not None:
                next_print = time.monotonic() + 2.0
                d = 4 * ROBOT_APB * abs(state['turn'])
                print(f'  wheel distance {d:.4f} m (firmware units) = {d / M_PER_COUNT:7.0f} counts '
                      f'= {d / M_PER_COUNT / ENCODER_COUNTS:.3f} assumed revs', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    d = 4 * ROBOT_APB * abs(state['turn'])
    counts = d / M_PER_COUNT
    print(f'final: {counts:.0f} counts. counts/rev = {counts:.0f} / <turns you made>')
    for n in (5, 10, 20):
        print(f'  if {n} turns: {counts / n:.0f} counts/rev')
    return 0


if __name__ == '__main__':
    sys.exit(main())
