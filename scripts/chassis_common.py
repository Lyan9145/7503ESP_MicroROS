"""Shared helpers for the chassis calibration scripts (ROS 2 Jazzy, rclpy).

Needs:
    source /opt/ros/jazzy/setup.bash
    source src/car_ws/install/setup.bash
    export ROS_DOMAIN_ID=20
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from std_msgs.msg import Bool

from car_interfaces.msg import EkfState, MotorState, WheelOdom

FIRMWARE_NODE = '/car_node'
WHEELS = ('m1 FL', 'm2 RL', 'm3 FR', 'm4 RR')


class Chassis(Node):
    """Records the firmware topics and talks to its parameter server."""

    def __init__(self, name='chassis_calib'):
        super().__init__(name)
        self.ekf = []
        self.wheel = []
        self.motor = []
        self.create_subscription(EkfState, 'ekf_state', self._on_ekf, qos_profile_sensor_data)
        self.create_subscription(WheelOdom, 'wheel_odom', self._on_wheel, qos_profile_sensor_data)
        self.create_subscription(MotorState, 'motor_state', self._on_motor,
                                 qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.hold_pub = self.create_publisher(Bool, 'heading_hold', 10)
        self.get_cli = self.create_client(GetParameters, FIRMWARE_NODE + '/get_parameters')
        self.set_cli = self.create_client(SetParameters, FIRMWARE_NODE + '/set_parameters')
        self.last_ekf = None
        self.last_ekf_time = 0.0

    def _on_ekf(self, m):
        self.last_ekf = m
        self.last_ekf_time = time.monotonic()
        self.ekf.append(m)

    def _on_wheel(self, m):
        self.wheel.append(m)

    def _on_motor(self, m):
        self.motor.append((time.monotonic(), m))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def clear(self):
        self.ekf.clear()
        self.wheel.clear()
        self.motor.clear()

    def wait_ready(self, timeout=8.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (self.cmd_pub.get_subscription_count() and self.hold_pub.get_subscription_count()
                    and self.set_cli.service_is_ready() and self.get_cli.service_is_ready()
                    and self.last_ekf is not None):
                return True
            self.spin_for(0.05)
        return False

    def _call(self, cli, req, timeout=5.0):
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        if not fut.done():
            raise RuntimeError(f'{cli.srv_name} timed out')
        return fut.result()

    def get_params(self, names):
        req = GetParameters.Request()
        req.names = list(names)
        res = self._call(self.get_cli, req)
        out = {}
        for n, v in zip(names, res.values):
            if v.type == ParameterType.PARAMETER_DOUBLE:
                out[n] = v.double_value
            elif v.type == ParameterType.PARAMETER_INTEGER:
                out[n] = v.integer_value
            elif v.type == ParameterType.PARAMETER_BOOL:
                out[n] = v.bool_value
            else:
                out[n] = None
        return out

    def set_params(self, values):
        """values: {name: float|int|bool}. Raises if the firmware rejects any of them."""
        req = SetParameters.Request()
        for name, value in values.items():
            pv = ParameterValue()
            if isinstance(value, bool):
                pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, value
            elif isinstance(value, int):
                pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, value
            else:
                pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
            req.parameters.append(Parameter(name=name, value=pv))
        res = self._call(self.set_cli, req)
        failed = [(n, r.reason) for n, r in zip(values, res.results) if not r.successful]
        if failed:
            raise RuntimeError(f'parameters rejected: {failed}')

    def send(self, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(t)

    def stop(self, settle=0.0):
        for _ in range(3):
            self.send()
            self.spin_for(0.05)
        if settle > 0:
            self.spin_for(settle)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def init():
    rclpy.init()


def shutdown(node, stop=True):
    try:
        if stop:
            node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()
