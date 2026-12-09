"""imu/data 를 imu/data_gated 로 넘기되, 바퀴(odom)가 서 있는 동안은 회전 속도를 0 으로 바꿔 보낸다.

EKF(tetra_bringup/params/ekf_{m,h,mh,s,sm}.yaml)는 imu/data_gated 를 받아 서 있는 동안 방향이 흐르지 않는다.
바퀴는 서 있는데 몸체가 크게 돌면(밀어 돌림·들어 옮김·바퀴 헛돎) IMU 를 그대로 보내고 감지 전 회전도 따라잡게 한다.
바퀴 오도메트리가 끊기면 IMU 를 그대로 보낸다. 판단과 근거는 gate.py.
0 으로 바꿔 보내는 상태가 바뀔 때마다 ~/imu_blocked (Bool, transient_local) 로 알린다.
"""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

from .gate import GateConfig, GateMode, StandstillGate


class ImuStandstillGateNode(Node):
    def __init__(self) -> None:
        super().__init__('imu_standstill_gate')
        defaults = GateConfig()
        config = GateConfig(
            standstill_velocity=float(self.declare_parameter('standstill_velocity', defaults.standstill_velocity).value),
            settle_time=float(self.declare_parameter('settle_time', defaults.settle_time).value),
            odom_timeout=float(self.declare_parameter('odom_timeout', defaults.odom_timeout).value),
            rotation_rate_threshold=float(
                self.declare_parameter('rotation_rate_threshold', defaults.rotation_rate_threshold).value),
            rotation_angle_threshold=float(
                self.declare_parameter('rotation_angle_threshold', defaults.rotation_angle_threshold).value),
        )
        self._gate = StandstillGate(config)
        self._blocked = False
        self._imu_publisher = self.create_publisher(Imu, 'imu/data_gated', qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._blocked_publisher = self.create_publisher(Bool, '~/imu_blocked', latched)
        self._blocked_publisher.publish(Bool(data=False))
        self.create_subscription(Odometry, 'odom', self._on_odometry, 30)
        self.create_subscription(Imu, 'imu/data', self._on_imu, qos_profile_sensor_data)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odometry(self, odometry: Odometry) -> None:
        twist = odometry.twist.twist
        self._gate.on_odometry(self._now(), twist.linear.x, twist.angular.z)

    def _on_imu(self, imu_message: Imu) -> None:
        previous_mode = self._gate.mode
        imu_message.angular_velocity.z = self._gate.filter_rate(self._now(), imu_message.angular_velocity.z)
        self._imu_publisher.publish(imu_message)
        mode = self._gate.mode
        if mode is GateMode.OVERRIDE and previous_mode is not GateMode.OVERRIDE:
            self.get_logger().info(
                f'wheels stopped but body is turning: passing IMU through '
                f'(catching up {math.degrees(self._gate.last_override_angle):.1f} deg)')
        blocked = mode is GateMode.HOLD
        if blocked != self._blocked:
            self._blocked = blocked
            self._blocked_publisher.publish(Bool(data=blocked))


def main() -> None:
    rclpy.init()
    node = ImuStandstillGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
