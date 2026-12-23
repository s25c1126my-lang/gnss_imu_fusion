# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""GNSS and IMU sensor fusion node."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix


class FusionNode(Node):
    """Receive GNSS and IMU sensor data."""

    def __init__(self):
        """Initialize the fusion node."""
        super().__init__('fusion_node')

        # 初期位置
        self.origin_lat = None
        self.origin_lon = None

        # GNSSサブスクライバー
        self.gnss_sub = self.create_subscription(
            NavSatFix,
            '/fix',
            self.gnss_callback,
            qos_profile_sensor_data
        )

        # IMUサブスクライバー
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu_callback,
            qos_profile_sensor_data
        )

    def gnss_callback(self, msg):
        """Convert GNSS coordinates to local XY coordinates."""

        # 測位状態の確認
        if msg.status.status < 0:
            self.get_logger().warning('Invalid GNSS fix')
            return

        # 緯度・経度の範囲確認
        if not (-90 <= msg.latitude <= 90 and
                -180 <= msg.longitude <= 180):
            self.get_logger().warning('Invalid coordinates')
            return

        # ラジアンへの変換
        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)

        # 最初の測位地点を原点に設定
        if self.origin_lat is None:
            self.origin_lat = lat
            self.origin_lon = lon

        # 地球の近似半径（m）
        earth_radius = 6371000.0

        # 経度差の計算
        delta_lon = lon - self.origin_lon
        delta_lon = math.remainder(delta_lon, 2 * math.pi)

        # ローカル座標への変換
        x = earth_radius * math.cos(self.origin_lat) * delta_lon
        y = earth_radius * (lat - self.origin_lat)

        # GNSS座標の表示
        self.get_logger().info(
            f'Local position: x={x:.3f} m, y={y:.3f} m'
        )

    def imu_callback(self, msg):
        """Receive and display IMU acceleration."""

        # 各方向の加速度を取得
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z

        # IMU加速度の表示
        self.get_logger().info(
            f'IMU: ax={ax:.3f}, ay={ay:.3f}, az={az:.3f} m/s^2'
        )


def main(args=None):
    """Start the ROS 2 node."""
    rclpy.init(args=args)
    node = FusionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
