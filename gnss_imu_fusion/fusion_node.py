# Copyright 2026 Takumi Yokoyama
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Takumi Yokoyama nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""Two-dimensional GNSS and IMU position estimation."""

import math

from geometry_msgs.msg import PointStamped
from gnss_imu_fusion.kalman import KalmanAxis
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix


class FusionNode(Node):
    """Estimate local position using GNSS and IMU."""

    def __init__(self):
        """Initialize the fusion node."""
        super().__init__('fusion_node')

        # GNSS初期位置
        self.origin_lat = None
        self.origin_lon = None

        # X方向・Y方向のカルマンフィルタ
        self.filter_x = KalmanAxis()
        self.filter_y = KalmanAxis()

        # 測定時刻と前回の加速度
        self.last_time = None
        self.last_ax = 0.0
        self.last_ay = 0.0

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

        # 推定位置のパブリッシャー
        self.position_pub = self.create_publisher(
            PointStamped,
            '/estimated_position',
            10
        )

    def advance(self, current_time):
        """Predict the state to the current measurement time."""
        dt = (current_time - self.last_time) / 1e9

        # 測定時刻の逆転を検出
        if dt < 0.0:
            self.get_logger().warning('Out-of-order measurement')
            return False

        # 測定間隔の異常を検出
        if dt > 2.0:
            self.get_logger().warning(
                'Measurement gap too large. Waiting for GNSS.'
            )
            self.last_time = None
            return False

        # 前回の加速度による位置と速度の予測
        if dt > 0.0:
            self.filter_x.predict(self.last_ax, dt)
            self.filter_y.predict(self.last_ay, dt)

        self.last_time = current_time
        return True

    def gnss_callback(self, msg):
        """Correct the estimated position using GNSS."""
        # GNSS測位状態の確認
        if msg.status.status < 0:
            self.get_logger().warning('Invalid GNSS fix')
            return

        # 緯度・経度の範囲確認
        if not (-90 <= msg.latitude <= 90 and
                -180 <= msg.longitude <= 180):
            self.get_logger().warning('Invalid coordinates')
            return

        # 測定時刻をナノ秒単位で取得
        current_time = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

        if current_time <= 0:
            self.get_logger().warning('Invalid GNSS timestamp')
            return

        # ラジアンへの変換
        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)

        # 初期測位地点を原点に設定
        if self.origin_lat is None:
            self.origin_lat = lat
            self.origin_lon = lon

        # 地球の近似半径
        earth_radius = 6371000.0

        # 経度差の正規化
        delta_lon = math.remainder(
            lon - self.origin_lon,
            2 * math.pi
        )

        # ローカル座標変換
        x = earth_radius * math.cos(self.origin_lat) * delta_lon
        y = earth_radius * (lat - self.origin_lat)

        # 測定時刻まで予測
        if self.last_time is not None:
            if not self.advance(current_time):
                if self.last_time is not None:
                    return

        # 初回測位または再初期化
        if self.last_time is None:
            self.filter_x = KalmanAxis()
            self.filter_y = KalmanAxis()

            self.filter_x.position = x
            self.filter_y.position = y

            self.last_ax = 0.0
            self.last_ay = 0.0
            self.last_time = current_time

        else:
            # GNSS観測値による補正
            self.filter_x.update(x)
            self.filter_y.update(y)

        self.get_logger().info(
            f'GNSS position: x={x:.3f}, y={y:.3f}'
        )

        self.publish_position(msg.header.stamp)

    def imu_callback(self, msg):
        """Predict the position using local-frame acceleration."""
        # GNSSの初期測位を待つ
        if self.last_time is None:
            return

        # ローカル座標系の加速度のみ受け付ける
        if msg.header.frame_id != 'gnss_local':
            self.get_logger().warning('Invalid IMU reference frame')
            return

        # 加速度データの有無を確認
        if msg.linear_acceleration_covariance[0] == -1.0:
            return

        # 加速度の取得
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y

        # NaN・無限大の除外
        if not (math.isfinite(ax) and math.isfinite(ay)):
            self.get_logger().warning('Invalid IMU acceleration')
            return

        # 測定時刻の取得
        current_time = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

        if current_time <= 0:
            self.get_logger().warning('Invalid IMU timestamp')
            return

        # 位置と速度の予測
        if not self.advance(current_time):
            return

        # 次回の予測に使用する加速度
        self.last_ax = ax
        self.last_ay = ay

        self.publish_position(msg.header.stamp)

    def publish_position(self, stamp):
        """Publish the estimated two-dimensional position."""
        msg = PointStamped()

        msg.header.stamp = stamp
        msg.header.frame_id = 'gnss_local'

        msg.point.x = self.filter_x.position
        msg.point.y = self.filter_y.position
        msg.point.z = 0.0

        self.position_pub.publish(msg)

        self.get_logger().info(
            f'Estimated position: '
            f'x={msg.point.x:.3f} m, '
            f'y={msg.point.y:.3f} m'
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
