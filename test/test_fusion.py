# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""Integration test for ROS 2 sensor fusion."""

import time

from geometry_msgs.msg import PointStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix

from gnss_imu_fusion.fusion_node import FusionNode


def wait_for(executor, condition, timeout=10.0):
    """Wait until a condition is satisfied."""
    deadline = time.monotonic() + timeout

    while not condition():
        if time.monotonic() >= deadline:
            pytest.fail('ROS 2 communication timed out')

        executor.spin_once(timeout_sec=0.1)


def test_sensor_fusion():
    """Check GNSS and IMU communication and estimation."""

    rclpy.init()

    fusion = FusionNode()
    tester = Node('fusion_test')

    executor = SingleThreadedExecutor()
    executor.add_node(fusion)
    executor.add_node(tester)

    received = []

    try:
        gnss_pub = tester.create_publisher(
            NavSatFix,
            '/fix',
            10
        )

        imu_pub = tester.create_publisher(
            Imu,
            '/imu/data',
            10
        )

        subscription = tester.create_subscription(
            PointStamped,
            '/estimated_position',
            received.append,
            10
        )

        # ROS 2通信の接続を待機
        wait_for(
            executor,
            lambda: (
                gnss_pub.get_subscription_count() > 0
                and imu_pub.get_subscription_count() > 0
                and fusion.position_pub.get_subscription_count() > 0
            )
        )

        # GNSS初期位置
        gps = NavSatFix()
        gps.header.stamp.sec = 1
        gps.status.status = 0
        gps.status.service = 1
        gps.latitude = 35.68539
        gps.longitude = 140.02613

        gnss_pub.publish(gps)

        wait_for(executor, lambda: len(received) == 1)

        assert received[-1].point.x == pytest.approx(0.0)
        assert received[-1].point.y == pytest.approx(0.0)

        # IMU加速度設定
        imu = Imu()
        imu.header.stamp.sec = 1
        imu.header.frame_id = 'gnss_local'
        imu.linear_acceleration.x = 1.0

        imu_pub.publish(imu)

        wait_for(executor, lambda: len(received) == 2)

        # IMUによる位置予測
        imu.header.stamp.sec = 2
        imu_pub.publish(imu)

        wait_for(executor, lambda: len(received) == 3)

        assert received[-1].point.x == pytest.approx(0.5)

        # GNSSによる位置補正
        gps.header.stamp.sec = 2
        gnss_pub.publish(gps)

        wait_for(executor, lambda: len(received) == 4)

        assert received[-1].point.x == pytest.approx(
            0.2162162162
        )
        assert received[-1].point.y == pytest.approx(0.0)

        tester.destroy_subscription(subscription)

    finally:
        executor.shutdown()
        fusion.destroy_node()
        tester.destroy_node()
        rclpy.shutdown()
