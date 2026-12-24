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

"""Integration test for ROS 2 sensor fusion."""

import time

from geometry_msgs.msg import PointStamped
from gnss_imu_fusion.fusion_node import FusionNode
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix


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


@pytest.fixture
def fusion_node():
    """Create a fusion node for invalid input tests."""
    rclpy.init()
    node = FusionNode()

    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def create_gnss():
    """Create a valid GNSS message."""
    msg = NavSatFix()
    msg.header.stamp.sec = 10
    msg.status.status = 0
    msg.latitude = 35.68539
    msg.longitude = 140.02613
    return msg


def create_imu():
    """Create a valid IMU message."""
    msg = Imu()
    msg.header.stamp.sec = 11
    msg.header.frame_id = 'gnss_local'
    msg.linear_acceleration.x = 1.0
    msg.linear_acceleration.y = 0.0
    return msg


def test_invalid_gnss_status(fusion_node):
    """Reject GNSS data without a valid fix."""
    msg = create_gnss()
    msg.status.status = -1

    fusion_node.gnss_callback(msg)

    assert fusion_node.origin_lat is None
    assert fusion_node.last_time is None


def test_invalid_latitude(fusion_node):
    """Reject latitude outside the valid range."""
    msg = create_gnss()
    msg.latitude = 91.0

    fusion_node.gnss_callback(msg)

    assert fusion_node.origin_lat is None


def test_invalid_longitude(fusion_node):
    """Reject longitude outside the valid range."""
    msg = create_gnss()
    msg.longitude = 181.0

    fusion_node.gnss_callback(msg)

    assert fusion_node.origin_lon is None


def test_invalid_timestamp(fusion_node):
    """Reject a zero GNSS timestamp."""
    msg = create_gnss()
    msg.header.stamp.sec = 0

    fusion_node.gnss_callback(msg)

    assert fusion_node.last_time is None


def test_imu_before_gnss(fusion_node):
    """Ignore IMU data before GNSS initialization."""
    msg = create_imu()

    fusion_node.imu_callback(msg)

    assert fusion_node.last_time is None
    assert fusion_node.last_ax == 0.0


def test_nan_acceleration(fusion_node):
    """Reject NaN acceleration."""
    fusion_node.gnss_callback(create_gnss())

    msg = create_imu()
    msg.linear_acceleration.x = float('nan')

    fusion_node.imu_callback(msg)

    assert fusion_node.last_ax == 0.0
    assert fusion_node.last_time == 10000000000


def test_infinite_acceleration(fusion_node):
    """Reject infinite acceleration."""
    fusion_node.gnss_callback(create_gnss())

    msg = create_imu()
    msg.linear_acceleration.x = float('inf')

    fusion_node.imu_callback(msg)

    assert fusion_node.last_ax == 0.0
    assert fusion_node.last_time == 10000000000


def test_reversed_timestamp(fusion_node):
    """Reject out-of-order measurements."""
    fusion_node.gnss_callback(create_gnss())

    msg = create_imu()
    msg.header.stamp.sec = 9

    fusion_node.imu_callback(msg)

    assert fusion_node.last_time == 10000000000
    assert fusion_node.last_ax == 0.0


def test_invalid_frame(fusion_node):
    """Reject acceleration in an unexpected frame."""
    fusion_node.gnss_callback(create_gnss())

    msg = create_imu()
    msg.header.frame_id = 'invalid_frame'

    fusion_node.imu_callback(msg)

    assert fusion_node.last_ax == 0.0
    assert fusion_node.last_time == 10000000000


def test_measurement_gap(fusion_node):
    """Check reinitialization after a measurement gap."""
    fusion_node.gnss_callback(create_gnss())

    msg = create_imu()
    msg.header.stamp.sec = 13

    fusion_node.imu_callback(msg)

    assert fusion_node.last_time is None

    gps = create_gnss()
    gps.header.stamp.sec = 14

    fusion_node.gnss_callback(gps)

    assert fusion_node.last_time == 14000000000
    assert fusion_node.filter_x.velocity == 0.0
