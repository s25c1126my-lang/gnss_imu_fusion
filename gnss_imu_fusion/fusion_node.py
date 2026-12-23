# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

"""GNSS and IMU sensor fusion node."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix


class FusionNode(Node):
    """Receive GNSS sensor data."""

    def __init__(self):
        super().__init__('fusion_node')

        self.gnss_sub = self.create_subscription(
            NavSatFix,
            '/fix',
            self.gnss_callback,
            qos_profile_sensor_data
        )

    def gnss_callback(self, msg):
        """Receive and display GNSS data."""
        self.get_logger().info(
            f'Latitude: {msg.latitude}, '
            f'Longitude: {msg.longitude}, '
            f'Altitude: {msg.altitude}'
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
