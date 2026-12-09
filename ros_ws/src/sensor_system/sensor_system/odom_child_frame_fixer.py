#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomChildFrameFixer(Node):
    def __init__(self):
        super().__init__('odom_child_frame_fixer')
        self.declare_parameter('input', '/odometry/gps')
        self.declare_parameter('output', '/odometry/gps_fixed')
        self.declare_parameter('child_frame_id', 'base_link')

        self.input = self.get_parameter('input').value
        self.output = self.get_parameter('output').value
        self.child_frame_id = self.get_parameter('child_frame_id').value

        self.pub = self.create_publisher(Odometry, self.output, 10)
        self.sub = self.create_subscription(Odometry, self.input, self.cb, 10)

    def cb(self, msg: Odometry):
        # republish with fixed child_frame_id
        msg.child_frame_id = self.child_frame_id
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = OdomChildFrameFixer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()