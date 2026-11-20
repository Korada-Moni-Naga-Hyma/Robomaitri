#!/usr/bin/env python3
"""Merge every robot's TF tree into one, so ONE RViz window can show the whole fleet.

Each robot runs Nav2 with its own TF tree on /robotN/tf (frames map, odom, base_link, ...).
This node republishes all of them on the global /tf with prefixed frame names:
    map                -> map            (shared by all robots)
    odom, base_link... -> robotN/odom, robotN/base_link, ...
and republishes each laser scan as /robotN/scan_viz with frame robotN/<frame>.
Only RViz uses the global /tf; the robots' own Nav2 stacks are untouched.
"""
import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

STATIC_QOS = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.RELIABLE,
                        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class FleetViz(Node):
    def __init__(self):
        super().__init__('fleet_viz')
        robots = self.declare_parameter('robots', ['robot1', 'robot2']).value
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.static_pub = self.create_publisher(TFMessage, '/tf_static', STATIC_QOS)
        self.static = {}
        for r in robots:
            self.create_subscription(TFMessage, f'/{r}/tf', lambda m, r=r: self.on_tf(r, m), 100)
            self.create_subscription(TFMessage, f'/{r}/tf_static', lambda m, r=r: self.on_static(r, m), STATIC_QOS)
            pub = self.create_publisher(LaserScan, f'/{r}/scan_viz', qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{r}/scan',
                                     lambda m, r=r, p=pub: self.on_scan(r, m, p), qos_profile_sensor_data)
        self.get_logger().info(f'merging TF of {robots} into /tf (frames prefixed with robot name)')

    @staticmethod
    def pre(robot, frame):
        frame = frame.lstrip('/')
        return 'map' if frame == 'map' else f'{robot}/{frame}'

    def prefixed(self, robot, msg):
        out = TFMessage()
        for t in msg.transforms:
            t = copy.deepcopy(t)
            t.header.frame_id = self.pre(robot, t.header.frame_id)
            t.child_frame_id = self.pre(robot, t.child_frame_id)
            out.transforms.append(t)
        return out

    def on_tf(self, robot, msg):
        self.tf_pub.publish(self.prefixed(robot, msg))

    def on_static(self, robot, msg):
        for t in self.prefixed(robot, msg).transforms:
            self.static[t.child_frame_id] = t
        self.static_pub.publish(TFMessage(transforms=list(self.static.values())))

    def on_scan(self, robot, msg, pub):
        msg.header.frame_id = self.pre(robot, msg.header.frame_id)
        pub.publish(msg)


def main():
    rclpy.init()
    node = FleetViz()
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
