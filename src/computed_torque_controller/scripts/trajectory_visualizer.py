#!/usr/bin/env python3

from collections import deque

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

from computed_torque_controller.msg import ComputedTorqueDebug


class TrajectoryVisualizer(Node):
    def __init__(self):
        super().__init__('computed_torque_trajectory_visualizer')
        self.declare_parameter('max_points', 2000)
        max_points = int(self.get_parameter('max_points').value)
        self.actual = deque(maxlen=max_points)
        self.desired = deque(maxlen=max_points)
        self.last_stamp = None
        self.publisher = self.create_publisher(
            MarkerArray, '/computed_torque_controller/trajectory_markers', 1)
        self.subscription = self.create_subscription(
            ComputedTorqueDebug,
            '/computed_torque_controller/debug',
            self.callback,
            qos_profile_sensor_data,
        )

    @staticmethod
    def line(marker_id, namespace, color, points, stamp):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.006
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.points = list(points)
        return marker

    def callback(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if message.trajectory_was_restarted or (self.last_stamp is not None and stamp < self.last_stamp):
            self.actual.clear()
            self.desired.clear()
        self.last_stamp = stamp
        actual = Point(
            x=message.tcp_position_actual.x,
            y=message.tcp_position_actual.y,
            z=message.tcp_position_actual.z,
        )
        desired = Point(
            x=message.tcp_position_desired.x,
            y=message.tcp_position_desired.y,
            z=message.tcp_position_desired.z,
        )
        self.actual.append(actual)
        self.desired.append(desired)
        markers = MarkerArray()
        markers.markers = [
            self.line(0, 'actual_tcp', (0.1, 0.8, 1.0, 1.0), self.actual, message.header.stamp),
            self.line(1, 'desired_tcp', (1.0, 0.25, 0.1, 1.0), self.desired, message.header.stamp),
        ]
        self.publisher.publish(markers)


def main():
    rclpy.init()
    node = TrajectoryVisualizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
