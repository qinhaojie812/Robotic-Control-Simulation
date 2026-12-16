#!/usr/bin/env python3

from datetime import datetime
import math
from pathlib import Path
from tempfile import mkdtemp

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from analyze_bag import write_analysis
from computed_torque_controller.msg import ComputedTorqueDebug


class AutoAnalysis(Node):
    def __init__(self):
        super().__init__('ctc_auto_analysis')
        self.end_time = self.declare_parameter('end_time', 44.0).value
        self.output = Path(self.declare_parameter('output_root', 'ctc_analysis').value)
        topic = self.declare_parameter('debug_topic', '/computed_torque_controller/debug').value
        if not math.isfinite(self.end_time) or self.end_time <= 0.0:
            raise ValueError('end_time must be positive and finite')
        self.samples = []
        self.finished = False
        self.interrupted = False
        self.create_subscription(ComputedTorqueDebug, topic, self.receive, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {topic}; analyzing at {self.end_time:g} s of trajectory time')

    def receive(self, message):
        elapsed = message.trajectory_time
        if not math.isfinite(elapsed) or elapsed < 0.0:
            return
        if message.trajectory_was_restarted or (
            self.samples and elapsed < self.samples[-1].trajectory_time
        ):
            self.interrupted = True
            self.get_logger().warning('Trajectory reset before completion; skipping the automatic report')
            return
        self.samples.append(message)
        self.finished = elapsed >= self.end_time


def main():
    rclpy.init()
    node = AutoAnalysis()
    try:
        while rclpy.ok() and not node.finished and not node.interrupted:
            rclpy.spin_once(node)
        if node.finished:
            node.output.mkdir(parents=True, exist_ok=True)
            prefix = datetime.now().strftime('run_%Y%m%d_%H%M%S_')
            directory = mkdtemp(prefix=prefix, dir=node.output)
            write_analysis(node.samples, directory)
            node.get_logger().info(f'Analysis saved to {directory}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
