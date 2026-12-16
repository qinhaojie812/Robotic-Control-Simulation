#!/usr/bin/env python3

import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


TOPIC = '/computed_torque_controller/debug'


def storage_identifier(bag_directory):
    metadata = os.path.join(bag_directory, 'metadata.yaml')
    with open(metadata, encoding='utf-8') as stream:
        content = yaml.safe_load(stream)
    return content['rosbag2_bagfile_information']['storage_identifier']


def read_debug(bag_directory):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=bag_directory,
            storage_id=storage_identifier(bag_directory),
        ),
        rosbag2_py.ConverterOptions('', ''),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if TOPIC not in topic_types:
        raise RuntimeError(f'{TOPIC} is not present in the bag')
    message_type = get_message(topic_types[TOPIC])
    messages = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == TOPIC:
            messages.append(deserialize_message(data, message_type))
    if not messages:
        raise RuntimeError(f'{TOPIC} contains no samples')
    return messages


def write_analysis(messages, output):
    os.makedirs(output, exist_ok=True)
    time = np.array([
        message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        for message in messages
    ])
    time -= time[0]
    q_error = np.array([message.q_error for message in messages])
    q_actual = np.array([message.q_actual for message in messages])
    q_desired = np.array([message.q_desired for message in messages])
    tau_requested = np.array([message.tau_total_requested for message in messages])
    tau_command = np.array([message.tau_effort_command for message in messages])
    tau_measured = np.array([message.tau_measured for message in messages])
    trajectory_time = np.array([message.trajectory_time for message in messages])
    control_period_ms = np.array([message.control_period_sec * 1e3 for message in messages])
    computation_time_us = np.array([message.computation_time_sec * 1e6 for message in messages])
    tcp_error = np.array([[message.tcp_position_error.x,
                           message.tcp_position_error.y,
                           message.tcp_position_error.z] for message in messages])

    summary = {
        'samples': len(messages),
        'duration_sec': float(time[-1]),
        'trajectory_time_first_sec': float(trajectory_time[0]),
        'trajectory_time_last_sec': float(trajectory_time[-1]),
        'control_mode': int(messages[0].control_mode),
        'joint_rmse_rad': np.sqrt(np.mean(q_error ** 2, axis=0)).tolist(),
        'joint_peak_abs_error_rad': np.max(np.abs(q_error), axis=0).tolist(),
        'tcp_rmse_m': float(math.sqrt(np.mean(np.sum(tcp_error ** 2, axis=1)))),
        'tcp_peak_error_m': float(np.max(np.linalg.norm(tcp_error, axis=1))),
        'requested_peak_abs_torque_nm': np.max(np.abs(tau_requested), axis=0).tolist(),
        'command_peak_abs_torque_nm': np.max(np.abs(tau_command), axis=0).tolist(),
        'torque_feedback_samples': int(sum(message.torque_feedback_available for message in messages)),
        'external_wrench_samples': int(sum(message.external_wrench_available for message in messages)),
        'control_period_median_ms': float(np.median(control_period_ms)),
        'computation_time_p95_us': float(np.percentile(computation_time_us, 95)),
        'torque_saturation_samples': int(sum(message.torque_saturated for message in messages)),
        'torque_rate_limit_samples': int(sum(message.torque_rate_limited for message in messages)),
        'actual_acceleration_source': 'finite-difference velocity, low-pass filtered',
        'external_wrench_source': 'Gazebo model-residual estimate' if messages[0].external_wrench_is_estimated else 'unavailable',
    }
    with open(os.path.join(output, 'summary.json'), 'w', encoding='utf-8') as stream:
        json.dump(summary, stream, indent=2)

    with open(os.path.join(output, 'samples.csv'), 'w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        header = ['time_sec', 'trajectory_time_sec', 'control_period_ms', 'computation_time_us',
                  'tcp_position_error_norm_m']
        for field in ('q_actual', 'q_desired', 'q_error', 'tau_requested', 'tau_command', 'tau_measured'):
            header.extend(f'{field}_j{index + 1}' for index in range(7))
        writer.writerow(header)
        for index in range(len(messages)):
            writer.writerow([time[index], trajectory_time[index], control_period_ms[index],
                             computation_time_us[index], np.linalg.norm(tcp_error[index]),
                             *q_actual[index], *q_desired[index], *q_error[index],
                             *tau_requested[index], *tau_command[index], *tau_measured[index]])

    figure, axes = plt.subplots(3, 1, figsize=(13, 11), sharex=True)
    for joint in range(7):
        actual_line, = axes[0].plot(time, q_actual[:, joint], label=f'q{joint + 1}')
        axes[0].plot(time, q_desired[:, joint], '--', color=actual_line.get_color(), alpha=0.65)
        axes[1].plot(time, q_error[:, joint], label=f'e{joint + 1}')
        axes[2].plot(time, tau_command[:, joint], label=f'tau{joint + 1}')
    axes[0].set_ylabel('position [rad]\nsolid actual / dashed desired')
    axes[1].set_ylabel('position error [rad]')
    axes[2].set_ylabel('effort command [Nm]')
    axes[2].set_xlabel('simulation time [s]')
    for axis in axes:
        axis.grid(True, alpha=0.3)
        axis.legend(ncol=7, fontsize=8)
    figure.tight_layout()
    figure.savefig(os.path.join(output, 'tracking.png'), dpi=160)
    plt.close(figure)
    return summary


def main():
    parser = argparse.ArgumentParser(description='Analyze a computed-torque rosbag2 recording.')
    parser.add_argument('bag', help='rosbag2 directory')
    parser.add_argument('--output', default='ctc_analysis', help='result directory')
    args = parser.parse_args()
    print(json.dumps(write_analysis(read_debug(args.bag), args.output), indent=2))


if __name__ == '__main__':
    main()
