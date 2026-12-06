#!/usr/bin/env python3
"""Record control loop timing statistics to CSV for offline analysis."""

import csv
from datetime import datetime
import os

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robotic_arm_interfaces.msg import ControlLoopStats

try:
    import psutil
    HAS_PSUTIL = True
except ImportError:
    HAS_PSUTIL = False


class ControlLoopRecorder(Node):

    def __init__(self):
        super().__init__('control_loop_recorder')

        self.declare_parameter('output_dir', '/tmp/control_loop_data')
        self.declare_parameter('filename_prefix', 'profiling')

        output_dir = self.get_parameter('output_dir').value
        filename_prefix = self.get_parameter('filename_prefix').value

        os.makedirs(output_dir, exist_ok=True)

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(
            output_dir, f'{filename_prefix}_{timestamp}.csv'
        )

        fieldnames = [
            'timestamp_ns',
            'expected_period_ms',
            'deadline_threshold_ms',
            'window_cycles',
            'total_cycles',
            'missed_deadlines',
            'period_mean_ms',
            'period_min_ms',
            'period_max_ms',
            'period_std_ms',
            'read_mean_ms',
            'read_min_ms',
            'read_max_ms',
            'write_mean_ms',
            'write_min_ms',
            'write_max_ms',
            'cycle_mean_ms',
            'cycle_min_ms',
            'cycle_max_ms',
            'io_utilization_percent',
            'cycle_utilization_percent',
        ]
        if HAS_PSUTIL:
            fieldnames.append('cpu_percent')

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.DictWriter(self.csv_file, fieldnames=fieldnames)
        self.writer.writeheader()
        self.csv_file.flush()

        self.get_logger().info(f'Recording control loop stats to {self.csv_path}')

        self._process = psutil.Process() if HAS_PSUTIL else None

        self.subscription = self.create_subscription(
            ControlLoopStats,
            '/arm_hardware/control_loop_stats',
            self.callback,
            qos_profile_sensor_data,
        )

    def callback(self, msg: ControlLoopStats):
        row = {
            'timestamp_ns': msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
            'expected_period_ms': msg.expected_period_ms,
            'deadline_threshold_ms': msg.deadline_threshold_ms,
            'window_cycles': msg.window_cycles,
            'total_cycles': msg.total_cycles,
            'missed_deadlines': msg.missed_deadlines,
            'period_mean_ms': msg.period_mean_ms,
            'period_min_ms': msg.period_min_ms,
            'period_max_ms': msg.period_max_ms,
            'period_std_ms': msg.period_std_ms,
            'read_mean_ms': msg.read_mean_ms,
            'read_min_ms': msg.read_min_ms,
            'read_max_ms': msg.read_max_ms,
            'write_mean_ms': msg.write_mean_ms,
            'write_min_ms': msg.write_min_ms,
            'write_max_ms': msg.write_max_ms,
            'cycle_mean_ms': msg.cycle_mean_ms,
            'cycle_min_ms': msg.cycle_min_ms,
            'cycle_max_ms': msg.cycle_max_ms,
            'io_utilization_percent': msg.io_utilization_percent,
            'cycle_utilization_percent': msg.cycle_utilization_percent,
        }
        if HAS_PSUTIL and self._process:
            row['cpu_percent'] = self._process.cpu_percent()

        self.writer.writerow(row)
        self.csv_file.flush()

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = ControlLoopRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
