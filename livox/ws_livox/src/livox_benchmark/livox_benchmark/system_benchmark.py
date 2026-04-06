"""System Performance Benchmark — CPU, RAM, bandwidth, latency, drop rate.

Usage:
  ros2 run livox_benchmark system_benchmark --ros-args \
    -p duration:=60.0 \
    -p output_dir:=/tmp/livox_benchmark

Monitors the LiDAR driver's resource usage and data throughput while running.
"""

import os
import time
import subprocess

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, Imu

from livox_benchmark.utils import (
    BenchmarkStats,
    CSVLogger,
    make_output_dir,
    print_table,
)


def get_process_stats(process_name='livox_ros_driver'):
    """Get CPU% and RSS(MB) for a process by name using ps."""
    try:
        result = subprocess.run(
            ['ps', 'aux'], capture_output=True, text=True, timeout=2)
        for line in result.stdout.splitlines():
            if process_name in line and 'grep' not in line:
                parts = line.split()
                cpu_pct = float(parts[2])
                rss_kb = float(parts[5])
                return cpu_pct, rss_kb / 1024.0  # return MB
    except Exception:
        pass
    return 0.0, 0.0


class SystemBenchmark(Node):
    def __init__(self):
        super().__init__('system_benchmark')

        self.declare_parameter('duration', 60.0)
        self.declare_parameter('output_dir', '/tmp/livox_benchmark')
        self.declare_parameter('pointcloud_topic', '/livox/lidar')
        self.declare_parameter('imu_topic', '/livox/imu')
        self.declare_parameter('driver_process_name', 'livox_ros_driver')
        self.declare_parameter('sample_interval', 2.0)

        self.duration = self.get_parameter('duration').value
        self.output_dir = make_output_dir(
            self.get_parameter('output_dir').value, 'system')
        pc_topic = self.get_parameter('pointcloud_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        self.driver_name = self.get_parameter('driver_process_name').value
        self.sample_interval = self.get_parameter('sample_interval').value

        # State
        self.start_time = None
        self.done = False

        # Point cloud stats
        self.pc_msg_count = 0
        self.pc_total_points = 0
        self.pc_total_bytes = 0
        self.pc_msg_sizes = BenchmarkStats()
        self.pc_point_counts = BenchmarkStats()
        self.pc_latencies = BenchmarkStats()       # header stamp vs receive time
        self.pc_intervals = BenchmarkStats()       # inter-message intervals
        self.last_pc_time = None

        # IMU stats
        self.imu_msg_count = 0
        self.imu_total_bytes = 0
        self.imu_latencies = BenchmarkStats()
        self.imu_intervals = BenchmarkStats()
        self.last_imu_time = None

        # System resource stats
        self.cpu_stats = BenchmarkStats()
        self.ram_stats = BenchmarkStats()
        self.last_sample_time = 0.0

        # CSV loggers
        self.csv_pc = CSVLogger(
            os.path.join(self.output_dir, 'pointcloud_stats.csv'),
            ['elapsed_s', 'msg_idx', 'n_points', 'msg_bytes',
             'latency_ms', 'interval_ms']
        )
        self.csv_sys = CSVLogger(
            os.path.join(self.output_dir, 'system_resources.csv'),
            ['elapsed_s', 'cpu_pct', 'ram_mb']
        )

        self.get_logger().info(f'System benchmark starting')
        self.get_logger().info(f'  Duration: {self.duration}s | Output: {self.output_dir}')
        self.get_logger().info(f'  Monitoring process: {self.driver_name}')

        self.pc_sub = self.create_subscription(
            PointCloud2, pc_topic, self.on_pointcloud, 10)
        self.imu_sub = self.create_subscription(
            Imu, imu_topic, self.on_imu, 50)

    def on_pointcloud(self, msg: PointCloud2):
        if self.done:
            return

        now = time.time()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('First message received — monitoring...')

        elapsed = now - self.start_time
        if elapsed > self.duration:
            self.finish()
            return

        self.pc_msg_count += 1
        n_points = msg.width * msg.height
        msg_bytes = len(msg.data)

        self.pc_total_points += n_points
        self.pc_total_bytes += msg_bytes
        self.pc_msg_sizes.add(msg_bytes)
        self.pc_point_counts.add(n_points)

        # Latency: header timestamp vs wall clock
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp_sec > 1e6:  # valid timestamp
            latency_ms = (now - stamp_sec) * 1000
            if 0 < latency_ms < 5000:  # sanity check
                self.pc_latencies.add(latency_ms)

        # Inter-message interval
        if self.last_pc_time is not None:
            interval_ms = (now - self.last_pc_time) * 1000
            self.pc_intervals.add(interval_ms)
        self.last_pc_time = now

        self.csv_pc.log([
            f'{elapsed:.3f}', self.pc_msg_count, n_points, msg_bytes,
            f'{self.pc_latencies.values[-1]:.1f}' if self.pc_latencies.count() > 0 else 'N/A',
            f'{self.pc_intervals.values[-1]:.1f}' if self.pc_intervals.count() > 0 else 'N/A',
        ])

        # Periodic system resource sampling
        if now - self.last_sample_time >= self.sample_interval:
            cpu, ram = get_process_stats(self.driver_name)
            self.cpu_stats.add(cpu)
            self.ram_stats.add(ram)
            self.csv_sys.log([f'{elapsed:.1f}', f'{cpu:.1f}', f'{ram:.1f}'])
            self.last_sample_time = now

        if self.pc_msg_count % 100 == 0:
            rate = self.pc_msg_count / elapsed if elapsed > 0 else 0
            bw = (self.pc_total_bytes / elapsed) / 1e6 if elapsed > 0 else 0
            self.get_logger().info(
                f'  [{elapsed:.1f}s] msgs={self.pc_msg_count} '
                f'rate={rate:.1f}Hz bw={bw:.2f}MB/s '
                f'pts/msg={n_points}'
            )

    def on_imu(self, msg: Imu):
        if self.done or self.start_time is None:
            return

        now = time.time()
        self.imu_msg_count += 1

        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp_sec > 1e6:
            latency_ms = (now - stamp_sec) * 1000
            if 0 < latency_ms < 5000:
                self.imu_latencies.add(latency_ms)

        if self.last_imu_time is not None:
            interval_ms = (now - self.last_imu_time) * 1000
            self.imu_intervals.add(interval_ms)
        self.last_imu_time = now

    def finish(self):
        self.done = True
        self.csv_pc.close()
        self.csv_sys.close()

        elapsed = self.duration

        # --- Point Cloud Stats ---
        pc_rate = self.pc_msg_count / elapsed if elapsed > 0 else 0
        pts_rate = self.pc_total_points / elapsed if elapsed > 0 else 0
        bw_mbps = (self.pc_total_bytes * 8 / elapsed) / 1e6 if elapsed > 0 else 0
        bw_mbs = (self.pc_total_bytes / elapsed) / 1e6 if elapsed > 0 else 0

        print_table(
            ['Metric', 'Value'],
            [
                ['Duration (s)', f'{elapsed:.1f}'],
                ['Total messages', f'{self.pc_msg_count}'],
                ['Message rate (Hz)', f'{pc_rate:.1f}'],
                ['Total points', f'{self.pc_total_points}'],
                ['Point rate (pts/s)', f'{pts_rate:.0f}'],
                ['Avg points/msg', f'{self.pc_point_counts.mean():.0f}'],
                ['Total data (MB)', f'{self.pc_total_bytes / 1e6:.1f}'],
                ['Bandwidth (MB/s)', f'{bw_mbs:.2f}'],
                ['Bandwidth (Mbps)', f'{bw_mbps:.1f}'],
                ['Avg msg size (bytes)', f'{self.pc_msg_sizes.mean():.0f}'],
            ],
            title='POINT CLOUD THROUGHPUT'
        )

        if self.pc_latencies.count() > 0:
            ls = self.pc_latencies.summary()
            print_table(
                ['Metric', 'Value'],
                [
                    ['Mean latency (ms)', f'{ls["mean"]:.1f}'],
                    ['Std latency (ms)', f'{ls["std"]:.1f}'],
                    ['Min latency (ms)', f'{ls["min"]:.1f}'],
                    ['Max latency (ms)', f'{ls["max"]:.1f}'],
                    ['P5 latency (ms)', f'{ls["p5"]:.1f}'],
                    ['P95 latency (ms)', f'{ls["p95"]:.1f}'],
                ],
                title='POINT CLOUD LATENCY (header stamp → receive)'
            )

        if self.pc_intervals.count() > 0:
            ivs = self.pc_intervals.summary()
            jitter = ivs['std']
            print_table(
                ['Metric', 'Value'],
                [
                    ['Mean interval (ms)', f'{ivs["mean"]:.1f}'],
                    ['Std (jitter) (ms)', f'{jitter:.1f}'],
                    ['Min interval (ms)', f'{ivs["min"]:.1f}'],
                    ['Max interval (ms)', f'{ivs["max"]:.1f}'],
                ],
                title='MESSAGE TIMING JITTER'
            )

        # --- IMU Stats ---
        if self.imu_msg_count > 0:
            imu_rate = self.imu_msg_count / elapsed if elapsed > 0 else 0
            rows = [
                ['Total IMU messages', f'{self.imu_msg_count}'],
                ['IMU rate (Hz)', f'{imu_rate:.1f}'],
            ]
            if self.imu_latencies.count() > 0:
                il = self.imu_latencies.summary()
                rows.append(['Mean IMU latency (ms)', f'{il["mean"]:.1f}'])
            if self.imu_intervals.count() > 0:
                ii = self.imu_intervals.summary()
                rows.append(['Mean IMU interval (ms)', f'{ii["mean"]:.1f}'])
                rows.append(['IMU jitter std (ms)', f'{ii["std"]:.1f}'])

            print_table(['Metric', 'Value'], rows, title='IMU THROUGHPUT')

        # --- System Resources ---
        if self.cpu_stats.count() > 0:
            print_table(
                ['Metric', 'Value'],
                [
                    ['Mean CPU (%)', f'{self.cpu_stats.mean():.1f}'],
                    ['Max CPU (%)', f'{self.cpu_stats.max():.1f}'],
                    ['Mean RAM (MB)', f'{self.ram_stats.mean():.1f}'],
                    ['Max RAM (MB)', f'{self.ram_stats.max():.1f}'],
                ],
                title=f'SYSTEM RESOURCES ({self.driver_name})'
            )

        # Save summary
        summary_path = os.path.join(self.output_dir, 'system_summary.txt')
        with open(summary_path, 'w') as f:
            f.write(f'System Performance Summary\n')
            f.write(f'==========================\n')
            f.write(f'PC rate: {pc_rate:.1f} Hz\n')
            f.write(f'Point rate: {pts_rate:.0f} pts/s\n')
            f.write(f'Bandwidth: {bw_mbs:.2f} MB/s ({bw_mbps:.1f} Mbps)\n')
            if self.pc_latencies.count() > 0:
                f.write(f'Latency: {self.pc_latencies.mean():.1f} +/- {self.pc_latencies.std():.1f} ms\n')
            if self.cpu_stats.count() > 0:
                f.write(f'CPU: {self.cpu_stats.mean():.1f}% avg, {self.cpu_stats.max():.1f}% max\n')
                f.write(f'RAM: {self.ram_stats.mean():.1f} MB avg, {self.ram_stats.max():.1f} MB max\n')

        self.get_logger().info(f'Results saved to {self.output_dir}')
        self.get_logger().info('System benchmark complete. Ctrl+C to exit.')


def main(args=None):
    rclpy.init(args=args)
    node = SystemBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
