"""Thermal Drift Benchmark — monitors range drift during cold start.

Usage:
  ros2 run livox_benchmark thermal_benchmark --ros-args \
    -p target_distance:=1.0 \
    -p duration:=900.0 \
    -p sample_interval:=5.0 \
    -p output_dir:=/tmp/livox_benchmark

Start this node immediately after powering on the LiDAR.
It samples the mean range to a fixed wall every `sample_interval` seconds
for `duration` seconds (default 15 min), tracking how measurements drift
as the unit warms up.
"""

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from livox_benchmark.utils import (
    parse_pointcloud2_fast,
    BenchmarkStats,
    CSVLogger,
    make_output_dir,
    print_table,
)


class ThermalBenchmark(Node):
    def __init__(self):
        super().__init__('thermal_benchmark')

        self.declare_parameter('target_distance', 1.0)
        self.declare_parameter('duration', 900.0)           # 15 minutes
        self.declare_parameter('sample_interval', 5.0)       # sample every 5s
        self.declare_parameter('output_dir', '/tmp/livox_benchmark')
        self.declare_parameter('topic', '/livox/lidar')
        self.declare_parameter('wall_axis', 'x')
        self.declare_parameter('wall_tolerance', 0.3)
        self.declare_parameter('y_range', [-2.0, 2.0])
        self.declare_parameter('z_range', [-2.0, 2.0])

        self.target_dist = self.get_parameter('target_distance').value
        self.duration = self.get_parameter('duration').value
        self.sample_interval = self.get_parameter('sample_interval').value
        self.output_dir = make_output_dir(
            self.get_parameter('output_dir').value, 'thermal')
        topic = self.get_parameter('topic').value
        self.wall_axis = self.get_parameter('wall_axis').value
        self.wall_tol = self.get_parameter('wall_tolerance').value
        self.y_range = self.get_parameter('y_range').value
        self.z_range = self.get_parameter('z_range').value

        # State
        self.start_time = None
        self.done = False
        self.last_sample_time = 0.0
        self.current_window = BenchmarkStats()    # accumulates within a sample window
        self.samples = []                         # (elapsed, mean, std, n_pts)

        self.csv = CSVLogger(
            os.path.join(self.output_dir, 'thermal_drift.csv'),
            ['elapsed_s', 'elapsed_min', 'mean_range_m', 'std_range_mm',
             'drift_from_first_mm', 'n_points', 'point_rate']
        )

        self.get_logger().info(f'Thermal drift benchmark starting')
        self.get_logger().info(f'  Target: {self.target_dist}m | Duration: {self.duration}s')
        self.get_logger().info(f'  Sample every: {self.sample_interval}s')
        self.get_logger().info(f'  Output: {self.output_dir}')
        self.get_logger().info(f'  START THIS RIGHT AFTER POWERING ON THE LIDAR')

        self.sub = self.create_subscription(
            PointCloud2, topic, self.on_pointcloud, 10)

    def on_pointcloud(self, msg: PointCloud2):
        if self.done:
            return

        now = time.time()
        if self.start_time is None:
            self.start_time = now
            self.last_sample_time = now
            self.get_logger().info('First message received — monitoring thermal drift...')

        elapsed = now - self.start_time
        if elapsed > self.duration:
            self.flush_window(elapsed)
            self.finish()
            return

        points = parse_pointcloud2_fast(msg)
        if len(points) == 0:
            return

        # Filter to wall band
        axis_idx = {'x': 0, 'y': 1, 'z': 2}[self.wall_axis]
        lateral_axes = [i for i in range(3) if i != axis_idx]

        mask = (
            (np.abs(points[:, axis_idx]) >= self.target_dist - self.wall_tol) &
            (np.abs(points[:, axis_idx]) <= self.target_dist + self.wall_tol) &
            (points[:, lateral_axes[0]] >= self.y_range[0]) &
            (points[:, lateral_axes[0]] <= self.y_range[1]) &
            (points[:, lateral_axes[1]] >= self.z_range[0]) &
            (points[:, lateral_axes[1]] <= self.z_range[1])
        )
        wall_dists = np.abs(points[mask, axis_idx])

        for v in wall_dists:
            self.current_window.add(float(v))

        # Flush window at sample interval
        if now - self.last_sample_time >= self.sample_interval:
            self.flush_window(elapsed)
            self.last_sample_time = now

    def flush_window(self, elapsed: float):
        if self.current_window.count() == 0:
            return

        mean_r = self.current_window.mean()
        std_r = self.current_window.std()
        n_pts = self.current_window.count()
        pts_per_sec = n_pts / self.sample_interval if self.sample_interval > 0 else 0

        # Drift from first sample
        first_mean = self.samples[0][1] if self.samples else mean_r
        drift_mm = (mean_r - first_mean) * 1000

        self.samples.append((elapsed, mean_r, std_r, n_pts))

        self.csv.log([
            f'{elapsed:.1f}',
            f'{elapsed / 60:.2f}',
            f'{mean_r:.6f}',
            f'{std_r * 1000:.2f}',
            f'{drift_mm:.2f}',
            n_pts,
            f'{pts_per_sec:.0f}',
        ])

        self.get_logger().info(
            f'  [{elapsed / 60:.1f}min] range={mean_r:.4f}m '
            f'std={std_r * 1000:.1f}mm drift={drift_mm:+.2f}mm '
            f'pts={n_pts}'
        )

        self.current_window = BenchmarkStats()

    def finish(self):
        self.done = True
        self.csv.close()

        if len(self.samples) < 2:
            self.get_logger().warn('Not enough samples collected.')
            return

        first_mean = self.samples[0][1]
        last_mean = self.samples[-1][1]
        total_drift_mm = (last_mean - first_mean) * 1000

        # Find stabilization point: first sample where drift stays < 0.5mm
        # for the rest of the run
        stable_time = None
        for i in range(len(self.samples)):
            remaining_drifts = [
                abs(s[1] - self.samples[i][1]) * 1000
                for s in self.samples[i:]
            ]
            if max(remaining_drifts) < 0.5:
                stable_time = self.samples[i][0]
                break

        # Max drift
        means = [s[1] for s in self.samples]
        max_drift_mm = (max(means) - min(means)) * 1000

        # Noise trend: compare first and last 3 samples' std dev
        early_noise = np.mean([s[2] for s in self.samples[:3]]) * 1000
        late_noise = np.mean([s[2] for s in self.samples[-3:]]) * 1000

        rows = [
            ['First reading (m)', f'{first_mean:.6f}'],
            ['Last reading (m)', f'{last_mean:.6f}'],
            ['Total drift (mm)', f'{total_drift_mm:+.2f}'],
            ['Max drift range (mm)', f'{max_drift_mm:.2f}'],
            ['Stabilization time (s)', f'{stable_time:.0f}' if stable_time else 'Did not stabilize'],
            ['Stabilization time (min)', f'{stable_time / 60:.1f}' if stable_time else 'N/A'],
            ['Early noise std (mm)', f'{early_noise:.2f}'],
            ['Late noise std (mm)', f'{late_noise:.2f}'],
            ['Total samples', f'{len(self.samples)}'],
        ]

        print_table(['Metric', 'Value'], rows,
                     title='THERMAL DRIFT SUMMARY')

        # Time series table (every 30s or fewer)
        step = max(1, len(self.samples) // 20)
        time_rows = []
        for i in range(0, len(self.samples), step):
            t, m, s, n = self.samples[i]
            drift = (m - first_mean) * 1000
            time_rows.append([
                f'{t:.0f}', f'{t / 60:.1f}', f'{m:.5f}',
                f'{s * 1000:.2f}', f'{drift:+.2f}', n
            ])
        # Always include last
        t, m, s, n = self.samples[-1]
        drift = (m - first_mean) * 1000
        time_rows.append([
            f'{t:.0f}', f'{t / 60:.1f}', f'{m:.5f}',
            f'{s * 1000:.2f}', f'{drift:+.2f}', n
        ])

        print_table(
            ['Time(s)', 'Time(min)', 'Mean(m)', 'Std(mm)', 'Drift(mm)', 'Points'],
            time_rows,
            title='THERMAL DRIFT TIME SERIES'
        )

        # Save
        summary_path = os.path.join(self.output_dir, 'thermal_summary.txt')
        with open(summary_path, 'w') as f:
            f.write(f'Thermal Drift Summary\n')
            f.write(f'=====================\n')
            f.write(f'Total drift: {total_drift_mm:+.2f} mm\n')
            f.write(f'Max drift range: {max_drift_mm:.2f} mm\n')
            f.write(f'Stabilization: {stable_time:.0f}s\n' if stable_time else 'Did not stabilize\n')
            f.write(f'Early noise: {early_noise:.2f} mm\n')
            f.write(f'Late noise: {late_noise:.2f} mm\n')

        self.get_logger().info(f'Results saved to {self.output_dir}')
        self.get_logger().info('Thermal benchmark complete. Ctrl+C to exit.')


def main(args=None):
    rclpy.init(args=args)
    node = ThermalBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
