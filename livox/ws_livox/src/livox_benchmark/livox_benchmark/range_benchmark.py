"""Range Benchmark Node — measures accuracy, precision, and minimum range.

Usage:
  ros2 run livox_benchmark range_benchmark --ros-args \
    -p target_distance:=1.0 \
    -p duration:=30.0 \
    -p output_dir:=/tmp/livox_benchmark

Place a flat wall/target at a known distance from the LiDAR.
The node collects points for `duration` seconds, bins them by range,
and computes accuracy (mean error) and precision (std dev) metrics.
"""

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from livox_benchmark.utils import (
    parse_pointcloud2_fast,
    compute_ranges,
    filter_by_box,
    BenchmarkStats,
    CSVLogger,
    make_output_dir,
    print_table,
)


class RangeBenchmark(Node):
    def __init__(self):
        super().__init__('range_benchmark')

        # Parameters
        self.declare_parameter('target_distance', 1.0)       # meters — known wall distance
        self.declare_parameter('duration', 30.0)              # seconds to collect
        self.declare_parameter('output_dir', '/tmp/livox_benchmark')
        self.declare_parameter('topic', '/livox/lidar')
        self.declare_parameter('wall_axis', 'x')              # which axis the wall is perpendicular to
        self.declare_parameter('wall_tolerance', 0.3)         # meters — band around target to accept
        self.declare_parameter('y_range', [-2.0, 2.0])        # lateral filter
        self.declare_parameter('z_range', [-2.0, 2.0])        # vertical filter

        self.target_dist = self.get_parameter('target_distance').value
        self.duration = self.get_parameter('duration').value
        self.output_dir = make_output_dir(
            self.get_parameter('output_dir').value, 'range')
        topic = self.get_parameter('topic').value
        self.wall_axis = self.get_parameter('wall_axis').value
        self.wall_tol = self.get_parameter('wall_tolerance').value
        self.y_range = self.get_parameter('y_range').value
        self.z_range = self.get_parameter('z_range').value

        # State
        self.range_stats = BenchmarkStats()
        self.per_msg_ranges = []          # mean range per message (for time series)
        self.point_counts = []            # points per message
        self.min_range_bins = {}          # distance_cm -> point_count (for min range test)
        self.start_time = None
        self.msg_count = 0
        self.done = False

        # CSV logger
        self.csv = CSVLogger(
            os.path.join(self.output_dir, 'range_timeseries.csv'),
            ['elapsed_s', 'msg_idx', 'n_points', 'mean_range_m',
             'std_range_mm', 'min_range_m', 'max_range_m']
        )

        self.get_logger().info(f'Range benchmark starting')
        self.get_logger().info(f'  Target distance: {self.target_dist} m')
        self.get_logger().info(f'  Wall axis: {self.wall_axis}')
        self.get_logger().info(f'  Duration: {self.duration} s')
        self.get_logger().info(f'  Output: {self.output_dir}')
        self.get_logger().info(f'  Subscribing to: {topic}')

        self.sub = self.create_subscription(
            PointCloud2, topic, self.on_pointcloud, 10)

    def on_pointcloud(self, msg: PointCloud2):
        if self.done:
            return

        now = time.time()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('First message received — collecting...')

        elapsed = now - self.start_time
        if elapsed > self.duration:
            self.finish()
            return

        points = parse_pointcloud2_fast(msg)
        if len(points) == 0:
            return

        # Filter: keep points in the lateral/vertical window
        points = filter_by_box(
            points,
            x_range=(-100.0, 100.0),
            y_range=tuple(self.y_range),
            z_range=tuple(self.z_range),
        )
        if len(points) == 0:
            return

        # Compute ranges along the wall axis
        axis_idx = {'x': 0, 'y': 1, 'z': 2}[self.wall_axis]
        wall_distances = np.abs(points[:, axis_idx])

        # --- Min range test: bin ALL points by distance (10cm bins) ---
        all_ranges = compute_ranges(points)
        bin_edges = np.arange(0, 10.05, 0.10)  # 0 to 10m in 10cm steps
        for i in range(len(bin_edges) - 1):
            low, high = bin_edges[i], bin_edges[i + 1]
            key = int(round(low * 100))  # cm as integer key
            count = int(np.sum((all_ranges >= low) & (all_ranges < high)))
            self.min_range_bins[key] = self.min_range_bins.get(key, 0) + count

        # --- Accuracy/precision: filter to wall band only ---
        band_mask = (
            (wall_distances >= self.target_dist - self.wall_tol) &
            (wall_distances <= self.target_dist + self.wall_tol)
        )
        wall_points = wall_distances[band_mask]

        if len(wall_points) == 0:
            return

        self.msg_count += 1
        for v in wall_points:
            self.range_stats.add(float(v))

        mean_r = float(np.mean(wall_points))
        std_r = float(np.std(wall_points)) * 1000  # mm
        min_r = float(np.min(wall_points))
        max_r = float(np.max(wall_points))

        self.per_msg_ranges.append(mean_r)
        self.point_counts.append(len(wall_points))

        self.csv.log([
            f'{elapsed:.3f}', self.msg_count, len(wall_points),
            f'{mean_r:.6f}', f'{std_r:.2f}', f'{min_r:.6f}', f'{max_r:.6f}'
        ])

        if self.msg_count % 50 == 0:
            self.get_logger().info(
                f'  [{elapsed:.1f}s] msgs={self.msg_count} '
                f'mean={mean_r:.4f}m std={std_r:.1f}mm pts={len(wall_points)}'
            )

    def finish(self):
        self.done = True
        self.csv.close()

        s = self.range_stats.summary()
        error_mm = (s['mean'] - self.target_dist) * 1000

        self.get_logger().info('')
        print_table(
            ['Metric', 'Value'],
            [
                ['Target distance (m)', f'{self.target_dist:.3f}'],
                ['Measured mean (m)', f'{s["mean"]:.6f}'],
                ['Accuracy error (mm)', f'{error_mm:.2f}'],
                ['Precision std (mm)', f'{s["std"] * 1000:.2f}'],
                ['Min measured (m)', f'{s["min"]:.6f}'],
                ['Max measured (m)', f'{s["max"]:.6f}'],
                ['5th percentile (m)', f'{s["p5"]:.6f}'],
                ['95th percentile (m)', f'{s["p95"]:.6f}'],
                ['Total points', f'{s["count"]}'],
                ['Messages processed', f'{self.msg_count}'],
                ['Avg points/msg', f'{s["count"] / max(self.msg_count, 1):.0f}'],
            ],
            title=f'RANGE ACCURACY & PRECISION @ {self.target_dist}m'
        )

        # Min range table
        rows = []
        sorted_bins = sorted(self.min_range_bins.keys())
        for cm in sorted_bins:
            if cm <= 200:  # show up to 2m
                rows.append([f'{cm / 100:.2f}', self.min_range_bins[cm]])

        print_table(
            ['Distance (m)', 'Point Count'],
            rows,
            title='MIN RANGE DETECTION (10cm bins, 0-2m)'
        )

        # Find effective minimum range (first bin with >100 points)
        for cm in sorted_bins:
            if self.min_range_bins[cm] > 100:
                self.get_logger().info(
                    f'Effective minimum range: ~{cm / 100:.2f}m '
                    f'(first bin with >100 points)')
                break

        # Save summary
        summary_path = os.path.join(self.output_dir, 'range_summary.txt')
        with open(summary_path, 'w') as f:
            f.write(f'Range Benchmark Summary\n')
            f.write(f'=======================\n')
            f.write(f'Target distance: {self.target_dist} m\n')
            f.write(f'Wall axis: {self.wall_axis}\n')
            f.write(f'Duration: {self.duration} s\n\n')
            f.write(f'Measured mean: {s["mean"]:.6f} m\n')
            f.write(f'Accuracy error: {error_mm:.2f} mm\n')
            f.write(f'Precision (std): {s["std"] * 1000:.2f} mm\n')
            f.write(f'Range [min, max]: [{s["min"]:.6f}, {s["max"]:.6f}] m\n')
            f.write(f'Total points: {s["count"]}\n')
            f.write(f'Messages: {self.msg_count}\n')
            f.write(f'\nMin range bins (cm: count):\n')
            for cm in sorted_bins:
                if cm <= 200:
                    f.write(f'  {cm}: {self.min_range_bins[cm]}\n')

        self.get_logger().info(f'Results saved to {self.output_dir}')
        self.get_logger().info('Range benchmark complete. Ctrl+C to exit.')


def main(args=None):
    rclpy.init(args=args)
    node = RangeBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
