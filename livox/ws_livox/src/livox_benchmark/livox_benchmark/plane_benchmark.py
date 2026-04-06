"""Plane Flatness & Geometric Accuracy Benchmark.

Usage:
  ros2 run livox_benchmark plane_benchmark --ros-args \
    -p duration:=30.0 \
    -p target_distance:=1.0 \
    -p output_dir:=/tmp/livox_benchmark

Point the LiDAR at a flat wall. This node:
  1. Collects points on the wall for `duration` seconds
  2. Fits a plane using SVD least-squares
  3. Reports RMS residual (flatness), per-point distance histogram
  4. Repeats at multiple distance bands if points are available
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
    fit_plane,
    BenchmarkStats,
    CSVLogger,
    make_output_dir,
    print_table,
)

# Distance bands to attempt plane fitting
PLANE_BANDS = [
    (0.5, 1.5, '1.0m'),
    (1.5, 2.5, '2.0m'),
    (2.5, 3.5, '3.0m'),
    (4.0, 6.0, '5.0m'),
]


class PlaneBenchmark(Node):
    def __init__(self):
        super().__init__('plane_benchmark')

        self.declare_parameter('duration', 30.0)
        self.declare_parameter('output_dir', '/tmp/livox_benchmark')
        self.declare_parameter('topic', '/livox/lidar')
        self.declare_parameter('wall_axis', 'x')
        self.declare_parameter('y_range', [-2.0, 2.0])
        self.declare_parameter('z_range', [-2.0, 2.0])

        self.duration = self.get_parameter('duration').value
        self.output_dir = make_output_dir(
            self.get_parameter('output_dir').value, 'plane')
        topic = self.get_parameter('topic').value
        self.wall_axis = self.get_parameter('wall_axis').value
        self.y_range = self.get_parameter('y_range').value
        self.z_range = self.get_parameter('z_range').value

        # Accumulate all points per band
        self.band_points = {label: [] for _, _, label in PLANE_BANDS}
        self.start_time = None
        self.done = False
        self.msg_count = 0

        self.get_logger().info(f'Plane flatness benchmark starting')
        self.get_logger().info(f'  Duration: {self.duration}s | Output: {self.output_dir}')
        self.get_logger().info(f'  Point at a flat wall and wait...')

        self.sub = self.create_subscription(
            PointCloud2, topic, self.on_pointcloud, 10)

    def on_pointcloud(self, msg: PointCloud2):
        if self.done:
            return

        now = time.time()
        if self.start_time is None:
            self.start_time = now
            self.get_logger().info('First message received — collecting points...')

        elapsed = now - self.start_time
        if elapsed > self.duration:
            self.finish()
            return

        points = parse_pointcloud2_fast(msg)
        if len(points) == 0:
            return

        self.msg_count += 1

        # Filter lateral/vertical
        axis_idx = {'x': 0, 'y': 1, 'z': 2}[self.wall_axis]
        lateral_axes = [i for i in range(3) if i != axis_idx]

        mask = (
            (points[:, lateral_axes[0]] >= self.y_range[0]) &
            (points[:, lateral_axes[0]] <= self.y_range[1]) &
            (points[:, lateral_axes[1]] >= self.z_range[0]) &
            (points[:, lateral_axes[1]] <= self.z_range[1])
        )
        filtered = points[mask]
        if len(filtered) == 0:
            return

        wall_dists = np.abs(filtered[:, axis_idx])

        for low, high, label in PLANE_BANDS:
            band_mask = (wall_dists >= low) & (wall_dists < high)
            band_pts = filtered[band_mask]
            if len(band_pts) > 0:
                self.band_points[label].append(band_pts[:, :3].copy())

        if self.msg_count % 50 == 0:
            counts = {l: sum(len(p) for p in ps) for l, ps in self.band_points.items()}
            self.get_logger().info(
                f'  [{elapsed:.1f}s] msgs={self.msg_count} points/band: {counts}')

    def finish(self):
        self.done = True

        summary_rows = []
        all_results = []

        for low, high, label in PLANE_BANDS:
            chunks = self.band_points[label]
            if not chunks:
                summary_rows.append([label, '0', 'N/A', 'N/A', 'N/A', 'N/A'])
                continue

            all_pts = np.vstack(chunks)
            n = len(all_pts)

            if n < 10:
                summary_rows.append([label, str(n), 'Too few', 'N/A', 'N/A', 'N/A'])
                continue

            normal, d, rms = fit_plane(all_pts)

            # Per-point signed distances from plane
            distances = all_pts[:, :3] @ normal + d
            abs_dists = np.abs(distances)

            rms_mm = rms * 1000
            mean_mm = float(np.mean(abs_dists)) * 1000
            max_mm = float(np.max(abs_dists)) * 1000
            p95_mm = float(np.percentile(abs_dists, 95)) * 1000

            summary_rows.append([
                label, str(n),
                f'{rms_mm:.2f}', f'{mean_mm:.2f}',
                f'{max_mm:.2f}', f'{p95_mm:.2f}'
            ])

            all_results.append({
                'band': label,
                'n_points': n,
                'rms_mm': rms_mm,
                'mean_mm': mean_mm,
                'max_mm': max_mm,
                'p95_mm': p95_mm,
                'normal': normal.tolist(),
            })

            # Save per-band residual histogram
            hist_path = os.path.join(self.output_dir, f'residuals_{label}.csv')
            csv = CSVLogger(hist_path, ['distance_mm'])
            for dist in distances:
                csv.log([f'{dist * 1000:.4f}'])
            csv.close()

        print_table(
            ['Band', 'Points', 'RMS(mm)', 'Mean(mm)', 'Max(mm)', 'P95(mm)'],
            summary_rows,
            title='PLANE FLATNESS (SVD least-squares fit)'
        )

        # Interpretation
        self.get_logger().info('')
        self.get_logger().info('Interpretation:')
        self.get_logger().info('  RMS < 2mm  = excellent precision')
        self.get_logger().info('  RMS 2-5mm  = good for most mapping')
        self.get_logger().info('  RMS 5-10mm = acceptable for navigation')
        self.get_logger().info('  RMS > 10mm = noisy, check setup')

        # Save summary
        summary_path = os.path.join(self.output_dir, 'plane_summary.txt')
        with open(summary_path, 'w') as f:
            f.write('Plane Flatness Summary\n')
            f.write('======================\n\n')
            for r in all_results:
                f.write(f'{r["band"]}:\n')
                f.write(f'  Points: {r["n_points"]}\n')
                f.write(f'  RMS: {r["rms_mm"]:.2f} mm\n')
                f.write(f'  Mean residual: {r["mean_mm"]:.2f} mm\n')
                f.write(f'  Max residual: {r["max_mm"]:.2f} mm\n')
                f.write(f'  P95 residual: {r["p95_mm"]:.2f} mm\n')
                f.write(f'  Plane normal: {r["normal"]}\n\n')

        self.get_logger().info(f'Results saved to {self.output_dir}')
        self.get_logger().info('Plane benchmark complete. Ctrl+C to exit.')


def main(args=None):
    rclpy.init(args=args)
    node = PlaneBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
