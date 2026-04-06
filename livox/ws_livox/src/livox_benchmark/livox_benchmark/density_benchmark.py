"""Density Benchmark Node — measures point density and coverage over time.

Usage:
  ros2 run livox_benchmark density_benchmark --ros-args \
    -p duration:=30.0 \
    -p output_dir:=/tmp/livox_benchmark

Measures:
  - Points per m^2 at various distance bands
  - Total point rate (pts/sec)
  - Coverage over time: how quickly a 2D grid gets filled
    (demonstrates non-repetitive scan advantage)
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
    BenchmarkStats,
    CSVLogger,
    make_output_dir,
    print_table,
)


# Distance bands for density measurement
DISTANCE_BANDS = [
    (0.3, 0.7, '0.5m'),
    (0.8, 1.2, '1.0m'),
    (1.5, 2.5, '2.0m'),
    (2.5, 3.5, '3.0m'),
    (4.0, 6.0, '5.0m'),
]

# Coverage grid: project points onto a vertical plane and track filled cells
COVERAGE_CELL_SIZE = 0.01  # 1cm cells
COVERAGE_GRID_RANGE = 3.0  # +/- 3m lateral and vertical
COVERAGE_SNAPSHOTS = [0.1, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 30.0]


class DensityBenchmark(Node):
    def __init__(self):
        super().__init__('density_benchmark')

        self.declare_parameter('duration', 30.0)
        self.declare_parameter('output_dir', '/tmp/livox_benchmark')
        self.declare_parameter('topic', '/livox/lidar')
        self.declare_parameter('wall_axis', 'x')
        self.declare_parameter('wall_distance', 1.0)    # approximate wall distance for coverage
        self.declare_parameter('wall_tolerance', 0.3)

        self.duration = self.get_parameter('duration').value
        self.output_dir = make_output_dir(
            self.get_parameter('output_dir').value, 'density')
        topic = self.get_parameter('topic').value
        self.wall_axis = self.get_parameter('wall_axis').value
        self.wall_dist = self.get_parameter('wall_distance').value
        self.wall_tol = self.get_parameter('wall_tolerance').value

        # State
        self.start_time = None
        self.done = False
        self.msg_count = 0
        self.total_points = 0

        # Density: per-band point accumulators
        self.band_stats = {label: BenchmarkStats() for _, _, label in DISTANCE_BANDS}
        self.band_point_counts = {label: 0 for _, _, label in DISTANCE_BANDS}

        # Coverage grid (lateral x vertical), using a set of occupied cell indices
        grid_size = int(2 * COVERAGE_GRID_RANGE / COVERAGE_CELL_SIZE)
        self.grid_total_cells = grid_size * grid_size
        self.occupied_cells = set()
        self.coverage_snapshots = {}  # elapsed_s -> coverage_pct
        self.next_snapshot_idx = 0

        # CSV loggers
        self.csv_rate = CSVLogger(
            os.path.join(self.output_dir, 'point_rate.csv'),
            ['elapsed_s', 'msg_idx', 'n_points', 'cumulative_pts', 'pts_per_sec']
        )
        self.csv_coverage = CSVLogger(
            os.path.join(self.output_dir, 'coverage_timeseries.csv'),
            ['elapsed_s', 'occupied_cells', 'total_cells', 'coverage_pct']
        )

        self.get_logger().info(f'Density benchmark starting')
        self.get_logger().info(f'  Duration: {self.duration}s | Output: {self.output_dir}')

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
        n = len(points)
        if n == 0:
            return

        self.msg_count += 1
        self.total_points += n

        ranges = compute_ranges(points)

        # --- Point density per distance band ---
        for low, high, label in DISTANCE_BANDS:
            mask = (ranges >= low) & (ranges < high)
            count = int(np.sum(mask))
            self.band_point_counts[label] += count

            if count > 0:
                # Approximate area of spherical shell band at this distance
                # For a flat wall at distance d, 1m x 1m target:
                #   angular coverage is known, so just track raw count per message
                self.band_stats[label].add(count)

        # --- Coverage grid: project wall-band points onto YZ plane ---
        axis_idx = {'x': 0, 'y': 1, 'z': 2}[self.wall_axis]
        lateral_axes = [i for i in range(3) if i != axis_idx]

        wall_dists = np.abs(points[:, axis_idx])
        wall_mask = (
            (wall_dists >= self.wall_dist - self.wall_tol) &
            (wall_dists <= self.wall_dist + self.wall_tol)
        )
        wall_pts = points[wall_mask]

        if len(wall_pts) > 0:
            lat = wall_pts[:, lateral_axes[0]]
            vert = wall_pts[:, lateral_axes[1]]

            # Convert to grid indices
            lat_idx = ((lat + COVERAGE_GRID_RANGE) / COVERAGE_CELL_SIZE).astype(int)
            vert_idx = ((vert + COVERAGE_GRID_RANGE) / COVERAGE_CELL_SIZE).astype(int)

            grid_size = int(2 * COVERAGE_GRID_RANGE / COVERAGE_CELL_SIZE)
            valid = (
                (lat_idx >= 0) & (lat_idx < grid_size) &
                (vert_idx >= 0) & (vert_idx < grid_size)
            )
            for li, vi in zip(lat_idx[valid], vert_idx[valid]):
                self.occupied_cells.add((int(li), int(vi)))

        # Check coverage snapshots
        while (self.next_snapshot_idx < len(COVERAGE_SNAPSHOTS) and
               elapsed >= COVERAGE_SNAPSHOTS[self.next_snapshot_idx]):
            t = COVERAGE_SNAPSHOTS[self.next_snapshot_idx]
            occ = len(self.occupied_cells)
            pct = (occ / self.grid_total_cells) * 100 if self.grid_total_cells > 0 else 0
            self.coverage_snapshots[t] = pct
            self.csv_coverage.log([
                f'{t:.1f}', occ, self.grid_total_cells, f'{pct:.4f}'
            ])
            self.next_snapshot_idx += 1

        # Log point rate
        pts_per_sec = self.total_points / elapsed if elapsed > 0 else 0
        self.csv_rate.log([
            f'{elapsed:.3f}', self.msg_count, n,
            self.total_points, f'{pts_per_sec:.0f}'
        ])

        if self.msg_count % 50 == 0:
            self.get_logger().info(
                f'  [{elapsed:.1f}s] msgs={self.msg_count} '
                f'total_pts={self.total_points} '
                f'rate={pts_per_sec:.0f}pts/s '
                f'coverage={len(self.occupied_cells)} cells'
            )

    def finish(self):
        self.done = True
        self.csv_rate.close()
        self.csv_coverage.close()

        elapsed = self.duration
        overall_rate = self.total_points / elapsed if elapsed > 0 else 0

        # --- Point Rate Summary ---
        print_table(
            ['Metric', 'Value'],
            [
                ['Duration (s)', f'{elapsed:.1f}'],
                ['Total points', f'{self.total_points}'],
                ['Total messages', f'{self.msg_count}'],
                ['Avg point rate (pts/s)', f'{overall_rate:.0f}'],
                ['Avg points/message', f'{self.total_points / max(self.msg_count, 1):.0f}'],
                ['Avg message rate (Hz)', f'{self.msg_count / elapsed:.1f}'],
            ],
            title='POINT RATE'
        )

        # --- Density per distance band ---
        rows = []
        for low, high, label in DISTANCE_BANDS:
            count = self.band_point_counts[label]
            # Rough pts/m2/s: count over duration, assume ~1m2 visible area at each band
            density = count / elapsed if elapsed > 0 else 0
            rows.append([label, count, f'{density:.0f}'])

        print_table(
            ['Distance Band', 'Total Points', 'Approx pts/s in band'],
            rows,
            title='POINT DENSITY BY DISTANCE'
        )

        # --- Coverage over time ---
        rows = []
        for t in sorted(self.coverage_snapshots.keys()):
            rows.append([f'{t:.1f}', f'{self.coverage_snapshots[t]:.4f}%'])

        print_table(
            ['Time (s)', 'Coverage (%)'],
            rows,
            title=f'COVERAGE OVER TIME (1cm grid, wall at {self.wall_dist}m)'
        )

        # Save summary
        summary_path = os.path.join(self.output_dir, 'density_summary.txt')
        with open(summary_path, 'w') as f:
            f.write(f'Density Benchmark Summary\n')
            f.write(f'=========================\n')
            f.write(f'Duration: {elapsed:.1f}s\n')
            f.write(f'Total points: {self.total_points}\n')
            f.write(f'Avg rate: {overall_rate:.0f} pts/s\n\n')
            f.write(f'Density per band:\n')
            for low, high, label in DISTANCE_BANDS:
                c = self.band_point_counts[label]
                f.write(f'  {label}: {c} pts ({c / elapsed:.0f} pts/s)\n')
            f.write(f'\nCoverage snapshots:\n')
            for t in sorted(self.coverage_snapshots.keys()):
                f.write(f'  {t:.1f}s: {self.coverage_snapshots[t]:.4f}%\n')

        self.get_logger().info(f'Results saved to {self.output_dir}')
        self.get_logger().info('Density benchmark complete. Ctrl+C to exit.')


def main(args=None):
    rclpy.init(args=args)
    node = DensityBenchmark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
