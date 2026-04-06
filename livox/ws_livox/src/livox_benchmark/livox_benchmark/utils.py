"""Shared utilities for Livox LiDAR benchmarking."""

import csv
import math
import os
import struct
import time
from datetime import datetime
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np


@dataclass
class PointXYZIRT:
    """Single LiDAR point."""
    x: float
    y: float
    z: float
    intensity: float
    ring: int = 0
    timestamp: float = 0.0


@dataclass
class BenchmarkStats:
    """Accumulator for computing running statistics."""
    values: List[float] = field(default_factory=list)

    def add(self, v: float):
        self.values.append(v)

    def mean(self) -> float:
        return np.mean(self.values) if self.values else 0.0

    def std(self) -> float:
        return np.std(self.values) if self.values else 0.0

    def min(self) -> float:
        return np.min(self.values) if self.values else 0.0

    def max(self) -> float:
        return np.max(self.values) if self.values else 0.0

    def count(self) -> int:
        return len(self.values)

    def percentile(self, p: float) -> float:
        return np.percentile(self.values, p) if self.values else 0.0

    def summary(self) -> dict:
        if not self.values:
            return {'count': 0, 'mean': 0, 'std': 0, 'min': 0, 'max': 0}
        return {
            'count': len(self.values),
            'mean': float(np.mean(self.values)),
            'std': float(np.std(self.values)),
            'min': float(np.min(self.values)),
            'max': float(np.max(self.values)),
            'p5': float(np.percentile(self.values, 5)),
            'p95': float(np.percentile(self.values, 95)),
        }


def parse_pointcloud2(msg) -> np.ndarray:
    """Parse sensor_msgs/PointCloud2 into structured numpy array.

    Returns array with columns: x, y, z, intensity, ring, timestamp
    """
    # Extract field offsets from the message
    field_map = {}
    for f in msg.fields:
        field_map[f.name] = (f.offset, f.datatype)

    point_step = msg.point_step
    n_points = msg.width * msg.height
    data = bytes(msg.data)

    if n_points == 0:
        return np.empty((0, 6))

    # Map datatype enum to struct format
    DTYPE_MAP = {
        1: 'b',   # INT8
        2: 'B',   # UINT8
        3: 'h',   # INT16
        4: 'H',   # UINT16
        5: 'i',   # INT32
        6: 'I',   # UINT32
        7: 'f',   # FLOAT32
        8: 'd',   # FLOAT64
    }

    points = np.zeros((n_points, 6), dtype=np.float64)

    for i in range(n_points):
        base = i * point_step

        # x, y, z (required)
        if 'x' in field_map:
            off, dt = field_map['x']
            points[i, 0] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]
        if 'y' in field_map:
            off, dt = field_map['y']
            points[i, 1] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]
        if 'z' in field_map:
            off, dt = field_map['z']
            points[i, 2] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]

        # intensity
        if 'intensity' in field_map:
            off, dt = field_map['intensity']
            points[i, 3] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]

        # ring / line
        if 'ring' in field_map:
            off, dt = field_map['ring']
            points[i, 4] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]
        elif 'line' in field_map:
            off, dt = field_map['line']
            points[i, 4] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]

        # timestamp / time
        if 'timestamp' in field_map:
            off, dt = field_map['timestamp']
            points[i, 5] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]
        elif 'time' in field_map:
            off, dt = field_map['time']
            points[i, 5] = struct.unpack_from(DTYPE_MAP[dt], data, base + off)[0]

    return points


def parse_pointcloud2_fast(msg) -> np.ndarray:
    """Faster PointCloud2 parsing using numpy buffer reads.

    Returns array with columns: x, y, z, intensity
    Assumes standard Livox layout: x(f32), y(f32), z(f32), intensity(f32), ...
    """
    field_map = {f.name: f.offset for f in msg.fields}
    point_step = msg.point_step
    n_points = msg.width * msg.height
    data = np.frombuffer(msg.data, dtype=np.uint8)

    if n_points == 0:
        return np.empty((0, 4))

    # Reshape to per-point view
    point_data = data[:n_points * point_step].reshape(n_points, point_step)

    result = np.zeros((n_points, 4), dtype=np.float32)

    for i, name in enumerate(['x', 'y', 'z', 'intensity']):
        if name in field_map:
            off = field_map[name]
            result[:, i] = point_data[:, off:off+4].view(np.float32).flatten()

    return result


def compute_ranges(points: np.ndarray) -> np.ndarray:
    """Compute Euclidean distance from origin for each point.

    Args:
        points: Nx4+ array with columns x, y, z, ...
    """
    return np.sqrt(points[:, 0]**2 + points[:, 1]**2 + points[:, 2]**2)


def filter_by_range(points: np.ndarray, min_r: float, max_r: float) -> np.ndarray:
    """Filter points within a range band."""
    ranges = compute_ranges(points)
    mask = (ranges >= min_r) & (ranges <= max_r)
    return points[mask]


def filter_by_box(points: np.ndarray,
                  x_range: Tuple[float, float],
                  y_range: Tuple[float, float],
                  z_range: Tuple[float, float]) -> np.ndarray:
    """Filter points within an axis-aligned bounding box."""
    mask = (
        (points[:, 0] >= x_range[0]) & (points[:, 0] <= x_range[1]) &
        (points[:, 1] >= y_range[0]) & (points[:, 1] <= y_range[1]) &
        (points[:, 2] >= z_range[0]) & (points[:, 2] <= z_range[1])
    )
    return points[mask]


def fit_plane(points: np.ndarray) -> Tuple[np.ndarray, float]:
    """Fit a plane to 3D points using least-squares SVD.

    Args:
        points: Nx3+ array (uses first 3 columns: x, y, z)

    Returns:
        (normal_vector, d): Plane equation ax + by + cz + d = 0
        rms_residual: RMS distance of points from fitted plane
    """
    xyz = points[:, :3]
    centroid = xyz.mean(axis=0)
    centered = xyz - centroid

    _, _, Vt = np.linalg.svd(centered)
    normal = Vt[-1]  # Last row = smallest singular value direction

    d = -np.dot(normal, centroid)
    distances = np.abs(xyz @ normal + d)
    rms = np.sqrt(np.mean(distances**2))

    return normal, d, rms


def make_output_dir(base_dir: str, test_name: str) -> str:
    """Create timestamped output directory for benchmark results."""
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    out_dir = os.path.join(base_dir, f'{test_name}_{timestamp}')
    os.makedirs(out_dir, exist_ok=True)
    return out_dir


class CSVLogger:
    """Simple CSV logger for benchmark time series data."""

    def __init__(self, filepath: str, columns: List[str]):
        self.filepath = filepath
        self.columns = columns
        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(columns)
        self.file.flush()

    def log(self, values: list):
        self.writer.writerow(values)
        self.file.flush()

    def close(self):
        self.file.close()


def print_table(headers: List[str], rows: List[list], title: str = ''):
    """Pretty-print a table to console."""
    if title:
        print(f'\n{"=" * 60}')
        print(f'  {title}')
        print(f'{"=" * 60}')

    col_widths = [len(h) for h in headers]
    for row in rows:
        for i, val in enumerate(row):
            col_widths[i] = max(col_widths[i], len(str(val)))

    fmt = '  '.join(f'{{:<{w}}}' for w in col_widths)
    print(fmt.format(*headers))
    print('-' * sum(col_widths) + '-' * (2 * (len(headers) - 1)))
    for row in rows:
        print(fmt.format(*[str(v) for v in row]))
    print()
