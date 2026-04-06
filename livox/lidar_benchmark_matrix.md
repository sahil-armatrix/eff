# LiDAR Benchmark Matrix — Confined Space Evaluation

## Test Environment

| Parameter | Value |
|-----------|-------|
| Room dimensions | ___ m x ___ m x ___ m |
| Ambient temperature | ___ C |
| Mounting height | ___ m |
| Mounting angle | ___ deg |
| Host machine | ___ |
| ROS2 distro | ___ |
| Test date | ___ |

### Target Setup
- White wall (baseline reference)
- Black matte panel (low reflectivity)
- Reflective metal sheet (specular)
- Glass panel (transparent/semi-reflective)
- Sharp 90-degree corner
- Known-distance markers at 0.1m, 0.5m, 1.0m, 2.0m, 5.0m

---

## 1. Hardware Specs (Datasheet)

| Metric | Mid-360 | HAP | LiDAR C | Notes |
|--------|---------|-----|---------|-------|
| Price | | | | |
| FOV (H x V) | 360 x 59 | 120 x 25.1 | | Wider = better for confined |
| Detection range (min) | 0.1m | 0.1m | | Critical in tight spaces |
| Detection range (max) | 40m | 150m | | Less important indoors |
| Blind spot distance | | | | Actual unusable zone |
| Point rate (pts/sec) | 200,000 | 240,000 | | |
| Number of laser lines | 4 | 8 | | Vertical resolution |
| Scan type | Non-repetitive | Non-repetitive | | Repetitive vs non-rep |
| Angular resolution (H) | | | | deg |
| Angular resolution (V) | | | | deg |
| Return mode | Single/Dual | Single/Dual | | Dual helps in dust/fog |
| IMU built-in | Yes | No | | Required for SLAM |
| Weight | 265g | 224g | | |
| Dimensions | 65x65x58mm | 95x82x70mm | | Mounting constraints |
| Power consumption | 9W typical | 10W typical | | Heat + battery budget |
| IP rating | IP67 | IP67 | | Dust/water |
| Operating temp range | -20 to 55 C | -20 to 65 C | | |
| Connector type | | | | |
| Interface | 100Mbps Ethernet | 100Mbps Ethernet | | |
| PPS/gPTP sync | Yes | Yes | | Time sync capability |

---

## 2. Range Performance

### 2.1 Minimum Range Test
Place flat white target at increasing distances. Record first distance where >90% of expected points appear.

| Distance | Mid-360 | HAP | LiDAR C |
|----------|---------|-----|---------|
| 5 cm | ___ pts / ___ expected | | |
| 10 cm | | | |
| 15 cm | | | |
| 20 cm | | | |
| 30 cm | | | |
| 50 cm | | | |

**Effective min range**: Mid-360: ___ | HAP: ___ | LiDAR C: ___

### 2.2 Range Accuracy
Measure to a flat wall at known distances. Record mean measured distance and error.

| True Distance | Mid-360 (mean / error) | HAP (mean / error) | LiDAR C |
|---------------|------------------------|---------------------|---------|
| 0.5 m | ___ m / ___ mm | | |
| 1.0 m | | | |
| 2.0 m | | | |
| 3.0 m | | | |
| 5.0 m | | | |

### 2.3 Range Precision (Noise/Jitter)
Measure to static wall for 60 seconds. Report std dev of range values.

| Distance | Mid-360 (std dev) | HAP (std dev) | LiDAR C |
|----------|-------------------|---------------|---------|
| 1.0 m | ___ mm | | |
| 2.0 m | ___ mm | | |
| 5.0 m | ___ mm | | |

---

## 3. Point Density

### 3.1 Point Density at Distance
Count points landing on a 1m x 1m flat target over 1 second.

| Distance | Mid-360 (pts/m2/s) | HAP (pts/m2/s) | LiDAR C |
|----------|---------------------|-----------------|---------|
| 0.5 m | | | |
| 1.0 m | | | |
| 2.0 m | | | |
| 3.0 m | | | |
| 5.0 m | | | |

### 3.2 Coverage Over Time (Non-Repetitive Scan Advantage)
Percentage of a 1m x 1m target covered (>1 point per cm2) over time.

| Time | Mid-360 (%) | HAP (%) | LiDAR C |
|------|-------------|---------|---------|
| 0.1 s | | | |
| 0.5 s | | | |
| 1.0 s | | | |
| 2.0 s | | | |
| 5.0 s | | | |
| 10.0 s | | | |

---

## 4. Surface Material Performance

### 4.1 Detection Rate by Material
Points returned vs expected on each surface at 1.0m distance over 1 second.

| Surface | Mid-360 (pts / rate%) | HAP (pts / rate%) | LiDAR C |
|---------|----------------------|---------------------|---------|
| White wall (baseline) | ___ / 100% | ___ / 100% | |
| Light grey | ___ / ___% | | |
| Dark grey | | | |
| Black matte | | | |
| Polished metal | | | |
| Brushed metal | | | |
| Glass (clear) | | | |
| Glass (frosted) | | | |
| Cardboard | | | |
| Fabric/cloth | | | |
| Concrete | | | |
| Wet surface | | | |

### 4.2 Ghost Point / Multi-Path Artifacts
Count spurious points behind or around reflective targets (10 second capture).

| Surface | Mid-360 (ghost pts) | HAP (ghost pts) | LiDAR C |
|---------|---------------------|------------------|---------|
| Polished metal | | | |
| Glass | | | |
| Mirror | | | |
| Retroreflective tape | | | |

---

## 5. Geometric Accuracy

### 5.1 Edge Sharpness
Scan a sharp 90-degree corner. Measure point spread around the edge.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Edge spread (mm) at 1m | | | |
| Edge spread (mm) at 2m | | | |
| Points on wrong side of edge (%) | | | |

### 5.2 Angular Accuracy
Measure known angle between two walls (e.g., 90-degree room corner).

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Measured angle (deg) | | | |
| Error (deg) | | | |

### 5.3 Plane Flatness
Fit plane to wall points. Report RMS residual.

| Distance | Mid-360 (RMS mm) | HAP (RMS mm) | LiDAR C |
|----------|-------------------|---------------|---------|
| 1.0 m | | | |
| 2.0 m | | | |
| 5.0 m | | | |

---

## 6. Thermal Behavior

### 6.1 Cold Start Drift
Range to fixed wall measured every 30 seconds during first 15 minutes after power-on.

| Time after power-on | Mid-360 (range mm) | HAP (range mm) | LiDAR C |
|---------------------|---------------------|-----------------|---------|
| 0:00 (first reading) | | | |
| 0:30 | | | |
| 1:00 | | | |
| 2:00 | | | |
| 3:00 | | | |
| 5:00 | | | |
| 10:00 | | | |
| 15:00 | | | |

**Warmup stabilization time**: Mid-360: ___ min | HAP: ___ min

### 6.2 Operating Temperature

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Ambient temp (C) | | | |
| Housing temp at 5 min (C) | | | |
| Housing temp at 15 min (C) | | | |
| Housing temp at 30 min (steady state) (C) | | | |
| Heat delta above ambient (C) | | | |

### 6.3 Thermal Impact on Performance
After 30 min runtime, repeat range accuracy test at 1.0m.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Range error cold (mm) | | | |
| Range error warm (mm) | | | |
| Noise cold (std dev mm) | | | |
| Noise warm (std dev mm) | | | |
| Point rate cold (pts/s) | | | |
| Point rate warm (pts/s) | | | |

---

## 7. System Performance

### 7.1 Host Resource Usage
Measured during normal operation (single LiDAR, PointCloud2 format, 10 Hz publish).

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| CPU usage — driver node (%) | | | |
| CPU usage — total SDK (%) | | | |
| RAM usage (MB) | | | |
| Ethernet bandwidth (Mbps) | | | |
| ROS topic bandwidth (MB/s) | | | |
| Publish latency (ms) | | | |

### 7.2 Data Throughput

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Actual point rate (pts/s) | | | |
| Packets per second (UDP) | | | |
| Dropped packets (%) over 5 min | | | |
| Points per ROS message (at 10Hz) | | | |

### 7.3 Startup Time

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Time to first point (s) | | | |
| Time to stable point rate (s) | | | |
| SDK init time (s) | | | |

---

## 8. Confined Space Specific Tests

### 8.1 Self-Interference (Multi-LiDAR)
Two identical units facing each other at 2m. Measure artifact count vs single unit.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Ghost points (single unit) | | | |
| Ghost points (dual facing) | | | |
| Interference factor (x) | | | |

### 8.2 Close-Range Room Scan Quality
Full 360 scan of test room. Measure completeness and accuracy.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Wall coverage after 1s (%) | | | |
| Wall coverage after 5s (%) | | | |
| Wall coverage after 10s (%) | | | |
| Floor coverage after 10s (%) | | | |
| Ceiling coverage after 10s (%) | | | |
| Corner detection (out of N) | | | |
| Mean wall-to-wall distance error (mm) | | | |

### 8.3 Occlusion & FOV Gaps
Identify dead zones in the confined space from a single mounting point.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Horizontal FOV (deg) | 360 | 120 | |
| Vertical FOV (deg) | 59 | 25.1 | |
| Blind cone above (deg) | | | |
| Blind cone below (deg) | | | |
| Estimated room volume visible (%) | | | |
| Number of mount points for full coverage | | | |

### 8.4 Dust / Particulate Robustness
If applicable — introduce controlled dust/aerosol.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Range reduction (%) | | | |
| False point increase (%) | | | |
| Usable after clearing (Y/N) | | | |

---

## 9. SLAM / Mapping Performance

Run identical SLAM algorithm (e.g., FAST-LIO2) on each LiDAR in same confined space.

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| SLAM algorithm used | | | |
| Map completeness (%) | | | |
| Loop closure error (mm) | | | |
| Localization drift over 1 min (mm) | | | |
| Max tracking speed before loss (m/s) | | | |
| IMU required externally | No | Yes | |
| Real-time capable on host (Y/N) | | | |

---

## 10. Software & Integration

| Metric | Mid-360 | HAP | LiDAR C |
|--------|---------|-----|---------|
| Official ROS2 driver | Yes | Yes | |
| Custom message support | Yes | Yes | |
| PointCloud2 support | Yes | Yes | |
| Multi-LiDAR in single driver | Yes | Yes | |
| Extrinsic calibration in config | Yes | Yes | |
| SDK documentation quality (1-5) | | | |
| Community / forum activity (1-5) | | | |
| Firmware update ease (1-5) | | | |
| Viewer / diagnostic tool | LivoxViewer2 | LivoxViewer2 | |
| Config parameters available | FOV, scan pattern, blind spot, dual emit, work mode | Same | |

---

## 11. Overall Scoring

Rate each category 1-5 (5 = best). Weight by importance for confined space use.

| Category | Weight | Mid-360 | HAP | LiDAR C |
|----------|--------|---------|-----|---------|
| Min range performance | 5 | /5 | /5 | /5 |
| Point density at close range | 5 | /5 | /5 | /5 |
| Range accuracy | 4 | /5 | /5 | /5 |
| Range precision (noise) | 4 | /5 | /5 | /5 |
| FOV / coverage | 5 | /5 | /5 | /5 |
| Reflective surface handling | 4 | /5 | /5 | /5 |
| Dark surface detection | 3 | /5 | /5 | /5 |
| Thermal stability | 3 | /5 | /5 | /5 |
| Heat output | 3 | /5 | /5 | /5 |
| Size / weight | 3 | /5 | /5 | /5 |
| Power consumption | 2 | /5 | /5 | /5 |
| IMU integration | 4 | /5 | /5 | /5 |
| SLAM quality | 5 | /5 | /5 | /5 |
| Software maturity | 3 | /5 | /5 | /5 |
| Price | 4 | /5 | /5 | /5 |
| **Weighted total** | | **/5** | **/5** | **/5** |

---

## Test Procedures

### Recording a Benchmark Rosbag
```bash
# Start the driver
ros2 launch livox_ros_driver2 rviz_MID360_launch.py

# In another terminal — record all livox topics for 60 seconds
ros2 bag record /livox_point_cloud /livox_imu -d 60 -o benchmark_mid360_1m_white
```

### Measuring Point Density
```bash
# Subscribe and count points per message
ros2 topic hz /livox_point_cloud
ros2 topic bw /livox_point_cloud
```

### Measuring CPU/Memory
```bash
# While driver is running
top -b -n 10 -p $(pgrep livox_ros_driver) > cpu_log.txt
```

### Extracting Range Statistics
```python
# Example: compute range stats from a rosbag
# Use ros2 bag play + a subscriber node that computes
# mean, std dev, min, max of point distances to origin
```

---

## Notes
- All tests should be repeated 3 times minimum, report mean and std dev
- Allow 15 min warmup before precision/accuracy tests
- Record ambient conditions (temp, humidity, lighting) for each session
- Save rosbags for every test for offline reanalysis
- Photograph test setup for reproducibility
