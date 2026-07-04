# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_1_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_1_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_1.csv` |
| Run timestamp | 2026-06-22 23:45:47 |
| Valid Cartesian points | 413 |
| Clusters found | 9 |
| Noise points | 47 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 59.7521 mm |
| Eps source | auto — k-dist knee at sorted index 100 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.31 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 24 | -609.6 | 1642.5 | 312.8 | 1752.0 |
| 2 | 31 | 126.5 | 1611.4 | 388.0 | 1616.4 |
| 3 | 7 | 648.7 | 1691.8 | 91.4 | 1811.9 |
| 4 | 5 | 794.5 | 1136.9 | 65.7 | 1387.0 |
| 5 | 73 | 844.4 | 361.4 | 673.8 | 918.4 |
| 6 | 11 | 1298.5 | -372.1 | 112.4 | 1350.8 |
| 7 | 35 | 880.7 | -688.0 | 441.5 | 1117.6 |
| 8 | 60 | 86.0 | -1677.4 | 802.1 | 1679.6 |
| 9 | 120 | -832.7 | -35.8 | 1046.4 | 833.5 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
