# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_9_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_9_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_9.csv` |
| Run timestamp | 2026-06-23 00:47:16 |
| Valid Cartesian points | 392 |
| Clusters found | 8 |
| Noise points | 5 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 102.5013 mm |
| Eps source | auto — k-dist knee at sorted index 9 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **5.78 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 73 | -848.9 | 804.3 | 873.4 | 1169.4 |
| 2 | 52 | 71.5 | 791.5 | 310.8 | 794.7 |
| 3 | 118 | 857.2 | 200.8 | 1274.8 | 880.4 |
| 4 | 8 | 935.1 | -1041.7 | 80.2 | 1399.8 |
| 5 | 31 | 335.0 | -753.5 | 215.4 | 824.6 |
| 6 | 22 | -12.4 | -1682.7 | 268.0 | 1682.7 |
| 7 | 37 | -350.4 | -678.6 | 210.4 | 763.8 |
| 8 | 46 | -811.1 | -406.4 | 389.0 | 907.2 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
