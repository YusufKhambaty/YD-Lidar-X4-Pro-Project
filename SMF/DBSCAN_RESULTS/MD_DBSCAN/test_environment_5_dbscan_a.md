# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_5_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_5_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_5.csv` |
| Run timestamp | 2026-06-22 23:43:55 |
| Valid Cartesian points | 385 |
| Clusters found | 10 |
| Noise points | 5 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 86.6122 mm |
| Eps source | auto — k-dist knee at sorted index 24 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.94 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 42 | -327.9 | 1621.0 | 568.8 | 1653.8 |
| 2 | 12 | 525.7 | 1674.3 | 170.2 | 1754.9 |
| 3 | 4 | 739.8 | 1397.9 | 67.5 | 1581.6 |
| 4 | 77 | 829.4 | 431.0 | 787.0 | 934.7 |
| 5 | 11 | 1146.3 | -286.2 | 94.2 | 1181.5 |
| 6 | 35 | 899.1 | -661.0 | 450.9 | 1115.9 |
| 7 | 28 | 345.7 | -743.7 | 196.0 | 820.1 |
| 8 | 21 | 35.7 | -1680.9 | 261.0 | 1681.3 |
| 9 | 37 | -330.7 | -689.6 | 211.8 | 764.8 |
| 10 | 113 | -841.3 | 66.9 | 1050.0 | 843.9 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
