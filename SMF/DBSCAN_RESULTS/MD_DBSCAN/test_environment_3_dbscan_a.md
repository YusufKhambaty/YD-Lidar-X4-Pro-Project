# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_3_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_3_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_3.csv` |
| Run timestamp | 2026-06-22 23:45:59 |
| Valid Cartesian points | 405 |
| Clusters found | 12 |
| Noise points | 24 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 58.1574 mm |
| Eps source | auto — k-dist knee at sorted index 74 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.43 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 25 | -642.5 | 1626.5 | 326.6 | 1748.8 |
| 2 | 30 | 88.1 | 1615.3 | 374.7 | 1617.7 |
| 3 | 7 | 593.1 | 1707.5 | 93.0 | 1807.6 |
| 4 | 4 | 768.6 | 1158.1 | 43.3 | 1389.9 |
| 5 | 72 | 830.5 | 395.5 | 673.1 | 919.9 |
| 6 | 11 | 1146.1 | -284.1 | 93.4 | 1180.8 |
| 7 | 30 | 896.4 | -588.1 | 334.2 | 1072.1 |
| 8 | 5 | 937.1 | -1023.9 | 72.7 | 1388.0 |
| 9 | 30 | 365.6 | -740.8 | 211.0 | 826.1 |
| 10 | 21 | 28.1 | -1680.5 | 256.4 | 1680.8 |
| 11 | 37 | -331.1 | -689.3 | 211.5 | 764.7 |
| 12 | 109 | -836.7 | 24.4 | 946.9 | 837.1 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
