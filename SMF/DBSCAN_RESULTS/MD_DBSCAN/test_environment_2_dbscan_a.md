# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_2_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_2_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_2.csv` |
| Run timestamp | 2026-06-22 23:45:53 |
| Valid Cartesian points | 407 |
| Clusters found | 9 |
| Noise points | 43 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 63.1263 mm |
| Eps source | auto — k-dist knee at sorted index 91 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.42 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 24 | -633.8 | 1627.0 | 331.0 | 1746.1 |
| 2 | 31 | 96.5 | 1616.6 | 402.0 | 1619.5 |
| 3 | 7 | 617.2 | 1714.2 | 89.9 | 1821.9 |
| 4 | 78 | 825.5 | 443.1 | 801.5 | 936.9 |
| 5 | 10 | 1257.2 | -324.6 | 96.4 | 1298.4 |
| 6 | 33 | 900.7 | -682.5 | 427.3 | 1130.1 |
| 7 | 47 | 109.4 | -764.6 | 288.3 | 772.4 |
| 8 | 11 | -586.0 | -1716.7 | 142.6 | 1814.0 |
| 9 | 123 | -830.6 | -57.2 | 1089.1 | 832.6 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
