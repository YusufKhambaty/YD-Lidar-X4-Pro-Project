# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_4_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_4_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_4.csv` |
| Run timestamp | 2026-06-22 23:46:06 |
| Valid Cartesian points | 392 |
| Clusters found | 8 |
| Noise points | 4 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 104.6098 mm |
| Eps source | auto — k-dist knee at sorted index 13 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **3.20 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 158 | -749.7 | 495.7 | 1398.8 | 898.8 |
| 2 | 15 | 542.2 | 1670.9 | 278.7 | 1756.7 |
| 3 | 81 | 825.6 | 470.2 | 895.5 | 950.1 |
| 4 | 11 | 1145.0 | -289.7 | 92.0 | 1181.1 |
| 5 | 35 | 902.1 | -660.3 | 444.6 | 1117.9 |
| 6 | 30 | 357.1 | -742.9 | 212.5 | 824.2 |
| 7 | 21 | 31.5 | -1680.6 | 258.7 | 1680.9 |
| 8 | 37 | -331.6 | -689.3 | 212.5 | 764.9 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
