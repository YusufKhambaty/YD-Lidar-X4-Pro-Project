# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_8_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_8_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_8.csv` |
| Run timestamp | 2026-06-22 23:46:25 |
| Valid Cartesian points | 405 |
| Clusters found | 4 |
| Noise points | 16 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 37.8863 mm |
| Eps source | auto — k-dist knee at sorted index 29 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **5.23 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 305 | -14.6 | 135.6 | 603.5 | 136.3 |
| 2 | 32 | 280.7 | -313.2 | 169.7 | 420.6 |
| 3 | 29 | 141.4 | -904.1 | 196.7 | 915.1 |
| 4 | 23 | -160.1 | -379.2 | 127.4 | 411.6 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
