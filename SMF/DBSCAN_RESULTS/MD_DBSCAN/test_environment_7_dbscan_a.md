# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_7_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_7_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_7.csv` |
| Run timestamp | 2026-06-22 23:46:18 |
| Valid Cartesian points | 415 |
| Clusters found | 6 |
| Noise points | 33 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 42.5309 mm |
| Eps source | auto — k-dist knee at sorted index 64 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.74 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 148 | -23.9 | 319.1 | 637.4 | 320.0 |
| 2 | 52 | 809.7 | 116.4 | 317.6 | 818.0 |
| 3 | 51 | 345.0 | -304.6 | 298.8 | 460.3 |
| 4 | 27 | 137.4 | -907.4 | 182.4 | 917.8 |
| 5 | 52 | -279.8 | -366.2 | 308.0 | 460.8 |
| 6 | 52 | -801.2 | -97.9 | 320.0 | 807.2 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
