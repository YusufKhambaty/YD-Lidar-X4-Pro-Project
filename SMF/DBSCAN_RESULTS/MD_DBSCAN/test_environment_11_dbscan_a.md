# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_11_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_11_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_11.csv` |
| Run timestamp | 2026-06-23 00:47:29 |
| Valid Cartesian points | 381 |
| Clusters found | 12 |
| Noise points | 8 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 106.4218 mm |
| Eps source | auto — k-dist knee at sorted index 18 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.93 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 61 | -129.1 | 765.0 | 350.0 | 775.8 |
| 2 | 26 | 464.3 | 813.6 | 254.2 | 936.8 |
| 3 | 100 | 860.4 | 38.2 | 807.5 | 861.3 |
| 4 | 8 | 935.6 | -1042.6 | 80.2 | 1400.8 |
| 5 | 31 | 334.2 | -754.5 | 216.3 | 825.2 |
| 6 | 18 | 34.7 | -1680.9 | 218.4 | 1681.3 |
| 7 | 10 | -545.3 | -1707.7 | 129.6 | 1792.7 |
| 8 | 9 | -756.1 | -1404.9 | 198.1 | 1595.4 |
| 9 | 37 | -800.5 | -640.6 | 406.4 | 1025.3 |
| 10 | 43 | -658.5 | -17.3 | 216.8 | 658.7 |
| 11 | 25 | -854.9 | 467.6 | 224.0 | 974.4 |
| 12 | 5 | -885.1 | 1074.7 | 70.6 | 1392.3 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
