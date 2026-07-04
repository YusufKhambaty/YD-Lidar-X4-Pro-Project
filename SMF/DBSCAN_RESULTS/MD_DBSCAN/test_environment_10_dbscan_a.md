# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_10_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_10_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_10.csv` |
| Run timestamp | 2026-06-23 00:47:23 |
| Valid Cartesian points | 386 |
| Clusters found | 10 |
| Noise points | 23 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 65.3987 mm |
| Eps source | auto — k-dist knee at sorted index 43 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **4.18 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 47 | -48.9 | 820.4 | 289.3 | 821.8 |
| 2 | 12 | 256.3 | 600.8 | 60.4 | 653.2 |
| 3 | 106 | 858.5 | 112.7 | 950.9 | 865.9 |
| 4 | 8 | 945.8 | -1033.2 | 81.6 | 1400.7 |
| 5 | 31 | 342.9 | -752.2 | 218.6 | 826.7 |
| 6 | 21 | -8.2 | -1682.9 | 256.0 | 1682.9 |
| 7 | 36 | -349.9 | -678.7 | 204.8 | 763.6 |
| 8 | 46 | -810.5 | -412.8 | 394.8 | 909.6 |
| 9 | 51 | -857.0 | 531.5 | 566.8 | 1008.4 |
| 10 | 5 | -878.2 | 1607.5 | 72.0 | 1831.8 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
