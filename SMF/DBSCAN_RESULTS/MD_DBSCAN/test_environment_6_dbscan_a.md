# DBSCAN Report — Option A (Pure Clustering)

**Experiment:** `test_environment_6_dbscan_a`

## Coordinate Convention

`x = dist * sin(angle)`,  `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) — matches the live GUI, SMF, and RANSAC scripts.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_6_dbscan_a` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\CSV\test_environment_6.csv` |
| Run timestamp | 2026-06-22 23:46:12 |
| Valid Cartesian points | 406 |
| Clusters found | 11 |
| Noise points | 44 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration | d_cal = 1.0037 x d_raw + 5.0307 |
| MinPts (= k) | 4 |
| Eps | 60.9985 mm |
| Eps source | auto — k-dist knee at sorted index 93 |

## Execution Time

> Timing covers the DBSCAN core only — excludes
> preprocessing, distance matrix build, k-dist computation,
> knee detection, plotting, and report writing.

| Phase | Time |
|---|---|
| **DBSCAN core** | **1.64 ms** |

## Cluster Summary

| Cluster | Points | Centroid X (mm) | Centroid Y (mm) | Spread (mm) | Sensor dist (mm) |
|---:|---:|---:|---:|---:|---:|
| 1 | 24 | -636.0 | 1630.7 | 329.1 | 1750.3 |
| 2 | 22 | -3.6 | 1175.0 | 217.6 | 1175.0 |
| 3 | 7 | 385.7 | 1633.7 | 80.1 | 1678.6 |
| 4 | 8 | 615.2 | 1712.0 | 106.8 | 1819.1 |
| 5 | 76 | 827.3 | 444.7 | 784.4 | 939.3 |
| 6 | 10 | 1146.5 | -290.1 | 84.4 | 1182.7 |
| 7 | 35 | 900.4 | -652.4 | 443.9 | 1112.0 |
| 8 | 63 | 118.8 | -1672.7 | 846.6 | 1676.9 |
| 9 | 43 | -786.3 | -625.7 | 468.5 | 1004.9 |
| 10 | 41 | -666.3 | 10.9 | 211.3 | 666.4 |
| 11 | 33 | -883.3 | 600.3 | 381.9 | 1068.0 |

### Column Definitions

| Column | Meaning |
|---|---|
| Points | Number of points in this cluster |
| Centroid X/Y | Mean X/Y of all cluster points (mm) |
| Spread | Maximum distance from centroid to any cluster point — approximate physical size of the cluster (mm) |
| Sensor dist | Euclidean distance from sensor origin to the cluster centroid (mm) |
