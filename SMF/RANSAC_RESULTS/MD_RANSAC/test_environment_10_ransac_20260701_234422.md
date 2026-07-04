# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_10.csv`

**Generated:** 2026-07-01 23:44:23

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer.

## Algorithm Parameters

- Calibration: `d_cal = 1.0037 * d_raw + 5.0307`
- Model points required (n): 2
- Error tolerance: 2.0 x sigma(distance), sigma interpolated from 29-point noise model
- Confidence (z): 0.99
- Minimum consensus threshold (t): 7
- Max lines cap: 20
- Consecutive failure limit: 5

## Execution Summary

- **Algorithm execution time:** 0.1184 seconds (RANSAC core only)
- Total points in scan: 386
- Total RANSAC trials across all lines: 17583
- Lines successfully extracted: 15
- Points left unassigned: 101
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 830.08 | 182.78 | 61 | 183 | 0.1580 | 0.358 | 0.0015 |
| 2 | 763.58 | 243.17 | 29 | 577 | 0.0892 | 0.239 | 0.0046 |
| 3 | 859.12 | 4.40 | 26 | 595 | 0.0878 | 0.372 | 0.0041 |
| 4 | 770.96 | 273.50 | 24 | 581 | 0.0889 | 0.414 | 0.0040 |
| 5 | 828.51 | 182.80 | 24 | 482 | 0.0976 | 0.382 | 0.0033 |
| 6 | 847.66 | 0.86 | 19 | 627 | 0.0856 | 0.276 | 0.0046 |
| 7 | 1681.37 | 272.35 | 19 | 524 | 0.0936 | 0.439 | 0.0036 |
| 8 | 855.58 | 3.31 | 16 | 607 | 0.0870 | 0.377 | 0.0040 |
| 9 | 869.31 | 1.43 | 13 | 767 | 0.0774 | 0.324 | 0.0052 |
| 10 | 836.91 | 182.40 | 13 | 653 | 0.0839 | 0.271 | 0.0044 |
| 11 | 871.83 | 82.47 | 11 | 766 | 0.0775 | 0.426 | 0.0051 |
| 12 | 857.13 | 3.30 | 9 | 974 | 0.0687 | 0.288 | 0.0065 |
| 13 | 634.75 | 79.58 | 7 | 1397 | 0.0574 | 0.137 | 0.0089 |
| 14 | 854.36 | 6.71 | 7 | 1241 | 0.0609 | 0.250 | 0.0081 |
| 15 | 891.45 | 2.53 | 7 | 1094 | 0.0648 | 0.590 | 0.0073 |
