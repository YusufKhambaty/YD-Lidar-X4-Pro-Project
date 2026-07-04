# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_3.csv`

**Generated:** 2026-06-21 00:30:09

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer.

## Algorithm Parameters

- Calibration: `d_cal = 1.0037 * d_raw + 5.0307`
- Model points required (n): 2
- Error tolerance: 2.0 x sigma(distance), sigma interpolated from 29-point noise model
- Confidence (z): 0.99
- Minimum consensus threshold (t): 8
- Max lines cap: 20
- Consecutive failure limit: 5

## Execution Summary

- **Algorithm execution time:** 0.2776 seconds (RANSAC core only)
- Total points in scan: 405
- Total RANSAC trials across all lines: 14282
- Lines successfully extracted: 16
- Points left unassigned: 84
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 832.01 | 184.65 | 67 | 166 | 0.1654 | 0.369 | 0.0039 |
| 2 | 764.75 | 245.46 | 27 | 720 | 0.0799 | 0.329 | 0.0158 |
| 3 | 863.17 | 8.44 | 29 | 528 | 0.0932 | 0.404 | 0.0111 |
| 4 | 832.92 | 184.42 | 27 | 501 | 0.0957 | 0.454 | 0.0101 |
| 5 | 766.97 | 274.38 | 22 | 623 | 0.0863 | 0.367 | 0.0119 |
| 6 | 1678.65 | 273.89 | 20 | 623 | 0.0858 | 0.493 | 0.0117 |
| 7 | 869.85 | 5.49 | 21 | 472 | 0.0986 | 0.451 | 0.0089 |
| 8 | 1604.45 | 93.94 | 20 | 423 | 0.1042 | 0.601 | 0.0081 |
| 9 | 832.06 | 184.80 | 15 | 604 | 0.0872 | 0.415 | 0.0117 |
| 10 | 1681.48 | 94.89 | 15 | 503 | 0.0955 | 0.679 | 0.0097 |
| 11 | 820.77 | 6.11 | 13 | 548 | 0.0915 | 0.378 | 0.0103 |
| 12 | 871.47 | 5.84 | 13 | 452 | 0.1008 | 0.398 | 0.0084 |
| 13 | 1141.61 | 0.97 | 8 | 966 | 0.0690 | 0.230 | 0.0176 |
| 14 | 1610.00 | 93.12 | 8 | 935 | 0.0741 | 0.727 | 0.0171 |
| 15 | 821.20 | 5.99 | 8 | 718 | 0.0800 | 0.326 | 0.0129 |
| 16 | 831.90 | 184.55 | 8 | 607 | 0.0870 | 0.322 | 0.0121 |
