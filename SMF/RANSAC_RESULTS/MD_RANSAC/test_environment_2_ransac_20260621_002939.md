# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_2.csv`

**Generated:** 2026-06-21 00:29:41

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

- **Algorithm execution time:** 0.2571 seconds (RANSAC core only)
- Total points in scan: 407
- Total RANSAC trials across all lines: 12032
- Lines successfully extracted: 16
- Points left unassigned: 80
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 832.14 | 184.71 | 69 | 158 | 0.1695 | 0.426 | 0.0044 |
| 2 | 832.47 | 184.60 | 32 | 512 | 0.0947 | 0.355 | 0.0121 |
| 3 | 862.49 | 7.83 | 31 | 447 | 0.1013 | 0.382 | 0.0107 |
| 4 | 770.43 | 274.37 | 26 | 513 | 0.0945 | 0.282 | 0.0113 |
| 5 | 1607.05 | 93.48 | 20 | 712 | 0.0803 | 0.664 | 0.0147 |
| 6 | 832.58 | 184.81 | 18 | 744 | 0.0786 | 0.475 | 0.0152 |
| 7 | 869.28 | 5.64 | 20 | 511 | 0.0948 | 0.458 | 0.0108 |
| 8 | 1680.78 | 95.09 | 18 | 517 | 0.0942 | 0.580 | 0.0109 |
| 9 | 828.10 | 5.64 | 15 | 611 | 0.0867 | 0.387 | 0.0127 |
| 10 | 830.73 | 184.58 | 16 | 447 | 0.1013 | 0.360 | 0.0100 |
| 11 | 871.33 | 5.92 | 13 | 548 | 0.0915 | 0.273 | 0.0118 |
| 12 | 767.92 | 273.43 | 13 | 452 | 0.1008 | 0.398 | 0.0090 |
| 13 | 888.65 | 2.49 | 11 | 510 | 0.0948 | 0.427 | 0.0097 |
| 14 | 832.38 | 184.51 | 8 | 792 | 0.0762 | 0.226 | 0.0150 |
| 15 | 846.24 | 4.11 | 8 | 675 | 0.0825 | 0.326 | 0.0129 |
| 16 | 1678.41 | 274.64 | 9 | 449 | 0.1011 | 0.818 | 0.0088 |
