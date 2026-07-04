# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_4.csv`

**Generated:** 2026-06-21 00:30:30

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

- **Algorithm execution time:** 0.3816 seconds (RANSAC core only)
- Total points in scan: 392
- Total RANSAC trials across all lines: 15554
- Lines successfully extracted: 14
- Points left unassigned: 91
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 832.43 | 184.61 | 74 | 127 | 0.1888 | 0.353 | 0.0036 |
| 2 | 764.72 | 245.52 | 31 | 483 | 0.0975 | 0.373 | 0.0121 |
| 3 | 864.56 | 8.67 | 29 | 449 | 0.1010 | 0.369 | 0.0115 |
| 4 | 840.96 | 184.01 | 20 | 765 | 0.0775 | 0.399 | 0.0225 |
| 5 | 766.51 | 274.29 | 22 | 537 | 0.0924 | 0.415 | 0.0132 |
| 6 | 1678.60 | 274.00 | 20 | 535 | 0.0926 | 0.548 | 0.0199 |
| 7 | 873.35 | 5.86 | 18 | 544 | 0.0918 | 0.381 | 0.0136 |
| 8 | 1680.03 | 94.60 | 17 | 503 | 0.0955 | 0.461 | 0.0110 |
| 9 | 825.29 | 5.76 | 16 | 464 | 0.0994 | 0.324 | 0.0098 |
| 10 | 831.13 | 184.65 | 15 | 429 | 0.1034 | 0.311 | 0.0312 |
| 11 | 871.89 | 5.61 | 12 | 539 | 0.0923 | 0.384 | 0.0194 |
| 12 | 1603.81 | 93.98 | 13 | 500 | 0.1102 | 0.588 | 0.0098 |
| 13 | 864.87 | 9.06 | 7 | 1034 | 0.0667 | 0.212 | 0.0200 |
| 14 | 818.20 | 6.26 | 7 | 901 | 0.0714 | 0.330 | 0.0172 |
