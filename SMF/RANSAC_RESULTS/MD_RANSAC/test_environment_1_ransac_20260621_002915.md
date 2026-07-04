# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_1.csv`

**Generated:** 2026-06-21 00:29:16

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

- **Algorithm execution time:** 0.2180 seconds (RANSAC core only)
- Total points in scan: 413
- Total RANSAC trials across all lines: 10618
- Lines successfully extracted: 16
- Points left unassigned: 70
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 833.54 | 182.92 | 75 | 138 | 0.1816 | 0.392 | 0.0033 |
| 2 | 1680.35 | 272.35 | 44 | 283 | 0.1302 | 0.679 | 0.0064 |
| 3 | 833.35 | 183.08 | 43 | 213 | 0.1463 | 0.417 | 0.0048 |
| 4 | 863.50 | 5.15 | 26 | 427 | 0.1036 | 0.427 | 0.0088 |
| 5 | 873.18 | 4.10 | 19 | 644 | 0.0844 | 0.356 | 0.0129 |
| 6 | 1679.86 | 93.28 | 20 | 487 | 0.0971 | 0.518 | 0.0099 |
| 7 | 1606.56 | 91.89 | 17 | 549 | 0.0914 | 0.615 | 0.0110 |
| 8 | 821.73 | 4.22 | 16 | 512 | 0.0947 | 0.319 | 0.0104 |
| 9 | 832.27 | 182.90 | 15 | 477 | 0.0980 | 0.366 | 0.0098 |
| 10 | 856.77 | 3.43 | 13 | 517 | 0.0942 | 0.374 | 0.0105 |
| 11 | 1678.91 | 272.66 | 10 | 718 | 0.0800 | 0.516 | 0.0145 |
| 12 | 849.76 | 2.52 | 10 | 607 | 0.0870 | 0.429 | 0.0118 |
| 13 | 834.78 | 182.93 | 10 | 506 | 0.0952 | 0.273 | 0.0100 |
| 14 | 904.39 | 0.14 | 8 | 648 | 0.0842 | 0.498 | 0.0131 |
| 15 | 1606.85 | 94.80 | 8 | 659 | 0.0920 | 0.645 | 0.0134 |
| 16 | 879.15 | 4.77 | 9 | 353 | 0.1139 | 0.490 | 0.0069 |
