# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_9.csv`

**Generated:** 2026-07-01 23:43:20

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

- **Algorithm execution time:** 0.1625 seconds (RANSAC core only)
- Total points in scan: 392
- Total RANSAC trials across all lines: 23903
- Lines successfully extracted: 17
- Points left unassigned: 103
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 830.42 | 182.84 | 68 | 151 | 0.1735 | 0.442 | 0.0013 |
| 2 | 763.65 | 243.12 | 27 | 661 | 0.0833 | 0.353 | 0.0052 |
| 3 | 856.25 | 3.39 | 28 | 516 | 0.0943 | 0.382 | 0.0036 |
| 4 | 771.57 | 273.77 | 22 | 687 | 0.0818 | 0.305 | 0.0045 |
| 5 | 845.89 | 0.72 | 18 | 865 | 0.0729 | 0.327 | 0.0058 |
| 6 | 830.05 | 182.94 | 17 | 834 | 0.0742 | 0.307 | 0.0056 |
| 7 | 1681.12 | 272.29 | 16 | 807 | 0.0755 | 0.732 | 0.0055 |
| 8 | 858.54 | 5.34 | 15 | 784 | 0.0765 | 0.341 | 0.0054 |
| 9 | 868.68 | 1.54 | 14 | 768 | 0.0773 | 0.324 | 0.0050 |
| 10 | 854.55 | 3.39 | 11 | 1060 | 0.0659 | 0.445 | 0.0070 |
| 11 | 836.92 | 181.88 | 10 | 1201 | 0.0641 | 0.332 | 0.0079 |
| 12 | 674.08 | 120.79 | 8 | 1532 | 0.0548 | 0.376 | 0.0101 |
| 13 | 763.78 | 243.54 | 7 | 1788 | 0.0507 | 0.205 | 0.0117 |
| 14 | 724.29 | 112.48 | 7 | 1611 | 0.0534 | 0.307 | 0.0106 |
| 15 | 910.51 | 3.39 | 7 | 1443 | 0.0565 | 0.342 | 0.0099 |
| 16 | 831.54 | 182.91 | 7 | 1285 | 0.0598 | 0.222 | 0.0083 |
| 17 | 885.89 | 356.81 | 7 | 1135 | 0.0636 | 0.294 | 0.0082 |
