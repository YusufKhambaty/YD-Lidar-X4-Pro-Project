# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_6.csv`

**Generated:** 2026-06-21 00:31:25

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

- **Algorithm execution time:** 0.3182 seconds (RANSAC core only)
- Total points in scan: 406
- Total RANSAC trials across all lines: 14711
- Lines successfully extracted: 13
- Points left unassigned: 117
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 832.83 | 184.47 | 67 | 167 | 0.1650 | 0.458 | 0.0041 |
| 2 | 1680.03 | 273.90 | 40 | 329 | 0.1180 | 0.630 | 0.0090 |
| 3 | 864.56 | 8.67 | 23 | 776 | 0.0769 | 0.399 | 0.0172 |
| 4 | 872.07 | 5.62 | 22 | 723 | 0.0797 | 0.415 | 0.0164 |
| 5 | 663.75 | 184.38 | 22 | 612 | 0.0866 | 0.310 | 0.0134 |
| 6 | 839.57 | 184.15 | 19 | 685 | 0.0819 | 0.311 | 0.0144 |
| 7 | 828.85 | 5.31 | 16 | 814 | 0.0751 | 0.314 | 0.0172 |
| 8 | 1681.92 | 94.84 | 16 | 696 | 0.0812 | 0.542 | 0.0140 |
| 9 | 1071.27 | 65.95 | 15 | 669 | 0.0829 | 0.364 | 0.0138 |
| 10 | 890.73 | 2.25 | 13 | 809 | 0.0783 | 0.490 | 0.0166 |
| 11 | 1679.86 | 274.10 | 12 | 844 | 0.0784 | 0.561 | 0.0170 |
| 12 | 859.12 | 4.98 | 13 | 540 | 0.0922 | 0.440 | 0.0110 |
| 13 | 665.29 | 183.59 | 11 | 622 | 0.0859 | 0.257 | 0.0130 |
