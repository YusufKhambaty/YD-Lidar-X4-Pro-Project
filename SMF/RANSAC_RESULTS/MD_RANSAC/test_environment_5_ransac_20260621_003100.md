# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_5.csv`

**Generated:** 2026-06-21 00:31:02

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

- **Algorithm execution time:** 0.3415 seconds (RANSAC core only)
- Total points in scan: 385
- Total RANSAC trials across all lines: 13732
- Lines successfully extracted: 16
- Points left unassigned: 82
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 832.50 | 184.42 | 55 | 224 | 0.1429 | 0.379 | 0.0057 |
| 2 | 832.00 | 184.79 | 34 | 432 | 0.1030 | 0.313 | 0.0097 |
| 3 | 764.75 | 245.42 | 30 | 447 | 0.1014 | 0.258 | 0.0095 |
| 4 | 864.77 | 8.78 | 27 | 445 | 0.1015 | 0.402 | 0.0101 |
| 5 | 871.09 | 5.55 | 19 | 727 | 0.0795 | 0.347 | 0.0156 |
| 6 | 768.01 | 274.68 | 20 | 555 | 0.0909 | 0.351 | 0.0139 |
| 7 | 1679.45 | 274.18 | 18 | 567 | 0.0900 | 0.523 | 0.0127 |
| 8 | 1679.45 | 94.64 | 16 | 594 | 0.0879 | 0.561 | 0.0232 |
| 9 | 835.50 | 184.60 | 14 | 646 | 0.0843 | 0.283 | 0.0216 |
| 10 | 1605.39 | 93.88 | 14 | 541 | 0.0921 | 0.615 | 0.0128 |
| 11 | 827.15 | 5.37 | 14 | 446 | 0.1014 | 0.346 | 0.0090 |
| 12 | 884.97 | 6.64 | 11 | 583 | 0.0887 | 0.351 | 0.0164 |
| 13 | 844.18 | 4.25 | 10 | 586 | 0.0885 | 0.401 | 0.0136 |
| 14 | 1139.15 | 1.50 | 7 | 995 | 0.0680 | 0.241 | 0.0265 |
| 15 | 832.09 | 184.58 | 7 | 864 | 0.0729 | 0.228 | 0.0167 |
| 16 | 1609.78 | 92.65 | 7 | 743 | 0.0787 | 0.569 | 0.0142 |
