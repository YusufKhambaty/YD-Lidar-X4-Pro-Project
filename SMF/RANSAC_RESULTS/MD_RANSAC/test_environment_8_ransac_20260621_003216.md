# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_8.csv`

**Generated:** 2026-06-21 00:32:17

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

- **Algorithm execution time:** 0.2269 seconds (RANSAC core only)
- Total points in scan: 405
- Total RANSAC trials across all lines: 10466
- Lines successfully extracted: 15
- Points left unassigned: 76
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 320.98 | 98.70 | 51 | 289 | 0.1259 | 0.181 | 0.0068 |
| 2 | 326.95 | 336.41 | 50 | 229 | 0.1412 | 0.225 | 0.0050 |
| 3 | 321.53 | 97.74 | 46 | 199 | 0.1513 | 0.197 | 0.0041 |
| 4 | 306.24 | 215.16 | 39 | 200 | 0.1512 | 0.201 | 0.0041 |
| 5 | 304.26 | 216.61 | 23 | 416 | 0.1050 | 0.183 | 0.0087 |
| 6 | 320.13 | 98.24 | 18 | 544 | 0.0918 | 0.162 | 0.0124 |
| 7 | 326.30 | 336.39 | 16 | 568 | 0.0899 | 0.122 | 0.0171 |
| 8 | 918.03 | 279.28 | 17 | 416 | 0.1049 | 0.373 | 0.0091 |
| 9 | 218.21 | 6.62 | 13 | 571 | 0.0897 | 0.201 | 0.0123 |
| 10 | 303.91 | 215.59 | 10 | 801 | 0.0758 | 0.176 | 0.0162 |
| 11 | 319.89 | 98.50 | 10 | 684 | 0.0820 | 0.160 | 0.0134 |
| 12 | 231.01 | 4.99 | 10 | 576 | 0.0893 | 0.188 | 0.0111 |
| 13 | 304.85 | 215.55 | 9 | 590 | 0.0882 | 0.179 | 0.0113 |
| 14 | 192.31 | 188.96 | 9 | 490 | 0.0968 | 0.235 | 0.0095 |
| 15 | 327.16 | 336.25 | 8 | 506 | 0.0952 | 0.288 | 0.0097 |
