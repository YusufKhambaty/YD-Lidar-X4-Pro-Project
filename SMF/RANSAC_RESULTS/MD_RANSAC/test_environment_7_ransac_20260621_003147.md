# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_7.csv`

**Generated:** 2026-06-21 00:31:48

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

- **Algorithm execution time:** 0.2537 seconds (RANSAC core only)
- Total points in scan: 415
- Total RANSAC trials across all lines: 10974
- Lines successfully extracted: 16
- Points left unassigned: 72
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 320.02 | 98.04 | 78 | 129 | 0.1880 | 0.219 | 0.0037 |
| 2 | 321.20 | 97.45 | 48 | 225 | 0.1424 | 0.236 | 0.0049 |
| 3 | 807.71 | 187.39 | 30 | 426 | 0.1038 | 0.288 | 0.0091 |
| 4 | 818.89 | 8.31 | 24 | 535 | 0.0927 | 0.325 | 0.0113 |
| 5 | 320.63 | 98.04 | 24 | 440 | 0.1021 | 0.146 | 0.0083 |
| 6 | 918.42 | 279.05 | 22 | 422 | 0.1043 | 0.440 | 0.0080 |
| 7 | 306.05 | 277.58 | 22 | 338 | 0.1164 | 0.244 | 0.0065 |
| 8 | 286.15 | 279.08 | 15 | 569 | 0.0898 | 0.274 | 0.0112 |
| 9 | 192.38 | 188.63 | 12 | 737 | 0.0789 | 0.224 | 0.0154 |
| 10 | 221.64 | 5.93 | 11 | 744 | 0.0786 | 0.262 | 0.0139 |
| 11 | 820.51 | 8.27 | 11 | 632 | 0.0853 | 0.418 | 0.0117 |
| 12 | 336.65 | 271.40 | 11 | 539 | 0.0932 | 0.206 | 0.0097 |
| 13 | 293.34 | 278.49 | 11 | 434 | 0.1028 | 0.232 | 0.0090 |
| 14 | 282.20 | 276.37 | 8 | 661 | 0.0833 | 0.220 | 0.0122 |
| 15 | 806.21 | 186.52 | 8 | 555 | 0.0909 | 0.324 | 0.0178 |
| 16 | 319.55 | 98.09 | 8 | 459 | 0.1000 | 0.131 | 0.0187 |
