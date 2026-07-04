# Sequential RANSAC Line Extraction Report

**Input scan:** `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_11.csv`

**Generated:** 2026-07-01 23:44:41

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

- **Algorithm execution time:** 0.2418 seconds (RANSAC core only)
- Total points in scan: 381
- Total RANSAC trials across all lines: 33016
- Lines successfully extracted: 16
- Points left unassigned: 122
- Stopping reason: consecutive_failures

## Extracted Lines

| Line | rho (mm) | alpha (deg) | Inliers | Trials | Final w | Dispersion RMS (mm) | Time (s) |
|---|---|---|---|---|---|---|---|
| 1 | 830.38 | 182.78 | 31 | 694 | 0.0814 | 0.392 | 0.0058 |
| 2 | 658.69 | 182.77 | 26 | 833 | 0.0743 | 0.280 | 0.0065 |
| 3 | 859.08 | 4.50 | 27 | 698 | 0.0833 | 0.401 | 0.0055 |
| 4 | 771.49 | 273.59 | 22 | 837 | 0.0741 | 0.344 | 0.0060 |
| 5 | 831.61 | 182.78 | 23 | 657 | 0.0836 | 0.329 | 0.0047 |
| 6 | 855.36 | 3.39 | 20 | 729 | 0.0794 | 0.420 | 0.0055 |
| 7 | 1681.46 | 272.55 | 18 | 763 | 0.0776 | 0.713 | 0.0054 |
| 8 | 849.50 | 1.06 | 15 | 936 | 0.0701 | 0.318 | 0.0066 |
| 9 | 863.85 | 2.05 | 14 | 1033 | 0.0704 | 0.272 | 0.0075 |
| 10 | 829.81 | 183.08 | 12 | 1093 | 0.0649 | 0.390 | 0.0078 |
| 11 | 659.15 | 182.43 | 10 | 1376 | 0.0578 | 0.268 | 0.0097 |
| 12 | 873.59 | 0.51 | 11 | 1009 | 0.0675 | 0.265 | 0.0071 |
| 13 | 509.88 | 160.87 | 9 | 1312 | 0.0592 | 0.264 | 0.0099 |
| 14 | 658.30 | 183.12 | 7 | 1920 | 0.0490 | 0.345 | 0.0140 |
| 15 | 692.25 | 17.13 | 7 | 1737 | 0.0515 | 0.353 | 0.0122 |
| 16 | 523.75 | 159.11 | 7 | 1562 | 0.0543 | 0.459 | 0.0109 |
