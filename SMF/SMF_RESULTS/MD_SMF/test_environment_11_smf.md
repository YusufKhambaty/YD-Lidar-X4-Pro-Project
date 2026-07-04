# SMF Line Extraction Report

**Experiment:** `test_environment_11_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_11_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_11.csv` |
| Run timestamp | 2026-07-01 23:40:29 |
| Valid Cartesian points | 381 |
| Segments extracted | 24 |

## Algorithm Parameters

| Parameter | Value |
|---|---|
| Calibration model | y_hat = 1.0037 x mu + 5.0307 |
| sigma_max | 22.8929 mm^2 |
| sigma_max derivation | mean((3 x sigma_i)^2) across 29 RGB-127 positions -- validated against f^2 (perpendicular distance) only, not full d^2 |
| Fuzziness exponent m | 2.0 |
| Min support points | 5 |
| Max range | 4910 mm (calibrated envelope) |

## Execution Time

> Timing covers the SMF algorithm only (split phase + merge phase).
> Preprocessing, Cartesian conversion, and file saving are excluded.

| Phase | Time (ms) |
|---|---:|
| Split phase | 1115.0 |
| Merge phase | 49.7 |
| **Total SMF** | **1164.8** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | 1681.2 | -87.47 | -530.0 | -1706.3 | 252.8 | -1671.7 | 783.6 | 1694.7 | 16 | 2.1061 | outward | GOOD |
| 2 | 1698.2 | -89.32 | -744.0 | -1707.1 | -559.0 | -1704.9 | 185.0 | 1826.2 | 6 | 1850.5599 | outward | MARGINAL |
| 3 | -269.5 | -18.43 | -794.9 | -1532.4 | -668.0 | -1151.6 | 401.3 | 1528.4 | 9 | 4122.6254 | inward | MARGINAL |
| 4 | -930.9 | 29.50 | -95.1 | -1722.2 | -341.2 | -1287.2 | 499.8 | 1520.4 | 8 | 6559.7852 | inward | MARGINAL |
| 5 | -829.6 | 2.66 | -781.9 | -1046.6 | -815.3 | -328.1 | 719.2 | 1053.6 | 30 | 0.6129 | inward | GOOD |
| 6 | 776.6 | -88.56 | -793.3 | -796.8 | -167.7 | -781.0 | 625.8 | 923.7 | 8 | 2009.1966 | outward | MARGINAL |
| 7 | -658.6 | 2.84 | -647.8 | -232.3 | -669.2 | 199.2 | 432.1 | 658.7 | 43 | 0.3541 | inward | GOOD |
| 8 | -830.2 | 2.88 | -845.1 | 273.7 | -889.0 | 1145.2 | 872.6 | 1120.3 | 30 | 1.6327 | inward | MARGINAL |
| 9 | 490.5 | 78.43 | -345.7 | 571.5 | -426.4 | 588.0 | 82.4 | 696.5 | 7 | 136.4713 | outward | MARGINAL |
| 10 | -516.4 | -19.89 | -332.7 | 598.3 | -204.3 | 953.3 | 377.5 | 820.9 | 22 | 14.0054 | inward | MARGINAL |
| 11 | 670.8 | 50.09 | -77.3 | 939.2 | -174.3 | 1020.5 | 126.6 | 987.9 | 8 | 376.8668 | outward | MARGINAL |
| 12 | 501.6 | 39.28 | 61.7 | 716.9 | -7.7 | 801.8 | 109.7 | 759.8 | 7 | 6.8550 | outward | MARGINAL |
| 13 | 711.5 | 78.31 | 147.9 | 696.0 | 73.9 | 711.3 | 75.6 | 712.3 | 8 | 6.2237 | outward | MARGINAL |
| 14 | -393.4 | -46.36 | 161.0 | 697.1 | 224.1 | 757.2 | 87.1 | 752.2 | 5 | 9.7518 | inward | MARGINAL |
| 15 | 881.5 | 32.24 | 415.0 | 994.4 | 379.3 | 1051.1 | 67.0 | 1097.1 | 5 | 233.2946 | outward | MARGINAL |
| 16 | 801.4 | 27.80 | 447.7 | 869.3 | 411.5 | 937.8 | 77.5 | 1000.5 | 5 | 5.1095 | outward | MARGINAL |
| 17 | 678.9 | 15.94 | 498.1 | 728.2 | 460.9 | 858.7 | 135.7 | 927.1 | 8 | 0.6909 | outward | GOOD |
| 18 | 743.6 | 25.86 | 528.5 | 614.4 | 486.9 | 700.3 | 95.5 | 830.6 | 8 | 404.3579 | outward | MARGINAL |
| 19 | 856.5 | 1.61 | 844.3 | 445.0 | 833.1 | 845.2 | 400.4 | 1058.1 | 21 | 18.4877 | outward | MARGINAL |
| 20 | 839.3 | 0.26 | 838.2 | 240.9 | 835.4 | 845.3 | 604.4 | 997.6 | 29 | 7.3125 | outward | MARGINAL |
| 21 | 857.8 | 3.29 | 902.8 | -757.4 | 834.7 | 426.7 | 1186.0 | 884.3 | 79 | 17.5514 | outward | MARGINAL |
| 22 | 714.3 | -51.20 | 134.1 | -808.7 | 213.3 | -745.0 | 101.6 | 796.1 | 8 | 284.5162 | outward | MARGINAL |
| 23 | 771.4 | -86.41 | 237.1 | -758.0 | 549.9 | -738.4 | 313.5 | 845.4 | 23 | 0.3915 | outward | GOOD |
| 24 | -894.8 | 81.47 | 1293.9 | -1098.9 | 906.2 | -1040.7 | 392.1 | 1534.5 | 9 | 1679.2779 | inward | MARGINAL |

### Column Definitions

| Column | Meaning |
|---|---|
| rho | Perpendicular distance from sensor origin to the infinite line (mm) |
| alpha | Angle of the line normal vector (degrees) |
| Start X / Y | Cartesian coordinates of the first endpoint (mm) |
| End X / Y | Cartesian coordinates of the second endpoint (mm) |
| Length | Visible extent of the detected surface (mm) |
| Dist | Distance from sensor origin to segment midpoint (mm) |
| Pts | Number of raw scan points assigned to this segment |
| sigma | Mean perpendicular-distance-squared (f^2) across support points, mm^2 -- NOT the full d^2=f^2+g^2 used for fuzzy membership, since g^2 scales with wall length and would make sigma_max meaningless for split/merge validation |
| Normal | Whether the line normal points toward or away from the sensor |
| Fit | EXCELLENT = within 1-sigma noise band / GOOD = within 3-sigma / MARGINAL = exceeds 3-sigma |
