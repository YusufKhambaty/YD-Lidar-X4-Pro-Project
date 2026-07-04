# SMF Line Extraction Report

**Experiment:** `test_environment_4_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_4_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_4.csv` |
| Run timestamp | 2026-06-21 00:20:09 |
| Valid Cartesian points | 392 |
| Segments extracted | 17 |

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
| Split phase | 617.2 |
| Merge phase | 188.5 |
| **Total SMF** | **805.7** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -832.2 | 4.53 | -777.2 | -726.3 | -934.1 | 1253.6 | 1986.1 | 895.4 | 112 | 1.2637 | inward | MARGINAL |
| 2 | 1678.7 | -86.00 | -226.6 | -1698.6 | 288.9 | -1662.6 | 516.8 | 1680.9 | 21 | 0.3798 | outward | EXCELLENT |
| 3 | -764.8 | 65.39 | -138.9 | -777.6 | -524.7 | -600.8 | 424.4 | 764.9 | 37 | 0.3593 | inward | GOOD |
| 4 | -1045.2 | -4.46 | -947.0 | 1297.8 | -920.0 | 1644.1 | 347.4 | 1742.2 | 8 | 373.3245 | inward | MARGINAL |
| 5 | -1680.4 | -85.30 | -860.3 | 1615.4 | -338.4 | 1658.3 | 523.6 | 1743.1 | 20 | 0.8356 | inward | GOOD |
| 6 | 1518.4 | 79.19 | -202.3 | 1584.5 | -295.2 | 1602.2 | 94.6 | 1612.6 | 5 | 88.2397 | outward | MARGINAL |
| 7 | -180.6 | -4.67 | -92.4 | 1088.1 | -49.3 | 1616.3 | 530.0 | 1354.1 | 7 | 3333.2307 | inward | MARGINAL |
| 8 | 794.4 | 24.95 | 296.0 | 1247.0 | 112.6 | 1641.1 | 434.6 | 1458.4 | 6 | 7128.4865 | outward | MARGINAL |
| 9 | -1436.3 | -72.40 | 373.1 | 1625.2 | 522.6 | 1672.6 | 156.8 | 1708.7 | 6 | 52.8524 | inward | MARGINAL |
| 10 | 1814.1 | 64.96 | 742.2 | 1655.6 | 568.1 | 1736.9 | 192.1 | 1818.4 | 8 | 789.8766 | outward | MARGINAL |
| 11 | 876.3 | 5.91 | 830.7 | 485.9 | 740.1 | 1361.6 | 880.4 | 1212.5 | 37 | 22.2571 | outward | MARGINAL |
| 12 | 774.9 | -5.42 | 812.4 | 359.0 | 822.0 | 460.3 | 101.8 | 914.2 | 7 | 41.9654 | outward | MARGINAL |
| 13 | 865.2 | 9.46 | 900.0 | -137.4 | 819.7 | 344.5 | 488.5 | 866.1 | 37 | 8.9119 | outward | MARGINAL |
| 14 | 771.4 | -84.95 | 171.4 | -759.2 | 568.7 | -724.2 | 398.9 | 828.9 | 30 | 14.8251 | outward | MARGINAL |
| 15 | 820.8 | 6.12 | 943.8 | -1102.8 | 869.0 | -405.3 | 701.5 | 1179.0 | 30 | 15.9922 | outward | MARGINAL |
| 16 | 627.0 | -72.30 | 867.0 | -381.5 | 958.0 | -352.4 | 95.6 | 983.5 | 5 | 21.5307 | outward | MARGINAL |
| 17 | 1142.0 | 0.53 | 1145.6 | -381.3 | 1143.9 | -197.8 | 183.5 | 1180.8 | 11 | 6.4338 | outward | MARGINAL |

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
