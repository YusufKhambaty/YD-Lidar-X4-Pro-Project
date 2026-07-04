# SMF Line Extraction Report

**Experiment:** `test_environment_3_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_3_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_3.csv` |
| Run timestamp | 2026-06-21 00:19:28 |
| Valid Cartesian points | 405 |
| Segments extracted | 14 |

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
| Split phase | 404.6 |
| Merge phase | 58.7 |
| **Total SMF** | **463.2** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -831.9 | 4.59 | -769.1 | -815.9 | -947.2 | 1404.3 | 2227.3 | 907.2 | 120 | 1.6953 | inward | MARGINAL |
| 2 | -764.7 | 65.48 | -139.1 | -777.1 | -523.6 | -601.6 | 422.6 | 764.8 | 37 | 0.7078 | inward | GOOD |
| 3 | 1678.6 | -86.16 | -227.7 | -1697.7 | 283.5 | -1663.4 | 512.4 | 1680.8 | 21 | 0.3726 | outward | EXCELLENT |
| 4 | -1751.4 | -77.47 | -902.8 | 1593.5 | -784.3 | 1619.9 | 121.4 | 1814.7 | 6 | 27.5526 | inward | MARGINAL |
| 5 | -1677.2 | -85.60 | -755.5 | 1624.0 | -350.6 | 1655.2 | 406.1 | 1730.4 | 16 | 5.4553 | inward | MARGINAL |
| 6 | -1608.5 | -87.34 | -213.0 | 1600.3 | 303.9 | 1624.3 | 517.4 | 1613.0 | 21 | 6.7046 | inward | MARGINAL |
| 7 | -1436.9 | -72.02 | 333.5 | 1618.9 | 570.3 | 1695.7 | 249.0 | 1717.8 | 9 | 217.1232 | inward | MARGINAL |
| 8 | 1793.0 | 80.14 | 723.7 | 1694.1 | 594.3 | 1716.6 | 131.4 | 1828.3 | 6 | 471.0972 | outward | MARGINAL |
| 9 | 870.8 | 5.55 | 826.9 | 494.7 | 739.0 | 1399.3 | 908.8 | 1228.8 | 37 | 17.7883 | outward | MARGINAL |
| 10 | 863.6 | 8.71 | 891.3 | -114.5 | 812.1 | 402.5 | 523.1 | 863.8 | 40 | 1.3937 | outward | MARGINAL |
| 11 | 708.4 | -66.30 | 865.0 | -394.0 | 969.9 | -348.0 | 114.5 | 989.6 | 7 | 171.5011 | outward | MARGINAL |
| 12 | 1137.0 | 1.72 | 1148.8 | -377.5 | 1143.2 | -192.2 | 185.4 | 1180.9 | 11 | 1.5512 | outward | MARGINAL |
| 13 | 758.7 | -87.14 | 188.4 | -750.3 | 576.2 | -730.9 | 388.3 | 833.5 | 29 | 14.6330 | outward | MARGINAL |
| 14 | 814.5 | 6.45 | 942.8 | -1088.6 | 868.3 | -429.8 | 663.0 | 1181.7 | 28 | 8.4428 | outward | MARGINAL |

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
