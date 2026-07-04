# SMF Line Extraction Report

**Experiment:** `test_environment_6_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_6_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_6.csv` |
| Run timestamp | 2026-06-21 00:21:34 |
| Valid Cartesian points | 406 |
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
| Split phase | 389.2 |
| Merge phase | 74.8 |
| **Total SMF** | **464.0** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -834.7 | 4.68 | -695.6 | -1733.9 | -814.9 | -276.3 | 1462.5 | 1257.2 | 58 | 16.9508 | inward | MARGINAL |
| 2 | 1679.1 | -86.04 | -630.4 | -1726.8 | 873.6 | -1622.6 | 1507.6 | 1679.1 | 57 | 9.4237 | outward | MARGINAL |
| 3 | -663.8 | 4.10 | -651.6 | -194.4 | -681.4 | 221.8 | 417.2 | 666.6 | 41 | 0.6705 | inward | MARGINAL |
| 4 | -834.4 | 4.40 | -860.2 | 302.4 | -942.9 | 1378.0 | 1078.8 | 1232.4 | 43 | 2.0120 | inward | MARGINAL |
| 5 | -1503.0 | -25.55 | -976.3 | 1442.7 | -884.4 | 1635.0 | 213.1 | 1798.2 | 8 | 1155.5482 | inward | MARGINAL |
| 6 | -1685.4 | -84.43 | -818.0 | 1613.7 | -352.3 | 1659.1 | 467.8 | 1737.8 | 18 | 12.0619 | inward | MARGINAL |
| 7 | 343.4 | 23.46 | -152.1 | 1213.1 | -327.9 | 1618.1 | 441.5 | 1435.8 | 6 | 421.1968 | outward | MARGINAL |
| 8 | 1076.6 | 66.57 | 176.7 | 1096.8 | -101.8 | 1217.4 | 303.5 | 1157.7 | 17 | 8.4934 | outward | MARGINAL |
| 9 | -1551.2 | -80.65 | 307.0 | 1622.6 | 464.1 | 1648.5 | 159.1 | 1680.4 | 7 | 26.2308 | inward | MARGINAL |
| 10 | 1776.7 | 81.85 | 723.4 | 1691.2 | 514.1 | 1721.2 | 211.5 | 1814.9 | 9 | 613.6284 | outward | MARGINAL |
| 11 | 872.4 | 5.62 | 828.3 | 491.0 | 720.8 | 1584.6 | 1098.9 | 1294.9 | 36 | 10.5701 | outward | MARGINAL |
| 12 | 841.1 | 3.72 | 819.0 | 367.6 | 765.5 | 1190.7 | 824.9 | 1111.2 | 18 | 19.9892 | outward | MARGINAL |
| 13 | 864.9 | 8.78 | 892.4 | -111.8 | 820.7 | 353.1 | 470.4 | 865.0 | 36 | 1.2187 | outward | GOOD |
| 14 | 831.2 | 5.18 | 944.0 | -1206.9 | 868.2 | -370.8 | 839.6 | 1201.4 | 35 | 21.7862 | outward | MARGINAL |
| 15 | 1138.9 | 1.44 | 1148.7 | -374.5 | 1144.5 | -207.3 | 167.2 | 1182.9 | 10 | 0.2933 | outward | GOOD |
| 16 | 832.8 | 4.64 | 951.5 | -1428.1 | 874.6 | -480.9 | 950.3 | 1320.9 | 13 | 8.2839 | outward | MARGINAL |
| 17 | 898.0 | 1.94 | 953.1 | -1608.2 | 948.6 | -1477.1 | 131.2 | 1812.2 | 5 | 796.3274 | outward | MARGINAL |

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
