# SMF Line Extraction Report

**Experiment:** `test_environment_2_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_2_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_2.csv` |
| Run timestamp | 2026-06-21 00:18:30 |
| Valid Cartesian points | 407 |
| Segments extracted | 15 |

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
| Split phase | 1815.5 |
| Merge phase | 72.1 |
| **Total SMF** | **1887.6** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -832.2 | 4.68 | -696.6 | -1690.1 | -949.2 | 1396.1 | 3096.5 | 836.0 | 144 | 1.8013 | inward | MARGINAL |
| 2 | 1699.5 | -87.30 | -682.3 | -1733.6 | -443.4 | -1722.3 | 239.1 | 1817.3 | 9 | 9.1195 | outward | MARGINAL |
| 3 | 770.6 | -85.79 | -165.6 | -784.9 | 396.9 | -743.4 | 563.9 | 772.9 | 47 | 1.5839 | outward | MARGINAL |
| 4 | -1764.8 | -48.13 | -984.5 | 1487.5 | -809.9 | 1644.0 | 234.5 | 1804.6 | 9 | 977.1062 | inward | MARGINAL |
| 5 | -1670.3 | -86.21 | -757.5 | 1623.9 | 678.4 | 1718.9 | 1439.0 | 1671.8 | 22 | 14.1064 | inward | MARGINAL |
| 6 | -1607.9 | -87.27 | -216.7 | 1599.4 | 323.9 | 1625.1 | 541.2 | 1613.1 | 22 | 8.9790 | inward | MARGINAL |
| 7 | -1507.4 | -77.23 | 351.1 | 1625.2 | 498.3 | 1658.6 | 151.0 | 1695.9 | 6 | 122.8715 | inward | MARGINAL |
| 8 | 871.6 | 5.73 | 826.9 | 489.3 | 703.6 | 1718.9 | 1235.7 | 1343.3 | 44 | 19.4704 | outward | MARGINAL |
| 9 | 863.1 | 7.72 | 888.7 | -130.3 | 809.2 | 456.1 | 591.7 | 864.4 | 44 | 3.0008 | outward | MARGINAL |
| 10 | 904.3 | -4.10 | 872.7 | -473.4 | 880.5 | -364.5 | 109.1 | 971.6 | 8 | 25.3297 | outward | MARGINAL |
| 11 | 818.2 | 6.34 | 942.5 | -1072.9 | 877.6 | -489.5 | 587.0 | 1199.4 | 24 | 13.4915 | outward | MARGINAL |
| 12 | 1243.2 | 2.00 | 1255.7 | -334.4 | 1252.1 | -231.5 | 103.0 | 1285.4 | 6 | 2.4708 | outward | MARGINAL |
| 13 | 907.1 | -63.57 | 1184.2 | -424.3 | 1271.4 | -381.0 | 97.4 | 1292.2 | 5 | 443.2402 | outward | MARGINAL |
| 14 | 887.8 | 2.55 | 948.8 | -1350.1 | 938.0 | -1108.1 | 242.2 | 1549.4 | 7 | 0.2794 | outward | GOOD |
| 15 | 909.7 | 1.68 | 957.2 | -1607.2 | 951.0 | -1395.6 | 211.7 | 1778.9 | 6 | 71.9922 | outward | MARGINAL |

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
