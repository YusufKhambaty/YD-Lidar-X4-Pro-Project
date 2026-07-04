# SMF Line Extraction Report

**Experiment:** `test_environment_1_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_1_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_1.csv` |
| Run timestamp | 2026-06-21 00:15:13 |
| Valid Cartesian points | 413 |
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
| Split phase | 1698.8 |
| Merge phase | 56.6 |
| **Total SMF** | **1755.4** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | 1680.1 | -87.56 | -742.8 | -1713.3 | 795.5 | -1647.7 | 1539.6 | 1680.7 | 58 | 3.7683 | outward | GOOD |
| 2 | -833.4 | 2.94 | -760.6 | -1439.4 | -909.2 | 1453.6 | 2896.8 | 834.9 | 140 | 1.1684 | inward | GOOD |
| 3 | -1615.2 | -33.61 | -929.0 | 1520.3 | -842.7 | 1650.2 | 156.0 | 1816.0 | 6 | 425.4202 | inward | MARGINAL |
| 4 | -1680.4 | -86.65 | -792.8 | 1636.9 | -325.1 | 1664.2 | 468.5 | 1742.6 | 18 | 0.2102 | inward | EXCELLENT |
| 5 | 1345.7 | 64.28 | -173.1 | 1577.1 | -309.6 | 1642.8 | 151.4 | 1628.0 | 6 | 348.8281 | outward | MARGINAL |
| 6 | -1609.1 | -88.53 | -139.2 | 1606.1 | 487.0 | 1622.1 | 626.4 | 1623.4 | 25 | 3.6106 | inward | MARGINAL |
| 7 | 1221.3 | 19.01 | 788.4 | 1461.0 | 701.1 | 1714.2 | 267.8 | 1753.6 | 9 | 956.9404 | outward | MARGINAL |
| 8 | 862.6 | 3.59 | 868.3 | -64.1 | 776.0 | 1407.2 | 1474.3 | 1061.5 | 67 | 16.4173 | outward | MARGINAL |
| 9 | 954.9 | 16.16 | 860.3 | 462.2 | 826.1 | 580.1 | 122.8 | 991.2 | 9 | 40.3743 | outward | MARGINAL |
| 10 | 825.4 | 4.00 | 906.3 | -1128.7 | 855.8 | -406.0 | 724.4 | 1168.4 | 32 | 17.1291 | outward | MARGINAL |
| 11 | 872.2 | 4.14 | 886.4 | -164.8 | 772.7 | 1407.0 | 1575.9 | 1036.3 | 37 | 15.5543 | outward | MARGINAL |
| 12 | 1239.9 | 7.18 | 1310.6 | -483.9 | 1282.9 | -263.5 | 222.1 | 1349.5 | 11 | 6.1892 | outward | MARGINAL |
| 13 | 904.8 | 0.06 | 906.4 | -1464.4 | 906.0 | -1166.7 | 297.7 | 1597.5 | 8 | 2.1191 | outward | GOOD |
| 14 | 1467.0 | -24.31 | 860.6 | -1658.5 | 923.0 | -1520.3 | 151.7 | 1822.5 | 6 | 728.5799 | outward | MARGINAL |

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
