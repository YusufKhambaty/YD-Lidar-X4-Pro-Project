# SMF Line Extraction Report

**Experiment:** `test_environment_9_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_9_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_9.csv` |
| Run timestamp | 2026-07-01 23:31:50 |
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
| Split phase | 357.7 |
| Merge phase | 14.9 |
| **Total SMF** | **372.5** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -830.7 | 2.91 | -791.3 | -794.9 | -827.3 | -87.8 | 708.0 | 921.8 | 46 | 0.5196 | inward | GOOD |
| 2 | -763.7 | 63.09 | -162.9 | -773.8 | -538.0 | -583.4 | 420.6 | 763.8 | 37 | 0.4896 | inward | GOOD |
| 3 | 1681.9 | -88.02 | -279.6 | -1692.5 | 153.2 | -1677.6 | 433.0 | 1686.2 | 18 | 0.4036 | outward | EXCELLENT |
| 4 | -830.3 | 2.86 | -837.3 | 118.1 | -901.0 | 1392.5 | 1275.9 | 1151.5 | 59 | 1.8739 | inward | MARGINAL |
| 5 | -1237.9 | -13.95 | -916.8 | 1444.3 | -871.8 | 1625.6 | 186.7 | 1776.5 | 6 | 323.9428 | inward | MARGINAL |
| 6 | -1697.8 | -84.93 | -819.6 | 1631.8 | -621.1 | 1649.4 | 199.2 | 1791.8 | 8 | 7.0223 | inward | MARGINAL |
| 7 | 628.1 | 69.26 | -146.1 | 726.9 | -240.4 | 762.6 | 100.8 | 769.4 | 8 | 16.8470 | outward | MARGINAL |
| 8 | -714.0 | -65.97 | -129.5 | 724.1 | 82.2 | 818.4 | 231.8 | 771.6 | 20 | 12.9651 | inward | MARGINAL |
| 9 | -611.9 | -53.62 | 95.3 | 830.2 | 182.6 | 894.4 | 108.4 | 873.4 | 7 | 0.4215 | inward | GOOD |
| 10 | 709.0 | 34.85 | 290.7 | 823.4 | 220.0 | 924.9 | 123.7 | 910.7 | 8 | 502.1660 | outward | MARGINAL |
| 11 | 804.7 | 75.16 | 369.1 | 734.6 | 271.4 | 760.5 | 101.2 | 813.3 | 9 | 211.1853 | outward | MARGINAL |
| 12 | 906.6 | 3.20 | 845.7 | 1113.6 | 825.4 | 1475.2 | 362.1 | 1540.7 | 10 | 0.1841 | outward | EXCELLENT |
| 13 | 847.8 | 0.95 | 846.9 | 64.4 | 830.1 | 1074.1 | 1009.8 | 1013.5 | 56 | 20.2488 | outward | MARGINAL |
| 14 | 601.0 | -36.61 | 139.9 | -819.4 | 194.8 | -745.6 | 92.0 | 800.2 | 7 | 264.4987 | outward | MARGINAL |
| 15 | 771.9 | -86.20 | 225.7 | -758.6 | 549.8 | -737.0 | 324.8 | 842.3 | 24 | 0.3462 | outward | GOOD |
| 16 | 863.8 | 2.64 | 899.9 | -761.4 | 862.4 | 52.0 | 814.3 | 949.8 | 52 | 13.0476 | outward | MARGINAL |
| 17 | -880.7 | 80.77 | 1295.9 | -1102.8 | 907.6 | -1039.7 | 393.5 | 1536.7 | 9 | 1711.6513 | inward | MARGINAL |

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
