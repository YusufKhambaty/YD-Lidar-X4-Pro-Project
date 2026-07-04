# SMF Line Extraction Report

**Experiment:** `test_environment_5_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_5_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_5.csv` |
| Run timestamp | 2026-06-21 00:21:07 |
| Valid Cartesian points | 385 |
| Segments extracted | 16 |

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
| Split phase | 457.6 |
| Merge phase | 81.8 |
| **Total SMF** | **539.4** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -833.2 | 4.60 | -770.6 | -811.2 | -925.5 | 1113.6 | 1931.1 | 861.4 | 113 | 2.5671 | inward | MARGINAL |
| 2 | -764.7 | 65.33 | -138.2 | -778.0 | -522.6 | -601.4 | 423.0 | 764.8 | 37 | 0.2997 | inward | GOOD |
| 3 | 1679.4 | -86.03 | -224.7 | -1699.0 | 293.3 | -1663.1 | 519.2 | 1681.4 | 21 | 0.7982 | outward | GOOD |
| 4 | 353.4 | -11.82 | 193.6 | -799.8 | 204.9 | -746.0 | 54.9 | 798.2 | 6 | 269.6047 | outward | MARGINAL |
| 5 | -1682.7 | -84.96 | -896.8 | 1610.2 | -447.7 | 1649.8 | 450.8 | 1763.2 | 17 | 1.1065 | inward | GOOD |
| 6 | 1318.9 | 64.26 | -293.2 | 1605.5 | -415.1 | 1664.3 | 135.4 | 1672.8 | 5 | 272.7675 | outward | MARGINAL |
| 7 | -1606.6 | -86.14 | -277.9 | 1591.5 | 113.0 | 1617.9 | 391.8 | 1606.8 | 12 | 11.8312 | inward | MARGINAL |
| 8 | 520.2 | 12.43 | 230.5 | 1371.4 | 174.3 | 1626.2 | 260.9 | 1512.4 | 5 | 608.3284 | outward | MARGINAL |
| 9 | -1397.4 | -69.96 | 364.6 | 1620.4 | 555.1 | 1689.9 | 202.8 | 1717.8 | 7 | 271.3270 | inward | MARGINAL |
| 10 | 1467.6 | 33.92 | 743.7 | 1524.1 | 604.5 | 1731.1 | 249.5 | 1761.7 | 7 | 669.1535 | outward | MARGINAL |
| 11 | 869.6 | 5.43 | 822.0 | 542.1 | 734.3 | 1465.1 | 927.2 | 1269.9 | 33 | 7.6790 | outward | MARGINAL |
| 12 | 723.8 | -10.67 | 812.9 | 405.6 | 835.9 | 527.5 | 124.0 | 947.2 | 8 | 82.1302 | outward | MARGINAL |
| 13 | 865.9 | 9.31 | 899.2 | -132.9 | 813.6 | 389.4 | 529.3 | 865.9 | 40 | 6.8907 | outward | MARGINAL |
| 14 | 1131.8 | 2.67 | 1150.8 | -380.3 | 1142.0 | -193.3 | 187.2 | 1181.7 | 11 | 2.4616 | outward | MARGINAL |
| 15 | 769.4 | -85.09 | 243.0 | -751.3 | 540.9 | -725.7 | 299.0 | 836.1 | 22 | 0.4472 | outward | GOOD |
| 16 | 829.7 | 5.18 | 933.8 | -1110.4 | 867.0 | -373.7 | 739.7 | 1166.8 | 32 | 20.0091 | outward | MARGINAL |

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
