# SMF Line Extraction Report

**Experiment:** `test_environment_7_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_7_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_7.csv` |
| Run timestamp | 2026-06-21 00:22:05 |
| Valid Cartesian points | 415 |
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
| Split phase | 786.5 |
| Merge phase | 336.3 |
| **Total SMF** | **1122.8** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -799.2 | 4.48 | -769.2 | -415.2 | -776.9 | -316.0 | 99.5 | 855.1 | 7 | 171.2400 | inward | MARGINAL |
| 2 | -808.0 | 7.65 | -774.7 | -302.0 | -842.7 | 204.5 | 511.1 | 810.1 | 41 | 4.5103 | inward | MARGINAL |
| 3 | -352.7 | -78.95 | -814.4 | 200.2 | -599.3 | 242.3 | 219.2 | 740.7 | 9 | 18.2782 | inward | MARGINAL |
| 4 | 289.3 | -81.15 | -767.2 | -412.2 | -449.4 | -362.7 | 321.7 | 721.2 | 14 | 0.3357 | outward | GOOD |
| 5 | 337.5 | -87.92 | -433.7 | -353.4 | -150.1 | -343.2 | 283.8 | 454.4 | 34 | 22.7770 | outward | MARGINAL |
| 6 | -319.3 | -82.18 | -816.3 | 210.2 | 713.5 | 420.3 | 1544.2 | 319.4 | 158 | 1.3577 | inward | MARGINAL |
| 7 | -194.5 | 8.84 | -89.1 | -692.8 | -132.9 | -411.2 | 284.9 | 563.1 | 12 | 0.1970 | inward | GOOD |
| 8 | 918.1 | -81.65 | -42.0 | -934.1 | 261.4 | -889.6 | 306.7 | 918.4 | 23 | 5.1221 | outward | MARGINAL |
| 9 | 641.6 | -24.97 | 291.7 | -893.3 | 320.0 | -832.7 | 66.9 | 915.6 | 5 | 148.5608 | outward | MARGINAL |
| 10 | 228.2 | 5.17 | 283.7 | -602.3 | 254.3 | -277.1 | 326.6 | 515.4 | 23 | 1.7540 | outward | MARGINAL |
| 11 | 350.3 | -66.48 | 261.2 | -268.3 | 315.4 | -244.7 | 59.2 | 385.9 | 10 | 12.4777 | outward | MARGINAL |
| 12 | 276.7 | -85.18 | 326.3 | -250.2 | 773.7 | -212.5 | 449.0 | 596.7 | 25 | 21.9994 | outward | MARGINAL |
| 13 | 819.6 | 8.25 | 847.1 | -130.4 | 766.6 | 425.0 | 561.2 | 820.2 | 45 | 18.1691 | outward | MARGINAL |
| 14 | 743.5 | -42.88 | 819.3 | -210.4 | 868.6 | -157.3 | 72.4 | 863.7 | 6 | 207.3180 | outward | MARGINAL |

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
