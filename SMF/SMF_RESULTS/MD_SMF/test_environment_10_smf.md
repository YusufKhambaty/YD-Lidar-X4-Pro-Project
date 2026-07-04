# SMF Line Extraction Report

**Experiment:** `test_environment_10_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_10_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_10.csv` |
| Run timestamp | 2026-07-01 23:34:32 |
| Valid Cartesian points | 386 |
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
| Split phase | 858.1 |
| Merge phase | 48.4 |
| **Total SMF** | **906.4** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -830.9 | 2.98 | -790.0 | -807.1 | -827.2 | -92.8 | 715.2 | 925.4 | 46 | 0.5895 | inward | GOOD |
| 2 | -763.6 | 63.15 | -167.2 | -771.2 | -532.4 | -586.3 | 409.3 | 763.6 | 36 | 0.3772 | inward | GOOD |
| 3 | 1681.3 | -87.76 | -264.0 | -1692.9 | 247.0 | -1672.9 | 511.4 | 1683.0 | 21 | 0.5059 | outward | GOOD |
| 4 | -197.4 | 65.44 | -564.6 | 40.9 | -855.0 | 173.7 | 319.3 | 717.8 | 8 | 519.8082 | inward | MARGINAL |
| 5 | -830.0 | 2.78 | -841.6 | 218.8 | -893.8 | 1292.9 | 1075.3 | 1150.8 | 49 | 1.5346 | inward | MARGINAL |
| 6 | -1033.6 | -5.71 | -904.8 | 1339.6 | -875.0 | 1637.7 | 299.7 | 1734.4 | 9 | 415.9121 | inward | MARGINAL |
| 7 | -655.0 | -42.05 | -286.3 | 660.5 | -239.1 | 712.8 | 70.4 | 735.2 | 7 | 31.0292 | inward | MARGINAL |
| 8 | -537.3 | -27.28 | -230.6 | 725.2 | -191.3 | 801.3 | 85.6 | 791.9 | 6 | 2.8802 | inward | MARGINAL |
| 9 | -859.1 | -79.35 | -188.4 | 838.8 | -99.3 | 855.5 | 90.6 | 859.3 | 8 | 199.7244 | inward | MARGINAL |
| 10 | 872.4 | 82.77 | 190.2 | 855.3 | -86.7 | 890.4 | 279.1 | 874.4 | 22 | 18.1319 | outward | MARGINAL |
| 11 | 624.5 | 83.95 | 316.0 | 594.5 | 201.3 | 606.7 | 115.3 | 653.9 | 12 | 8.9548 | outward | MARGINAL |
| 12 | 839.6 | 0.20 | 838.8 | 245.9 | 834.7 | 1424.7 | 1178.8 | 1182.3 | 51 | 8.4561 | outward | MARGINAL |
| 13 | 859.2 | 3.06 | 898.9 | -719.5 | 848.0 | 232.4 | 953.3 | 906.8 | 58 | 10.2332 | outward | MARGINAL |
| 14 | 775.5 | -85.76 | 152.0 | -766.4 | 560.9 | -736.0 | 410.0 | 831.5 | 31 | 15.2815 | outward | MARGINAL |
| 15 | 889.0 | -3.08 | 878.6 | -217.6 | 882.1 | -152.1 | 65.6 | 899.6 | 6 | 129.1460 | outward | MARGINAL |
| 16 | 1391.9 | -53.80 | 887.3 | -1075.5 | 1009.0 | -986.4 | 150.8 | 1400.7 | 8 | 279.3194 | outward | MARGINAL |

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
