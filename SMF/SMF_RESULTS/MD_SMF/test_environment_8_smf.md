# SMF Line Extraction Report

**Experiment:** `test_environment_8_smf`

## Coordinate Convention

`x = dist * sin(angle)`, `y = dist * cos(angle)` (0 deg = front = +Y, 90 deg = right = +X, CW positive) -- matches the live point cloud viewer and RANSAC script.

## Run Information

| Parameter | Value |
|---|---|
| Experiment name | `test_environment_8_smf` |
| Input CSV | `C:\Users\Asus\Desktop\LIDAR\SMF\test_environment_8.csv` |
| Run timestamp | 2026-06-21 00:22:32 |
| Valid Cartesian points | 405 |
| Segments extracted | 10 |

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
| Split phase | 271.4 |
| Merge phase | 33.1 |
| **Total SMF** | **304.5** |

## Extracted Segments

| # | rho (mm) | alpha (deg) | Start X (mm) | Start Y (mm) | End X (mm) | End Y (mm) | Length (mm) | Dist (mm) | Pts | sigma (mm^2) | Normal | Fit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| 1 | -304.3 | 35.59 | -190.2 | -257.2 | -517.0 | 199.4 | 561.5 | 354.7 | 89 | 0.8574 | inward | MARGINAL |
| 2 | -358.7 | 85.51 | -164.1 | -346.9 | -222.5 | -342.3 | 58.6 | 395.1 | 10 | 1.6996 | inward | MARGINAL |
| 3 | -207.7 | 10.53 | -66.3 | -779.6 | -146.4 | -348.8 | 438.2 | 574.2 | 19 | 20.5327 | inward | MARGINAL |
| 4 | 916.5 | -79.86 | -51.9 | -940.3 | 317.8 | -874.2 | 375.5 | 917.0 | 28 | 20.2938 | outward | MARGINAL |
| 5 | -319.9 | -81.34 | -549.4 | 239.8 | 251.4 | 361.9 | 810.0 | 335.8 | 118 | 10.8505 | inward | MARGINAL |
| 6 | -321.9 | -82.31 | 259.9 | 359.9 | 476.6 | 389.2 | 218.6 | 525.2 | 19 | 0.0859 | inward | GOOD |
| 7 | 327.6 | -23.28 | 282.7 | -172.0 | 527.4 | 397.0 | 619.4 | 420.4 | 79 | 15.4643 | outward | MARGINAL |
| 8 | 254.9 | 1.58 | 267.3 | -444.8 | 262.1 | -256.4 | 188.5 | 439.3 | 20 | 22.2477 | outward | MARGINAL |
| 9 | 297.5 | -79.86 | 277.8 | -252.5 | 356.6 | -238.4 | 80.0 | 401.1 | 10 | 1.6475 | outward | MARGINAL |
| 10 | 219.7 | 6.53 | 315.8 | -827.5 | 261.0 | -348.0 | 482.6 | 654.7 | 21 | 0.5803 | outward | MARGINAL |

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
