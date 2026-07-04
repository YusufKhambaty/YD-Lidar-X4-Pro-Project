# Noise Model: Sigma Query Table

## Calibration Results

|   True Distance (mm)   |      Sigma (mm)      |
|:----------------------:|:--------------------:|
|      150.0             |     0.0802           |
|      320.0             |     0.1735           |
|      490.0             |     0.2272           |
|      660.0             |     0.2321           |
|      830.0             |     0.3916           |
|     1000.0             |     0.3409           |
|     1170.0             |     0.3168           |
|     1340.0             |     0.4063           |
|     1510.0             |     0.4695           |
|     1680.0             |     0.6545           |
|     1850.0             |     0.6301           |
|     2020.0             |     0.6777           |
|     2190.0             |     0.7528           |
|     2360.0             |     0.9082           |
|     2530.0             |     1.1180           |
|     2700.0             |     0.9867           |
|     2870.0             |     1.2421           |
|     3040.0             |     1.2604           |
|     3210.0             |     1.5898           |
|     3380.0             |     2.0195           |
|     3550.0             |     1.5696           |
|     3720.0             |     1.8800           |
|     3890.0             |     2.3712           |
|     4060.0             |     2.6372           |
|     4230.0             |     2.4074           |
|     4400.0             |     2.2440           |
|     4570.0             |     2.7630           |
|     4740.0             |     3.2136           |
|     4910.0             |     3.2960           |

## Python Implementation

```python
import numpy as np

# Data structure: list of tuples (true_distance_mm, sigma_mm)
noise_model = [
    ( 150.0, 0.0802),
    ( 320.0, 0.1735),
    ( 490.0, 0.2272),
    ( 660.0, 0.2321),
    ( 830.0, 0.3916),
    (1000.0, 0.3409),
    (1170.0, 0.3168),
    (1340.0, 0.4063),
    (1510.0, 0.4695),
    (1680.0, 0.6545),
    (1850.0, 0.6301),
    (2020.0, 0.6777),
    (2190.0, 0.7528),
    (2360.0, 0.9082),
    (2530.0, 1.1180),
    (2700.0, 0.9867),
    (2870.0, 1.2421),
    (3040.0, 1.2604),
    (3210.0, 1.5898),
    (3380.0, 2.0195),
    (3550.0, 1.5696),
    (3720.0, 1.8800),
    (3890.0, 2.3712),
    (4060.0, 2.6372),
    (4230.0, 2.4074),
    (4400.0, 2.2440),
    (4570.0, 2.7630),
    (4740.0, 3.2136),
    (4910.0, 3.2960),
]

# Pre-calculate lookup arrays for fast interpolation
_distances = np.array([row[0] for row in noise_model])
_sigmas    = np.array([row[1] for row in noise_model])

def get_sigma(query_distance_mm: float) -> float:
    """
    Return interpolated sigma at any distance within [150, 4910] mm.
    Clamps to measured range boundaries — no extrapolation.
    """
    return float(np.interp(query_distance_mm, _distances, _sigmas))
```
