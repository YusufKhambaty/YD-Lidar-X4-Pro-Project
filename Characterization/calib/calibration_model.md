# Calibration Methodology and Results

## Methodology and Mathematical Formulas

To calibrate the measured range values, we estimate the true distance using a linear function. The mean of the measured distance (μ) has an approximate linear relationship with the true distance (y). The linear estimation function is given by:

y = k * μ + b

Where:
* "y" is the estimate of the true distance.
* "μ" is the measured range. (Note: This can be an average of multiple sensor readings for higher accuracy, or a single point reading depending on your application).
* "k" is the slope (scale factor) of the linear calibration model.
* "b" is the y-intercept (offset) of the linear calibration model.

To find the constants k and b, we minimize the square error between the actual true distance and the estimated distance. By minimizing this square error, we arrive at the following formulas for k and b:

k = [ Sum of (y_i - y_mean) * (μ_i - μ_mean) ] / [ Sum of (μ_i - μ_mean)^2 ]

b = y_mean - k * μ_mean

Where:
* "n" is the total number of target positions.
* "y_i" is the true distance at position i.
* "y_mean" is the overall average of all true distances.
* "μ_i" is the measured range at position i.
* "μ_mean" is the overall average of all measured ranges (μ_i).

## Final Calculations and Results

We processed the calibration data for the "rgb127" target from the CSV files located in the "calib" directory. 
* True distances (y_i) range from 150 mm to 4910 mm.(Over 42 Distance Points and 1500 samples each)
* For each position i, the mean of the measured ranges (μ_i) was calculated from the distance readings in the respective CSV file.

Using the mathematical formulas above, the constants were calculated as follows:
* k = 1.0037
* b = 5.0307

## The Final Calibration Model

Based on the calculated results, the final calibration equation to correct the measured ranges is:

y = 1.0037 * μ + 5.0307

### Variables Summary:
* "y": The final, calibrated true distance in mm.
* "μ": The raw distance reading given by the sensor in mm. (This can be an average of multiple readings or a single point reading).
* "1.0037": The empirically determined slope constant (k) correcting the proportional error of the scanner.
* "5.0307": The empirically determined offset constant (b) correcting the fixed bias error of the scanner.
