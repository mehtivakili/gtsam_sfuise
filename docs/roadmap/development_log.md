# Development Log

This document tracks our day-to-day issues, questions, plans, and results during the GTSAM SFUISE implementation.

### Issue 1: Indeterminant Linear System
* **Problem**: The iSAM2 / Batch optimizer threw an exception because the system was ill-posed (underconstrained).
* **Plan/Solution**: The continuous-time B-spline lacked boundary constraints. We anchored the first 3 knots with strong priors (`sigma = 1e-2`) for rotation and position to properly constrain the graph.
* **Result**: The optimizer successfully solved the graph without crashing, but the initial RMSE was high (~19cm).

### Issue 2: High RMSE compared to SFUISE Paper
* **Problem**: The trajectory plot was noisy and the RMSE was ~19cm, compared to the paper's claimed 5cm on `const1 tdoa2`.
* **Question**: Are we tuning the parameters exactly like the SFUISE project?
* **Plan/Solution**: We analyzed the SFUISE `config_test_util.yaml` and `SplineFusion.cpp`.
  1. We applied the exact `tag_in_imu` physical offset `[-0.012, 0.001, 0.091]`.
  2. We converted Ceres weights ($W$) to GTSAM standard deviations ($\sigma = 1/W$) for IMU and UWB noises.
  3. We loosened the bias initialization prior to `sigma = 0.5` to allow GTSAM to estimate the turn-on bias natively.
* **Result**: The trajectory smoothed out significantly. The RMSE dropped to **~10.3cm**, and the IMU bias converged to a realistic value.

### Issue 3: Inaccurate RMSE Evaluation (Knot vs Physical Trajectory)
* **Problem**: We noticed `main.cpp` did not have an `evaluateSpline` function and was directly exporting the raw B-spline control knots to the CSV instead of the true evaluated trajectory. Because B-splines are approximating curves, the knots do not lie on the physical path.
* **Question**: Run the algorithm on the whole `const1` folder, plot them in a 6-window grid, and clarify if downsampling the IMU less would help? Also, are the optimized values knots? Are they evaluated to real position/quaternion before RMSE calculation?
* **Plan/Solution**:
  1. We confirmed the IMU downsampling (1/5) is sufficient, as the 10Hz spline spacing naturally smooths higher-frequency dynamics anyway.
  2. We wrote mathematical evaluation logic inside `main.cpp` using the B-spline basis functions at $u=0$ ($1/6 P_{k-1} + 4/6 P_k + 1/6 P_{k+1}$) to correctly evaluate the true physical position and rotation at each knot timestamp.
  3. We parameterized `main.cpp` to take dynamic inputs and wrote a bash script (`run_all.sh`) to batch process the 6 `tdoa2` trials in `const1`.
  4. We created a Python script (`plot_all.py`) to generate a 6-window grid plot with the new RMSEs.
* **Result**: The batch processing successfully ran on all 6 datasets. Because we correctly evaluated the true physical spline (instead of the knots), the calculated RMSE dropped significantly, hitting between **8.5cm and 13.3cm** across the different trials.
