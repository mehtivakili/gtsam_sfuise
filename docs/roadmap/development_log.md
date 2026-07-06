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
