# Final Roadmap & Best Approaches

This document outlines the final, best approaches and parameters to successfully run the GTSAM Continuous-Time B-Spline fusion for the SFUISE dataset.

## Project Goal
Replicate the SFUISE continuous-time B-spline fusion (IMU + UWB TDOA) using the GTSAM framework, achieving the reported ~5cm RMSE on the `const1` dataset.

## Current Best Approach

### 1. Extrinsics & Priors
- **Tag-to-IMU Offset**: The physical offset between the UWB tag and the IMU must be modeled.
  - `tag_in_imu`: `[-0.012, 0.001, 0.091]`
- **Graph Initialization**: 
  - Anchor the first 3 knots with a strong prior (`sigma = 1e-2`) on Pose and Rotation to provide boundary conditions.
  - Apply a loose prior (`sigma = 0.5`) on the IMU bias to allow the batch optimizer to freely estimate the turn-on bias.

### 2. Noise Models (Mapped from Ceres to GTSAM)
To match the Ceres solver weights used in SFUISE, the following GTSAM standard deviations ($\sigma = 1 / \text{Weight}$) must be used:
- **UWB TDOA Noise**: $\sigma_{tdoa} = 0.00333$
- **Accelerometer Noise**: $\sigma_{acc} = 0.00365$
- **Gyroscope Noise**: $\sigma_{gyro} = 0.000367$
- **Bias Random Walk (Acc)**: $\sigma_{ba\_dot} = 4.33e-5$
- **Bias Random Walk (Gyro)**: $\sigma_{bg\_dot} = 2.66e-6$

### 3. Spline Evaluation for True Physical State
- **B-Spline Evaluation**: The graph optimizes the 1423 control knots of the approximating B-spline. Because B-spline knots do not perfectly lie on the physical trajectory, exporting the raw knots to calculate error is incorrect.
- **Physical Trajectory Math**: To extract the true physical state at each knot timestamp ($u=0$), the position is mathematically evaluated using the 3 adjacent knots: `P_true = 1/6*P_{k-1} + 4/6*P_k + 1/6*P_{k+1}`. The rotation is evaluated identically using the exponential map on the SO(3) manifold.

### 4. Current Results
- **Batch Processing**: A bash script successfully batch-processes all 6 datasets in the `const1` folder.
- **Optimization Status**: The iSAM2 batch solver successfully optimizes the 95,000+ factor graph for each trial.
- **RMSE**: By accurately evaluating the true physical B-spline, the current trajectory error has dropped to **8.5cm - 13.3cm** across the 6 `const1 tdoa2` trials.
## Next Steps to Reach Target (5cm)
- **Problem**: The remaining error gap is caused by Non-Line-of-Sight (NLOS) UWB measurements. The original SFUISE code handles this via robust outlier rejection (pruning residuals > 0.3m).
- **Final Target Approach**: Implement a robust noise model in GTSAM (e.g., `gtsam::noiseModel::Robust::Create` with a Huber estimator) for the `TDOASplineFactor` to dynamically downweight UWB outliers during optimization.
