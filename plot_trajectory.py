import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

# Load Optimized Trajectory
opt_df = pd.read_csv('optimized_trajectory.csv')

# Load Ground Truth
gt_df = pd.read_csv('const1/const1-trial1-tdoa2.csv')
# Ground truth poses might have NaNs where only IMU or TDOA was recorded, so drop NaNs for poses
gt_poses = gt_df[['t_pose', 'pose_x', 'pose_y', 'pose_z']].dropna()

# Create a figure with subplots
fig = plt.figure(figsize=(15, 10))

# 3D Plot
ax1 = fig.add_subplot(2, 2, 1, projection='3d')
ax1.plot(gt_poses['pose_x'], gt_poses['pose_y'], gt_poses['pose_z'], label='Ground Truth', color='blue', linewidth=2)
ax1.plot(opt_df['x'], opt_df['y'], opt_df['z'], label='Optimized', color='red', linestyle='dashed', linewidth=2)
ax1.set_xlabel('X (m)')
ax1.set_ylabel('Y (m)')
ax1.set_zlabel('Z (m)')
ax1.set_title('3D Trajectory')
ax1.legend()

# XY Plane
ax2 = fig.add_subplot(2, 2, 2)
ax2.plot(gt_poses['pose_x'], gt_poses['pose_y'], label='Ground Truth', color='blue')
ax2.plot(opt_df['x'], opt_df['y'], label='Optimized', color='red', linestyle='dashed')
ax2.set_xlabel('X (m)')
ax2.set_ylabel('Y (m)')
ax2.set_title('Top-Down View (XY Plane)')
ax2.grid(True)
ax2.legend()
ax2.axis('equal')

# XZ Plane
ax3 = fig.add_subplot(2, 2, 3)
ax3.plot(gt_poses['pose_x'], gt_poses['pose_z'], label='Ground Truth', color='blue')
ax3.plot(opt_df['x'], opt_df['z'], label='Optimized', color='red', linestyle='dashed')
ax3.set_xlabel('X (m)')
ax3.set_ylabel('Z (m)')
ax3.set_title('Side View (XZ Plane)')
ax3.grid(True)
ax3.legend()
ax3.axis('equal')

# YZ Plane
ax4 = fig.add_subplot(2, 2, 4)
ax4.plot(gt_poses['pose_y'], gt_poses['pose_z'], label='Ground Truth', color='blue')
ax4.plot(opt_df['y'], opt_df['z'], label='Optimized', color='red', linestyle='dashed')
ax4.set_xlabel('Y (m)')
ax4.set_ylabel('Z (m)')
ax4.set_title('Front View (YZ Plane)')
ax4.grid(True)
ax4.legend()
ax4.axis('equal')

plt.tight_layout()
plt.savefig('trajectory_comparison.png', dpi=300)
print("Saved trajectory comparison plot to trajectory_comparison.png")
