import pandas as pd
import numpy as np

# Load ground truth
gt_df = pd.read_csv('const1/const1-trial1-tdoa2.csv').dropna(subset=['pose_x', 'pose_y', 'pose_z'])
gt_t = gt_df['t_pose'].values
gt_p = gt_df[['pose_x', 'pose_y', 'pose_z']].values

# Load optimized trajectory
opt_df = pd.read_csv('optimized_trajectory.csv')
opt_t = opt_df['time'].values
opt_p = opt_df[['x', 'y', 'z']].values

errors = []
for t, p in zip(opt_t, opt_p):
    idx = np.searchsorted(gt_t, t)
    if idx == 0:
        gt_pos = gt_p[0]
    elif idx == len(gt_t):
        gt_pos = gt_p[-1]
    else:
        t0, t1 = gt_t[idx-1], gt_t[idx]
        p0, p1 = gt_p[idx-1], gt_p[idx]
        if t1 == t0:
            gt_pos = p0
        else:
            alpha = (t - t0) / (t1 - t0)
            gt_pos = p0 + alpha * (p1 - p0)
    
    err = np.linalg.norm(p - gt_pos)
    errors.append(err)

errors = np.array(errors)
print(f"Mean Error: {np.mean(errors):.4f} m")
print(f"RMSE: {np.sqrt(np.mean(errors**2)):.4f} m")
print(f"Median Error: {np.median(errors):.4f} m")
print(f"Max Error: {np.max(errors):.4f} m")
