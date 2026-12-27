import os, sys, numpy as np
from scipy.spatial.transform import Rotation
from evo.tools import file_interface
from evo.core import sync
from evo.core.trajectory import PoseTrajectory3D
from kiss_icp.metrics import sequence_error

gt = file_interface.read_tum_trajectory_file(os.path.expanduser('~/quad_gt.tum'))
est = file_interface.read_tum_trajectory_file(sys.argv[1])
gt, est = sync.associate_trajectories(gt, est, max_diff=0.05)
G, E = gt.poses_se3, est.poses_se3

def steps(P, k=10):
    return np.array([(np.linalg.inv(P[i]) @ P[i+k])[:3, 3] for i in range(0, len(P)-k, k)])

U, _, Vt = np.linalg.svd(steps(E).T @ steps(G))
R = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
print("LiDAR->base roll, pitch, yaw (deg):",
      Rotation.from_matrix(R).as_euler('xyz', degrees=True).round(2))

R = Rotation.from_euler('xyz', [0.34, 0.64, 135.02], degrees=True).as_matrix()
X = np.eye(4)
X[:3, :3] = R.T
fixed = [p @ X for p in E]
file_interface.write_tum_trajectory_file(
    sys.argv[2], PoseTrajectory3D(poses_se3=fixed, timestamps=est.timestamps))
t, r = sequence_error(np.array(G), np.array(fixed))
print("KITTI translation error (%):", t)
print("KITTI rotation error:", r)
