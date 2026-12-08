"""Ground-robot constraint: flat floor + rigid camera -> constant camera height and tilt.
   python planarize.py <run_dir> <out_run_dir>   (run_dir must have frames_world.csv, z up)"""
import sys, os, numpy as np
from scipy.spatial.transform import Rotation as Rot
a = np.loadtxt(f"{sys.argv[1]}/frames_world.csv")
R = Rot.from_quat(a[:, 4:8]).as_matrix()
fwd = R[:, :, 2]                                   # optical z = viewing direction
yaw = np.arctan2(fwd[:, 1], fwd[:, 0])
# camera orientation relative to its own heading frame, averaged = the fixed mounting tilt
Rz = Rot.from_euler("z", yaw[:, None]).as_matrix()
local = np.einsum("nji,njk->nik", Rz, R)           # Rz^T R
mount = Rot.from_matrix(local).mean().as_matrix()
out = np.empty_like(a)
out[:, 0] = a[:, 0]
out[:, 1:3] = a[:, 1:3]
out[:, 3] = np.mean(a[:, 3])
out[:, 4:8] = Rot.from_matrix(Rz @ mount).as_quat()
os.makedirs(sys.argv[2], exist_ok=True)
np.savetxt(f"{sys.argv[2]}/frames_world.csv", out, fmt=["%d"] + ["%.9f"] * 7)
tilt = np.degrees(Rot.from_matrix(np.einsum("ji,njk->nik", mount, local)).magnitude())
print(f"removed tilt deviation: median {np.median(tilt):.2f} deg, p95 {np.percentile(tilt, 95):.2f} deg; height std was {100*np.std(a[:,3]):.1f} cm")
