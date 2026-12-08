"""Score a replay run (or the live run) without ground truth, and render the fused dense map.
   python eval.py <run_dir> [<run_dir> ...]
Metrics
  tracked     fraction of frames with a pose
  height_cm   std of camera height after aligning "up" (flat floor -> ~0)
  scale       SLAM path length / wheel-odometry distance over the same frames (~1)
  pass_cm     median distance from the return-pass depth points to the outbound-pass points
              where both passes see the same place (wall doubling; lower is better)
  sharp_k     occupied 5 cm cells of the fused wall band, thousands (lower = crisper)"""
import ast, json, os, sys
import numpy as np
import cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.environ.get("REPLAY_WORK", os.getcwd())   # dataset, clouds.npz and runs/ live here
T_CAM_IMU = np.eye(4)
T_CAM_IMU[:3, :3] = Rot.from_quat([-0.0066, 0.001, 0.0066, 1.0]).as_matrix()
T_CAM_IMU[:3, 3] = [-0.002, -0.0231, 0.0002]
T_CAM_OPT = np.eye(4)
T_CAM_OPT[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
T_B_C = np.linalg.inv(T_CAM_IMU) @ T_CAM_OPT          # camera (optical) -> IMU body


def se3(t, q):
    T = np.eye(4); T[:3, :3] = Rot.from_quat(q).as_matrix(); T[:3, 3] = t
    return T


def load_poses(run):
    """Camera (optical) poses in the run's world frame: (t_ns, Nx4x4)."""
    if os.path.exists(f"{run}/frames_world.csv"):             # live run, already world
        a = np.loadtxt(f"{run}/frames_world.csv")
        return a[:, 0].astype(np.int64), np.array([se3(r[1:4], r[4:8]) for r in a])
    args = ast.literal_eval(open(f"{run}/args.txt").read())
    inertial = args["mode"] == "stereo_inertial"
    kf = np.loadtxt(f"{run}/keyframes.csv", delimiter=",", ndmin=2)
    sizes = {m: np.sum(kf[:, 0] == m) for m in np.unique(kf[:, 0])}
    big = max(sizes, key=sizes.get)
    k = kf[kf[:, 0] == big]
    k0 = k[np.argmin(k[:, 2])]
    T_w_c0 = se3(k0[4:7], k0[7:11])
    fr = np.loadtxt(f"{run}/frames_euroc.txt", ndmin=2)
    if inertial:
        T_w_b0 = T_w_c0 @ np.linalg.inv(T_B_C)
        T = np.array([T_w_b0 @ se3(r[1:4], r[4:8]) @ T_B_C for r in fr])
    else:
        T = np.array([T_w_c0 @ se3(r[1:4], r[4:8]) for r in fr])
    return np.round(fr[:, 0]).astype(np.int64), T


def up_alignment(T):
    """Rotation making the average camera 'up' (-y optical) the world +z."""
    up = -np.mean(T[:, :3, 1], axis=0); up /= np.linalg.norm(up)
    v = np.cross(up, [0, 0, 1]); s = np.linalg.norm(v)
    if s < 1e-9:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - up[2]) / s ** 2)


def interp(t_q, t, T):
    i = np.clip(np.searchsorted(t, t_q), 1, len(t) - 1)
    ok = (t_q >= t[0]) & (t_q <= t[-1]) & ((t[i] - t[i - 1]) < 2.5e8)
    out = np.zeros((len(t_q), 4, 4)); out[:, 3, 3] = 1
    for j in np.flatnonzero(ok):
        a, b = i[j] - 1, i[j]
        u = (t_q[j] - t[a]) / max(t[b] - t[a], 1)
        out[j, :3, 3] = T[a, :3, 3] * (1 - u) + T[b, :3, 3] * u
        out[j, :3, :3] = Slerp([0, 1], Rot.from_matrix([T[a, :3, :3], T[b, :3, :3]]))(u).as_matrix()
    return out, ok


def wheel_distance(t0, t1):
    v = np.loadtxt(f"{WORK}/ds/vesc.csv", delimiter=",")
    m = (v[:, 0] >= t0) & (v[:, 0] <= t1)
    return np.sum(np.abs(v[m, 1][1:]) * np.diff(v[m, 0]) * 1e-9)


def evaluate(run, clouds, render=True):
    t, T = load_poses(run)
    keep = np.isfinite(T).all(axis=(1, 2))
    t, T = t[keep], T[keep]
    if "live" in run:                                    # skip poses from before the IMU initialization
        t, T = t[t > t[0] + 5e9], T[t > t[0] + 5e9]
    R = up_alignment(T)
    A = np.eye(4); A[:3, :3] = R
    T = np.einsum("ij,njk->nik", A, T)
    n_frames = sum(1 for _ in open(f"{WORK}/ds/frames.csv"))
    pos = T[:, :3, 3]
    path = np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1))
    res = {"tracked": len(t) / n_frames, "height_cm": 100 * np.std(pos[:, 2]),
           "scale": path / wheel_distance(t[0], t[-1]), "path_m": path}

    # dense: ZED clouds through the interpolated poses
    ct = clouds["t"]
    Tc, ok = interp(ct, t, T)
    turn = t[np.argmax(np.linalg.norm(pos[:, :2] - pos[0, :2], axis=1))]   # farthest point from start
    cam_h = np.mean(pos[:, 2])
    out = {"A": [], "B": []}
    idx, P = clouds["idx"], clouds["p"]
    for j in np.flatnonzero(ok):
        p = P[idx[j]:idx[j + 1]]
        p = p[(p[:, 0] < 5.0)]                            # keep near-range depth (more accurate)
        w = (Tc[j] @ np.linalg.inv(T_CAM_OPT) @ np.c_[p, np.ones(len(p))].T).T[:, :3]
        band = (w[:, 2] > cam_h + 0.10) & (w[:, 2] < cam_h + 1.2)
        out["A" if ct[j] < turn else "B"].append(w[band])
    a, b = np.concatenate(out["A"]), np.concatenate(out["B"])
    def vox(p, s=0.05):
        return np.unique(np.floor(p / s).astype(np.int64), axis=0) * s + s / 2
    va, vb = vox(a), vox(b)
    d, _ = cKDTree(va).query(vb, distance_upper_bound=1.0)
    overlap = np.isfinite(d)
    res["pass_cm"] = 100 * np.median(d[overlap]) if overlap.any() else float("nan")
    res["pass_p90_cm"] = 100 * np.percentile(d[overlap], 90) if overlap.any() else float("nan")
    res["sharp_k"] = len(np.unique(np.floor(np.r_[a, b][:, :2] / 0.05).astype(np.int64), axis=0)) / 1000
    if render:
        allp = np.r_[va, vb][:, :2]
        lo, hi = np.percentile(allp, 0.2, axis=0) - 0.5, np.percentile(allp, 99.8, axis=0) + 0.5
        s = 0.05
        W, H = ((hi - lo) / s).astype(int) + 1
        img = np.full((H, W, 3), 255, np.uint8)
        for pts, col in ((va, (60, 60, 220)), (vb, (220, 120, 40))):
            u = ((pts[:, :2] - lo) / s).astype(int)
            m = (u[:, 0] >= 0) & (u[:, 0] < W) & (u[:, 1] >= 0) & (u[:, 1] < H)
            img[H - 1 - u[m, 1], u[m, 0]] = col
        pp = ((pos[:, :2] - lo) / s).astype(int); pp[:, 1] = H - 1 - pp[:, 1]
        cv2.polylines(img, [pp.reshape(-1, 1, 2)], False, (40, 160, 40), 1)
        cv2.imwrite(f"{run}/map_passes.png", img)
    json.dump(res, open(f"{run}/metrics.json", "w"), indent=1)
    return res


if __name__ == "__main__":
    clouds = np.load(f"{WORK}/clouds.npz")
    print(f"{'run':28s} tracked height_cm  scale  pass_cm  p90_cm  sharp_k")
    for run in sys.argv[1:]:
        try:
            r = evaluate(run.rstrip("/"), clouds)
            print(f"{os.path.basename(run.rstrip('/')):28s} {r['tracked']:6.2f} {r['height_cm']:9.1f} {r['scale']:6.3f}"
                  f" {r['pass_cm']:8.1f} {r['pass_p90_cm']:7.1f} {r['sharp_k']:8.1f}")
        except Exception as e:
            print(f"{os.path.basename(run):28s} failed: {type(e).__name__}: {e}")
