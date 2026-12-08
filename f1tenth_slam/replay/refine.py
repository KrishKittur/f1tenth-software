"""Geometric loop closure for out-and-back drives: align depth submaps from different passes with
ICP and optimize a pose graph, then write corrected per-frame poses.
   python refine.py <run_dir> <out_run_dir> [--submap-m 1.5] [--iters 2]
ORB-SLAM3 can't close these loops (the return pass faces the other way), but the ZED depth sees the
same walls from both directions."""
import argparse, os, sys
import numpy as np, open3d as o3d
from scipy.spatial.transform import Rotation as Rot, Slerp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval import load_poses, up_alignment, interp, T_CAM_OPT, WORK

reg = o3d.pipelines.registration


def build_submaps(t, T, clouds, submap_m, max_range):
    ct, idx, P = clouds["t"], clouds["idx"], clouds["p"]
    Tc, ok = interp(ct, t, T)
    groups, cur, last = [], [], None
    for j in np.flatnonzero(ok):
        pos = Tc[j, :3, 3]
        if cur and (np.linalg.norm(pos - last) > submap_m or len(cur) >= 25):
            groups.append(cur); cur = []
        if not cur:
            last = pos
        cur.append(j)
    if cur:
        groups.append(cur)
    subs = []
    for g in groups:
        A = Tc[g[0]]
        Ainv = np.linalg.inv(A)
        pts = []
        for j in g:
            p = P[idx[j]:idx[j + 1]]
            p = p[p[:, 0] < max_range]
            pts.append((Ainv @ Tc[j] @ np.linalg.inv(T_CAM_OPT) @ np.c_[p, np.ones(len(p))].T).T[:, :3])
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.concatenate(pts)))
        pc = pc.voxel_down_sample(0.05)
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.2, max_nn=30))
        subs.append({"t": ct[g[0]], "t_end": ct[g[-1]], "pose": A, "pc": pc,
                     "center_local": np.asarray(pc.points).mean(axis=0)})
    return subs


def plane_info(src, tgt, T, max_d=0.06, k=2000.0):
    """Point-to-plane information (Open3D order: rotation, translation). Directions the geometry
    doesn't constrain (e.g. along a corridor) get ~0, so odometry decides them."""
    ps = np.asarray(src.points) @ T[:3, :3].T + T[:3, 3]
    tree = o3d.geometry.KDTreeFlann(tgt)
    tp, tn = np.asarray(tgt.points), np.asarray(tgt.normals)
    J = []
    for p in ps[::3]:
        n_, idx, d2 = tree.search_knn_vector_3d(p, 1)
        if n_ and d2[0] < max_d ** 2:
            q, nrm = tp[idx[0]], tn[idx[0]]
            J.append(np.r_[np.cross(q, nrm), nrm])
    if len(J) < 50:
        return None
    J = np.array(J)
    return J.T @ J / len(J) * k


def icp(src, tgt, init):
    T = init
    for d in (0.25, 0.12, 0.06):
        r = reg.registration_icp(src, tgt, d, T, reg.TransformationEstimationPointToPlane(),
                                 reg.ICPConvergenceCriteria(max_iteration=40))
        T = r.transformation
    return T, r


def optimize(subs, min_gap_s, radius, verbose=True):
    pg = reg.PoseGraph()
    for s in subs:
        pg.nodes.append(reg.PoseGraphNode(s["pose"].copy()))
    odo_info = np.diag([8e4, 8e4, 8e4, 4e3, 4e3, 4e3])   # SLAM drift ~1 cm and ~0.2 deg per submap step
    for i in range(len(subs) - 1):          # odometry: keep SLAM's relative motion
        T = np.linalg.inv(subs[i + 1]["pose"]) @ subs[i]["pose"]
        info = odo_info
        pg.edges.append(reg.PoseGraphEdge(i, i + 1, T, info, uncertain=False))
    n_loop = 0
    centers = np.array([(s["pose"] @ np.r_[s["center_local"], 1])[:3] for s in subs])   # where the points are
    for i in range(len(subs)):
        for j in range(i + 1, len(subs)):
            if (subs[j]["t"] - subs[i]["t_end"]) * 1e-9 < min_gap_s:
                continue
            if np.linalg.norm(centers[i] - centers[j]) > radius:
                continue
            init = np.linalg.inv(subs[j]["pose"]) @ subs[i]["pose"]
            T, r = icp(subs[i]["pc"], subs[j]["pc"], init)
            corr = np.linalg.inv(init) @ T
            if (r.fitness < 0.3 or r.inlier_rmse > 0.05 or np.linalg.norm(corr[:3, 3]) > 0.6
                    or np.degrees(Rot.from_matrix(corr[:3, :3]).magnitude()) > 6):
                continue
            info = plane_info(subs[i]["pc"], subs[j]["pc"], T)
            if info is None:
                continue
            pg.edges.append(reg.PoseGraphEdge(i, j, T, info, uncertain=True))
            n_loop += 1
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    reg.global_optimization(pg, reg.GlobalOptimizationLevenbergMarquardt(), reg.GlobalOptimizationConvergenceCriteria(),
                            reg.GlobalOptimizationOption(max_correspondence_distance=0.1, edge_prune_threshold=0.25,
                                                         preference_loop_closure=2.0, reference_node=0))
    kept = sum(1 for e in pg.edges if e.uncertain)
    if verbose:
        print(f"  submaps {len(subs)}, loop edges found {n_loop}, kept after pruning {kept}")
    return [np.array(n.pose) for n in pg.nodes]


def apply(t, T, subs, new):
    """Per-frame correction, interpolated between submap anchors by time."""
    at = np.array([s["t"] for s in subs], np.int64)
    C = [n @ np.linalg.inv(s["pose"]) for s, n in zip(subs, new)]
    out = T.copy()
    rots = Rot.from_matrix([c[:3, :3] for c in C])
    for k in range(len(t)):
        i = np.clip(np.searchsorted(at, t[k]), 1, len(at) - 1)
        u = np.clip((t[k] - at[i - 1]) / max(at[i] - at[i - 1], 1), 0, 1)
        c = np.eye(4)
        c[:3, :3] = Slerp([0, 1], rots[[i - 1, i]])(u).as_matrix()
        c[:3, 3] = C[i - 1][:3, 3] * (1 - u) + C[i][:3, 3] * u
        out[k] = c @ T[k]
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run"); p.add_argument("out")
    p.add_argument("--submap-m", type=float, default=1.5)
    p.add_argument("--iters", type=int, default=2)
    p.add_argument("--min-gap-s", type=float, default=15.0)
    p.add_argument("--radius", type=float, default=1.5)
    p.add_argument("--max-range", type=float, default=4.0)
    a = p.parse_args()
    clouds = np.load(f"{WORK}/clouds.npz")
    t, T = load_poses(a.run)
    keep = np.isfinite(T).all(axis=(1, 2)); t, T = t[keep], T[keep]
    A = np.eye(4); A[:3, :3] = up_alignment(T)
    T = np.einsum("ij,njk->nik", A, T)
    for it in range(a.iters):
        subs = build_submaps(t, T, clouds, a.submap_m, a.max_range)
        new = optimize(subs, a.min_gap_s, a.radius)
        T = apply(t, T, subs, new)
    os.makedirs(a.out, exist_ok=True)
    with open(f"{a.out}/frames_world.csv", "w") as f:
        for tk, Tk in zip(t, T):
            q = Rot.from_matrix(Tk[:3, :3]).as_quat()
            f.write(f"{tk} {Tk[0,3]} {Tk[1,3]} {Tk[2,3]} {q[0]} {q[1]} {q[2]} {q[3]}\n")
    print("wrote", a.out)


if __name__ == "__main__":
    main()
