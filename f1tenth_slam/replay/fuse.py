"""Dense map: fuse the recorded ZED depth clouds along a run's trajectory into a TSDF.
   python fuse.py <mcap> <run_dir> [--voxel 0.03] [--max-depth 5]
Writes <run_dir>/dense_map.ply, dense_mesh.ply, dense_top.png (z-up, gravity aligned)."""
import argparse, os, sys
import numpy as np, cv2, open3d as o3d, open3d.core as o3c
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval import load_poses, up_alignment, interp, T_CAM_OPT

FX, CX, CY, W, H = 525.98, 619.84, 362.33, 1280, 720
DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("b", "u1"), ("g", "u1"), ("r", "u1"), ("a", "u1")])


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mcap"); p.add_argument("run")
    p.add_argument("--voxel", type=float, default=0.03)
    p.add_argument("--max-depth", type=float, default=5.0)
    a = p.parse_args()

    t, T = load_poses(a.run)
    keep = np.isfinite(T).all(axis=(1, 2)); t, T = t[keep], T[keep]
    if "live" in a.run:
        t, T = t[t > t[0] + 5e9], T[t > t[0] + 5e9]
    A = np.eye(4); A[:3, :3] = up_alignment(T)
    T = np.einsum("ij,njk->nik", A, T)

    w, h, s = 320, 180, 0.25
    K = np.array([[FX * s, 0, CX * s], [0, FX * s, CY * s], [0, 0, 1]])
    vbg = o3d.t.geometry.VoxelBlockGrid(("tsdf", "weight", "color"), (o3c.float32, o3c.float32, o3c.float32),
                                        ((1), (1), (3)), a.voxel, 16, 100000, o3c.Device("CPU:0"))
    Kt = o3c.Tensor(K, o3c.float64)
    r = make_reader(open(a.mcap, "rb"), decoder_factories=[DecoderFactory()])
    n = 0
    for _, ch, m, x in r.iter_decoded_messages(topics=["zed/points"]):
        tc = np.array([x.timestamp.seconds * 10**9 + x.timestamp.nanos], np.int64)
        Tw, ok = interp(tc, t, T)
        if not ok[0]:
            continue
        pts = np.frombuffer(x.data, DT)
        P = np.stack([pts["x"], pts["y"], pts["z"]], 1)
        opt = np.stack([-P[:, 1], -P[:, 2], P[:, 0]], 1)            # zed_camera -> optical
        z = opt[:, 2]
        good = (z > 0.2) & (z < a.max_depth)
        u = np.round(K[0, 0] * opt[good, 0] / z[good] + K[0, 2]).astype(int)
        v = np.round(K[1, 1] * opt[good, 1] / z[good] + K[1, 2]).astype(int)
        inb = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        depth = np.zeros((h, w), np.uint16); color = np.zeros((h, w, 3), np.uint8)
        order = np.argsort(-z[good][inb])                              # nearest written last
        uu, vv = u[inb][order], v[inb][order]
        depth[vv, uu] = (z[good][inb][order] * 1000).astype(np.uint16)
        color[vv, uu] = np.stack([pts["r"], pts["g"], pts["b"]], 1)[good][inb][order]
        E = o3c.Tensor(np.linalg.inv(Tw[0]), o3c.float64)
        di, ci = o3d.t.geometry.Image(o3c.Tensor(depth)), o3d.t.geometry.Image(o3c.Tensor(color))
        blocks = vbg.compute_unique_block_coordinates(di, Kt, E, 1000.0, a.max_depth)
        vbg.integrate(blocks, di, ci, Kt, Kt, E, 1000.0, a.max_depth)
        n += 1
    cloud = vbg.extract_point_cloud(weight_threshold=3.0).to_legacy()
    mesh = vbg.extract_triangle_mesh(weight_threshold=3.0).to_legacy()

    # level the map to its floor (removes the camera mount's pitch from the "up" estimate)
    P = np.asarray(cloud.points)
    cells = np.floor(P[:, :2]).astype(int)
    uniq, inv = np.unique(cells, axis=0, return_inverse=True)
    xy, f = [], []
    for k in range(len(uniq)):
        z = P[inv.ravel() == k, 2]
        if len(z) > 200:
            xy.append(uniq[k] + 0.5); f.append(np.percentile(z, 2))
    xy, f = np.array(xy), np.array(f)
    keep = np.ones(len(f), bool)
    for _ in range(3):
        coef, *_ = np.linalg.lstsq(np.c_[xy[keep], np.ones(keep.sum())], f[keep], rcond=None)
        res = f - np.c_[xy, np.ones(len(f))] @ coef
        keep = np.abs(res) < 3 * np.median(np.abs(res[keep])) + 0.02
    nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
    v = np.cross(nrm, [0, 0, 1]); sv = np.linalg.norm(v)
    L = np.eye(4)
    if sv > 1e-9:
        Kx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        L[:3, :3] = np.eye(3) + Kx + Kx @ Kx * ((1 - nrm[2]) / sv ** 2)
    L[2, 3] = -coef[2]                                                # floor at z = 0
    cloud.transform(L); mesh.transform(L)
    T = np.einsum("ij,njk->nik", L, T)
    print(f"leveled by {np.degrees(np.arccos(nrm[2])):.2f} deg; floor deviation median {100*np.median(np.abs(res[keep])):.1f} cm")
    from scipy.spatial.transform import Rotation
    q = Rotation.from_matrix(T[:, :3, :3]).as_quat()
    np.savetxt(f"{a.run}/trajectory_map.csv", np.c_[t, T[:, :3, 3], q], fmt=["%d"] + ["%.5f"] * 7, delimiter=",",
               header="t_ns,x,y,z,qx,qy,qz,qw (left optical camera, map frame: floor at z=0)", comments="")
    mesh.compute_vertex_normals()
    o3d.io.write_point_cloud(f"{a.run}/dense_map.ply", cloud)
    o3d.io.write_triangle_mesh(f"{a.run}/dense_mesh.ply", mesh)

    P = np.asarray(cloud.points); C = (np.asarray(cloud.colors) * 255).astype(np.uint8)
    cam_h = np.mean(T[:, 2, 3])
    order = np.argsort(P[:, 2]); P, C = P[order], C[order]               # top-down: highest point wins
    P, C = P[P[:, 2] < cam_h + 1.8], C[P[:, 2] < cam_h + 1.8]          # drop the ceiling
    res = 0.03
    lo, hi = P[:, :2].min(0) - 0.3, P[:, :2].max(0) + 0.3
    W2, H2 = ((hi - lo) / res).astype(int) + 1
    img = np.full((H2, W2, 3), 255, np.uint8)
    uv = ((P[:, :2] - lo) / res).astype(int)
    img[H2 - 1 - uv[:, 1], uv[:, 0]] = C[:, ::-1]
    cv2.imwrite(f"{a.run}/dense_top.png", img)
    print(f"fused {n} clouds -> {len(P)} points, mesh {len(mesh.vertices)} vertices, extent {np.ptp(P, 0).round(1)}")


if __name__ == "__main__":
    main()
