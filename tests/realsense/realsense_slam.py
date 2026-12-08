#!/usr/bin/env python3
"""Offline RGB-D (+IMU) SLAM on an MCAP from realsense_slam_record.py.

Pipeline
  1. Color is re-projected into the depth camera (per-pixel, using the depth and
     the factory extrinsics), so every pixel has color + metric depth in one frame
     (camera_depth_optical_frame).
  2. Tracking: ORB features are matched against the current keyframe and the
     pose comes from PnP-RANSAC on the keyframe's 3D points. The Pixracer yaw
     (if recorded) gates bad PnP solutions and carries the pose through frames
     where vision fails (rotation from IMU, constant-velocity translation).
  3. Keyframes are linked by PnP, refined with colored ICP, and stored in a
     pose graph. Each new keyframe is checked against older keyframes for
     loop closures (ORB appearance -> PnP -> colored ICP verification).
  4. The pose graph is optimized (Open3D Levenberg-Marquardt), and every
     frame is fused into a TSDF volume with the optimized poses.

Outputs (in --out, default ./slam_out/<recording name>)
  map.ply              colored point cloud of the fused map (map frame, z up)
  mesh.ply             triangle mesh of the fused map
  trajectory_tum.txt   camera_link pose per frame: t x y z qx qy qz qw (TUM format)
  trajectory.png       top-down view: path, keyframes, loop closures
  slam.mcap            /tf (map -> camera_link), /slam/path, /slam/map for Foxglove.
                       Open it together with the recording to see the images in 3D.

Map frame = camera_link at the first frame (x forward, y left, z up).

Usage
  python realsense_slam.py mcaps/slam_20261105_133906.mcap
  python realsense_slam.py rec.mcap --start 5 --end 60 --viz
Needs: pip install open3d opencv-python-headless numpy mcap mcap-ros2-support
(open3d has no Python 3.13+ wheels yet: use a 3.10-3.12 venv)
"""
import argparse
import json
import math
import os
import time
from dataclasses import dataclass, field

import cv2
import numpy as np
import open3d as o3d
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

COLOR_TOPIC = "/camera/color/image_raw/compressed"
DEPTH_TOPIC = "/camera/depth/image_rect_raw"
IMU_TOPIC = "/pixracer/imu"

# camera_link (x fwd, y left, z up) -> optical (x right, y down, z fwd)
T_LINK_OPT = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)


# ============================================================== small math helpers

def se3(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.ravel(t)
    return T


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def yaw_about_y(R):
    """Rotation angle about the optical y axis (down) = camera heading change."""
    return math.atan2(R[0, 2], R[2, 2])


def rot_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def mat_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return (q[0], q[1], q[2], (R[k, j] - R[j, k]) / s)


# ============================================================== loading

def load_calibration(path):
    with open(path, "rb") as f:
        for m in make_reader(f).iter_metadata():
            if m.name == "calibration":
                out = {}
                for k, v in m.metadata.items():      # values are JSON (numbers too) or plain strings
                    try:
                        out[k] = json.loads(v)
                    except ValueError:
                        out[k] = v
                return out
    raise SystemExit("no 'calibration' metadata in the MCAP (was it made by realsense_slam_record.py?)")


def load_imu_yaw(path):
    """Unwrapped Pixracer yaw (NED, + = turning right) vs time, or None."""
    ts, yaws = [], []
    with open(path, "rb") as f:
        r = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, _, _, msg in r.iter_decoded_messages(topics=[IMU_TOPIC]):
            if msg.orientation_covariance[0] < 0:          # no orientation yet
                continue
            q = msg.orientation
            ts.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            yaws.append(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    if len(ts) < 10:
        return None
    return np.array(ts), np.unwrap(np.array(yaws))


def iter_frames(path, start, end, stride):
    """Yield (t, color_bgr, depth_u16) for color/depth pairs with matching stamps."""
    t0, last, n = None, {}, 0
    with open(path, "rb") as f:
        r = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, ch, _, msg in r.iter_decoded_messages(topics=[COLOR_TOPIC, DEPTH_TOPIC]):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t0 = t if t0 is None else t0
            if t - t0 < start:
                continue
            if end and t - t0 > end:
                break
            last[ch.topic] = (t, msg)
            if len(last) < 2:
                continue
            (tc, mc), (td, md) = last[COLOR_TOPIC], last[DEPTH_TOPIC]
            if abs(tc - td) > 0.005:
                continue
            last.clear()
            n += 1
            if (n - 1) % stride:
                continue
            color = cv2.imdecode(np.frombuffer(bytes(mc.data), np.uint8), cv2.IMREAD_COLOR)
            depth = np.frombuffer(bytes(md.data), np.uint16).reshape(md.height, md.width)
            yield td, td - t0, color, depth


# ============================================================== color -> depth registration

class ColorToDepth:
    """Sample the color image at each depth pixel's projection in the color camera."""

    def __init__(self, cal, depth_scale, max_depth, track_depth):
        di, ci = cal["intrinsics"]["depth"], cal["intrinsics"]["color"]
        self.W, self.H = di["width"], di["height"]
        self.K = np.array([[di["fx"], 0, di["ppx"]], [0, di["fy"], di["ppy"]], [0, 0, 1]])
        self.ci = ci
        e = cal["extrinsics_to_depth"]["color"]                       # color -> depth
        R_dc = np.array(e["rotation_col_major"]).reshape(3, 3).T
        t_dc = np.array(e["translation_m"])
        self.R_cd, self.t_cd = R_dc.T, -R_dc.T @ t_dc                 # depth -> color
        u, v = np.meshgrid(np.arange(self.W), np.arange(self.H))
        self.rx = ((u - di["ppx"]) / di["fx"]).astype(np.float32)
        self.ry = ((v - di["ppy"]) / di["fy"]).astype(np.float32)
        self.scale, self.max_depth, self.track_depth = depth_scale, max_depth, track_depth

    def __call__(self, color, depth_u16):
        z = depth_u16.astype(np.float32) * self.scale
        zz = np.where((z > 0.1) & (z < self.track_depth), z, 3.0)    # far guess where no depth
        P = np.stack([self.rx * zz, self.ry * zz, zz], -1) @ self.R_cd.T.astype(np.float32) + self.t_cd
        ci = self.ci
        mx = (ci["fx"] * P[..., 0] / P[..., 2] + ci["ppx"]).astype(np.float32)
        my = (ci["fy"] * P[..., 1] / P[..., 2] + ci["ppy"]).astype(np.float32)
        reg = cv2.remap(color, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        inside = (mx >= 0) & (mx < ci["width"] - 1) & (my >= 0) & (my < ci["height"] - 1)
        good_map = (z > 0.1) & (z < self.max_depth) & inside           # for fusion / ICP
        good_track = (z > 0.1) & (z < self.track_depth) & inside       # for feature 3D points
        return reg, z, inside, good_map, good_track


# ============================================================== frames, keyframes

@dataclass
class Frame:
    idx: int
    t: float
    rel_t: float
    kps: np.ndarray            # (N,2) pixel coords
    des: np.ndarray            # ORB descriptors
    pts3d: np.ndarray          # (N,3) in this camera frame (nan where no depth)
    pose: np.ndarray = field(default_factory=lambda: np.eye(4))     # world <- camera
    color: np.ndarray = None   # registered color (depth frame), kept for keyframes
    depth: np.ndarray = None   # metres, masked to the color-valid area


class Slam:
    def __init__(self, cal, imu, a):
        self.a = a
        self.reg = ColorToDepth(cal, cal["depth_scale_m_per_unit"], a.max_depth, a.track_depth)
        self.K = self.reg.K
        di = cal["intrinsics"]["depth"]
        self.o3d_K = o3d.camera.PinholeCameraIntrinsic(di["width"], di["height"], di["fx"], di["fy"],
                                                       di["ppx"], di["ppy"])
        self.orb = cv2.ORB_create(nfeatures=a.features, scaleFactor=1.2, nlevels=8, fastThreshold=12)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.imu = imu
        self.imu_sign = None                     # learned: camera yaw = sign * imu yaw
        self.sign_samples = []
        self.keyframes, self.edges, self.loops = [], [], []
        self.kf = None
        self.prev = None
        self.prev_vel = np.eye(4)                # last inter-frame motion (constant-velocity model)
        self.frame_log = []                      # (t, kf_index, T_kf_frame)
        self.stats = {"frames": 0, "pnp": 0, "imu_fallback": 0, "imu_rejected": 0, "kf": 0}

    # ---------------------------------------------------------------- features
    def make_frame(self, idx, t, rel_t, color, depth_u16):
        reg, z, inside, good, good_track = self.reg(color, depth_u16)
        mask = cv2.erode(inside.astype(np.uint8) * 255, np.ones((15, 15), np.uint8))
        gray = cv2.cvtColor(reg, cv2.COLOR_BGR2GRAY)
        kps, des = self.orb.detectAndCompute(gray, mask)
        uv = np.array([k.pt for k in kps], np.float32).reshape(-1, 2)
        pts = np.full((len(uv), 3), np.nan, np.float32)
        if len(uv):
            ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
            zk = np.where(good_track[vi, ui], z[vi, ui], np.nan)
            pts[:, 0] = self.reg.rx[vi, ui] * zk
            pts[:, 1] = self.reg.ry[vi, ui] * zk
            pts[:, 2] = zk
        f = Frame(idx, t, rel_t, uv, des, pts)
        f.color = cv2.cvtColor(reg, cv2.COLOR_BGR2RGB)
        f.depth = np.where(good, z, 0).astype(np.float32)
        return f

    def match(self, a, b, ratio=0.75):
        if a.des is None or b.des is None or len(a.des) < 2 or len(b.des) < 2:
            return []
        out = []
        for m in self.bf.knnMatch(a.des, b.des, k=2):
            if len(m) == 2 and m[0].distance < ratio * m[1].distance:
                out.append(m[0])
        return out

    def pnp(self, ref, cur, init=None):
        """Pose of cur in ref's frame (T_ref_cur) from ref 3D <-> cur 2D, or None."""
        ms = [m for m in self.match(ref, cur) if not np.isnan(ref.pts3d[m.queryIdx, 2])]
        if len(ms) < self.a.min_inliers:
            return None, len(ms)
        obj = np.array([ref.pts3d[m.queryIdx] for m in ms], np.float64)
        img = np.array([cur.kps[m.trainIdx] for m in ms], np.float64)
        kw = {}
        if init is not None:                                  # guess = T_cur_ref
            T = np.linalg.inv(init)
            kw = dict(useExtrinsicGuess=True, rvec=cv2.Rodrigues(T[:3, :3])[0].copy(),
                      tvec=T[:3, 3].reshape(3, 1).copy())
        ok, rvec, tvec, inl = cv2.solvePnPRansac(obj, img, self.K, None, iterationsCount=300,
                                                 reprojectionError=3.0, confidence=0.999,
                                                 flags=cv2.SOLVEPNP_ITERATIVE, **kw)
        if not ok or inl is None or len(inl) < self.a.min_inliers:
            return None, 0 if inl is None else len(inl)
        inl = inl.ravel()
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], self.K, None, rvec, tvec)
        T_cur_ref = se3(cv2.Rodrigues(rvec)[0], tvec)
        return np.linalg.inv(T_cur_ref), len(inl)

    # ---------------------------------------------------------------- IMU
    def imu_dyaw(self, t0, t1):
        if self.imu is None:
            return None
        ts, ys = self.imu
        if t0 < ts[0] or t1 > ts[-1]:
            return None
        return float(np.interp(t1, ts, ys) - np.interp(t0, ts, ys))

    def imu_check(self, T_ref_cur, ref, cur):
        """True if the PnP heading change agrees with the IMU (or no IMU info)."""
        d = self.imu_dyaw(ref.t, cur.t)
        if d is None:
            return True
        cam = yaw_about_y(T_ref_cur[:3, :3])
        if self.imu_sign is None:                 # learn the axis sign from good tracks
            if abs(d) > math.radians(1.0):
                self.sign_samples.append((cam, d))
            if sum(x[1] ** 2 for x in self.sign_samples) > math.radians(20) ** 2:
                c = sum(x[0] * x[1] for x in self.sign_samples)
                g = c / sum(x[1] ** 2 for x in self.sign_samples)
                self.imu_sign = 1.0 if c > 0 else -1.0
                print(f"[imu] camera yaw = {g:+.2f} x Pixracer yaw (using sign {self.imu_sign:+.0f})")
            return True
        return abs(cam - self.imu_sign * d) < math.radians(self.a.imu_gate)

    def imu_motion(self, ref, cur, T_ref_prev):
        """Fallback pose: rotation from the IMU, translation from a damped constant
        velocity (clamped to 10 cm/frame so a bad estimate can't run away)."""
        v = self.prev_vel.copy()
        v[:3, 3] *= 0.5
        n = np.linalg.norm(v[:3, 3])
        if n > 0.10:
            v[:3, 3] *= 0.10 / n
        T = T_ref_prev @ v
        d = self.imu_dyaw(ref.t, cur.t)
        if d is not None and self.imu_sign is not None:
            T = se3(rot_y(self.imu_sign * d), T[:3, 3])
        return T

    # ---------------------------------------------------------------- keyframes / graph
    def cloud(self, f):
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(f.color)), o3d.geometry.Image(f.depth),
            depth_scale=1.0, depth_trunc=self.a.max_depth, convert_rgb_to_intensity=False)
        pc = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, self.o3d_K)
        pc = pc.voxel_down_sample(self.a.icp_voxel)
        pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=self.a.icp_voxel * 3, max_nn=30))
        return pc

    def refine(self, src, dst, T_dst_src):
        """Colored ICP from src keyframe into dst; returns (T, info) or (None, None)."""
        ps, pd = src._cloud, dst._cloud
        if len(ps.points) < 200 or len(pd.points) < 200:
            return None, None
        T = T_dst_src
        try:
            for r in (self.a.icp_voxel * 2.5, self.a.icp_voxel * 1.5):
                res = o3d.pipelines.registration.registration_colored_icp(
                    ps, pd, r, T, o3d.pipelines.registration.TransformationEstimationForColoredICP(),
                    o3d.pipelines.registration.ICPConvergenceCriteria(relative_fitness=1e-6,
                                                                      relative_rmse=1e-6, max_iteration=30))
                T = res.transformation
        except RuntimeError:
            return None, None
        dT = np.linalg.inv(T_dst_src) @ T
        if (res.fitness < 0.3 or np.linalg.norm(dT[:3, 3]) > 0.10
                or rot_angle(dT[:3, :3]) > math.radians(5)):
            return None, None
        info = o3d.pipelines.registration.get_information_matrix_from_point_clouds(
            ps, pd, self.a.icp_voxel * 1.5, T)
        return T, info

    def edge_info(self, n_inliers):
        return np.eye(6) * max(n_inliers, 1) * 10.0

    def add_keyframe(self, f):
        f._cloud = self.cloud(f)
        f._kfi = len(self.keyframes)
        if self.keyframes:
            prev = self.keyframes[-1]
            T_prev_f = np.linalg.inv(prev.pose) @ f.pose
            T_f_prev = np.linalg.inv(T_prev_f)
            T, info = self.refine(prev, f, T_f_prev)
            if T is None:
                T, info = T_f_prev, self.edge_info(getattr(f, "_inliers", 30))
            else:
                f.pose = prev.pose @ np.linalg.inv(T)          # use the refined relative pose
            self.edges.append((prev._kfi, f._kfi, T, info, False))
        self.keyframes.append(f)
        self.kf = f
        self.stats["kf"] += 1
        if f._kfi >= self.a.loop_min_gap:
            self.detect_loops(f)

    def detect_loops(self, f):
        cands = []
        for k in self.keyframes[: f._kfi - self.a.loop_min_gap]:
            n = len(self.match(k, f, ratio=0.7))
            if n >= self.a.loop_min_matches:
                cands.append((n, k))
        for n, k in sorted(cands, key=lambda x: -x[0])[:3]:
            T_k_f, inl = self.pnp(k, f)
            if T_k_f is None or inl < self.a.loop_min_inliers:
                continue
            T_f_k = np.linalg.inv(T_k_f)
            T, info = self.refine(k, f, T_f_k)
            if T is None:
                continue
            self.edges.append((k._kfi, f._kfi, T, info, True))
            self.loops.append((k._kfi, f._kfi, inl))
            print(f"[loop] keyframe {f._kfi} (t={f.rel_t:.1f}s) <-> keyframe {k._kfi} "
                  f"(t={k.rel_t:.1f}s)  {inl} inliers")
            break

    # ---------------------------------------------------------------- tracking
    def track(self, f):
        self.stats["frames"] += 1
        if self.kf is None:
            f._inliers = 999
            self.add_keyframe(f)
            self.prev, self.prev_T, self.prev_ok, self.prev_inl = f, np.eye(4), True, 999
            self.frame_log.append((f.t, f._kfi, np.eye(4)))
            return
        guess = self.prev_T @ self.prev_vel
        T, inl = self.pnp(self.kf, f, init=guess)
        ok = T is not None and self.imu_check(T, self.kf, f)
        if T is not None and not ok:
            self.stats["imu_rejected"] += 1
        # tracking weakening (or lost): promote the previous frame to keyframe and retry.
        # Its pose is the best estimate we have (vision, or IMU while lost), so this
        # also re-acquires tracking one frame after vision comes back.
        if (not ok or inl < self.a.kf_inliers) and self.prev is not self.kf:
            self.prev.pose = self.kf.pose @ self.prev_T
            self.prev._inliers = self.prev_inl if self.prev_ok else 3
            self.add_keyframe(self.prev)
            self.prev_T = np.eye(4)
            guess = self.prev_vel
            T, inl = self.pnp(self.kf, f, init=guess)
            ok = T is not None and self.imu_check(T, self.kf, f)
        if ok:
            self.stats["pnp"] += 1
        else:
            T = self.imu_motion(self.kf, f, self.prev_T)
            self.stats["imu_fallback"] += 1
        # keyframe on distance / angle too
        f.pose = self.kf.pose @ T
        self.prev_vel = np.linalg.inv(self.prev_T) @ T
        self.prev, self.prev_T, self.prev_ok, self.prev_inl = f, T, ok, inl
        self.frame_log.append((f.t, self.kf._kfi, T))
        if ok and (np.linalg.norm(T[:3, 3]) > self.a.kf_dist or
                   rot_angle(T[:3, :3]) > math.radians(self.a.kf_angle)):
            f._inliers = inl
            self.add_keyframe(f)
            self.prev_T = np.eye(4)
            self.frame_log[-1] = (f.t, f._kfi, np.eye(4))

    # ---------------------------------------------------------------- optimization
    def optimize(self):
        reg = o3d.pipelines.registration
        pg = reg.PoseGraph()
        for k in self.keyframes:
            pg.nodes.append(reg.PoseGraphNode(k.pose.copy()))
        for s, d, T, info, unc in self.edges:
            pg.edges.append(reg.PoseGraphEdge(s, d, T, info, uncertain=unc))   # T maps s into d
        if self.loops:
            o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
            reg.global_optimization(pg, reg.GlobalOptimizationLevenbergMarquardt(),
                                    reg.GlobalOptimizationConvergenceCriteria(),
                                    reg.GlobalOptimizationOption(max_correspondence_distance=self.a.icp_voxel * 1.5,
                                                                 edge_prune_threshold=0.25,
                                                                 preference_loop_closure=2.0,
                                                                 reference_node=0))
        return [np.array(n.pose) for n in pg.nodes]


# ============================================================== outputs

def write_foxglove(path, times, poses_map_link, cloud_map):
    from mcap_ros2.writer import Writer
    sep = "=" * 80 + "\n"
    tm = "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
    hd = "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
    v3 = "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n"
    qt = "MSG: geometry_msgs/Quaternion\nfloat64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
    pt = "MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z\n"
    tf_def = ("geometry_msgs/TransformStamped[] transforms\n" + sep +
              "MSG: geometry_msgs/TransformStamped\nstd_msgs/Header header\nstring child_frame_id\n"
              "geometry_msgs/Transform transform\n" + sep + hd + sep + tm + sep +
              "MSG: geometry_msgs/Transform\ngeometry_msgs/Vector3 translation\n"
              "geometry_msgs/Quaternion rotation\n" + sep + v3 + sep + qt)
    path_def = ("std_msgs/Header header\ngeometry_msgs/PoseStamped[] poses\n" + sep + hd + sep + tm + sep +
                "MSG: geometry_msgs/PoseStamped\nstd_msgs/Header header\ngeometry_msgs/Pose pose\n" + sep +
                "MSG: geometry_msgs/Pose\ngeometry_msgs/Point position\ngeometry_msgs/Quaternion orientation\n"
                + sep + pt + sep + qt)
    pc_def = ("std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\n"
              "bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense\n" + sep +
              hd + sep + tm + sep +
              "MSG: sensor_msgs/PointField\nuint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\n"
              "uint8 INT32=5\nuint8 UINT32=6\nuint8 FLOAT32=7\nuint8 FLOAT64=8\n"
              "string name\nuint32 offset\nuint8 datatype\nuint32 count\n")

    def st(t):
        return {"sec": int(t), "nanosec": int(round((t - int(t)) * 1e9)) % 1_000_000_000}

    def pose_dict(T):
        q = mat_to_quat(T[:3, :3])
        return {"position": dict(zip("xyz", map(float, T[:3, 3]))), "orientation": dict(zip("xyzw", q))}

    with open(path, "wb") as f:
        w = Writer(f, compression="lz4")
        s_tf = w.register_msgdef("tf2_msgs/msg/TFMessage", tf_def)
        s_path = w.register_msgdef("nav_msgs/msg/Path", path_def)
        s_pc = w.register_msgdef("sensor_msgs/msg/PointCloud2", pc_def)
        t0 = times[0]
        # map cloud: x y z float32 + rgb packed float
        P = np.asarray(cloud_map.points, np.float32)
        C = (np.asarray(cloud_map.colors) * 255).astype(np.uint32)
        rgb = ((C[:, 0] << 16) | (C[:, 1] << 8) | C[:, 2]).astype(np.uint32)
        buf = np.zeros(len(P), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        buf["x"], buf["y"], buf["z"], buf["rgb"] = P[:, 0], P[:, 1], P[:, 2], rgb
        fields = [{"name": n, "offset": 4 * i, "datatype": 7, "count": 1}
                  for i, n in enumerate(("x", "y", "z", "rgb"))]
        ns = int(t0 * 1e9)
        w.write_message("/slam/map", s_pc, {"header": {"stamp": st(t0), "frame_id": "map"}, "height": 1,
                                            "width": len(P), "fields": fields, "is_bigendian": False,
                                            "point_step": 16, "row_step": 16 * len(P),
                                            "data": buf.tobytes(), "is_dense": True}, ns, ns)
        w.write_message("/slam/path", s_path, {
            "header": {"stamp": st(t0), "frame_id": "map"},
            "poses": [{"header": {"stamp": st(t), "frame_id": "map"}, "pose": pose_dict(T)}
                      for t, T in zip(times, poses_map_link)]}, ns, ns)
        for t, T in zip(times, poses_map_link):
            q = mat_to_quat(T[:3, :3])
            n = int(t * 1e9)
            w.write_message("/tf", s_tf, {"transforms": [{
                "header": {"stamp": st(t), "frame_id": "map"}, "child_frame_id": "camera_link",
                "transform": {"translation": dict(zip("xyz", map(float, T[:3, 3]))),
                              "rotation": dict(zip("xyzw", q))}}]}, n, n)
        w.finish()


def draw_topdown(path, xy, kf_xy, loops_xy, raw_xy):
    pts = np.vstack([xy, raw_xy]) if len(raw_xy) else xy
    lo, hi = pts.min(0) - 0.5, pts.max(0) + 0.5
    size = 900
    s = (size - 40) / max(hi - lo)

    def px(p):    # map x forward -> image up, y left -> image left
        return (int(20 + (hi[1] - p[1]) * s), int(20 + (hi[0] - p[0]) * s))
    img = np.full((size, size, 3), 255, np.uint8)
    for gx in np.arange(math.floor(lo[0]), math.ceil(hi[0]) + 1):
        cv2.line(img, px((gx, lo[1])), px((gx, hi[1])), (235, 235, 235), 1)
    for gy in np.arange(math.floor(lo[1]), math.ceil(hi[1]) + 1):
        cv2.line(img, px((lo[0], gy)), px((hi[0], gy)), (235, 235, 235), 1)
    if len(raw_xy):
        cv2.polylines(img, [np.array([px(p) for p in raw_xy], np.int32)], False, (180, 180, 180), 1)
    cv2.polylines(img, [np.array([px(p) for p in xy], np.int32)], False, (200, 90, 20), 2)
    for p in kf_xy:
        cv2.circle(img, px(p), 3, (40, 40, 40), -1)
    for a, b in loops_xy:
        cv2.line(img, px(a), px(b), (40, 40, 220), 2)
    cv2.circle(img, px(xy[0]), 7, (40, 170, 40), -1)
    cv2.circle(img, px(xy[-1]), 7, (40, 40, 220), 2)
    cv2.putText(img, "blue: optimized path   grey: before loop closure   red: loop closures   "
                "green: start   1 m grid", (12, size - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 60), 1)
    cv2.imwrite(path, img)


# ============================================================== main

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mcap")
    p.add_argument("--out", default=None, help="output dir (default ./slam_out/<recording>)")
    p.add_argument("--start", type=float, default=0.0, help="s into the recording")
    p.add_argument("--end", type=float, default=0.0, help="s into the recording (0 = to the end)")
    p.add_argument("--stride", type=int, default=1, help="use every Nth frame")
    p.add_argument("--no-imu", action="store_true", help="ignore the Pixracer IMU")
    p.add_argument("--features", type=int, default=1500)
    p.add_argument("--max-depth", type=float, default=4.0,
                   help="m, depth used for the map / ICP (D435 gets noisy beyond ~4 m)")
    p.add_argument("--track-depth", type=float, default=6.0,
                   help="m, depth range for feature 3D points (PnP tolerates more noise)")
    p.add_argument("--min-inliers", type=int, default=25)
    p.add_argument("--kf-inliers", type=int, default=80, help="new keyframe when tracking drops below this")
    p.add_argument("--kf-dist", type=float, default=0.25, help="m between keyframes")
    p.add_argument("--kf-angle", type=float, default=12.0, help="deg between keyframes")
    p.add_argument("--imu-gate", type=float, default=8.0,
                   help="deg: reject PnP whose heading change disagrees with the IMU by more")
    p.add_argument("--icp-voxel", type=float, default=0.03, help="m")
    p.add_argument("--loop-min-gap", type=int, default=20, help="keyframes before a loop can close")
    p.add_argument("--loop-min-matches", type=int, default=60)
    p.add_argument("--loop-min-inliers", type=int, default=40)
    p.add_argument("--tsdf-voxel", type=float, default=0.02, help="m")
    p.add_argument("--tsdf-stride", type=int, default=2, help="fuse every Nth frame into the map")
    p.add_argument("--viz", action="store_true", help="open a 3D window with the map + path at the end")
    a = p.parse_args()

    name = os.path.splitext(os.path.basename(a.mcap))[0]
    out = a.out or os.path.join("slam_out", name)
    os.makedirs(out, exist_ok=True)
    cal = load_calibration(a.mcap)
    imu = None if a.no_imu else load_imu_yaw(a.mcap)
    print(f"[slam] {a.mcap}\n       IMU: {'Pixracer yaw, %d samples' % len(imu[0]) if imu else 'none'}  "
          f"usb {cal.get('usb')}  emitter {cal.get('emitter')}")

    slam = Slam(cal, imu, a)
    t_wall = time.time()
    times = []
    for i, (t, rel, color, depth) in enumerate(iter_frames(a.mcap, a.start, a.end, a.stride)):
        f = slam.make_frame(i, t, rel, color, depth)
        slam.track(f)
        times.append(t)
        if i % 100 == 0:
            s = slam.stats
            print(f"[track] t={rel:6.1f}s frame {i:5d}  keyframes {s['kf']:4d}  "
                  f"vision {s['pnp']}/{s['frames']}  imu-fallback {s['imu_fallback']}  "
                  f"imu-rejected {s['imu_rejected']}  loops {len(slam.loops)}")
    if len(slam.keyframes) < 2:
        raise SystemExit("not enough keyframes")
    s = slam.stats
    print(f"[track] done: {s['frames']} frames, {s['kf']} keyframes, vision tracked "
          f"{100 * s['pnp'] / max(s['frames'] - 1, 1):.0f}%, IMU fallback {s['imu_fallback']}, "
          f"IMU-rejected PnP {s['imu_rejected']}, loop closures {len(slam.loops)}  "
          f"({time.time() - t_wall:.0f} s)")

    raw_kf = [k.pose.copy() for k in slam.keyframes]
    opt_kf = slam.optimize()

    def frame_poses(kf_poses):
        return [kf_poses[k] @ T for _, k, T in slam.frame_log]
    raw_poses, poses = frame_poses(raw_kf), frame_poses(opt_kf)
    to_map = T_LINK_OPT                                     # map = camera_link at t0
    opt_to_link = np.linalg.inv(T_LINK_OPT)
    poses_map_link = [to_map @ P @ opt_to_link for P in poses]
    raw_map_link = [to_map @ P @ opt_to_link for P in raw_poses]

    # ---- fuse
    print("[map] fusing frames into TSDF ...")
    # (Open3D's legacy ScalableTSDFVolume returns nothing in 0.20, so use the tensor VoxelBlockGrid)
    import open3d.core as o3c
    vbg = o3d.t.geometry.VoxelBlockGrid(
        attr_names=("tsdf", "weight", "color"), attr_dtypes=(o3c.float32, o3c.float32, o3c.float32),
        attr_channels=((1), (1), (3)), voxel_size=a.tsdf_voxel, block_resolution=16,
        block_count=200000, device=o3c.Device("CPU:0"))
    K = o3c.Tensor(slam.K, o3c.float64)
    pose_by_t = dict(zip([x[0] for x in slam.frame_log], poses))
    n_fused = 0
    for i, (t, rel, color, depth) in enumerate(iter_frames(a.mcap, a.start, a.end, a.stride)):
        if i % a.tsdf_stride or t not in pose_by_t:
            continue
        f = slam.make_frame(i, t, rel, color, depth)
        dimg = o3d.t.geometry.Image(o3c.Tensor((f.depth * 1000).astype(np.uint16)))
        cimg = o3d.t.geometry.Image(o3c.Tensor(np.ascontiguousarray(f.color)))
        E = o3c.Tensor(np.linalg.inv(pose_by_t[t]), o3c.float64)
        blocks = vbg.compute_unique_block_coordinates(dimg, K, E, 1000.0, a.max_depth)
        vbg.integrate(blocks, dimg, cimg, K, K, E, 1000.0, a.max_depth)
        n_fused += 1
    print(f"[map] fused {n_fused} frames")
    cloud = vbg.extract_point_cloud(weight_threshold=2.0).to_legacy().transform(to_map)
    mesh = vbg.extract_triangle_mesh(weight_threshold=2.0).to_legacy().transform(to_map)
    mesh.compute_vertex_normals()
    o3d.io.write_point_cloud(os.path.join(out, "map.ply"), cloud)
    o3d.io.write_triangle_mesh(os.path.join(out, "mesh.ply"), mesh)

    # ---- trajectory files
    with open(os.path.join(out, "trajectory_tum.txt"), "w") as fo:
        fo.write("# timestamp tx ty tz qx qy qz qw  (camera_link in map)\n")
        for t, T in zip(times, poses_map_link):
            q = mat_to_quat(T[:3, :3])
            fo.write(f"{t:.6f} {T[0, 3]:.5f} {T[1, 3]:.5f} {T[2, 3]:.5f} "
                     f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}\n")
    xy = np.array([T[:2, 3] for T in poses_map_link])
    raw_xy = np.array([T[:2, 3] for T in raw_map_link]) if slam.loops else np.zeros((0, 2))
    kf_xy = [(to_map @ P)[:2, 3] for P in opt_kf]
    loops_xy = [(kf_xy[i], kf_xy[j]) for i, j, _ in slam.loops]
    draw_topdown(os.path.join(out, "trajectory.png"), xy, kf_xy, loops_xy, raw_xy)
    write_foxglove(os.path.join(out, "slam.mcap"), times, poses_map_link,
                   cloud.voxel_down_sample(0.03))

    length = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
    end_gap = float(np.linalg.norm(xy[-1] - xy[0]))
    z_range = float(np.ptp([T[2, 3] for T in poses_map_link]))
    print(f"[done] path length {length:.1f} m, start->end distance {end_gap:.2f} m, "
          f"height variation {z_range:.2f} m, map {len(cloud.points)} points")
    print(f"       wrote {out}/: map.ply mesh.ply trajectory_tum.txt trajectory.png slam.mcap")

    if a.viz:
        path_ls = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(np.array([T[:3, 3] for T in poses_map_link])),
            lines=o3d.utility.Vector2iVector([[i, i + 1] for i in range(len(poses_map_link) - 1)]))
        path_ls.paint_uniform_color([1, 0.3, 0])
        o3d.visualization.draw_geometries([cloud, path_ls], window_name=f"SLAM: {name}")


if __name__ == "__main__":
    main()
