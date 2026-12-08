"""Generate ORB-SLAM3 settings from the recorded calibration and run one replay experiment.
   python run_exp.py <name> [--mode stereo_inertial|stereo] [--scale 1.0] [--features 1200]
                     [--noise sdk|euroc|d435i] [--noise-scale 1] [--th-depth 5] [--speed 1]"""
import argparse, os, subprocess, time
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "orbreplay", "build", "orbreplay")
WORK = os.environ.get("REPLAY_WORK", os.getcwd())   # dataset, clouds.npz and runs/ live here

VOCAB = os.environ.get("ORB_VOCAB", "ORBvoc.txt")

# from the recording: zed/left/calibration, tf zed_camera -> zed_imu
FX, CX, CY, W, H, BASELINE = 525.98, 619.84, 362.33, 1280, 720, 63.015 / 525.98
T_CAM_IMU = np.eye(4)
T_CAM_IMU[:3, :3] = Rot.from_quat([-0.0066, 0.001, 0.0066, 1.0]).as_matrix()
T_CAM_IMU[:3, 3] = [-0.002, -0.0231, 0.0002]
T_CAM_OPT = np.eye(4)
T_CAM_OPT[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
NOISE = {   # gyro noise, accel noise, gyro walk, accel walk
    "sdk": (8.71e-05, 4.40e-04, 7.40e-04, 2.02e-02),          # what the car uses (ZED SDK values)
    "euroc": (1.7e-4, 2.0e-3, 1.9393e-05, 3.0e-03),            # ORB-SLAM3 EuRoC settings
    "d435i": (1e-3, 1e-2, 1e-6, 1e-4),                         # ORB-SLAM3 RealSense D435i example
}


def real(v):
    s = f"{v:.10g}"
    return s if any(c in s for c in ".e") else s + ".0"


def write_settings(path, a):
    w, h = int(round(W * a.scale)), int(round(H * a.scale))
    s = w / W
    T = np.linalg.inv(T_CAM_IMU) @ T_CAM_OPT
    g, acc, gw, aw = (v * a.noise_scale for v in NOISE[a.noise])
    lines = ['%YAML:1.0', 'File.version: "1.0"', 'Camera.type: "Rectified"',
             f"Camera1.fx: {real(FX * s)}", f"Camera1.fy: {real(FX * s)}",
             f"Camera1.cx: {real(CX * s)}", f"Camera1.cy: {real(CY * s)}",
             f"Stereo.b: {real(BASELINE)}", f"Camera.width: {w}", f"Camera.height: {h}",
             f"Camera.fps: {a.fps}", "Camera.RGB: 0", f"Stereo.ThDepth: {real(a.th_depth / BASELINE)}",
             "IMU.T_b_c1: !!opencv-matrix", "   rows: 4", "   cols: 4", "   dt: f",
             "   data: [" + ", ".join(real(x) for x in T.flatten()) + "]",
             "IMU.InsertKFsWhenLost: 0", f"IMU.NoiseGyro: {real(g)}", f"IMU.NoiseAcc: {real(acc)}",
             f"IMU.GyroWalk: {real(gw)}", f"IMU.AccWalk: {real(aw)}", "IMU.Frequency: 400.0",
             f"ORBextractor.nFeatures: {a.features}", "ORBextractor.scaleFactor: 1.2", "ORBextractor.nLevels: 8",
             f"ORBextractor.iniThFAST: {a.ini_fast}", f"ORBextractor.minThFAST: {a.min_fast}"]
    if a.scale != 1.0:
        lines += [f"Camera.newWidth: {w}", f"Camera.newHeight: {h}"]
        # images are full-res; ORB-SLAM3 resizes them, intrinsics above are for the full image
        lines = [l for l in lines if not l.startswith(("Camera1.f", "Camera1.c", "Camera.width", "Camera.height"))]
        lines += [f"Camera1.fx: {real(FX)}", f"Camera1.fy: {real(FX)}", f"Camera1.cx: {real(CX)}",
                  f"Camera1.cy: {real(CY)}", f"Camera.width: {W}", f"Camera.height: {H}"]
    lines += ["Viewer.KeyFrameSize: 0.05", "Viewer.KeyFrameLineWidth: 1.0", "Viewer.GraphLineWidth: 0.9",
              "Viewer.PointSize: 2.0", "Viewer.CameraSize: 0.08", "Viewer.CameraLineWidth: 3.0",
              "Viewer.ViewpointX: 0.0", "Viewer.ViewpointY: -0.7", "Viewer.ViewpointZ: -3.5", "Viewer.ViewpointF: 500.0"]
    open(path, "w").write("\n".join(lines) + "\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("--mode", default="stereo_inertial")
    p.add_argument("--scale", type=float, default=1.0)
    p.add_argument("--features", type=int, default=1200)
    p.add_argument("--noise", default="sdk")
    p.add_argument("--noise-scale", type=float, default=1.0)
    p.add_argument("--th-depth", type=float, default=5.0)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--ini-fast", type=int, default=20)
    p.add_argument("--min-fast", type=int, default=7)
    p.add_argument("--speed", type=float, default=1.0)
    p.add_argument("--dataset", default=os.path.join(WORK, "ds"))
    a = p.parse_args()
    out = os.path.join(WORK, "runs", a.name)
    os.makedirs(out, exist_ok=True)
    write_settings(os.path.join(out, "settings.yaml"), a)
    open(os.path.join(out, "args.txt"), "w").write(str(vars(a)) + "\n")
    t0 = time.time()
    with open(os.path.join(out, "log.txt"), "w") as log:
        rc = subprocess.call([TOOL, VOCAB, os.path.join(out, "settings.yaml"), a.dataset, out, a.mode, str(a.speed)],
                             stdout=log, stderr=subprocess.STDOUT)
    print(f"{a.name}: exit {rc} in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
