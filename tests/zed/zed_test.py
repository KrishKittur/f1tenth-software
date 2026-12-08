"""
Stereo-inertial SLAM on a ZED camera, streamed live to Foxglove and recorded to MCAP.

Every run does both at once:
  - serves a Foxglove WebSocket on ws://<host>:8765 (Open connection > Foxglove WebSocket)
  - writes recordings/<name>_<timestamp>.mcap you can open in Foxglove later

Topics
  /zed/left/image          CompressedImage (JPEG) or RawImage with --raw
  /zed/right/image         same, right camera
  /zed/left/calibration    CameraCalibration (lets the 3D panel project the image)
  /zed/point_cloud         PointCloud, colored, camera frame, every Nth frame
  /zed/pose                PoseInFrame, camera pose in world
  /zed/path                PosesInFrame, full trajectory so far
  /tf                      FrameTransforms: world -> zed_camera -> zed_left_optical
  /zed/imu                 JSON: accel, gyro, IMU orientation
  /zed/tracking            JSON: tracking state, confidence, loop-closure status, fps
  /zed/map                 PointCloud, fused world map (only with --map)

Usage
  python zed_slam.py --svo drive.svo2              replay, process every frame
  python zed_slam.py --svo drive.svo2 --realtime   replay at recorded speed (may drop frames)
  python zed_slam.py --svo drive.svo2 --map        also build and stream the fused map
  python zed_slam.py                               live camera
  python zed_slam.py --host 0.0.0.0                view from another machine (e.g. Jetson -> laptop)

Requires: ZED SDK + pyzed, pip install foxglove-sdk numpy opencv-python
"""

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import foxglove
import numpy as np
import pyzed.sl as sl
from foxglove.messages import (
    CameraCalibration,
    CompressedImage,
    FrameTransform,
    FrameTransforms,
    PackedElementField,
    PackedElementFieldNumericType as NT,
    PointCloud,
    Pose,
    PoseInFrame,
    PosesInFrame,
    Quaternion,
    RawImage,
    Timestamp,
    Vector3,
)

WORLD = "world"
CAMERA = "zed_camera"          # body frame: x forward, y left, z up (ROS convention)
OPTICAL = "zed_left_optical"   # image frame: z forward, x right, y down
RIGHT_OPTICAL = "zed_right_optical"
BODY_TO_OPTICAL = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
IDENTITY = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

# x, y, z as float32, then the ZED's packed RGBA color as 4 bytes
XYZRGBA_FIELDS = [
    PackedElementField(name="x", offset=0, type=NT.Float32),
    PackedElementField(name="y", offset=4, type=NT.Float32),
    PackedElementField(name="z", offset=8, type=NT.Float32),
    PackedElementField(name="red", offset=12, type=NT.Uint8),
    PackedElementField(name="green", offset=13, type=NT.Uint8),
    PackedElementField(name="blue", offset=14, type=NT.Uint8),
    PackedElementField(name="alpha", offset=15, type=NT.Uint8),
]


def stamp(ns: int) -> Timestamp:
    return Timestamp(sec=ns // 1_000_000_000, nsec=ns % 1_000_000_000)


def xyzrgba_cloud(points: np.ndarray, frame_id: str, ns: int) -> PointCloud:
    """points: (..., 4) float32 from the ZED, NaN where depth is invalid."""
    flat = points.reshape(-1, 4)
    flat = np.ascontiguousarray(flat[np.isfinite(flat[:, 0])], dtype=np.float32)
    return PointCloud(
        timestamp=stamp(ns),
        frame_id=frame_id,
        pose=Pose(position=Vector3(x=0.0, y=0.0, z=0.0), orientation=IDENTITY),
        point_stride=16,
        fields=XYZRGBA_FIELDS,
        data=flat.tobytes(),
    )


def image_msg(mat: sl.Mat, frame_id: str, ns: int, raw: bool, jpeg_quality: int):
    bgra = mat.get_data()
    h, w = bgra.shape[:2]
    if raw:
        return RawImage(
            timestamp=stamp(ns), frame_id=frame_id, width=w, height=h,
            encoding="bgra8", step=w * 4, data=np.ascontiguousarray(bgra).tobytes(),
        )
    ok, jpg = cv2.imencode(".jpg", bgra[:, :, :3], [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
    return CompressedImage(timestamp=stamp(ns), frame_id=frame_id, data=jpg.tobytes(), format="jpeg")


def calibration_msg(cam_info, ns: int) -> CameraCalibration:
    conf = cam_info.camera_configuration
    left = conf.calibration_parameters.left_cam
    fx, fy, cx, cy = left.fx, left.fy, left.cx, left.cy
    return CameraCalibration(
        timestamp=stamp(ns),
        frame_id=OPTICAL,
        width=conf.resolution.width,
        height=conf.resolution.height,
        distortion_model="plumb_bob",
        D=[0.0] * 5,  # retrieve_image returns rectified images, so no distortion
        K=[fx, 0, cx, 0, fy, cy, 0, 0, 1],
        R=[1, 0, 0, 0, 1, 0, 0, 0, 1],
        P=[fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0],
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--svo", help="replay a recorded .svo/.svo2 file instead of the live camera")
    ap.add_argument("--realtime", action="store_true", help="replay the SVO at recorded speed")
    ap.add_argument("--map", action="store_true", help="build a fused point-cloud map (heavier on the GPU)")
    ap.add_argument("--area-in", help="load a saved .area file to relocalize in a known map")
    ap.add_argument("--raw", action="store_true", help="log uncompressed images (~80 MB/s at 720p)")
    ap.add_argument("--jpeg-quality", type=int, default=85)
    ap.add_argument("--pc-every", type=int, default=3, help="log the point cloud every N frames")
    ap.add_argument("--pc-scale", type=int, default=4, help="downsample point cloud by this factor per axis")
    ap.add_argument("--host", default="127.0.0.1", help="Foxglove server bind address")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--out", default="recordings", help="output directory")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    name = Path(args.svo).stem if args.svo else "live"
    base = out_dir / f"{name}_{datetime.now():%Y%m%d_%H%M%S}"

    # ---- camera ----
    zed = sl.Camera()
    init = sl.InitParameters()
    init.camera_resolution = sl.RESOLUTION.HD720
    init.camera_fps = 30
    init.depth_mode = sl.DEPTH_MODE.NEURAL
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD  # matches Foxglove/ROS
    if args.svo:
        init.set_from_svo_file(args.svo)
        init.svo_real_time_mode = args.realtime

    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        sys.exit(f"Could not open camera: >>{err}")
    cam_info = zed.get_camera_information()
    try:
        baseline = cam_info.camera_configuration.calibration_parameters.get_camera_baseline()  # meters
    except Exception:
        baseline = 0.12

    tracking = sl.PositionalTrackingParameters()
    tracking.enable_area_memory = True   # loop closure
    tracking.enable_imu_fusion = True    # visual-inertial
    tracking.set_floor_as_origin = False
    if args.area_in:
        tracking.area_file_path = args.area_in
    err = zed.enable_positional_tracking(tracking)
    if err != sl.ERROR_CODE.SUCCESS:
        sys.exit(f"Could not start tracking: {err}")

    fused = None
    if args.map:
        mapping = sl.SpatialMappingParameters(
            resolution=sl.MAPPING_RESOLUTION.MEDIUM,
            mapping_range=sl.MAPPING_RANGE.MEDIUM,
        )
        mapping.map_type = sl.SPATIAL_MAP_TYPE.FUSED_POINT_CLOUD
        zed.enable_spatial_mapping(mapping)
        fused = sl.FusedPointCloud()
>
    runtime = sl.RuntimeParameters()
    pose = sl.Pose()
    left, right, cloud = sl.Mat(), sl.Mat(), sl.Mat()
    res = cam_info.camera_configuration.resolution
    pc_res = sl.Resolution(res.width // args.pc_scale, res.height // args.pc_scale)
    sensors = sl.SensorsData()
    have_imu = True
    map_requested = False
    last_map_request = 0.0

    path_poses = []
    last_xyz = None
    frame = 0
    fps_t0, fps_n, fps = time.time(), 0, 0.0
    last_print = 0.0

    traj_file = open(base.with_suffix(".trajectory.csv"), "w", newline="")
    traj = csv.writer(traj_file)
    traj.writerow(["timestamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw", "confidence"])

    print("Running. Ctrl+C to stop.")
    try:
        while True:
            status = zed.grab(runtime)
            if status == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                print("End of SVO.")
                break
            if status != sl.ERROR_CODE.SUCCESS:
                continue

            ns = zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
            frame += 1

            # ---- raw stream ----
            zed.retrieve_image(left, sl.VIEW.LEFT)
            zed.retrieve_image(right, sl.VIEW.RIGHT)
            foxglove.log("/zed/left/image", image_msg(left, OPTICAL, ns, args.raw, args.jpeg_quality), log_time=ns)
            foxglove.log("/zed/right/image", image_msg(right, RIGHT_OPTICAL, ns, args.raw, args.jpeg_quality), log_time=ns)
            foxglove.log("/zed/left/calibration", calibration_msg(cam_info, ns), log_time=ns)

            if frame % args.pc_every == 0:
                zed.retrieve_measure(cloud, sl.MEASURE.XYZRGBA, sl.MEM.CPU, pc_res)
                foxglove.log("/zed/point_cloud", xyzrgba_cloud(cloud.get_data(), CAMERA, ns), log_time=ns)

            if have_imu:
                try:
                    zed.get_sensors_data(sensors, sl.TIME_REFERENCE.IMAGE)
                    imu = sensors.get_imu_data()
                    acc = imu.get_linear_acceleration()
                    gyr = imu.get_angular_velocity()
                    q = imu.get_pose().get_orientation(sl.Orientation()).get()
                    foxglove.log("/zed/imu", {
                        "accel": {"x": acc[0], "y": acc[1], "z": acc[2]},           # m/s^2
                        "gyro": {"x": gyr[0], "y": gyr[1], "z": gyr[2]},            # deg/s
                        "orientation": {"x": q[0], "y": q[1], "z": q[2], "w": q[3]},
                    }, log_time=ns)
                except Exception as e:
                    print(f"No IMU data ({e}); skipping /zed/imu")
                    have_imu = False

            # ---- SLAM ----
            state = zed.get_position(pose, sl.REFERENCE_FRAME.WORLD)
            confidence = getattr(pose, "pose_confidence", None)
            track = {"state": str(state), "confidence": confidence, "frame": frame, "fps": round(fps, 1)}
            try:  # SDK 4.1+: odometry and spatial-memory (loop closure) status
                ts = zed.get_positional_tracking_status()
                track["odometry"] = str(ts.odometry_status)
                track["spatial_memory"] = str(ts.spatial_memory_status)
            except Exception:
                pass
            foxglove.log("/zed/tracking", track, log_time=ns)

            if state == sl.POSITIONAL_TRACKING_STATE.OK:
                x, y, z = pose.get_translation(sl.Translation()).get()
                qx, qy, qz, qw = pose.get_orientation(sl.Orientation()).get()
                pos = Vector3(x=x, y=y, z=z)
                rot = Quaternion(x=qx, y=qy, z=qz, w=qw)
                p = Pose(position=pos, orientation=rot)
                last_xyz = (x, y, z)

                foxglove.log("/tf", FrameTransforms(transforms=[
                    FrameTransform(timestamp=stamp(ns), parent_frame_id=WORLD, child_frame_id=CAMERA,
                                   translation=pos, rotation=rot),
                    FrameTransform(timestamp=stamp(ns), parent_frame_id=CAMERA, child_frame_id=OPTICAL,
                                   translation=Vector3(x=0.0, y=0.0, z=0.0), rotation=BODY_TO_OPTICAL),
                    FrameTransform(timestamp=stamp(ns), parent_frame_id=CAMERA, child_frame_id=RIGHT_OPTICAL,
                                   translation=Vector3(x=0.0, y=-baseline, z=0.0), rotation=BODY_TO_OPTICAL),
                ]), log_time=ns)
                foxglove.log("/zed/pose", PoseInFrame(timestamp=stamp(ns), frame_id=WORLD, pose=p), log_time=ns)

                path_poses.append(p)
                if frame % 5 == 0:
                    foxglove.log("/zed/path", PosesInFrame(timestamp=stamp(ns), frame_id=WORLD,
                                                           poses=path_poses[::2]), log_time=ns)
                traj.writerow([ns, x, y, z, qx, qy, qz, qw, confidence])

            # ---- fused map, refreshed about every 2 s ----
            if fused is not None:
                now = time.time()
                if not map_requested and now - last_map_request > 2.0:
                    zed.request_spatial_map_async()
                    map_requested, last_map_request = True, now
                elif map_requested and zed.get_spatial_map_request_status_async() == sl.ERROR_CODE.SUCCESS:
                    zed.retrieve_spatial_map_async(fused)
                    if len(fused.vertices):
                        foxglove.log("/zed/map", xyzrgba_cloud(np.asarray(fused.vertices), WORLD, ns), log_time=ns)
                    map_requested = False

            # ---- console ----
            fps_n += 1
            now = time.time()
            if now - fps_t0 >= 1.0:
                fps, fps_t0, fps_n = fps_n / (now - fps_t0), now, 0
            if now - last_print > 1.0 and last_xyz:
                x, y, z = last_xyz
                print(f"frame {frame:6d}  {fps:4.1f} fps  pos ({x:+7.2f}, {y:+7.2f}, {z:+7.2f}) m  {state}")
                last_print = now
    except KeyboardInterrupt:
        pass
    finally:
        traj_file.close()

        if fused is not None:
            print("Extracting final map...")
            try:
                zed.extract_whole_spatial_map(fused)
                fused.save(str(base.with_suffix(".map.obj")))
                print(f"Saved {base.with_suffix('.map.obj')}")
            except Exception as e:
                print(f"Map save failed: {e}")
            zed.disable_spatial_mapping()

        zed.save_area_map(str(base.with_suffix(".area")))  # reuse with --area-in
        time.sleep(1)  # area save runs asynchronously
        zed.disable_positional_tracking()
        zed.close()

        writer.close()
        server.stop()
        print(f"Saved {mcap_path}, {base.with_suffix('.trajectory.csv')}, {base.with_suffix('.area')}")


if __name__ == "__main__":
    main()