# Offline SLAM replay + dense map

Rebuilds a clean dense map from a drive recorded by the f1tenth app (ZED stereo + IMU + depth
clouds + VESC in one MCAP), using the same vendored ORB-SLAM3 as the car.

Live ORB-SLAM3 can't close loops when the car drives back the way it came (the camera faces the
other way, so appearance matching fails), which leaves doubled walls. This pipeline replays the
drive offline, then closes those loops geometrically with the ZED depth and fuses a TSDF mesh.

## Pipeline

```bash
# once: build the replay tool (laptop, needs OpenCV/Eigen/Boost serialization/OpenSSL dev packages)
cd f1tenth_slam/replay/orbreplay
CC=gcc-15 CXX=g++-15 cmake -S . -B build -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && cmake --build build -j

# per recording, in a work dir (dataset, clouds.npz and runs/ are written there)
export REPLAY_WORK=~/slam_work/first-drive ORB_VOCAB=/path/to/ORBvoc.txt
R=~/Documents/DRL/f1tenth-software/f1tenth_slam/replay   # python env: mcap mcap-protobuf-support numpy scipy opencv-python-headless open3d
mkdir -p $REPLAY_WORK/ds/left $REPLAY_WORK/ds/right && cd $REPLAY_WORK
python $R/export.py drive.mcap ds                 # stereo JPEGs, IMU, VESC
python $R/cache_clouds.py drive.mcap clouds.npz   # subsampled ZED depth, for scoring / loop closure
python $R/run_exp.py stereo --mode stereo --speed 0.5     # ORB-SLAM3 replay (half real time)
python $R/refine.py runs/stereo runs/stereo_ref --iters 4 # geometric loop closure (depth ICP + pose graph)
python $R/planarize.py runs/stereo_ref runs/final         # flat floor + rigid camera mount
python $R/eval.py runs/stereo runs/final                  # scores, map_passes.png
python $R/fuse.py drive.mcap runs/final --voxel 0.02      # dense_mesh.ply, dense_map.ply, dense_top.png
```

`eval.py` scores without ground truth: height drift, path length vs wheel odometry, and
`pass_cm`, the distance between the walls seen on the way out and on the way back (doubling).

The calibration constants (intrinsics, baseline, IMU transform) in `run_exp.py` / `eval.py` /
`fuse.py` are for the car's ZED 2i (serial 32676512) at HD720, as recorded on the topics.

## First drive (Nov 23, 2026) results

| run | out/back wall offset (median / p90) | floor deviation after leveling |
|---|---|---|
| live on the car | 15 / 40 cm | 24.7 cm |
| replay, stereo | 14 / 63 cm | |
| + geometric loop closure | 5 / 36 cm | 1.2 cm |
| + flat-floor constraint | 5 / 35 cm | 0.7 cm |

Stereo-inertial replays did worse here (25 IMU-initialization resets, floor smear from pitch errors).
The median offset saturates at the 5 cm scoring voxel.
