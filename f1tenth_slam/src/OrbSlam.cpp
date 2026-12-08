#include "OrbSlam.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include <fmt/format.h>
#include <foxglove/PointCloud.pb.h>
#include <foxglove/PosesInFrame.pb.h>
#include <google/protobuf/timestamp.pb.h>
#include <spdlog/spdlog.h>

#include <System.h>

namespace {

    constexpr size_t MAX_QUEUED_IMU = 4000;   // ~10 s at 400 Hz

    // ORB-SLAM3's example values for a consumer IMU, used if the SDK doesn't report noise
    constexpr double DEFAULT_GYRO_NOISE = 1e-3;
    constexpr double DEFAULT_ACCEL_NOISE = 1e-2;
    constexpr double DEFAULT_GYRO_WALK = 1e-6;
    constexpr double DEFAULT_ACCEL_WALK = 1e-4;

    void set_stamp(google::protobuf::Timestamp* stamp, uint64_t ns) {
        stamp->set_seconds(static_cast<int64_t>(ns / 1000000000ULL));
        stamp->set_nanos(static_cast<int32_t>(ns % 1000000000ULL));
    }

    // ORB-SLAM3 aborts if a float setting is written like an int ("400"), so always keep a '.' or exponent
    std::string real(double value) {
        std::string s = fmt::format("{:.10g}", value);
        if (s.find_first_of(".e") == std::string::npos) {
            s += ".0";
        }
        return s;
    }

    double or_default(double value, double fallback) {
        return std::isfinite(value) && value > 0.0 ? value : fallback;
    }

    // zed_camera (x fwd, y left, z up) -> optical (x right, y down, z fwd)
    Eigen::Isometry3d camera_to_optical() {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() << 0, 0, 1,
                     -1, 0, 0,
                      0, -1, 0;
        return T;
    }

    const char* state_name(int state) {
        switch (state) {
            case ORB_SLAM3::Tracking::SYSTEM_NOT_READY: return "SYSTEM_NOT_READY";
            case ORB_SLAM3::Tracking::NO_IMAGES_YET: return "NO_IMAGES_YET";
            case ORB_SLAM3::Tracking::NOT_INITIALIZED: return "NOT_INITIALIZED";
            case ORB_SLAM3::Tracking::OK: return "OK";
            case ORB_SLAM3::Tracking::RECENTLY_LOST: return "RECENTLY_LOST";
            case ORB_SLAM3::Tracking::LOST: return "LOST";
            case ORB_SLAM3::Tracking::OK_KLT: return "OK_KLT";
            default: return "UNKNOWN";
        }
    }

    void set_pose(foxglove::Pose* pose, const Sophus::SE3f& T) {
        const Eigen::Vector3f t = T.translation();
        const Eigen::Quaternionf q = T.unit_quaternion();
        pose->mutable_position()->set_x(t.x());
        pose->mutable_position()->set_y(t.y());
        pose->mutable_position()->set_z(t.z());
        pose->mutable_orientation()->set_x(q.x());
        pose->mutable_orientation()->set_y(q.y());
        pose->mutable_orientation()->set_z(q.z());
        pose->mutable_orientation()->set_w(q.w());
    }
}

namespace slam {

    OrbSlam::OrbSlam(const comms::ZedStereoCalibration& calib) : _calib(calib) {
        auto& params = core::FoxgloveServer::instance();
        _vocabulary = params.get_param<std::string>("slam/vocabulary").value_or("ORBvoc.txt");
        _recordings_dir = params.get_param<std::string>("recordings_dir").value_or("recordings");
        _features = params.get_param<int>("slam/features").value_or(1200);
        _fps = params.get_param<float>("slam/fps").value_or(15.0f);
        _th_depth_m = params.get_param<float>("slam/th_depth_m").value_or(5.0f);
        _imu_noise_scale = params.get_param<float>("slam/imu_noise_scale").value_or(1.0f);
        _save_trajectory = params.get_param<bool>("slam/save_trajectory").value_or(true);
        _inertial = params.get_param<bool>("slam/inertial").value_or(false);
    }

    OrbSlam::~OrbSlam() {
        stop();
    }

    void OrbSlam::start() {
        // ORB-SLAM3 calls exit() on a bad vocabulary path, so check it here
        if (!std::filesystem::exists(_vocabulary)) {
            throw std::runtime_error("ORB vocabulary not found: " + _vocabulary);
        }
        _running = true;
        _thread = std::thread(&OrbSlam::_run, this);
    }

    void OrbSlam::stop() {
        {
            std::lock_guard lock(_frame_mutex);
            _running = false;
        }
        _frame_cv.notify_all();
        if (_thread.joinable()) {
            _thread.join();
        }
    }

    void OrbSlam::add_imu(const comms::ZedImuSample& sample) {
        if (!_ready || !_inertial) {
            return;
        }
        std::lock_guard lock(_imu_mutex);
        _imu.push_back(sample);
        if (_imu.size() > MAX_QUEUED_IMU) {
            _imu.pop_front();
        }
    }

    void OrbSlam::add_frame(const comms::ZedGrayFrame& frame) {
        if (!_ready) {
            return;
        }
        std::lock_guard lock(_frame_mutex);
        if (_pending_full) {
            return;
        }
        _pending.width = frame.width;
        _pending.height = frame.height;
        _pending.timestamp_ns = frame.timestamp_ns;
        _pending.left.resize(static_cast<size_t>(frame.width) * frame.height);
        _pending.right.resize(_pending.left.size());
        for (int row = 0; row < frame.height; ++row) {
            std::copy_n(frame.left + row * frame.step, frame.width, _pending.left.data() + row * frame.width);
            std::copy_n(frame.right + row * frame.step, frame.width, _pending.right.data() + row * frame.width);
        }
        _pending_full = true;
        _frame_cv.notify_one();
    }

    void OrbSlam::_run() {
        const std::string settings = "/tmp/f1tenth_orbslam3.yaml";
        _write_settings(settings);

        spdlog::info("SLAM: loading {} ...", _vocabulary);
        const auto load_start = std::chrono::steady_clock::now();
        _system = std::make_unique<ORB_SLAM3::System>(
            _vocabulary, settings, _inertial ? ORB_SLAM3::System::IMU_STEREO : ORB_SLAM3::System::STEREO, false);
        spdlog::info("SLAM: ready after {:.0f} s, tracking {}x{} {}", std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - load_start).count(), _calib.width, _calib.height,
                     _inertial ? "stereo-inertial" : "stereo");
        _ready = true;

        Frame frame;
        auto last_map = std::chrono::steady_clock::now();
        while (true) {
            {
                std::unique_lock lock(_frame_mutex);
                _frame_cv.wait(lock, [this] { return _pending_full || !_running; });
                if (!_running) {
                    break;
                }
                std::swap(frame, _pending);
                _pending_full = false;
            }

            // Wait until the IMU has caught up past this frame, so its interval is complete
            const auto wait_start = std::chrono::steady_clock::now();
            while (_inertial && _running && std::chrono::steady_clock::now() - wait_start < std::chrono::milliseconds(100)) {
                {
                    std::lock_guard lock(_imu_mutex);
                    if (!_imu.empty() && _imu.back().timestamp_ns > frame.timestamp_ns) {
                        break;
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            std::vector<ORB_SLAM3::IMU::Point> imu;
            {
                std::lock_guard lock(_imu_mutex);
                while (!_imu.empty() && _imu.front().timestamp_ns <= frame.timestamp_ns) {
                    const auto& s = _imu.front();
                    imu.emplace_back(s.accel_ms2.x(), s.accel_ms2.y(), s.accel_ms2.z(),
                                     s.gyro_rads.x(), s.gyro_rads.y(), s.gyro_rads.z(), s.timestamp_ns * 1e-9);
                    _imu.pop_front();
                }
            }

            // ORB-SLAM3's inertial tracking can segfault on a frame without IMU samples: skip it,
            // its interval is covered by the next frame's samples
            if (_inertial && imu.empty()) {
                continue;
            }

            const cv::Mat left(frame.height, frame.width, CV_8UC1, frame.left.data());
            const cv::Mat right(frame.height, frame.width, CV_8UC1, frame.right.data());
            const auto track_start = std::chrono::steady_clock::now();
            const Sophus::SE3f Tcw = _inertial ? _system->TrackStereo(left, right, frame.timestamp_ns * 1e-9, imu)
                                               : _system->TrackStereo(left, right, frame.timestamp_ns * 1e-9);
            const double track_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - track_start).count();
            const int state = _system->GetTrackingState();

            const auto tracked = _system->GetTrackedMapPoints();
            auto* map = _system->GetAtlas()->GetCurrentMap();
            auto status = std::make_shared<f1tenth_msgs::SlamStatus>();
            status->set_state(state_name(state));
            status->set_track_ms(static_cast<float>(track_ms));
            status->set_tracked_points(static_cast<uint32_t>(
                std::count_if(tracked.begin(), tracked.end(), [](auto* p) { return p != nullptr; })));
            status->set_keyframes(map ? static_cast<uint32_t>(map->KeyFramesInMap()) : 0);
            status->set_map_points(map ? static_cast<uint32_t>(map->MapPointsInMap()) : 0);
            status->set_maps(static_cast<uint32_t>(_system->GetAtlas()->GetAllMaps().size()));
            status->set_imu_samples(static_cast<uint32_t>(imu.size()));
            core::log(status, "slam/status");

            if (state == ORB_SLAM3::Tracking::OK || state == ORB_SLAM3::Tracking::OK_KLT) {
                const Eigen::Isometry3d Twc(Tcw.inverse().matrix().cast<double>());
                core::publish_transform("slam_map", "slam_camera", frame.timestamp_ns, Twc);
            }

            if (std::chrono::steady_clock::now() - last_map > std::chrono::seconds(1)) {
                last_map = std::chrono::steady_clock::now();
                _publish_map(frame.timestamp_ns);
            }
        }

        spdlog::info("SLAM: shutting down");
        _system->Shutdown();
        if (_save_trajectory) {
            const auto path = fmt::format("{}/slam_{}_keyframes.txt", _recordings_dir, std::time(nullptr));
            _system->SaveKeyFrameTrajectoryEuRoC(path);
            spdlog::info("SLAM: keyframe trajectory saved to {}", path);
        }
        _ready = false;
    }

    void OrbSlam::_publish_map(uint64_t timestamp_ns) {
        auto* map = _system->GetAtlas()->GetCurrentMap();
        if (!map) {
            return;
        }

        auto cloud = std::make_shared<foxglove::PointCloud>();
        set_stamp(cloud->mutable_timestamp(), timestamp_ns);
        cloud->set_frame_id("slam_map");
        cloud->mutable_pose()->mutable_orientation()->set_w(1.0);
        cloud->set_point_stride(12);
        for (const auto& [name, offset] : {std::pair{"x", 0}, std::pair{"y", 4}, std::pair{"z", 8}}) {
            auto* field = cloud->add_fields();
            field->set_name(name);
            field->set_offset(offset);
            field->set_type(foxglove::PackedElementField::FLOAT32);
        }
        std::string* data = cloud->mutable_data();
        for (auto* point : map->GetAllMapPoints()) {
            if (point && !point->isBad()) {
                const Eigen::Vector3f p = point->GetWorldPos();
                data->append(reinterpret_cast<const char*>(p.data()), 12);
            }
        }
        core::log(cloud, "slam/map");

        std::vector<ORB_SLAM3::KeyFrame*> keyframes = map->GetAllKeyFrames();
        keyframes.erase(std::remove_if(keyframes.begin(), keyframes.end(),
                                       [](auto* kf) { return !kf || kf->isBad(); }), keyframes.end());
        std::sort(keyframes.begin(), keyframes.end(), [](auto* a, auto* b) { return a->mTimeStamp < b->mTimeStamp; });

        auto poses = std::make_shared<foxglove::PosesInFrame>();
        set_stamp(poses->mutable_timestamp(), timestamp_ns);
        poses->set_frame_id("slam_map");
        for (auto* kf : keyframes) {
            set_pose(poses->add_poses(), kf->GetPoseInverse());
        }
        core::log(poses, "slam/keyframes");
    }

    void OrbSlam::_write_settings(const std::string& path) const {
        // Body = zed_imu frame (the SDK's IMU axes), camera 1 = left optical frame
        const Eigen::Matrix4d T_b_c1 = (_calib.T_camera_imu.inverse() * camera_to_optical()).matrix();
        const double s = _imu_noise_scale;
        const double gyro_noise = or_default(_calib.gyro_noise, DEFAULT_GYRO_NOISE) * s;
        const double accel_noise = or_default(_calib.accel_noise, DEFAULT_ACCEL_NOISE) * s;
        const double gyro_walk = or_default(_calib.gyro_walk, DEFAULT_GYRO_WALK) * s;
        const double accel_walk = or_default(_calib.accel_walk, DEFAULT_ACCEL_WALK) * s;
        const double imu_rate = or_default(_calib.imu_rate_hz, 400.0);

        std::ofstream f(path);
        f << "%YAML:1.0\n"
          << "File.version: \"1.0\"\n"
          << "Camera.type: \"Rectified\"\n"
          << fmt::format("Camera1.fx: {}\nCamera1.fy: {}\nCamera1.cx: {}\nCamera1.cy: {}\n",
                         real(_calib.fx), real(_calib.fy), real(_calib.cx), real(_calib.cy))
          << fmt::format("Stereo.b: {}\n", real(_calib.baseline_m))
          << fmt::format("Camera.width: {}\nCamera.height: {}\nCamera.fps: {}\nCamera.RGB: 0\n",
                         _calib.width, _calib.height, static_cast<int>(_fps))
          << fmt::format("Stereo.ThDepth: {}\n", real(_th_depth_m / _calib.baseline_m))
          << "IMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: f\n   data: [";
        for (int i = 0; i < 16; ++i) {
            f << real(T_b_c1(i / 4, i % 4)) << (i < 15 ? ", " : "]\n");
        }
        f << "IMU.InsertKFsWhenLost: 0\n"
          << fmt::format("IMU.NoiseGyro: {}\nIMU.NoiseAcc: {}\nIMU.GyroWalk: {}\nIMU.AccWalk: {}\nIMU.Frequency: {}\n",
                         real(gyro_noise), real(accel_noise), real(gyro_walk), real(accel_walk), real(imu_rate))
          << fmt::format("ORBextractor.nFeatures: {}\n", _features)
          << "ORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n"
          << "ORBextractor.iniThFAST: 20\nORBextractor.minThFAST: 7\n"
          << "Viewer.KeyFrameSize: 0.05\nViewer.KeyFrameLineWidth: 1.0\nViewer.GraphLineWidth: 0.9\n"
          << "Viewer.PointSize: 2.0\nViewer.CameraSize: 0.08\nViewer.CameraLineWidth: 3.0\n"
          << "Viewer.ViewpointX: 0.0\nViewer.ViewpointY: -0.7\nViewer.ViewpointZ: -3.5\nViewer.ViewpointF: 500.0\n";

        spdlog::info("SLAM: {}x{} fx {:.1f} baseline {:.1f} mm, IMU {:.0f} Hz noise gyro {:.2e} accel {:.2e} walk gyro {:.2e} accel {:.2e}",
                     _calib.width, _calib.height, _calib.fx, _calib.baseline_m * 1000.0, imu_rate,
                     gyro_noise, accel_noise, gyro_walk, accel_walk);
    }
}
