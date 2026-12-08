#include "ZedComms.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <stdexcept>

#include <fmt/format.h>
#include <foxglove/CompressedImage.pb.h>
#include <foxglove/PointCloud.pb.h>
#include <google/protobuf/timestamp.pb.h>
#include <sl/Camera.hpp>
#include <spdlog/spdlog.h>
#include <turbojpeg.h>

namespace {

    constexpr double DEG_TO_RAD = M_PI / 180.0;

    template <typename E>
    E parse_enum(const std::string& name, E fallback) {
        for (int i = 0; i < static_cast<int>(E::LAST); ++i) {
            if (name == sl::toString(static_cast<E>(i)).c_str()) {
                return static_cast<E>(i);
            }
        }
        spdlog::warn("ZED: unknown option '{}', using {}", name, sl::toString(fallback).c_str());
        return fallback;
    }

    void set_stamp(google::protobuf::Timestamp* stamp, uint64_t ns) {
        stamp->set_seconds(static_cast<int64_t>(ns / 1000000000ULL));
        stamp->set_nanos(static_cast<int32_t>(ns % 1000000000ULL));
    }

    Eigen::Isometry3d to_isometry(const sl::Transform& T) {
        const sl::Translation t = T.getTranslation();
        const sl::Orientation q = T.getOrientation();
        Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
        out.translate(Eigen::Vector3d(t.tx, t.ty, t.tz));
        out.rotate(Eigen::Quaterniond(q.ow, q.ox, q.oy, q.oz));
        return out;
    }

    // zed_camera (x fwd, y left, z up) -> optical (x right, y down, z fwd)
    Eigen::Isometry3d camera_to_optical() {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() << 0, 0, 1,
                     -1, 0, 0,
                      0, -1, 0;
        return T;
    }

    foxglove::CameraCalibration make_calibration(const sl::CameraParameters& cam, const std::string& frame, double tx) {
        const double fx = cam.fx;
        const double fy = cam.fy;
        const double cx = cam.cx;
        const double cy = cam.cy;

        foxglove::CameraCalibration c;
        c.set_frame_id(frame);
        c.set_width(static_cast<uint32_t>(cam.image_size.width));
        c.set_height(static_cast<uint32_t>(cam.image_size.height));
        c.set_distortion_model("plumb_bob");
        for (int i = 0; i < 5; ++i) {
            c.add_d(0.0);   // SDK images are already rectified
        }
        for (double k : {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}) {
            c.add_k(k);
        }
        for (double r : {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}) {
            c.add_r(r);
        }
        for (double p : {fx, 0.0, cx, tx, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0}) {
            c.add_p(p);
        }
        return c;
    }

    void add_field(foxglove::PointCloud& pc, const char* name, uint32_t offset,
                   foxglove::PackedElementField::NumericType type) {
        auto* field = pc.add_fields();
        field->set_name(name);
        field->set_offset(offset);
        field->set_type(type);
    }

    bool copy_image(sl::Camera& zed, sl::Mat& image, sl::VIEW view, std::vector<uint8_t>& out) {
        if (zed.retrieveImage(image, view) != sl::ERROR_CODE::SUCCESS) {
            return false;
        }
        const auto* data = image.getPtr<sl::uchar1>();
        out.assign(data, data + image.getStepBytes() * image.getHeight());
        return true;
    }

    void publish_image(tjhandle tj, const std::vector<uint8_t>& bgra, int width, int height, int step,
                       const std::string& eye, const foxglove::CameraCalibration& calib, uint64_t timestamp_ns) {
        unsigned char* jpeg = nullptr;
        size_t jpeg_size = 0;
        if (tj3Compress8(tj, bgra.data(), width, step, height, TJPF_BGRA, &jpeg, &jpeg_size) < 0) {
            spdlog::warn("ZED jpeg: {}", tj3GetErrorStr(tj));
            tj3Free(jpeg);
            return;
        }

        auto img = std::make_shared<foxglove::CompressedImage>();
        set_stamp(img->mutable_timestamp(), timestamp_ns);
        img->set_frame_id("zed_" + eye + "_optical");
        img->set_format("jpeg");
        img->set_data(reinterpret_cast<const char*>(jpeg), jpeg_size);
        tj3Free(jpeg);
        core::log(img, "zed/" + eye + "/image");

        auto cal = std::make_shared<foxglove::CameraCalibration>(calib);
        set_stamp(cal->mutable_timestamp(), timestamp_ns);
        core::log(cal, "zed/" + eye + "/calibration");
    }

    void publish_cloud(sl::Camera& zed, sl::Mat& cloud, sl::Resolution resolution, uint64_t timestamp_ns) {
        if (zed.retrieveMeasure(cloud, sl::MEASURE::XYZBGRA, sl::MEM::CPU, resolution) != sl::ERROR_CODE::SUCCESS) {
            return;
        }

        auto pc = std::make_shared<foxglove::PointCloud>();
        set_stamp(pc->mutable_timestamp(), timestamp_ns);
        pc->set_frame_id("zed_camera");
        pc->mutable_pose()->mutable_orientation()->set_w(1.0);
        pc->set_point_stride(sizeof(sl::float4));
        add_field(*pc, "x", 0, foxglove::PackedElementField::FLOAT32);
        add_field(*pc, "y", 4, foxglove::PackedElementField::FLOAT32);
        add_field(*pc, "z", 8, foxglove::PackedElementField::FLOAT32);
        add_field(*pc, "blue", 12, foxglove::PackedElementField::UINT8);
        add_field(*pc, "green", 13, foxglove::PackedElementField::UINT8);
        add_field(*pc, "red", 14, foxglove::PackedElementField::UINT8);
        add_field(*pc, "alpha", 15, foxglove::PackedElementField::UINT8);

        std::string* data = pc->mutable_data();
        data->reserve(cloud.getWidth() * cloud.getHeight() * sizeof(sl::float4));
        for (size_t row = 0; row < cloud.getHeight(); ++row) {
            const sl::float4* points = cloud.getPtr<sl::float4>() + row * cloud.getStep();
            for (size_t col = 0; col < cloud.getWidth(); ++col) {
                if (std::isfinite(points[col].x)) {
                    data->append(reinterpret_cast<const char*>(&points[col]), sizeof(sl::float4));
                }
            }
        }
        core::log(pc, "zed/points");
    }

    void publish_pose(sl::Camera& zed, uint64_t timestamp_ns) {
        sl::Pose pose;
        if (zed.getPosition(pose, sl::REFERENCE_FRAME::WORLD) == sl::POSITIONAL_TRACKING_STATE::OK) {
            core::publish_transform("map", "zed_camera", timestamp_ns, to_isometry(pose.pose_data));
        }
    }
}

namespace comms {

    ZedComms::ZedComms() : _zed(std::make_unique<sl::Camera>()) {
        auto& params = core::FoxgloveServer::instance();
        _serial_number = params.get_param<int>("zed/serial_number").value_or(0);
        _resolution = params.get_param<std::string>("zed/resolution").value_or("HD720");
        _depth_mode = params.get_param<std::string>("zed/depth_mode").value_or("NEURAL");
        _recordings_dir = params.get_param<std::string>("recordings_dir").value_or("recordings");
        _fps = params.get_param<int>("zed/fps").value_or(30);
        _image_publish_hz = std::max(1, params.get_param<int>("zed/image_publish_hz").value_or(15));
        _cloud_publish_hz = std::max(1, params.get_param<int>("zed/cloud_publish_hz").value_or(5));
        _cloud_width = std::max(16, params.get_param<int>("zed/cloud_width").value_or(320));
        _jpeg_quality = std::clamp(params.get_param<int>("zed/jpeg_quality").value_or(80), 1, 100);
        _max_depth_m = params.get_param<float>("zed/max_depth_m").value_or(10.0f);
        _positional_tracking = params.get_param<bool>("zed/positional_tracking").value_or(true);
        _record_svo = params.get_param<bool>("zed/record_svo").value_or(false);
    }

    ZedComms::~ZedComms() {
        stop();
    }

    void ZedComms::start() {
        sl::InitParameters init;
        init.camera_resolution = parse_enum(_resolution, sl::RESOLUTION::HD720);
        init.camera_fps = _fps;
        init.depth_mode = parse_enum(_depth_mode, sl::DEPTH_MODE::NEURAL);
        init.depth_maximum_distance = _max_depth_m;
        init.coordinate_units = sl::UNIT::METER;
        init.coordinate_system = sl::COORDINATE_SYSTEM::RIGHT_HANDED_Z_UP_X_FWD;
        init.sdk_verbose = 0;
        if (_serial_number > 0) {
            init.input.setFromSerialNumber(static_cast<unsigned int>(_serial_number));
        }

        if (const auto err = _zed->open(init); err != sl::ERROR_CODE::SUCCESS) {
            throw std::runtime_error(std::string("ZED open failed: ") + sl::toString(err).c_str());
        }

        if (_positional_tracking) {
            sl::PositionalTrackingParameters tracking;
            tracking.enable_area_memory = true;
            if (const auto err = _zed->enablePositionalTracking(tracking); err != sl::ERROR_CODE::SUCCESS) {
                spdlog::warn("ZED positional tracking disabled: {}", sl::toString(err).c_str());
                _positional_tracking = false;
            }
        }

        if (_record_svo) {
            const auto path = fmt::format("{}/zed_{}.svo2", _recordings_dir, std::time(nullptr));
            sl::RecordingParameters recording(path.c_str(), sl::SVO_COMPRESSION_MODE::H265);
            if (const auto err = _zed->enableRecording(recording); err != sl::ERROR_CODE::SUCCESS) {
                spdlog::warn("ZED SVO recording disabled: {}", sl::toString(err).c_str());
            } else {
                spdlog::info("ZED recording SVO to {}", path);
            }
        }

        const auto info = _zed->getCameraInformation();
        const auto& calib = info.camera_configuration.calibration_parameters;
        const auto& res = info.camera_configuration.resolution;
        _baseline_m = calib.getCameraBaseline();
        _left_calib = make_calibration(calib.left_cam, "zed_left_optical", 0.0);
        _right_calib = make_calibration(calib.right_cam, "zed_right_optical", -calib.right_cam.fx * _baseline_m);
        _T_camera_imu = to_isometry(info.sensors_configuration.camera_imu_transform);
        _cloud_height = static_cast<int>(_cloud_width * res.height / res.width);

        const auto& gyro = info.sensors_configuration.gyroscope_parameters;
        const auto& accel = info.sensors_configuration.accelerometer_parameters;
        _stereo_calib = {static_cast<int>(res.width), static_cast<int>(res.height),
                         calib.left_cam.fx, calib.left_cam.fy, calib.left_cam.cx, calib.left_cam.cy,
                         _baseline_m, static_cast<double>(_fps), _T_camera_imu,
                         gyro.noise_density * DEG_TO_RAD, gyro.random_walk * DEG_TO_RAD,
                         accel.noise_density, accel.random_walk, gyro.sampling_rate};

        spdlog::info("ZED {} {} opened: {}x{} @ {} fps, depth {}, baseline {:.1f} mm, tracking {}",
                     sl::toString(info.camera_model).c_str(), info.serial_number, res.width, res.height,
                     _fps, _depth_mode, _baseline_m * 1000.0, _positional_tracking);

        _running = true;
        _grab_thread = std::thread(&ZedComms::_grab_loop, this);
        _imu_thread = std::thread(&ZedComms::_imu_loop, this);
        _image_thread = std::thread(&ZedComms::_image_loop, this);
    }

    void ZedComms::stop() {
        {
            std::lock_guard lock(_pending_mutex);
            _running = false;
        }
        _pending_cv.notify_all();
        for (auto* t : {&_grab_thread, &_imu_thread, &_image_thread}) {
            if (t->joinable()) {
                t->join();
            }
        }
        _zed->close();
    }

    ZedStereoCalibration ZedComms::stereo_calibration(int width) const {
        ZedStereoCalibration c = _stereo_calib;
        const double scale = static_cast<double>(width) / _stereo_calib.width;
        c.width = width;
        c.height = static_cast<int>(std::lround(_stereo_calib.height * scale));
        c.fx *= scale;
        c.fy *= scale;
        c.cx *= scale;
        c.cy *= scale;
        return c;
    }

    void ZedComms::set_slam_sink(int width, std::function<void(const ZedGrayFrame&)> on_frame,
                                 std::function<void(const ZedImuSample&)> on_imu) {
        std::lock_guard lock(_slam_mutex);
        _slam_width = width;
        _on_slam_frame = std::move(on_frame);
        _on_slam_imu = std::move(on_imu);
    }

    void ZedComms::_grab_loop() {
        // Half a frame of slack, so frame jitter can't turn e.g. 15 Hz into every third frame (10 Hz)
        const int64_t slack_ns = 500000000LL / std::max(1, _fps);
        const uint64_t image_period_ns = std::max<int64_t>(0, 1000000000LL / _image_publish_hz - slack_ns);
        const uint64_t cloud_period_ns = std::max<int64_t>(0, 1000000000LL / _cloud_publish_hz - slack_ns);
        const sl::Resolution cloud_resolution(_cloud_width, _cloud_height);
        const Eigen::Isometry3d T_left_right(Eigen::Translation3d(_baseline_m, 0.0, 0.0));
        uint64_t last_image_ns = 0;
        uint64_t last_cloud_ns = 0;
        uint64_t last_static_ns = 0;
        sl::Mat image;
        sl::Mat cloud;
        sl::Mat gray_left;
        sl::Mat gray_right;
        sl::RuntimeParameters runtime;

        while (_running) {
            if (const auto err = _zed->grab(runtime); err != sl::ERROR_CODE::SUCCESS) {
                spdlog::warn("ZED grab: {}", sl::toString(err).c_str());
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            const uint64_t ts = _zed->getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds();

            {
                std::lock_guard lock(_slam_mutex);
                if (_on_slam_frame) {
                    const sl::Resolution size(_slam_width, _slam_width * _stereo_calib.height / _stereo_calib.width);
                    if (_zed->retrieveImage(gray_left, sl::VIEW::LEFT_GRAY, sl::MEM::CPU, size) == sl::ERROR_CODE::SUCCESS &&
                        _zed->retrieveImage(gray_right, sl::VIEW::RIGHT_GRAY, sl::MEM::CPU, size) == sl::ERROR_CODE::SUCCESS) {
                        _on_slam_frame({gray_left.getPtr<sl::uchar1>(), gray_right.getPtr<sl::uchar1>(),
                                        static_cast<int>(gray_left.getWidth()), static_cast<int>(gray_left.getHeight()),
                                        static_cast<int>(gray_left.getStepBytes()), ts});
                    }
                }
            }

            if (ts - last_image_ns >= image_period_ns) {
                // JPEG encoding happens on the image thread; skip this frame if it's still busy
                std::lock_guard lock(_pending_mutex);
                if (!_pending_full && copy_image(*_zed, image, sl::VIEW::LEFT, _pending.left) &&
                    copy_image(*_zed, image, sl::VIEW::RIGHT, _pending.right)) {
                    _pending.width = static_cast<int>(image.getWidth());
                    _pending.height = static_cast<int>(image.getHeight());
                    _pending.step = static_cast<int>(image.getStepBytes());
                    _pending.timestamp_ns = ts;
                    _pending_full = true;
                    last_image_ns = ts;
                    _pending_cv.notify_one();
                }
            }
            if (ts - last_cloud_ns >= cloud_period_ns) {
                last_cloud_ns = ts;
                publish_cloud(*_zed, cloud, cloud_resolution, ts);
            }
            if (_positional_tracking) {
                publish_pose(*_zed, ts);
            }
            if (ts - last_static_ns >= 1000000000ULL) {
                last_static_ns = ts;
                core::publish_transform("zed_camera", "zed_left_optical", ts, camera_to_optical());
                core::publish_transform("zed_left_optical", "zed_right_optical", ts, T_left_right);
                core::publish_transform("zed_camera", "zed_imu", ts, _T_camera_imu);
            }
        }
    }

    void ZedComms::_image_loop() {
        tjhandle tj = tj3Init(TJINIT_COMPRESS);
        tj3Set(tj, TJPARAM_QUALITY, _jpeg_quality);
        tj3Set(tj, TJPARAM_SUBSAMP, TJSAMP_420);
        StereoFrame frame;

        while (true) {
            {
                std::unique_lock lock(_pending_mutex);
                _pending_cv.wait(lock, [this] { return _pending_full || !_running; });
                if (!_running) {
                    break;
                }
                std::swap(frame, _pending);
                _pending_full = false;
            }
            publish_image(tj, frame.left, frame.width, frame.height, frame.step, "left", _left_calib, frame.timestamp_ns);
            publish_image(tj, frame.right, frame.width, frame.height, frame.step, "right", _right_calib, frame.timestamp_ns);
        }

        tj3Destroy(tj);
    }

    void ZedComms::_imu_loop() {
        sl::SensorsData sensors;
        uint64_t last_ns = 0;

        while (_running) {
            if (_zed->getSensorsData(sensors, sl::TIME_REFERENCE::CURRENT) == sl::ERROR_CODE::SUCCESS) {
                const auto& imu = sensors.imu;
                const uint64_t ts = imu.timestamp.getNanoseconds();
                if (ts != last_ns) {
                    last_ns = ts;
                    const sl::Orientation q = imu.pose.getOrientation();

                    auto msg = std::make_shared<f1tenth_msgs::Imu>();
                    msg->set_frame_id("zed_imu");
                    msg->set_timestamp_ns(ts);
                    msg->mutable_angular_velocity_rads()->set_x(imu.angular_velocity.x * DEG_TO_RAD);
                    msg->mutable_angular_velocity_rads()->set_y(imu.angular_velocity.y * DEG_TO_RAD);
                    msg->mutable_angular_velocity_rads()->set_z(imu.angular_velocity.z * DEG_TO_RAD);
                    msg->mutable_linear_acceleration_ms2()->set_x(imu.linear_acceleration.x);
                    msg->mutable_linear_acceleration_ms2()->set_y(imu.linear_acceleration.y);
                    msg->mutable_linear_acceleration_ms2()->set_z(imu.linear_acceleration.z);
                    msg->mutable_orientation()->set_x(q.ox);
                    msg->mutable_orientation()->set_y(q.oy);
                    msg->mutable_orientation()->set_z(q.oz);
                    msg->mutable_orientation()->set_w(q.ow);
                    core::log(msg, "zed/imu");

                    std::lock_guard lock(_slam_mutex);
                    if (_on_slam_imu) {
                        _on_slam_imu({ts,
                                      Eigen::Vector3d(imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z) * DEG_TO_RAD,
                                      Eigen::Vector3d(imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z)});
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    }
}
