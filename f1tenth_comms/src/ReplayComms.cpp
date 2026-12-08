#include "ReplayComms.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <foxglove/CameraCalibration.pb.h>
#include <foxglove/CompressedImage.pb.h>
#include <foxglove/FrameTransform.pb.h>
#include <google/protobuf/descriptor.h>
#include <google/protobuf/dynamic_message.h>
#include <google/protobuf/timestamp.pb.h>
#include <mcap/reader.hpp>   // implementation is compiled in MCAPLogger.cpp
#include <spdlog/spdlog.h>
#include <turbojpeg.h>

namespace {

    using google::protobuf::Message;

    uint64_t epoch_ns() {
        return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    }

    // Recorded outputs of the app itself, replaced by the live ones
    bool skip_topic(const std::string& topic) {
        return topic == "McapInfo" || topic.rfind("slam/", 0) == 0 || topic.rfind("replay/", 0) == 0;
    }

    std::unique_ptr<Message> parse(const std::string& type, const std::byte* data, size_t size) {
        const auto* desc = google::protobuf::DescriptorPool::generated_pool()->FindMessageTypeByName(type);
        if (!desc) {
            return nullptr;
        }
        const Message* proto = google::protobuf::MessageFactory::generated_factory()->GetPrototype(desc);
        std::unique_ptr<Message> msg(proto->New());
        if (!msg->ParseFromArray(data, static_cast<int>(size))) {
            return nullptr;
        }
        return msg;
    }

    // Moves a message's own timestamp (google.protobuf.Timestamp "timestamp" or uint64 "timestamp_ns")
    void shift_stamp(Message& msg, int64_t offset_ns) {
        const auto* desc = msg.GetDescriptor();
        const auto* refl = msg.GetReflection();
        if (const auto* f = desc->FindFieldByName("timestamp_ns"); f && f->type() == google::protobuf::FieldDescriptor::TYPE_UINT64) {
            refl->SetUInt64(&msg, f, static_cast<uint64_t>(static_cast<int64_t>(refl->GetUInt64(msg, f)) + offset_ns));
        }
        if (const auto* f = desc->FindFieldByName("timestamp"); f && f->message_type() &&
            f->message_type()->full_name() == "google.protobuf.Timestamp") {
            auto* ts = static_cast<google::protobuf::Timestamp*>(refl->MutableMessage(&msg, f));
            const int64_t ns = (ts->seconds() * 1000000000LL + ts->nanos()) + offset_ns;
            ts->set_seconds(ns / 1000000000LL);
            ts->set_nanos(static_cast<int32_t>(ns % 1000000000LL));
        }
    }

    uint64_t stamp_ns(const google::protobuf::Timestamp& t) {
        return static_cast<uint64_t>(t.seconds()) * 1000000000ULL + static_cast<uint64_t>(t.nanos());
    }
}

namespace comms {

    ReplayComms::ReplayComms() {
        auto& params = core::FoxgloveServer::instance();
        _file = params.get_param<std::string>("replay/file").value_or("");
        _speed = std::max(0.05f, params.get_param<float>("replay/speed").value_or(1.0f));
    }

    ReplayComms::~ReplayComms() {
        stop();
    }

    void ReplayComms::start() {
        mcap::McapReader reader;
        if (const auto status = reader.open(_file); !status.ok()) {
            throw std::runtime_error("replay: can't open " + _file + ": " + status.message);
        }

        // calibration: rectified left intrinsics, baseline from the right P, IMU pose from tf
        bool have_left = false, have_right = false, have_imu = false;
        double baseline = 0.0;
        auto on_problem = [](const mcap::Status&) {};
        for (const auto& view : reader.readMessages(on_problem)) {
            const std::string& topic = view.channel->topic;
            if (topic == "zed/left/calibration" && !have_left) {
                foxglove::CameraCalibration c;
                c.ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize));
                _calib.width = static_cast<int>(c.width());
                _calib.height = static_cast<int>(c.height());
                _calib.fx = c.k(0); _calib.fy = c.k(4); _calib.cx = c.k(2); _calib.cy = c.k(5);
                have_left = true;
            } else if (topic == "zed/right/calibration" && !have_right) {
                foxglove::CameraCalibration c;
                c.ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize));
                baseline = -c.p(3) / c.p(0);
                have_right = true;
            } else if (topic == "tf" && !have_imu) {
                foxglove::FrameTransform tf;
                tf.ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize));
                if (tf.parent_frame_id() == "zed_camera" && tf.child_frame_id() == "zed_imu") {
                    _calib.T_camera_imu = Eigen::Isometry3d::Identity();
                    _calib.T_camera_imu.translate(Eigen::Vector3d(tf.translation().x(), tf.translation().y(), tf.translation().z()));
                    _calib.T_camera_imu.rotate(Eigen::Quaterniond(tf.rotation().w(), tf.rotation().x(), tf.rotation().y(), tf.rotation().z()));
                    have_imu = true;
                }
            }
            if (have_left && have_right && have_imu) {
                break;
            }
        }
        reader.close();
        if (!have_left || !have_right) {
            throw std::runtime_error("replay: no zed/left|right/calibration in " + _file);
        }
        if (!have_imu) {
            _calib.T_camera_imu = Eigen::Isometry3d::Identity();
        }
        const double nan = std::numeric_limits<double>::quiet_NaN();
        _calib.baseline_m = baseline;
        _calib.fps = 30.0;
        _calib.gyro_noise = _calib.gyro_walk = _calib.accel_noise = _calib.accel_walk = nan;
        _calib.imu_rate_hz = 400.0;
        spdlog::info("Replay: {} ({}x{}, baseline {:.1f} mm), speed {:.2f}x", _file, _calib.width, _calib.height,
                     baseline * 1000.0, _speed);
    }

    void ReplayComms::play() {
        if (_running) {
            return;
        }
        _running = true;
        _thread = std::thread(&ReplayComms::_loop, this);
    }

    void ReplayComms::stop() {
        _running = false;
        if (_thread.joinable()) {
            _thread.join();
        }
    }

    ZedStereoCalibration ReplayComms::stereo_calibration(int width) const {
        ZedStereoCalibration c = _calib;
        const double scale = static_cast<double>(width) / _calib.width;
        c.width = width;
        c.height = static_cast<int>(std::lround(_calib.height * scale));
        c.fx *= scale; c.fy *= scale; c.cx *= scale; c.cy *= scale;
        return c;
    }

    void ReplayComms::set_slam_sink(int width, std::function<void(const ZedGrayFrame&)> on_frame,
                                    std::function<void(const ZedImuSample&)> on_imu) {
        std::lock_guard lock(_sink_mutex);
        _slam_width = width;
        _on_slam_frame = std::move(on_frame);
        _on_slam_imu = std::move(on_imu);
    }

    void ReplayComms::_loop() {
        mcap::McapReader reader;
        if (const auto status = reader.open(_file); !status.ok()) {
            spdlog::error("Replay: can't open {}: {}", _file, status.message);
            _finished = true;
            return;
        }

        tjhandle tj = tj3Init(TJINIT_DECOMPRESS);
        std::map<uint64_t, std::vector<uint8_t>> left, right;   // decoded gray frames waiting for their pair
        int gray_w = 0, gray_h = 0;
        auto decode = [&](const foxglove::CompressedImage& img, std::vector<uint8_t>& out) {
            const auto* data = reinterpret_cast<const unsigned char*>(img.data().data());
            if (tj3DecompressHeader(tj, data, img.data().size()) < 0) {
                return false;
            }
            const int w = tj3Get(tj, TJPARAM_JPEGWIDTH), h = tj3Get(tj, TJPARAM_JPEGHEIGHT);
            int width;
            { std::lock_guard lock(_sink_mutex); width = _slam_width > 0 ? _slam_width : w; }
            const int g = std::gcd(width, w);
            tj3SetScalingFactor(tj, tjscalingfactor{width / g, w / g});
            gray_w = TJSCALED(w, (tjscalingfactor{width / g, w / g}));
            gray_h = TJSCALED(h, (tjscalingfactor{width / g, w / g}));
            out.resize(static_cast<size_t>(gray_w) * gray_h);
            return tj3Decompress8(tj, data, img.data().size(), out.data(), gray_w, TJPF_GRAY) == 0;
        };

        uint64_t t0 = 0;
        int64_t offset_ns = 0;
        auto wall0 = std::chrono::steady_clock::now();
        size_t n_msgs = 0, n_frames = 0;
        auto on_problem = [](const mcap::Status& s) { spdlog::warn("Replay: {}", s.message); };

        for (const auto& view : reader.readMessages(on_problem)) {
            if (!_running) {
                break;
            }
            if (view.channel->messageEncoding != "protobuf" || !view.schema) {
                continue;
            }
            const std::string& topic = view.channel->topic;
            if (skip_topic(topic)) {
                continue;
            }
            if (t0 == 0) {
                t0 = view.message.logTime;
                wall0 = std::chrono::steady_clock::now();
                offset_ns = static_cast<int64_t>(epoch_ns()) - static_cast<int64_t>(t0);
                auto info = std::make_shared<f1tenth_msgs::ReplayInfo>();
                info->set_source(_file);
                info->set_time_offset_ns(offset_ns);
                core::log(info, "replay/info");
            }
            std::this_thread::sleep_until(wall0 + std::chrono::nanoseconds(
                static_cast<int64_t>((view.message.logTime - t0) / _speed)));

            auto msg = parse(view.schema->name, view.message.data, view.message.dataSize);
            if (!msg) {
                continue;
            }
            if (topic == "tf" && static_cast<foxglove::FrameTransform*>(msg.get())->child_frame_id() == "slam_camera") {
                continue;
            }
            shift_stamp(*msg, offset_ns);

            // SLAM hand-off, exactly like ZedComms
            std::function<void(const ZedGrayFrame&)> on_frame;
            std::function<void(const ZedImuSample&)> on_imu;
            {
                std::lock_guard lock(_sink_mutex);
                on_frame = _on_slam_frame;
                on_imu = _on_slam_imu;
            }
            if (on_imu && topic == "zed/imu") {
                const auto& imu = static_cast<const f1tenth_msgs::Imu&>(*msg);
                on_imu({imu.timestamp_ns(),
                        Eigen::Vector3d(imu.angular_velocity_rads().x(), imu.angular_velocity_rads().y(), imu.angular_velocity_rads().z()),
                        Eigen::Vector3d(imu.linear_acceleration_ms2().x(), imu.linear_acceleration_ms2().y(), imu.linear_acceleration_ms2().z())});
            }
            if (on_frame && (topic == "zed/left/image" || topic == "zed/right/image")) {
                const auto& img = static_cast<const foxglove::CompressedImage&>(*msg);
                const uint64_t ts = stamp_ns(img.timestamp());
                auto& mine = topic == "zed/left/image" ? left : right;
                auto& other = topic == "zed/left/image" ? right : left;
                if (decode(img, mine[ts])) {
                    if (auto it = other.find(ts); it != other.end()) {
                        const auto& l = topic == "zed/left/image" ? mine[ts] : it->second;
                        const auto& r = topic == "zed/left/image" ? it->second : mine[ts];
                        on_frame({l.data(), r.data(), gray_w, gray_h, gray_w, ts});
                        ++n_frames;
                        left.erase(left.begin(), left.upper_bound(ts));
                        right.erase(right.begin(), right.upper_bound(ts));
                    }
                } else {
                    mine.erase(ts);
                }
            }

            core::log(std::shared_ptr<const Message>(std::move(msg)), topic);
            ++n_msgs;
        }

        tj3Destroy(tj);
        reader.close();
        spdlog::info("Replay: finished, {} messages and {} stereo frames replayed", n_msgs, n_frames);
        _finished = true;
    }
}
