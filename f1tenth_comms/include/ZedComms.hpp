#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <foxglove/CameraCalibration.pb.h>

// The ZED SDK headers don't compile as C++20, so they stay out of this header
namespace sl { class Camera; }

namespace comms {

    /**
     * @struct Rectified stereo + IMU calibration at a given image size, for SLAM
     */
    struct ZedStereoCalibration {
        int width;
        int height;
        double fx, fy, cx, cy;
        double baseline_m;
        double fps;
        Eigen::Isometry3d T_camera_imu;   // zed_imu in zed_camera (x fwd, y left, z up)
        double gyro_noise;                // rad/s/sqrt(Hz), NaN if unknown
        double gyro_walk;                 // rad/s^2/sqrt(Hz)
        double accel_noise;               // m/s^2/sqrt(Hz)
        double accel_walk;                // m/s^3/sqrt(Hz)
        double imu_rate_hz;
    };

    /**
     * @struct Rectified gray stereo pair, only valid during the callback
     */
    struct ZedGrayFrame {
        const uint8_t* left;
        const uint8_t* right;
        int width;
        int height;
        int step;
        uint64_t timestamp_ns;
    };

    /**
     * @struct IMU sample in the zed_imu frame
     */
    struct ZedImuSample {
        uint64_t timestamp_ns;
        Eigen::Vector3d gyro_rads;
        Eigen::Vector3d accel_ms2;
    };

    /**
     * ZED 2i through the ZED SDK. Publishes rectified stereo images, a colored point cloud,
     * the IMU and the SDK's visual-inertial pose. Configured by the "zed/..." params.
     */
    class ZedComms {
        public:
            ZedComms();
            ~ZedComms();

            ZedComms(const ZedComms&) = delete;
            ZedComms& operator=(const ZedComms&) = delete;

            /**
             * Opens the camera, enables tracking / recording and starts the threads.
             * Throws std::runtime_error if the camera can't be opened.
             */
            void start();

            /**
             * Stops the threads and closes the camera. Safe to call more than once.
             */
            void stop();

            /**
             * Calibration of the rectified gray stream at the given width (aspect kept). Call after start().
             */
            ZedStereoCalibration stereo_calibration(int width) const;

            /**
             * Feeds every grabbed frame (rectified gray, resized to width) and every IMU sample
             * to the given callbacks, e.g. for SLAM. Pass empty callbacks to stop.
             */
            void set_slam_sink(int width, std::function<void(const ZedGrayFrame&)> on_frame,
                               std::function<void(const ZedImuSample&)> on_imu);

        private:
            /* A rectified BGRA stereo pair handed from the grab thread to the JPEG thread */
            struct StereoFrame {
                std::vector<uint8_t> left;
                std::vector<uint8_t> right;
                int width = 0;
                int height = 0;
                int step = 0;
                uint64_t timestamp_ns = 0;
            };

            void _grab_loop();
            void _imu_loop();
            void _image_loop();

            std::unique_ptr<sl::Camera> _zed;
            foxglove::CameraCalibration _left_calib;
            foxglove::CameraCalibration _right_calib;
            Eigen::Isometry3d _T_camera_imu = Eigen::Isometry3d::Identity();
            double _baseline_m = 0.0;
            int _cloud_height = 0;
            ZedStereoCalibration _stereo_calib{};

            int _slam_width = 0;
            std::function<void(const ZedGrayFrame&)> _on_slam_frame;
            std::function<void(const ZedImuSample&)> _on_slam_imu;
            std::mutex _slam_mutex;

            int _serial_number;
            std::string _resolution;
            std::string _depth_mode;
            std::string _recordings_dir;
            int _fps;
            int _image_publish_hz;
            int _cloud_publish_hz;
            int _cloud_width;
            int _jpeg_quality;
            float _max_depth_m;
            bool _positional_tracking;
            bool _record_svo;

            StereoFrame _pending;
            bool _pending_full = false;
            std::mutex _pending_mutex;
            std::condition_variable _pending_cv;

            std::atomic<bool> _running{false};
            std::thread _grab_thread;
            std::thread _imu_thread;
            std::thread _image_thread;
    };
}
