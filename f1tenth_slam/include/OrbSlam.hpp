#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ZedComms.hpp"

// ORB-SLAM3 headers stay out of this header
namespace ORB_SLAM3 { class System; }

namespace slam {

    /**
     * ORB-SLAM3 on the ZED 2i's rectified gray images, stereo or stereo-inertial ("slam/inertial"). Publishes the camera
     * pose on tf (slam_map -> slam_camera), slam/status every frame, and slam/map + slam/keyframes
     * at 1 Hz. Configured by the "slam/..." params.
     */
    class OrbSlam {
        public:
            explicit OrbSlam(const comms::ZedStereoCalibration& calib);
            ~OrbSlam();

            OrbSlam(const OrbSlam&) = delete;
            OrbSlam& operator=(const OrbSlam&) = delete;

            /**
             * Starts the SLAM thread, which loads the vocabulary (tens of seconds) and then tracks.
             * Throws std::runtime_error if the vocabulary is missing.
             */
            void start();

            /**
             * Stops tracking, shuts ORB-SLAM3 down and saves the keyframe trajectory. Safe to call more than once.
             */
            void stop();

            /**
             * True once the vocabulary is loaded and frames are being tracked.
             */
            bool ready() const { return _ready; }

            /**
             * Queues an IMU sample (zed_imu frame). Thread-safe.
             */
            void add_imu(const comms::ZedImuSample& sample);

            /**
             * Copies a frame for tracking; dropped if the tracker is still busy (its IMU samples are kept). Thread-safe.
             */
            void add_frame(const comms::ZedGrayFrame& frame);

        private:
            struct Frame {
                std::vector<uint8_t> left;
                std::vector<uint8_t> right;
                int width = 0;
                int height = 0;
                uint64_t timestamp_ns = 0;
            };

            void _run();
            void _write_settings(const std::string& path) const;
            void _publish_map(uint64_t timestamp_ns);

            comms::ZedStereoCalibration _calib;
            std::string _vocabulary;
            std::string _recordings_dir;
            int _features;
            float _fps;
            float _th_depth_m;
            float _imu_noise_scale;
            bool _save_trajectory;
            bool _inertial;

            std::unique_ptr<ORB_SLAM3::System> _system;
            std::atomic<bool> _ready{false};

            std::deque<comms::ZedImuSample> _imu;
            std::mutex _imu_mutex;

            Frame _pending;
            bool _pending_full = false;
            std::mutex _frame_mutex;
            std::condition_variable _frame_cv;

            std::atomic<bool> _running{false};
            std::thread _thread;
    };
}
