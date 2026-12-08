#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "ZedComms.hpp"   // ZedStereoCalibration / ZedGrayFrame / ZedImuSample (no ZED SDK needed)

namespace comms {

    /**
     * Replays a recording made by this app, like drivebrain's tests/replay. The recorded ZED stereo
     * and IMU go through the same SLAM hand-off as ZedComms, and the recorded sensor topics are
     * re-logged so the new MCAP is self-contained. Timestamps are shifted onto the replay clock;
     * the recording's own SLAM outputs are dropped so they don't mix with the live ones.
     * Configured by "replay/...".
     */
    class ReplayComms {
        public:
            ReplayComms();
            ~ReplayComms();

            ReplayComms(const ReplayComms&) = delete;
            ReplayComms& operator=(const ReplayComms&) = delete;

            /**
             * Opens the recording and reads the camera calibration. Throws std::runtime_error on failure.
             */
            void start();

            /**
             * Starts playing the recording (call once any SLAM consumer is ready).
             */
            void play();

            /**
             * Stops playback. Safe to call more than once.
             */
            void stop();

            /**
             * True once the whole recording has been played.
             */
            bool finished() const { return _finished; }

            /**
             * Calibration of the recorded rectified stereo at the given width (aspect kept).
             */
            ZedStereoCalibration stereo_calibration(int width) const;

            /**
             * Same as ZedComms::set_slam_sink: every recorded stereo pair (gray, resized to width) and
             * IMU sample goes to these callbacks.
             */
            void set_slam_sink(int width, std::function<void(const ZedGrayFrame&)> on_frame,
                               std::function<void(const ZedImuSample&)> on_imu);

        private:
            void _loop();

            std::string _file;
            double _speed;
            ZedStereoCalibration _calib{};

            int _slam_width = 0;
            std::function<void(const ZedGrayFrame&)> _on_slam_frame;
            std::function<void(const ZedImuSample&)> _on_slam_imu;
            std::mutex _sink_mutex;

            std::atomic<bool> _running{false};
            std::atomic<bool> _finished{false};
            std::thread _thread;
    };
}
