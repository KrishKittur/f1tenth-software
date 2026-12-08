#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace comms {

    /**
     * IMU from the mRo Pixracer Pro (ArduPilot) over USB MAVLink v2. Requests RAW_IMU and
     * ATTITUDE at "pixracer/rate_hz" and publishes them as f1tenth_msgs.Imu on pixracer/imu
     * (body FRD axes, orientation from ArduPilot's EKF in NED).
     */
    class PixracerComms {
        public:
            PixracerComms();
            ~PixracerComms();

            PixracerComms(const PixracerComms&) = delete;
            PixracerComms& operator=(const PixracerComms&) = delete;

            /**
             * Opens the serial port and starts the read thread. Throws std::runtime_error on failure.
             */
            void start();

            /**
             * Stops the read thread and closes the port. Safe to call more than once.
             */
            void stop();

            /**
             * Called from the read thread with every gyro sample: host time (ns) and body rates (rad/s, FRD axes).
             */
            void set_gyro_sink(std::function<void(uint64_t, double, double, double)> sink);

        private:
            void _read_loop();
            void _parse(std::vector<uint8_t>& buf);
            void _handle(uint32_t msg_id, uint8_t sys_id, uint8_t comp_id, const uint8_t* payload);
            void _request_rate(uint32_t msg_id);

            std::string _port;
            int _rate_hz;
            int _fd = -1;
            uint8_t _seq = 0;
            uint8_t _target_system = 1;
            bool _rates_requested = false;

            double _roll = 0.0;
            double _pitch = 0.0;
            double _yaw = 0.0;
            bool _have_attitude = false;

            std::mutex _sink_mutex;
            std::function<void(uint64_t, double, double, double)> _gyro_sink;

            std::atomic<bool> _running{false};
            std::thread _thread;
    };
}
