#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace comms {

    /**
     * Drive motor and steering servo through a VESC over USB serial. A thread re-sends the
     * latest command at "vesc/rate_hz" (SET_RPM, or zero brake current at zero speed, plus
     * SET_SERVO_POS) and polls COMM_GET_VALUES, published as f1tenth_msgs.VescState on vesc/state.
     * Speed drops to 0 if no command arrives within "vesc/command_timeout_s".
     */
    class VescComms {
        public:
            VescComms();
            ~VescComms();

            VescComms(const VescComms&) = delete;
            VescComms& operator=(const VescComms&) = delete;

            /**
             * Opens the serial port, checks the VESC answers COMM_FW_VERSION and starts the
             * command thread. Throws std::runtime_error on failure.
             */
            void start();

            /**
             * Sends zero speed and a centered servo once, stops the thread and closes the port.
             * Safe to call more than once.
             */
            void stop();

            /**
             * Sets the drive command. Thread-safe.
             *
             * @param speed_mps forward speed, clamped to +-"vesc/max_speed_mps"
             * @param steering_rad steering angle, positive is left, clamped to the servo limits
             */
            void set_command(float speed_mps, float steering_rad);

        private:
            void _loop();
            void _send(const std::vector<uint8_t>& payload);
            void _send_drive(float speed_mps, float servo);
            void _parse(std::vector<uint8_t>& buf);
            void _handle(const uint8_t* payload, size_t len);
            float _servo_for(float steering_rad) const;

            std::string _port;
            int _rate_hz;
            int _state_rate_hz;
            float _max_speed_mps;
            float _max_accel_mps2;
            float _command_timeout_s;
            float _speed_to_erpm_gain;
            float _speed_to_erpm_offset;
            float _steering_to_servo_gain;
            float _steering_to_servo_offset;
            float _servo_min;
            float _servo_max;

            int _fd = -1;
            std::string _fw_version;

            std::mutex _command_mutex;
            float _cmd_speed_mps = 0.0f;
            float _cmd_steering_rad = 0.0f;
            std::chrono::steady_clock::time_point _cmd_time{};

            float _out_speed_mps = 0.0f;
            float _out_servo = 0.0f;

            std::atomic<bool> _running{false};
            std::thread _thread;
    };
}
