#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <boost/signals2.hpp>

namespace comms {

    /**
     * Camera-mount pan servo: Feetech STS3215 bus servo over a USB serial adapter (1 Mbps half-duplex).
     * Follows the "servo/angle_deg" param (0 = forward, + = left), reads the measured position back at
     * "servo/rate_hz" and publishes servo/state plus tf base_link -> camera_pan.
     *
     * "servo/mode" = "stabilize" instead counter-rotates against the car's yaw (gyro from add_yaw_rate) so the
     * camera keeps facing one world direction. It runs the servo in speed (wheel) mode: rate = -car yaw rate
     * + "servo/stabilize_gain_per_s" x angle error. The held direction drifts back toward forward at
     * "servo/stabilize_return_dps" and resets to forward near the angle limits.
     */
    class ServoComms {
        public:
            ServoComms();
            ~ServoComms();

            ServoComms(const ServoComms&) = delete;
            ServoComms& operator=(const ServoComms&) = delete;

            /**
             * Opens the port, finds the servo, sets position mode, speed and acceleration, enables torque and
             * starts the control thread. Throws std::runtime_error on failure.
             */
            void start();

            /**
             * Stops the thread, disables torque (servo goes limp) and closes the port. Safe to call more than once.
             */
            void stop();

            /**
             * Sets the target angle, clamped to the configured limits. Thread-safe, sent on the next control tick.
             */
            void set_angle(float angle_deg);

            /**
             * Car yaw rate sample for stabilize mode. Thread-safe.
             *
             * @param timestamp_ns host time of the sample
             * @param gyro_z_rads raw gyro z; multiplied by "servo/stabilize_gyro_sign" to get counter-clockwise yaw rate
             */
            void add_yaw_rate(uint64_t timestamp_ns, double gyro_z_rads);

        private:
            void _loop();
            bool _transact(uint8_t instruction, const std::vector<uint8_t>& params, std::vector<uint8_t>* reply);
            bool _write(uint8_t reg, const std::vector<uint8_t>& data);
            bool _read(uint8_t reg, uint8_t len, std::vector<uint8_t>& out);
            void _send_goal(float angle_deg);
            void _send_speed(double rate_dps);
            void _set_mode(uint8_t mode);
            int _step(const std::vector<uint8_t>& s) const;
            float _stabilize_target(double measured_deg, bool entering, double dt, double& feedforward_dps);

            std::string _port;
            int _baud;
            uint8_t _id;
            int _center_step;
            int _direction;
            float _min_angle_deg;
            float _max_angle_deg;
            float _max_speed_dps;
            int _acceleration;
            int _rate_hz;
            float _latency_s;
            float _return_dps;
            float _gain_per_s;
            double _gyro_sign;

            std::atomic<bool> _stabilize{false};
            std::mutex _yaw_mutex;
            uint64_t _yaw_t_ns = 0;
            double _yaw_deg = 0.0;        // integrated car heading, counter-clockwise
            double _yaw_rate_dps = 0.0;
            double _hold_deg = 0.0;       // world direction held in stabilize mode

            int _wheel_shift = 0;   // speed mode reports position without the servo's stored offset: this much more
            bool _wheel_mode = false;

            int _fd = -1;
            std::atomic<float> _target_deg{0.0f};
            std::atomic<bool> _target_dirty{false};
            std::atomic<bool> _running{false};
            std::thread _thread;
            boost::signals2::connection _param_connection;
    };
}
