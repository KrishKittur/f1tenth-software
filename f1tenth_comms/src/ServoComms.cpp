#include "ServoComms.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <Eigen/Geometry>
#include <spdlog/spdlog.h>

namespace {

    // Feetech SCS/STS protocol
    constexpr uint8_t PING = 0x01, READ = 0x02, WRITE = 0x03;
    constexpr uint8_t REG_MODE = 33, REG_TORQUE = 40, REG_ACC = 41, REG_GOAL_POS = 42, REG_GOAL_SPEED = 46, REG_LOCK = 55,
                      REG_PRESENT_POS = 56;
    constexpr double STEPS_PER_DEG = 4096.0 / 360.0;

    uint64_t now_ns() {
        return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    }

    // STS sign-magnitude: speed uses bit 15, load bit 10
    int decode(uint16_t v, int sign_bit) {
        const int mag = v & ((1 << sign_bit) - 1);
        return (v >> sign_bit) & 1 ? -mag : mag;
    }

    speed_t baud_flag(int baud) {
        switch (baud) {
            case 1000000: return B1000000;
            case 500000: return B500000;
            case 115200: return B115200;
            default: throw std::runtime_error("servo: unsupported baud " + std::to_string(baud));
        }
    }
}

namespace comms {

    ServoComms::ServoComms() {
        auto& params = core::FoxgloveServer::instance();
        _port = params.get_param<std::string>("servo/port").value_or("/dev/ttyACM0");
        _baud = params.get_param<int>("servo/baud").value_or(1000000);
        _id = static_cast<uint8_t>(params.get_param<int>("servo/id").value_or(1));
        _center_step = params.get_param<int>("servo/center_step").value_or(2048);
        _direction = params.get_param<bool>("servo/invert").value_or(false) ? -1 : 1;
        _min_angle_deg = params.get_param<float>("servo/min_angle_deg").value_or(-150.0f);
        _max_angle_deg = params.get_param<float>("servo/max_angle_deg").value_or(150.0f);
        _max_speed_dps = params.get_param<float>("servo/max_speed_dps").value_or(280.0f);
        _acceleration = std::clamp(params.get_param<int>("servo/acceleration").value_or(0), 0, 254);
        _rate_hz = std::max(1, params.get_param<int>("servo/rate_hz").value_or(100));
        _stabilize = params.get_param<std::string>("servo/mode").value_or("angle") == "stabilize";
        _latency_s = params.get_param<float>("servo/stabilize_latency_s").value_or(0.05f);
        _return_dps = params.get_param<float>("servo/stabilize_return_dps").value_or(30.0f);
        _gain_per_s = params.get_param<float>("servo/stabilize_gain_per_s").value_or(5.0f);
        _gyro_sign = params.get_param<float>("servo/stabilize_gyro_sign").value_or(1.0f);
    }

    ServoComms::~ServoComms() {
        stop();
    }

    void ServoComms::start() {
        _fd = open(_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (_fd < 0) {
            throw std::runtime_error("open " + _port + ": " + std::strerror(errno));
        }
        termios tty{};
        tcgetattr(_fd, &tty);
        cfmakeraw(&tty);
        cfsetispeed(&tty, baud_flag(_baud));
        cfsetospeed(&tty, baud_flag(_baud));
        tty.c_cflag |= CLOCAL | CREAD;
        if (tcsetattr(_fd, TCSANOW, &tty) != 0) {
            const std::string err = std::strerror(errno);
            stop();
            throw std::runtime_error("tcsetattr " + _port + ": " + err);
        }
        tcflush(_fd, TCIOFLUSH);

        std::vector<uint8_t> mode;
        if (!_transact(PING, {}, nullptr) || !_read(REG_MODE, 1, mode)) {
            stop();
            throw std::runtime_error("no STS servo with id " + std::to_string(_id) + " on " + _port);
        }
        // Position mode lives in EEPROM: only rewrite it when needed
        if (mode[0] != 0) {
            _write(REG_TORQUE, {0});
            _write(REG_LOCK, {0});
            _write(REG_MODE, {0});
            _write(REG_LOCK, {1});
        }
        _write(REG_ACC, {static_cast<uint8_t>(_acceleration)});
        _write(REG_TORQUE, {1});

        set_angle(core::FoxgloveServer::instance().get_param<float>("servo/angle_deg").value_or(0.0f));
        _param_connection = core::FoxgloveServer::instance().register_param_callback(
            [this](const std::unordered_map<std::string, core::F1tenthParam>& params) {
                if (auto angle = core::process_param_update<float>(params, "servo/angle_deg")) {
                    set_angle(*angle);
                }
                if (auto mode = core::process_param_update<std::string>(params, "servo/mode")) {
                    _stabilize = *mode == "stabilize";
                    _target_dirty = true;
                    spdlog::info("Servo: mode {}", _stabilize ? "stabilize" : "angle");
                }
            });

        // Start facing forward: after a power loss the limp camera can be anywhere, and stabilize holds
        // whatever direction it starts in
        if (_stabilize) {
            _send_goal(0.0f);
            std::vector<uint8_t> p;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                if (_read(REG_PRESENT_POS, 2, p) && std::abs((p[0] | p[1] << 8) - _center_step) < 3.0 * STEPS_PER_DEG) {
                    break;
                }
            }
        }

        _running = true;
        _thread = std::thread(&ServoComms::_loop, this);
        spdlog::info("Servo: STS3215 id {} on {} at {} baud, limits {:.0f}..{:.0f} deg, {:.0f} deg/s, mode {}",
                     _id, _port, _baud, _min_angle_deg, _max_angle_deg, _max_speed_dps, _stabilize ? "stabilize" : "angle");
    }

    void ServoComms::stop() {
        _param_connection.disconnect();
        _running = false;
        if (_thread.joinable()) {
            _thread.join();
        }
        if (_fd >= 0) {
            _send_speed(0.0);
            if (_wheel_mode) {
                _set_mode(0);   // leave it in position mode: its stored forward offset only applies there
            }
            _write(REG_TORQUE, {0});
            close(_fd);
            _fd = -1;
        }
    }

    void ServoComms::set_angle(float angle_deg) {
        _target_deg = std::clamp(angle_deg, _min_angle_deg, _max_angle_deg);
        _target_dirty = true;
    }

    void ServoComms::add_yaw_rate(uint64_t timestamp_ns, double gyro_z_rads) {
        std::lock_guard lock(_yaw_mutex);
        const double rate_dps = _gyro_sign * gyro_z_rads * 180.0 / M_PI;
        if (_yaw_t_ns != 0 && timestamp_ns > _yaw_t_ns && timestamp_ns - _yaw_t_ns < 100000000ULL) {
            _yaw_deg += 0.5 * (rate_dps + _yaw_rate_dps) * (timestamp_ns - _yaw_t_ns) * 1e-9;
        }
        _yaw_t_ns = timestamp_ns;
        _yaw_rate_dps = rate_dps;
    }

    float ServoComms::_stabilize_target(double measured_deg, bool entering, double dt, double& feedforward_dps) {
        std::lock_guard lock(_yaw_mutex);
        const double predicted = _yaw_deg + _yaw_rate_dps * _latency_s;   // where the car will point once the servo responds
        if (entering) {
            _hold_deg = _yaw_deg + measured_deg;   // keep facing where the camera faces now
        }
        // drift the held direction back toward the car's heading, so the camera ends up forward again
        const double step = _return_dps * dt;
        _hold_deg += std::clamp(predicted - _hold_deg, -step, step);
        double pan = _hold_deg - predicted;
        const double margin = 10.0;
        if (pan > _max_angle_deg - margin || pan < _min_angle_deg + margin) {
            _hold_deg = predicted;   // out of range: reset to forward
            pan = 0.0;
        }
        feedforward_dps = -_yaw_rate_dps;
        return static_cast<float>(pan);
    }

    void ServoComms::_send_speed(double rate_dps) {
        const double max_steps = _max_speed_dps * STEPS_PER_DEG;
        const int steps = static_cast<int>(std::lround(std::clamp(_direction * rate_dps * STEPS_PER_DEG, -max_steps, max_steps)));
        const int mag = std::min(std::abs(steps), 0x7FFF);
        _write(REG_GOAL_SPEED, {static_cast<uint8_t>(mag & 0xFF), static_cast<uint8_t>((mag >> 8) | (steps < 0 ? 0x80 : 0))});
    }

    void ServoComms::_set_mode(uint8_t mode) {
        // The servo reports position with its stored forward offset only in position mode; in speed mode the
        // reading jumps. Measure the jump across the switch (the servo is held still) and undo it in _step().
        std::vector<uint8_t> before, after;
        const bool have_before = _read(REG_PRESENT_POS, 2, before);
        // the operating mode lives in EEPROM: unlock, write, lock
        _write(REG_LOCK, {0});
        _write(REG_MODE, {mode});
        _write(REG_LOCK, {1});
        _wheel_mode = mode == 1;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (mode == 0) {
            _wheel_shift = 0;
        } else if (have_before && _read(REG_PRESENT_POS, 2, after)) {
            const int jump = (after[0] | after[1] << 8) - (before[0] | before[1] << 8);
            _wheel_shift = ((jump + 2048) % 4096 + 4096) % 4096 - 2048;
            spdlog::info("Servo: speed mode position shift {} steps", _wheel_shift);
        }
    }

    int ServoComms::_step(const std::vector<uint8_t>& s) const {
        return (((s[0] | s[1] << 8) - _wheel_shift) % 4096 + 4096) % 4096;
    }

    void ServoComms::_send_goal(float angle_deg) {
        const int pos = std::clamp(static_cast<int>(std::lround(_center_step + _direction * angle_deg * STEPS_PER_DEG)), 0, 4095);
        const int speed = std::clamp(static_cast<int>(std::lround(_max_speed_dps * STEPS_PER_DEG)), 1, 0x7FFF);
        // goal position, goal time (0 = use speed), goal speed: registers 42..47
        _write(REG_GOAL_POS, {static_cast<uint8_t>(pos & 0xFF), static_cast<uint8_t>(pos >> 8), 0, 0,
                              static_cast<uint8_t>(speed & 0xFF), static_cast<uint8_t>(speed >> 8)});
    }

    void ServoComms::_loop() {
        const auto period = std::chrono::nanoseconds(1000000000LL / _rate_hz);
        auto next = std::chrono::steady_clock::now();
        int failures = 0;
        std::vector<uint8_t> s;
        bool was_stabilizing = false;
        double measured = 0.0;
        if (_read(REG_PRESENT_POS, 2, s)) {   // stabilize starts holding from the real camera direction
            measured = _direction * (_step(s) - _center_step) / STEPS_PER_DEG;
        }

        while (_running) {
            next += period;
            const bool stabilize = _stabilize;
            float target = _target_deg;
            if (stabilize && !was_stabilizing) {
                _send_speed(0.0);
                _set_mode(1);   // speed (wheel) mode
            } else if (!stabilize && was_stabilizing) {
                _send_speed(0.0);
                _set_mode(0);   // back to position mode
                _target_dirty = true;
            }
            if (stabilize) {
                double feedforward = 0.0;
                target = std::clamp(_stabilize_target(measured, !was_stabilizing, 1.0 / _rate_hz, feedforward),
                                    _min_angle_deg, _max_angle_deg);
                double rate = feedforward + _gain_per_s * (target - measured);
                // never drive past the limits (the position reading wraps at +-180)
                if ((measured > _max_angle_deg - 5.0 && rate > 0.0) || (measured < _min_angle_deg + 5.0 && rate < 0.0)) {
                    rate = 0.0;
                }
                _target_dirty = false;
                _send_speed(rate);
            } else if (_target_dirty.exchange(false)) {
                _send_goal(target);
            }
            was_stabilizing = stabilize;

            // position, speed, load, voltage, temperature: registers 56..63 in one read
            const uint64_t t0 = now_ns();
            if (_read(REG_PRESENT_POS, 8, s)) {
                const uint64_t stamp = t0 + (now_ns() - t0) / 2;
                failures = 0;
                const double angle = _direction * (_step(s) - _center_step) / STEPS_PER_DEG;
                measured = angle;

                auto state = std::make_shared<f1tenth_msgs::ServoState>();
                state->set_timestamp_ns(stamp);
                state->set_angle_deg(static_cast<float>(angle));
                state->set_target_deg(target);
                state->set_speed_dps(static_cast<float>(_direction * decode(s[2] | s[3] << 8, 15) / STEPS_PER_DEG));
                state->set_load_pct(decode(s[4] | s[5] << 8, 10) / 10.0f);
                state->set_voltage_v(s[6] / 10.0f);
                state->set_temperature_c(s[7]);
                state->set_mode(stabilize ? "stabilize" : "angle");
                {
                    std::lock_guard lock(_yaw_mutex);
                    state->set_car_yaw_deg(static_cast<float>(_yaw_deg));
                    state->set_car_yaw_rate_dps(static_cast<float>(_yaw_rate_dps));
                    state->set_hold_deg(static_cast<float>(_hold_deg));
                }
                core::log(state, "servo/state");

                core::publish_transform("base_link", "camera_pan", stamp,
                                        Eigen::Isometry3d(Eigen::AngleAxisd(angle * M_PI / 180.0, Eigen::Vector3d::UnitZ())));
            } else if (++failures == _rate_hz) {
                spdlog::warn("Servo: no reply from id {} for 1 s", _id);
            }

            std::this_thread::sleep_until(next);
            if (std::chrono::steady_clock::now() > next + period) {
                next = std::chrono::steady_clock::now();
            }
        }
    }

    bool ServoComms::_write(uint8_t reg, const std::vector<uint8_t>& data) {
        std::vector<uint8_t> params{reg};
        params.insert(params.end(), data.begin(), data.end());
        // EEPROM writes can answer late: retry once
        return _transact(WRITE, params, nullptr) || _transact(WRITE, params, nullptr);
    }

    bool ServoComms::_read(uint8_t reg, uint8_t len, std::vector<uint8_t>& out) {
        return _transact(READ, {reg, len}, &out) && out.size() == len;
    }

    bool ServoComms::_transact(uint8_t instruction, const std::vector<uint8_t>& params, std::vector<uint8_t>* reply) {
        std::vector<uint8_t> pkt{0xFF, 0xFF, _id, static_cast<uint8_t>(params.size() + 2), instruction};
        pkt.insert(pkt.end(), params.begin(), params.end());
        uint8_t sum = 0;
        for (size_t i = 2; i < pkt.size(); ++i) {
            sum += pkt[i];
        }
        pkt.push_back(static_cast<uint8_t>(~sum));

        tcflush(_fd, TCIFLUSH);
        if (write(_fd, pkt.data(), pkt.size()) != static_cast<ssize_t>(pkt.size())) {
            return false;
        }

        // Status packet FF FF id len err data... checksum; a half-duplex link also echoes our own packet first
        std::vector<uint8_t> buf;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
        while (std::chrono::steady_clock::now() < deadline) {
            pollfd pfd{_fd, POLLIN, 0};
            if (poll(&pfd, 1, 2) > 0) {
                uint8_t tmp[64];
                const ssize_t n = read(_fd, tmp, sizeof(tmp));
                if (n > 0) {
                    buf.insert(buf.end(), tmp, tmp + n);
                }
            }
            size_t i = 0;
            const size_t common = std::min(buf.size(), pkt.size());
            if (std::equal(buf.begin(), buf.begin() + static_cast<long>(common), pkt.begin())) {
                if (buf.size() < pkt.size()) {
                    continue;   // could still be our echo: wait for more
                }
                i = pkt.size();
            }
            for (; i + 4 < buf.size(); ++i) {
                if (buf[i] != 0xFF || buf[i + 1] != 0xFF || buf[i + 2] != _id) {
                    continue;
                }
                const size_t len = buf[i + 3];
                if (i + 4 + len > buf.size()) {
                    break;   // wait for the rest
                }
                uint8_t check = 0;
                for (size_t k = i + 2; k < i + 3 + len; ++k) {
                    check += buf[k];
                }
                if (static_cast<uint8_t>(~check) != buf[i + 3 + len]) {
                    return false;
                }
                if (reply) {
                    reply->assign(buf.begin() + static_cast<long>(i) + 5, buf.begin() + static_cast<long>(i) + 3 + static_cast<long>(len));
                }
                return true;
            }
        }
        return false;
    }
}
