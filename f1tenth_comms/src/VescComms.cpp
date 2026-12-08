#include "VescComms.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <type_traits>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

namespace {

    constexpr uint8_t FRAME_START = 0x02;
    constexpr uint8_t FRAME_END = 0x03;
    constexpr size_t FRAME_OVERHEAD = 5;   // start, len, crc[2], end

    constexpr uint8_t COMM_FW_VERSION = 0;
    constexpr uint8_t COMM_GET_VALUES = 4;
    constexpr uint8_t COMM_SET_CURRENT_BRAKE = 7;
    constexpr uint8_t COMM_SET_RPM = 8;
    constexpr uint8_t COMM_SET_SERVO_POS = 12;
    constexpr size_t GET_VALUES_MIN_LEN = 54;   // up to and including fault_code

    uint16_t crc16_xmodem(const uint8_t* data, size_t len) {
        uint16_t crc = 0;
        for (size_t i = 0; i < len; ++i) {
            crc ^= static_cast<uint16_t>(data[i] << 8);
            for (int b = 0; b < 8; ++b) {
                crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
            }
        }
        return crc;
    }

    template <typename T>
    T read_be(const uint8_t* p) {
        using U = std::make_unsigned_t<T>;
        U v = 0;
        for (size_t i = 0; i < sizeof(T); ++i) {
            v = static_cast<U>((v << 8) | p[i]);
        }
        return static_cast<T>(v);
    }

    template <typename T>
    void append_be(std::vector<uint8_t>& out, T v) {
        using U = std::make_unsigned_t<T>;
        const U u = static_cast<U>(v);
        for (int i = sizeof(T) - 1; i >= 0; --i) {
            out.push_back(static_cast<uint8_t>(u >> (8 * i)));
        }
    }

    uint64_t now_ns() {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
    }
}

namespace comms {

    VescComms::VescComms() {
        auto& params = core::FoxgloveServer::instance();
        _port = params.get_param<std::string>("vesc/port").value_or("/dev/sensors/vesc");
        _rate_hz = std::clamp(params.get_param<int>("vesc/rate_hz").value_or(50), 10, 200);
        _state_rate_hz = std::clamp(params.get_param<int>("vesc/state_rate_hz").value_or(25), 1, _rate_hz);
        _max_speed_mps = std::max(0.0f, params.get_param<float>("vesc/max_speed_mps").value_or(1.0f));
        _max_accel_mps2 = params.get_param<float>("vesc/max_accel_mps2").value_or(2.5f);
        _command_timeout_s = params.get_param<float>("vesc/command_timeout_s").value_or(0.5f);
        _speed_to_erpm_gain = params.get_param<float>("vesc/speed_to_erpm_gain").value_or(7445.0f);
        _speed_to_erpm_offset = params.get_param<float>("vesc/speed_to_erpm_offset").value_or(0.0f);
        _steering_to_servo_gain = params.get_param<float>("vesc/steering_angle_to_servo_gain").value_or(-1.2135f);
        _steering_to_servo_offset = params.get_param<float>("vesc/steering_angle_to_servo_offset").value_or(0.5404f);
        _servo_min = std::clamp(params.get_param<float>("vesc/servo_min").value_or(0.10f), 0.0f, 1.0f);
        _servo_max = std::clamp(params.get_param<float>("vesc/servo_max").value_or(0.95f), _servo_min, 1.0f);
        _out_servo = _servo_for(0.0f);
    }

    VescComms::~VescComms() {
        stop();
    }

    void VescComms::start() {
        _fd = open(_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (_fd < 0) {
            throw std::runtime_error("open " + _port + ": " + std::strerror(errno));
        }

        termios tty{};
        if (tcgetattr(_fd, &tty) != 0) {
            const std::string err = std::strerror(errno);
            stop();
            throw std::runtime_error("tcgetattr " + _port + ": " + err);
        }
        cfmakeraw(&tty);
        cfsetispeed(&tty, B115200);   // USB CDC, the baud rate is ignored
        cfsetospeed(&tty, B115200);
        tty.c_cflag |= CLOCAL | CREAD;
        if (tcsetattr(_fd, TCSANOW, &tty) != 0) {
            const std::string err = std::strerror(errno);
            stop();
            throw std::runtime_error("tcsetattr " + _port + ": " + err);
        }
        tcflush(_fd, TCIOFLUSH);

        // Make sure something that speaks the VESC protocol is on the port before driving it
        std::vector<uint8_t> buf;
        uint8_t chunk[512];
        pollfd pfd{_fd, POLLIN, 0};
        for (int attempt = 0; attempt < 3 && _fw_version.empty(); ++attempt) {
            _send({COMM_FW_VERSION});
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
            while (_fw_version.empty() && std::chrono::steady_clock::now() < deadline) {
                if (poll(&pfd, 1, 50) > 0 && (pfd.revents & POLLIN)) {
                    const ssize_t n = read(_fd, chunk, sizeof(chunk));
                    if (n > 0) {
                        buf.insert(buf.end(), chunk, chunk + n);
                        _parse(buf);
                    }
                }
            }
        }
        if (_fw_version.empty()) {
            stop();
            throw std::runtime_error("no COMM_FW_VERSION reply on " + _port);
        }

        spdlog::info("VESC {} on {}, commands at {} Hz, max speed {:.2f} m/s, servo {:.2f}..{:.2f}",
                     _fw_version, _port, _rate_hz, _max_speed_mps, _servo_min, _servo_max);
        _running = true;
        _thread = std::thread(&VescComms::_loop, this);
    }

    void VescComms::stop() {
        _running = false;
        if (_thread.joinable()) {
            _thread.join();
        }
        if (_fd < 0) {
            return;
        }
        if (!_fw_version.empty()) {
            _send_drive(0.0f, _servo_for(0.0f));
            tcdrain(_fd);
        }
        close(_fd);
        _fd = -1;
    }

    void VescComms::set_command(float speed_mps, float steering_rad) {
        std::lock_guard lock(_command_mutex);
        _cmd_speed_mps = std::isfinite(speed_mps) ? std::clamp(speed_mps, -_max_speed_mps, _max_speed_mps) : 0.0f;
        _cmd_steering_rad = std::isfinite(steering_rad) ? steering_rad : 0.0f;
        _cmd_time = std::chrono::steady_clock::now();
    }

    float VescComms::_servo_for(float steering_rad) const {
        return std::clamp(_steering_to_servo_gain * steering_rad + _steering_to_servo_offset, _servo_min, _servo_max);
    }

    void VescComms::_loop() {
        const auto period = std::chrono::microseconds(1000000 / _rate_hz);
        const float dt = 1.0f / static_cast<float>(_rate_hz);
        const int state_every = std::max(1, _rate_hz / _state_rate_hz);
        auto next_tick = std::chrono::steady_clock::now();
        std::vector<uint8_t> buf;
        uint8_t chunk[512];
        pollfd pfd{_fd, POLLIN, 0};
        bool timed_out = true;

        for (uint64_t tick = 0; _running; ++tick) {
            next_tick += period;

            float target_speed;
            float steering;
            {
                std::lock_guard lock(_command_mutex);
                const bool fresh = std::chrono::duration<float>(std::chrono::steady_clock::now() - _cmd_time).count() < _command_timeout_s;
                if (fresh == timed_out) {
                    timed_out = !fresh;
                    spdlog::info("VESC: {}", fresh ? "receiving commands" : "command timeout, speed -> 0");
                }
                target_speed = fresh ? _cmd_speed_mps : 0.0f;
                steering = _cmd_steering_rad;
            }

            const float step = _max_accel_mps2 > 0.0f ? _max_accel_mps2 * dt : INFINITY;
            _out_speed_mps += std::clamp(target_speed - _out_speed_mps, -step, step);
            _out_servo = _servo_for(steering);
            _send_drive(_out_speed_mps, _out_servo);
            if (tick % state_every == 0) {
                _send({COMM_GET_VALUES});
            }

            // Read replies until the next tick
            while (_running) {
                const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(next_tick - std::chrono::steady_clock::now());
                const int r = poll(&pfd, 1, static_cast<int>(std::max<int64_t>(0, remaining.count())));
                if (r > 0 && (pfd.revents & (POLLERR | POLLHUP))) {
                    spdlog::error("VESC: {} disconnected", _port);
                    _running = false;
                    break;
                }
                if (r <= 0) {
                    break;
                }
                const ssize_t n = read(_fd, chunk, sizeof(chunk));
                if (n > 0) {
                    buf.insert(buf.end(), chunk, chunk + n);
                    _parse(buf);
                }
            }

            const auto now = std::chrono::steady_clock::now();
            if (now > next_tick + period) {
                next_tick = now;
            }
            std::this_thread::sleep_until(next_tick);
        }
    }

    void VescComms::_send_drive(float speed_mps, float servo) {
        if (std::fabs(speed_mps) < 1e-3f) {
            std::vector<uint8_t> brake{COMM_SET_CURRENT_BRAKE};
            append_be<int32_t>(brake, 0);
            _send(brake);
        } else {
            std::vector<uint8_t> rpm{COMM_SET_RPM};
            append_be<int32_t>(rpm, static_cast<int32_t>(std::lround(_speed_to_erpm_gain * speed_mps + _speed_to_erpm_offset)));
            _send(rpm);
        }
        std::vector<uint8_t> servo_pos{COMM_SET_SERVO_POS};
        append_be<int16_t>(servo_pos, static_cast<int16_t>(std::lround(servo * 1000.0f)));
        _send(servo_pos);
    }

    void VescComms::_send(const std::vector<uint8_t>& payload) {
        std::vector<uint8_t> frame;
        frame.reserve(payload.size() + FRAME_OVERHEAD);
        frame.push_back(FRAME_START);
        frame.push_back(static_cast<uint8_t>(payload.size()));
        frame.insert(frame.end(), payload.begin(), payload.end());
        append_be<uint16_t>(frame, crc16_xmodem(payload.data(), payload.size()));
        frame.push_back(FRAME_END);
        if (write(_fd, frame.data(), frame.size()) != static_cast<ssize_t>(frame.size())) {
            spdlog::warn("VESC: write command {}: {}", payload[0], std::strerror(errno));
        }
    }

    void VescComms::_parse(std::vector<uint8_t>& buf) {
        size_t i = 0;
        while (true) {
            while (i < buf.size() && buf[i] != FRAME_START) {
                ++i;
            }
            if (buf.size() - i < FRAME_OVERHEAD) {
                break;
            }
            const size_t len = buf[i + 1];
            if (buf.size() - i < len + FRAME_OVERHEAD) {
                break;
            }
            const uint8_t* payload = buf.data() + i + 2;
            if (len == 0 || buf[i + len + 4] != FRAME_END || read_be<uint16_t>(payload + len) != crc16_xmodem(payload, len)) {
                ++i;
                continue;
            }
            _handle(payload, len);
            i += len + FRAME_OVERHEAD;
        }
        buf.erase(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(i));
    }

    void VescComms::_handle(const uint8_t* p, size_t len) {
        if (p[0] == COMM_FW_VERSION && len >= 3) {
            const auto name_end = std::find(p + 3, p + len, '\0');
            _fw_version = "fw " + std::to_string(p[1]) + "." + std::to_string(p[2]) + " " + std::string(p + 3, name_end);
        } else if (p[0] == COMM_GET_VALUES && len >= GET_VALUES_MIN_LEN) {
            auto state = std::make_shared<f1tenth_msgs::VescState>();
            state->set_timestamp_ns(now_ns());
            state->set_temp_fet_c(read_be<int16_t>(p + 1) / 10.0f);
            state->set_temp_motor_c(read_be<int16_t>(p + 3) / 10.0f);
            state->set_motor_current_a(read_be<int32_t>(p + 5) / 100.0f);
            state->set_input_current_a(read_be<int32_t>(p + 9) / 100.0f);
            state->set_duty_cycle(read_be<int16_t>(p + 21) / 1000.0f);
            const int32_t erpm = read_be<int32_t>(p + 23);
            state->set_erpm(erpm);
            state->set_speed_mps(_speed_to_erpm_gain != 0.0f ? (erpm - _speed_to_erpm_offset) / _speed_to_erpm_gain : 0.0f);
            state->set_input_voltage_v(read_be<int16_t>(p + 27) / 10.0f);
            state->set_tachometer(read_be<int32_t>(p + 45));
            state->set_tachometer_abs(read_be<int32_t>(p + 49));
            state->set_fault_code(p[53]);
            state->set_commanded_speed_mps(_out_speed_mps);
            state->set_commanded_servo(_out_servo);
            core::log(state, "vesc/state");
        }
    }
}
