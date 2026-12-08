#include "PixracerComms.hpp"
#include "FoxgloveServer.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <spdlog/spdlog.h>

namespace {

    constexpr uint8_t MAVLINK_V2_MAGIC = 0xFD;
    constexpr size_t HEADER_LEN = 10;      // magic, len, incompat, compat, seq, sysid, compid, msgid[3]
    constexpr size_t CRC_LEN = 2;
    constexpr size_t SIGNATURE_LEN = 13;
    constexpr uint8_t SIGNED_FLAG = 0x01;

    constexpr uint32_t MSG_HEARTBEAT = 0;
    constexpr uint32_t MSG_RAW_IMU = 27;
    constexpr uint32_t MSG_ATTITUDE = 30;
    constexpr uint32_t MSG_COMMAND_LONG = 76;
    constexpr uint8_t COMMAND_LONG_LEN = 33;
    constexpr uint16_t MAV_CMD_SET_MESSAGE_INTERVAL = 511;

    constexpr uint8_t AUTOPILOT_COMPONENT_ID = 1;
    constexpr uint8_t OUR_SYSTEM_ID = 255;
    constexpr uint8_t OUR_COMPONENT_ID = 190;
    constexpr double GRAVITY = 9.80665;

    // CRC_EXTRA seed per message, from the MAVLink common definitions
    std::optional<uint8_t> crc_extra(uint32_t msg_id) {
        switch (msg_id) {
            case MSG_HEARTBEAT: return 50;
            case MSG_RAW_IMU: return 144;
            case MSG_ATTITUDE: return 39;
            case MSG_COMMAND_LONG: return 152;
            default: return std::nullopt;
        }
    }

    uint16_t crc_x25(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF) {
        for (size_t i = 0; i < len; ++i) {
            uint8_t tmp = data[i] ^ static_cast<uint8_t>(crc & 0xFF);
            tmp ^= static_cast<uint8_t>(tmp << 4);
            crc = static_cast<uint16_t>((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4));
        }
        return crc;
    }

    uint16_t frame_crc(const uint8_t* frame, size_t payload_len, uint8_t extra) {
        return crc_x25(&extra, 1, crc_x25(frame + 1, HEADER_LEN - 1 + payload_len));
    }

    template <typename T>
    T read_le(const uint8_t* p) {
        T v;
        std::memcpy(&v, p, sizeof(T));
        return v;
    }

    template <typename T>
    void write_le(uint8_t* p, T v) {
        std::memcpy(p, &v, sizeof(T));
    }

    uint64_t now_ns() {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
    }
}

namespace comms {

    PixracerComms::PixracerComms() {
        auto& params = core::FoxgloveServer::instance();
        _port = params.get_param<std::string>("pixracer/port").value_or("/dev/ttyACM0");
        _rate_hz = std::clamp(params.get_param<int>("pixracer/rate_hz").value_or(200), 1, 1000);
    }

    PixracerComms::~PixracerComms() {
        stop();
    }

    void PixracerComms::start() {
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
        cfsetispeed(&tty, B921600);
        cfsetospeed(&tty, B921600);
        tty.c_cflag |= CLOCAL | CREAD;
        if (tcsetattr(_fd, TCSANOW, &tty) != 0) {
            const std::string err = std::strerror(errno);
            stop();
            throw std::runtime_error("tcsetattr " + _port + ": " + err);
        }
        tcflush(_fd, TCIFLUSH);

        spdlog::info("Pixracer on {}, requesting IMU at {} Hz", _port, _rate_hz);
        _running = true;
        _thread = std::thread(&PixracerComms::_read_loop, this);
    }

    void PixracerComms::stop() {
        _running = false;
        if (_thread.joinable()) {
            _thread.join();
        }
        if (_fd >= 0) {
            close(_fd);
            _fd = -1;
        }
    }

    void PixracerComms::_read_loop() {
        std::vector<uint8_t> buf;
        uint8_t chunk[4096];
        pollfd pfd{_fd, POLLIN, 0};
        auto last_data = std::chrono::steady_clock::now();
        bool warned = false;

        while (_running) {
            const int r = poll(&pfd, 1, 500);
            if (r > 0 && (pfd.revents & (POLLERR | POLLHUP))) {
                spdlog::error("Pixracer: {} disconnected", _port);
                break;
            }
            if (r <= 0) {
                if (!warned && std::chrono::steady_clock::now() - last_data > std::chrono::seconds(2)) {
                    spdlog::warn("Pixracer: no data on {}", _port);
                    warned = true;
                }
                continue;
            }

            const ssize_t n = read(_fd, chunk, sizeof(chunk));
            if (n < 0) {
                if (errno == EAGAIN || errno == EINTR) {
                    continue;
                }
                spdlog::error("Pixracer: {}", std::strerror(errno));
                break;
            }
            last_data = std::chrono::steady_clock::now();
            warned = false;
            buf.insert(buf.end(), chunk, chunk + n);
            _parse(buf);
        }
    }

    void PixracerComms::_parse(std::vector<uint8_t>& buf) {
        size_t i = 0;
        while (true) {
            while (i < buf.size() && buf[i] != MAVLINK_V2_MAGIC) {
                ++i;
            }
            if (buf.size() - i < HEADER_LEN + CRC_LEN) {
                break;
            }

            const uint8_t* frame = buf.data() + i;
            const size_t len = frame[1];
            const size_t frame_len = HEADER_LEN + len + CRC_LEN + ((frame[2] & SIGNED_FLAG) ? SIGNATURE_LEN : 0);
            if (buf.size() - i < frame_len) {
                break;
            }

            const uint32_t msg_id = frame[7] | (frame[8] << 8) | (frame[9] << 16);
            const auto extra = crc_extra(msg_id);
            if (!extra) {
                // Unknown message, so no CRC check: skip it if another frame starts right after, else resync
                const bool next_ok = buf.size() - i == frame_len || buf[i + frame_len] == MAVLINK_V2_MAGIC;
                i += next_ok ? frame_len : 1;
                continue;
            }
            if (frame_crc(frame, len, *extra) != read_le<uint16_t>(frame + HEADER_LEN + len)) {
                ++i;
                continue;
            }

            uint8_t payload[256] = {};   // MAVLink 2 trims trailing zero bytes
            std::memcpy(payload, frame + HEADER_LEN, len);
            _handle(msg_id, frame[5], frame[6], payload);
            i += frame_len;
        }
        buf.erase(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(i));
    }

    void PixracerComms::set_gyro_sink(std::function<void(uint64_t, double, double, double)> sink) {
        std::lock_guard lock(_sink_mutex);
        _gyro_sink = std::move(sink);
    }

    void PixracerComms::_handle(uint32_t msg_id, uint8_t sys_id, uint8_t comp_id, const uint8_t* payload) {
        if (msg_id == MSG_HEARTBEAT && comp_id == AUTOPILOT_COMPONENT_ID && !_rates_requested) {
            _target_system = sys_id;
            _request_rate(MSG_RAW_IMU);
            _request_rate(MSG_ATTITUDE);
            _rates_requested = true;
            spdlog::info("Pixracer: autopilot is system {}, requested RAW_IMU + ATTITUDE at {} Hz", sys_id, _rate_hz);
        } else if (msg_id == MSG_ATTITUDE) {
            _roll = read_le<float>(payload + 4);
            _pitch = read_le<float>(payload + 8);
            _yaw = read_le<float>(payload + 12);
            _have_attitude = true;
        } else if (msg_id == MSG_RAW_IMU) {
            auto imu = std::make_shared<f1tenth_msgs::Imu>();
            imu->set_frame_id("pixracer_imu");
            imu->set_timestamp_ns(now_ns());
            imu->mutable_linear_acceleration_ms2()->set_x(read_le<int16_t>(payload + 8) * 1e-3 * GRAVITY);    // mG
            imu->mutable_linear_acceleration_ms2()->set_y(read_le<int16_t>(payload + 10) * 1e-3 * GRAVITY);
            imu->mutable_linear_acceleration_ms2()->set_z(read_le<int16_t>(payload + 12) * 1e-3 * GRAVITY);
            imu->mutable_angular_velocity_rads()->set_x(read_le<int16_t>(payload + 14) * 1e-3);             // mrad/s
            imu->mutable_angular_velocity_rads()->set_y(read_le<int16_t>(payload + 16) * 1e-3);
            imu->mutable_angular_velocity_rads()->set_z(read_le<int16_t>(payload + 18) * 1e-3);

            {
                std::lock_guard lock(_sink_mutex);
                if (_gyro_sink) {
                    const auto& w = imu->angular_velocity_rads();
                    _gyro_sink(imu->timestamp_ns(), w.x(), w.y(), w.z());
                }
            }

            auto* q = imu->mutable_orientation();
            if (_have_attitude) {
                const double cr = std::cos(_roll / 2), sr = std::sin(_roll / 2);
                const double cp = std::cos(_pitch / 2), sp = std::sin(_pitch / 2);
                const double cy = std::cos(_yaw / 2), sy = std::sin(_yaw / 2);
                q->set_w(cr * cp * cy + sr * sp * sy);
                q->set_x(sr * cp * cy - cr * sp * sy);
                q->set_y(cr * sp * cy + sr * cp * sy);
                q->set_z(cr * cp * sy - sr * sp * cy);
            } else {
                q->set_w(1.0);
            }
            core::log(imu, "pixracer/imu");
        }
    }

    void PixracerComms::_request_rate(uint32_t msg_id) {
        uint8_t frame[HEADER_LEN + COMMAND_LONG_LEN + CRC_LEN] = {};
        frame[0] = MAVLINK_V2_MAGIC;
        frame[1] = COMMAND_LONG_LEN;
        frame[4] = _seq++;
        frame[5] = OUR_SYSTEM_ID;
        frame[6] = OUR_COMPONENT_ID;
        frame[7] = static_cast<uint8_t>(MSG_COMMAND_LONG);

        uint8_t* p = frame + HEADER_LEN;
        write_le<float>(p + 0, static_cast<float>(msg_id));             // param1: message id
        write_le<float>(p + 4, 1e6f / static_cast<float>(_rate_hz));    // param2: interval in us
        write_le<uint16_t>(p + 28, MAV_CMD_SET_MESSAGE_INTERVAL);
        p[30] = _target_system;
        p[31] = AUTOPILOT_COMPONENT_ID;

        write_le<uint16_t>(frame + HEADER_LEN + COMMAND_LONG_LEN, frame_crc(frame, COMMAND_LONG_LEN, *crc_extra(MSG_COMMAND_LONG)));
        if (write(_fd, frame, sizeof(frame)) != static_cast<ssize_t>(sizeof(frame))) {
            spdlog::warn("Pixracer: failed to request message {}: {}", msg_id, std::strerror(errno));
        }
    }
}
