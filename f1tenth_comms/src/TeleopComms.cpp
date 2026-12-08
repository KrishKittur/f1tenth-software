#include "TeleopComms.hpp"
#include "FoxgloveServer.hpp"
#include "StateTracker.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

namespace comms {

    TeleopComms::TeleopComms() {
        _port = core::FoxgloveServer::instance().get_param<int>("teleop/port").value_or(5600);
    }

    TeleopComms::~TeleopComms() {
        stop();
    }

    void TeleopComms::start() {
        _fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (_fd < 0) {
            throw std::runtime_error(std::string("teleop socket: ") + std::strerror(errno));
        }
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(static_cast<uint16_t>(_port));
        if (bind(_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            const std::string err = std::strerror(errno);
            stop();
            throw std::runtime_error("teleop bind UDP " + std::to_string(_port) + ": " + err);
        }

        spdlog::info("Teleop: listening on UDP {}", _port);
        _running = true;
        _thread = std::thread(&TeleopComms::_loop, this);
    }

    void TeleopComms::stop() {
        _running = false;
        if (_thread.joinable()) {
            _thread.join();
        }
        if (_fd >= 0) {
            close(_fd);
            _fd = -1;
        }
    }

    void TeleopComms::_loop() {
        pollfd pfd{_fd, POLLIN, 0};
        char buf[512];
        std::string sender;

        while (_running) {
            if (poll(&pfd, 1, 200) <= 0) {
                continue;
            }
            sockaddr_in from{};
            socklen_t from_len = sizeof(from);
            const ssize_t n = recvfrom(_fd, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&from), &from_len);
            if (n <= 0) {
                continue;
            }

            nlohmann::json msg;
            try {
                msg = nlohmann::json::parse(buf, buf + n);
            } catch (const nlohmann::json::exception&) {
                continue;
            }
            const float speed = msg.value("speed", 0.0f);
            const float steer = msg.value("steer", 0.0f);
            const uint64_t seq = msg.value("seq", uint64_t{0});

            core::TeleopCommand command;
            command.linear_x = std::isfinite(speed) ? speed : 0.0f;
            command.angular_z = std::isfinite(steer) ? steer : 0.0f;
            command.recv_time = std::chrono::steady_clock::now();
            core::StateTracker::instance().set_teleop_command(command);

            const std::string ack = nlohmann::json{{"seq", seq}}.dump();
            sendto(_fd, ack.data(), ack.size(), 0, reinterpret_cast<sockaddr*>(&from), from_len);

            const std::string from_str = std::string(inet_ntoa(from.sin_addr)) + ":" + std::to_string(ntohs(from.sin_port));
            if (from_str != sender) {
                sender = from_str;
                spdlog::info("Teleop: commands from {}", sender);
            }

            auto log_msg = std::make_shared<f1tenth_msgs::TeleopCommand>();
            log_msg->set_speed_mps(command.linear_x);
            log_msg->set_steering_rad(command.angular_z);
            log_msg->set_seq(seq);
            log_msg->set_source(sender);
            core::log(log_msg, "teleop/command");
        }
    }
}
