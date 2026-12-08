#include "f1tenth_app.hpp"
#include "FoxgloveServer.hpp"
#include "MCAPLogger.hpp"
#include "StateTracker.hpp"
#include "Telemetry.hpp"
#include "f1tenth_msgs.pb.h"
#include "OrbSlam.hpp"
#include "PixracerComms.hpp"
#include "ReplayComms.hpp"
#include "ServoComms.hpp"
#include "TeleopComms.hpp"
#include "VescComms.hpp"
#if JETSON_ENABLED
#include "ZedComms.hpp"
#endif

#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <fmt/chrono.h>
#include <mcap/writer.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

static std::atomic<bool> running{true};

static void sig_handler(int signal) {
  if (signal == SIGINT || signal == SIGTERM) {
    running = false;
  }
}

/* The logger is created before the Foxglove server (which owns the params), so read its dir straight from the json */
static std::string recordings_dir(const std::string& json_params_path) {
  std::ifstream file(json_params_path);
  auto params = nlohmann::json::parse(file);
  return params.value("recordings_dir", std::string("recordings"));
}

/* Creates and starts a comms interface if "<name>/enabled" is set; a failure is logged, not fatal */
template <typename Comms>
static void start_comms(std::unique_ptr<Comms>& comms, const std::string& name) {
  if (!core::FoxgloveServer::instance().get_param<bool>(name + "/enabled").value_or(false)) return;
  try {
    comms = std::make_unique<Comms>();
    comms->start();
  } catch (const std::exception& e) {
    spdlog::error("{} not started: {}", name, e.what());
    comms.reset();
  }
}

F1tenthApp::F1tenthApp(const std::string& json_param_path)
  : _json_params_path(json_param_path) {}

F1tenthApp::~F1tenthApp() {
  running = false;
  if (_loop_thread.joinable()) _loop_thread.join();

  // Comms log into the singletons, so they go first (ZED / replay before SLAM: they feed the SLAM)
#if JETSON_ENABLED
  _zed.reset();
#endif
  _replay.reset();
  _slam.reset();
  _teleop.reset();
  _vesc.reset();
  _pixracer.reset();
  _servo.reset();

  // Foxglove first: its param handler logs into the MCAP logger
  core::FoxgloveServer::destroy();
  core::MCAPLogger::destroy();
  core::StateTracker::destroy();
  spdlog::info("Logging singletons safely destroyed");
}

void F1tenthApp::run() {
  std::signal(SIGINT, sig_handler);
  std::signal(SIGTERM, sig_handler);

  core::MCAPLogger::create(recordings_dir(_json_params_path), mcap::McapWriterOptions(""), _json_params_path);
  core::StateTracker::create();
  core::FoxgloveServer::create(_json_params_path);

  if (core::MCAPLogger::instance().open_new_mcap() != 0) {
    spdlog::error("Failed to open mcap, continuing without recording");
  }
  core::MCAPLogger::instance().init_logging();

  spdlog::info("Constructed logging singletons");

  start_comms(_servo, "servo");
  start_comms(_pixracer, "pixracer");
  if (_servo && _pixracer) {   // stabilize mode counter-rotates the camera against the car's yaw
    auto* servo = _servo.get();
    _pixracer->set_gyro_sink([servo](uint64_t t, double, double, double gz) { servo->add_yaw_rate(t, gz); });
  }
  start_comms(_vesc, "vesc");
  start_comms(_teleop, "teleop");
#if JETSON_ENABLED
  start_comms(_zed, "zed");
  if (_zed) {
    _start_slam(*_zed);
  }
#endif
  start_comms(_replay, "replay");
  if (_replay) {
    _start_slam(*_replay);
    if (_slam) {   // don't play frames into a SLAM that is still loading its vocabulary
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::minutes(2);
      while (!_slam->ready() && running && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    _replay->play();
  }

  running = true;
  _loop_thread = std::thread([this]() {
    try {
      _loop();
    } catch (const std::exception& e) {
      spdlog::error("_loop threw: {}", e.what());
    } catch (...) {
      spdlog::error("_loop threw unknown exception");
    }
    running = false;
  });

  spdlog::info("Spawned threads");

  if (_loop_thread.joinable()) _loop_thread.join();
  spdlog::warn("Stopping f1tenth app");
}

template <typename Source>
void F1tenthApp::_start_slam(Source& source) {
  auto& params = core::FoxgloveServer::instance();
  if (_slam || !params.get_param<bool>("slam/enabled").value_or(false)) return;
  try {
    const int width = params.get_param<int>("slam/image_width").value_or(640);
    _slam = std::make_unique<slam::OrbSlam>(source.stereo_calibration(width));
    _slam->start();
    auto* slam = _slam.get();
    source.set_slam_sink(width,
                         [slam](const comms::ZedGrayFrame& frame) { slam->add_frame(frame); },
                         [slam](const comms::ZedImuSample& sample) { slam->add_imu(sample); });
  } catch (const std::exception& e) {
    spdlog::error("slam not started: {}", e.what());
    _slam.reset();
  }
}

void F1tenthApp::_loop() {
  const int loop_rate_hz = std::max(1, core::FoxgloveServer::instance().get_param<int>("loop_rate_hz").value_or(100));
  const auto loop_period = std::chrono::microseconds(1000000 / loop_rate_hz);
  auto next_tick = std::chrono::steady_clock::now();

  auto mcap_info = std::make_shared<f1tenth_msgs::McapInfo>();

  while (running) {
    next_tick += loop_period;

    // Log MCAP Info
    auto [log_name, logging] = core::MCAPLogger::instance().status();
    mcap_info->set_current_mcap(log_name);
    core::log(mcap_info);

    // Forward Foxglove teleop to the VESC: linear.x is speed in m/s, angular.z the steering angle in rad.
    // A stale command stops the car but holds the last steering angle.
    if (_vesc) {
      auto [teleop, fresh] = core::StateTracker::instance().teleop_command();
      _vesc->set_command(fresh ? teleop.linear_x : 0.0f, teleop.angular_z);
    }

    // A replay ends the app once the whole recording has been played
    if (_replay && _replay->finished()) {
      spdlog::info("Replay done, stopping");
      running = false;
    }

    // Check for loop overruns
    auto now = std::chrono::steady_clock::now();
    if (now > next_tick) {
      spdlog::warn("Loop overrun by {}", std::chrono::duration_cast<std::chrono::microseconds>(now - next_tick));
      next_tick = now;
    }

    std::this_thread::sleep_until(next_tick);
  }
}
