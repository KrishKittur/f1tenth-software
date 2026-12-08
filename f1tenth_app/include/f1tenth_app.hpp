#pragma once

#include <memory>
#include <string>
#include <thread>

namespace comms {
  class ServoComms;
  class PixracerComms;
  class VescComms;
  class TeleopComms;
  class ReplayComms;
#if JETSON_ENABLED
  class ZedComms;
#endif
}
namespace slam { class OrbSlam; }

class F1tenthApp {
public:
  /**
   * Creates a new instance of the f1tenth app
   *
   * @param json_params_path The path to the JSON parameters file
  */
  explicit F1tenthApp(const std::string& json_params_path);
  ~F1tenthApp();

  F1tenthApp& operator=(F1tenthApp&&) = delete;
  F1tenthApp(F1tenthApp&&) = delete;

  /**
   * Starts the logging singletons and runs the main loop until SIGINT / SIGTERM
  */
  void run();

private:
  /**
   * Main loop, runs at loop_rate_hz until stopped
  */
  void _loop();

  /**
   * Starts ORB-SLAM3 fed by a stereo source (ZedComms on the car, ReplayComms for recordings)
  */
  template <typename Source>
  void _start_slam(Source& source);

private:
  /* Threads */
  std::thread _loop_thread;

  /* Comms */
  std::unique_ptr<comms::ServoComms> _servo;
  std::unique_ptr<comms::PixracerComms> _pixracer;
  std::unique_ptr<comms::VescComms> _vesc;
  std::unique_ptr<comms::TeleopComms> _teleop;
  std::unique_ptr<comms::ReplayComms> _replay;
  std::unique_ptr<slam::OrbSlam> _slam;
#if JETSON_ENABLED
  std::unique_ptr<comms::ZedComms> _zed;
#endif

  /* Config paths */
  const std::string _json_params_path;
};
