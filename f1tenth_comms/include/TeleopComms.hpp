#pragma once

#include <atomic>
#include <thread>

namespace comms {

    /**
     * Teleop over UDP, e.g. from scripts/keyboard_drive.py. Each datagram is JSON
     * {"seq": n, "speed": m/s, "steer": rad} and becomes the StateTracker teleop command (the
     * same path as the Foxglove Teleop panel). Every datagram is answered with {"seq": n} so the
     * sender knows the link is up. Commands are logged on teleop/command.
     */
    class TeleopComms {
        public:
            TeleopComms();
            ~TeleopComms();

            TeleopComms(const TeleopComms&) = delete;
            TeleopComms& operator=(const TeleopComms&) = delete;

            /**
             * Binds the UDP port and starts the receive thread. Throws std::runtime_error on failure.
             */
            void start();

            /**
             * Stops the receive thread and closes the socket. Safe to call more than once.
             */
            void stop();

        private:
            void _loop();

            int _port;
            int _fd = -1;
            std::atomic<bool> _running{false};
            std::thread _thread;
    };
}
