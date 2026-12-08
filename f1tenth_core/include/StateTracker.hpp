#pragma once

#include <atomic>
#include <cassert>
#include <chrono>
#include <memory>
#include <mutex>
#include <utility>
#include <google/protobuf/message.h>
#include <spdlog/spdlog.h>

/**
 * The state tracker acts as a thread-safe translation unit
 * between our comms interfaces and the rest of the program. It keeps track
 * of current internal vehicle state, and observed external state.
 */
namespace core {

    /**
     * @struct Represents an xyz vector (3 elements of any type)
     */
    template <typename T>
    struct xyz_vec {
        T x;
        T y;
        T z;
    };

    /**
     * @struct Represents a ypr vector (3 elements of any type that represent angle)
     */
    template <typename T>
    struct ypr_vec {
        T yaw;
        T pitch;
        T roll;
    };

    /**
     * @struct A teleop command from the Foxglove teleop panel, as a Twist.
     */
    struct TeleopCommand {
        float linear_x;
        float angular_z;
        std::chrono::steady_clock::time_point recv_time;
    };

    /**
     * @struct The internal state of the car. Add fields here as sensors get hooked up.
     */
    struct VehicleState {
        xyz_vec<float> position_m;
        ypr_vec<float> ypr_rad;
        xyz_vec<float> body_vel_ms;
        xyz_vec<float> angular_rate_rads;
        float steering_angle_rad;
        bool state_is_valid;
    };

    /**
     * Allows different communications interfaces
     * to update the internal state of the car in a thread-safe manner
     */
    class StateTracker {

        public:

            /**
             * Constructor for initializing a new StateTracker singleton instance
             */
            static void create();

            /**
             * Fetches the StateTracker singleton instance
             */
            static StateTracker& instance();

            /* Destroys the StateTracker singleton instance */
            static void destroy();

            ~StateTracker() {
                spdlog::info("Destructing state tracker");
            }

            /**
             * Receives a protobuf message and adds any useful information to the internal
             * vehicle state.
             *
             * @param message the message with information to add.
             */
            void handle_receive_protobuf_message(std::shared_ptr<const google::protobuf::Message> message);

            /**
             * Returns a pair of the current vehicle state and whether or not it's valid
             *
             * @return the vehicle state and whether or not its valid.
             */
            std::pair<VehicleState, bool> vehicle_state();

            /**
             * Sets the latest teleop command received from the Foxglove teleop panel.
             *
             * @param command the teleop command
             */
            void set_teleop_command(const TeleopCommand& command);

            /**
             * Returns the latest teleop command.
             *
             * @return the teleop command, and whether it is recent enough to act on
             */
            std::pair<TeleopCommand, bool> teleop_command();

        private:

            /* Private constructor called by the create method */
            StateTracker() = default;

            /* Singleton move semantics */
            StateTracker(const StateTracker&) = delete;
            StateTracker& operator=(const StateTracker&) = delete;

            /* Singleton instance */
            inline static std::atomic<StateTracker*> _s_instance;

            VehicleState _vehicle_state = { };
            std::mutex _state_mutex;

            TeleopCommand _teleop_command = { };
            std::mutex _teleop_mutex;
    };
}
