#include <StateTracker.hpp>

using namespace core;

/* A teleop command older than this is treated as stale (e.g. the Foxglove client disconnected) */
static constexpr std::chrono::milliseconds TELEOP_TIMEOUT(250);

/****************************************************************
 * Public class methods
 ****************************************************************/
void StateTracker::create() {
    StateTracker* expected = nullptr;
    StateTracker* local = new StateTracker();
    if(!_s_instance.compare_exchange_strong(expected, local, std::memory_order_release, std::memory_order_relaxed)) {
        // Already initialized, delete local instance
        delete local;
    }
}

StateTracker& StateTracker::instance() {
    StateTracker* instance = _s_instance.load(std::memory_order_acquire);
    assert(instance != nullptr && "StateTracker has not been initialized");
    return *instance;
}

void StateTracker::destroy() {
    StateTracker* instance = _s_instance.exchange(nullptr, std::memory_order_acq_rel);
    if (instance) {
        delete instance;
    }
}

void StateTracker::handle_receive_protobuf_message(std::shared_ptr<const google::protobuf::Message> msg) {
    // Dispatch on message type as sensor drivers get added, e.g.
    //
    // if (msg->GetDescriptor() == foxglove::LaserScan::descriptor()) {
    //     auto in_msg = std::static_pointer_cast<const foxglove::LaserScan>(msg);
    //     std::unique_lock lk(_state_mutex);
    //     ...
    // }
    (void)msg;
}

std::pair<VehicleState, bool> StateTracker::vehicle_state() {
    std::unique_lock lk(_state_mutex);
    return {_vehicle_state, _vehicle_state.state_is_valid};
}

void StateTracker::set_teleop_command(const TeleopCommand& command) {
    std::unique_lock lk(_teleop_mutex);
    _teleop_command = command;
}

std::pair<TeleopCommand, bool> StateTracker::teleop_command() {
    TeleopCommand command;
    {
        std::unique_lock lk(_teleop_mutex);
        command = _teleop_command;
    }
    const bool fresh = (std::chrono::steady_clock::now() - command.recv_time) < TELEOP_TIMEOUT;
    return {command, fresh};
}
