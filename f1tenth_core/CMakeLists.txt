#################################
# f1tenth_core
#################################
add_library(f1tenth_core
    src/FoxgloveServer.cpp
    src/MCAPLogger.cpp
    src/StateTracker.cpp
)

target_include_directories(f1tenth_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")

target_link_libraries(f1tenth_core PUBLIC
    f1tenth_msgs
    spdlog::spdlog
    boost::boost
    nlohmann_json::nlohmann_json
    foxglove-websocket::foxglove-websocket
    foxglove-schemas-protobuf::foxglove-schemas-protobuf
    mcap::mcap
    protobuf::libprotobuf
    Eigen3::Eigen
)
