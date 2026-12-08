cmake_minimum_required(VERSION 3.15)
project(f1tenth LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/cmake")
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cuda_modules")

#################################
# Options
#################################
option(JETSON "Build for the Jetson with CUDA + the ZED SDK (dynamically linked)" OFF)
if(JETSON)
    set(CMAKE_SKIP_BUILD_RPATH ON)   # keep only the car's runtime paths from ZED.cmake
    include(ZED)
endif()

#################################
# Find packages
#################################
find_package(foxglove-websocket REQUIRED)
find_package(foxglove-schemas-protobuf REQUIRED)
find_package(Protobuf REQUIRED CONFIG)
find_package(Boost REQUIRED)
find_package(spdlog REQUIRED)
find_package(mcap REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Eigen3 REQUIRED)

#################################
# Custom libs
#################################
add_subdirectory(proto)
add_subdirectory(f1tenth_core)
add_subdirectory(f1tenth_comms)
add_subdirectory(f1tenth_slam)   # ORB-SLAM3; fed by the ZED on the car or by ReplayComms anywhere

#################################
# Main app
#################################
add_executable(f1tenth
    f1tenth_app/src/main.cpp
    f1tenth_app/src/f1tenth_app.cpp
)

target_include_directories(f1tenth PUBLIC f1tenth_app/include)

target_link_libraries(f1tenth PUBLIC
    f1tenth_core
    f1tenth_comms
    f1tenth_msgs
)
target_link_libraries(f1tenth PUBLIC f1tenth_slam)
