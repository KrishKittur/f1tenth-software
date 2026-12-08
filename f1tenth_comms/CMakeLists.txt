#################################
# f1tenth_comms
#################################
find_package(libjpeg-turbo REQUIRED)

add_library(f1tenth_comms
    src/ReplayComms.cpp
    src/ServoComms.cpp
    src/PixracerComms.cpp
    src/VescComms.cpp
    src/TeleopComms.cpp
)

target_include_directories(f1tenth_comms PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")

target_link_libraries(f1tenth_comms PUBLIC
    f1tenth_core
    f1tenth_msgs
    libjpeg-turbo::turbojpeg-static
)

if(JETSON)
    target_sources(f1tenth_comms PRIVATE src/ZedComms.cpp)
    target_link_libraries(f1tenth_comms PUBLIC ZED)
    target_compile_definitions(f1tenth_comms PUBLIC JETSON_ENABLED)
endif()

# The ZED SDK headers aren't valid C++20 (template-id constructors)
set_target_properties(f1tenth_comms PROPERTIES CXX_STANDARD 17)
