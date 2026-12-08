#################################
# ORB-SLAM3 (GPLv3, vendored, see third_party/ORB_SLAM3/README.md)
#################################
find_package(OpenCV REQUIRED CONFIG)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

set(ORB_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ORB_SLAM3)

file(GLOB ORB_SLAM3_SRCS
    ${ORB_ROOT}/src/*.cc
    ${ORB_ROOT}/src/*.cpp
    ${ORB_ROOT}/src/CameraModels/*.cpp
    ${ORB_ROOT}/Thirdparty/DBoW2/DBoW2/*.cpp
    ${ORB_ROOT}/Thirdparty/DBoW2/DUtils/*.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/core/*.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/types/*.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/stuff/*.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/stuff/*.c
)
# not part of upstream's g2o build
list(REMOVE_ITEM ORB_SLAM3_SRCS
    ${ORB_ROOT}/Thirdparty/g2o/g2o/core/optimization_algorithm_dogleg.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/core/sparse_block_matrix_test.cpp
    ${ORB_ROOT}/Thirdparty/g2o/g2o/types/se3mat.cpp
)

add_library(orb_slam3 STATIC ${ORB_SLAM3_SRCS})

target_include_directories(orb_slam3 SYSTEM PUBLIC
    ${ORB_ROOT}
    ${ORB_ROOT}/include
    ${ORB_ROOT}/include/CameraModels
    ${ORB_ROOT}/Thirdparty/Sophus
)

target_link_libraries(orb_slam3 PUBLIC
    opencv_core
    opencv_imgproc
    opencv_features2d
    opencv_calib3d
    Eigen3::Eigen
    Boost::serialization
    OpenSSL::Crypto
    Threads::Threads
)

target_compile_definitions(orb_slam3 PUBLIC COMPILEDWITHC11)
target_compile_options(orb_slam3 PRIVATE -w)   # upstream code, don't drown our warnings
set_target_properties(orb_slam3 PROPERTIES CXX_STANDARD 17)

#################################
# f1tenth_slam
#################################
add_library(f1tenth_slam
    src/OrbSlam.cpp
)

target_include_directories(f1tenth_slam PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")

target_link_libraries(f1tenth_slam PUBLIC
    f1tenth_core
    f1tenth_comms
    f1tenth_msgs
    orb_slam3
)

set_target_properties(f1tenth_slam PROPERTIES CXX_STANDARD 17)
