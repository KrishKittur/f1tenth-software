cmake_minimum_required(VERSION 3.15)
project(orbreplay CXX C)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -march=native -DNDEBUG -w")
set(CMAKE_C_FLAGS_RELEASE "-O3 -march=native -DNDEBUG -w")

find_package(OpenCV REQUIRED core imgproc features2d calib3d imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

set(ORB_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/ORB_SLAM3)
file(GLOB SRCS ${ORB_ROOT}/src/*.cc ${ORB_ROOT}/src/*.cpp ${ORB_ROOT}/src/CameraModels/*.cpp
     ${ORB_ROOT}/Thirdparty/DBoW2/DBoW2/*.cpp ${ORB_ROOT}/Thirdparty/DBoW2/DUtils/*.cpp
     ${ORB_ROOT}/Thirdparty/g2o/g2o/core/*.cpp ${ORB_ROOT}/Thirdparty/g2o/g2o/types/*.cpp
     ${ORB_ROOT}/Thirdparty/g2o/g2o/stuff/*.cpp ${ORB_ROOT}/Thirdparty/g2o/g2o/stuff/*.c)
list(REMOVE_ITEM SRCS ${ORB_ROOT}/Thirdparty/g2o/g2o/core/optimization_algorithm_dogleg.cpp
     ${ORB_ROOT}/Thirdparty/g2o/g2o/core/sparse_block_matrix_test.cpp ${ORB_ROOT}/Thirdparty/g2o/g2o/types/se3mat.cpp)

add_library(orb_slam3 STATIC ${SRCS})
target_include_directories(orb_slam3 SYSTEM PUBLIC ${ORB_ROOT} ${ORB_ROOT}/include ${ORB_ROOT}/include/CameraModels
                           ${ORB_ROOT}/Thirdparty/Sophus ${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(orb_slam3 PUBLIC COMPILEDWITHC11)
target_link_libraries(orb_slam3 PUBLIC ${OpenCV_LIBS} Eigen3::Eigen Boost::serialization OpenSSL::Crypto Threads::Threads)

add_executable(orbreplay replay.cc)
target_link_libraries(orbreplay orb_slam3)
