set(JETSON_SYSROOT $ENV{JETSON_SYSROOT})
if(NOT JETSON_SYSROOT)
    message(FATAL_ERROR "JETSON_SYSROOT not set - build inside the f1tenth Docker container")
endif()

file(GLOB CUDA_ROOT ${JETSON_SYSROOT}/usr/local/cuda-*/targets/aarch64-linux)
set(ZED_ROOT ${JETSON_SYSROOT}/usr/local/zed)

add_library(ZED INTERFACE)
target_include_directories(ZED SYSTEM INTERFACE ${ZED_ROOT}/include ${CUDA_ROOT}/include)
target_link_libraries(ZED INTERFACE ${ZED_ROOT}/lib/libsl_zed.so ${CUDA_ROOT}/lib/libcudart.so)
# libsl_zed's own deps (libcuda, L4T multimedia libs) only exist on the car
target_link_options(ZED INTERFACE -Wl,--allow-shlib-undefined -Wl,-rpath,/usr/local/zed/lib:/usr/local/cuda/lib64)
