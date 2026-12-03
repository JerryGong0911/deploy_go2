cmake_minimum_required(VERSION 3.16)
project(go2_deploy_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ONNX Runtime (prebuilt package: include/ + lib/libonnxruntime.so).
# The package is picked by target architecture from
#   library/thirdparty/onnxruntime/{x86_64,aarch64}
# override with
#   cmake .. -DORT_DIR=/path/to/onnxruntime
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    set(ORT_ARCH "x86_64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(ORT_ARCH "aarch64")
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(ORT_DIR "${CMAKE_CURRENT_LIST_DIR}/library/thirdparty/onnxruntime/${ORT_ARCH}"
    CACHE PATH "ONNX Runtime root directory")
if(NOT EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
    message(FATAL_ERROR "ONNX Runtime not found in ORT_DIR=${ORT_DIR}")
endif()
find_library(ORT_LIB onnxruntime PATHS "${ORT_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
message(STATUS "ONNX Runtime: ${ORT_LIB}")

find_package(yaml-cpp REQUIRED)
set(DDS_INCLUDE_DIRS "/usr/local/include/ddscxx"
                     "/usr/local/include/iceoryx/v2.0.2")

# ---------------------------------------------------------------------------
# inference/: controller + ONNX Runtime policy / encoder -> go2_deploy_cpp.
# Receives depth already processed by the perception/ publishers over DDS.
# ---------------------------------------------------------------------------
file(GLOB INFERENCE_SOURCES CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_LIST_DIR}/inference/src/*.cpp")
add_executable(${PROJECT_NAME} ${INFERENCE_SOURCES})
target_include_directories(${PROJECT_NAME} PRIVATE
                           "${CMAKE_CURRENT_LIST_DIR}/inference/inc"
                           "${ORT_DIR}/include"
                           ${DDS_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PRIVATE unitree_sdk2 ddsc ddscxx
                      yaml-cpp pthread ${ORT_LIB})
set_target_properties(${PROJECT_NAME} PROPERTIES
                      BUILD_RPATH "${ORT_DIR}/lib"
                      INSTALL_RPATH "${ORT_DIR}/lib")

# ---------------------------------------------------------------------------
# perception/: depth image -> network input
#   go2_depth_pub_real  RealSense -> depth.real (preprocessing + filters)
# In simulation unitree_mujoco publishes the processed image itself
# (depth.sim, same pipeline in numpy).
# ---------------------------------------------------------------------------
add_library(go2_perception STATIC
            perception/src/depth_filter.cpp
            perception/src/depth_processor.cpp
            perception/src/depth_publisher.cpp)
target_include_directories(go2_perception
                           PUBLIC "${CMAKE_CURRENT_LIST_DIR}/perception/inc"
                                  ${DDS_INCLUDE_DIRS})
target_link_libraries(go2_perception PUBLIC unitree_sdk2 ddsc ddscxx yaml-cpp
                                            pthread)

# Real robot: built only if librealsense2 is installed.
find_package(realsense2 QUIET)
if(realsense2_FOUND)
    add_executable(go2_depth_pub_real perception/tools/depth_pub_real.cpp)
    target_link_libraries(go2_depth_pub_real PRIVATE go2_perception
                          realsense2::realsense2)
else()
    message(STATUS "librealsense2 not found: skipping go2_depth_pub_real")
endif()
