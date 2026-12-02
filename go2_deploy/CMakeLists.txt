cmake_minimum_required(VERSION 3.16)
project(go2_deploy)

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()  # rclcpp, ament_index_cpp, unitree_go, unitree_api
find_package(nlohmann_json 3 REQUIRED)

# ONNX Runtime (prebuilt package: include/ + lib/libonnxruntime.so), bundled in
# the package like the camera SDK of ros2_hik_camera. Use the x64 package on PC
# and the aarch64 package on Jetson; override with
#   colcon build --cmake-args -DORT_DIR=/path/to/onnxruntime
set(ORT_DIR "${CMAKE_CURRENT_LIST_DIR}/library/thirdparty/onnxruntime"
    CACHE PATH "ONNX Runtime root directory")
if(NOT EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
  message(FATAL_ERROR "ONNX Runtime not found in ORT_DIR=${ORT_DIR}")
endif()
find_library(ORT_LIB onnxruntime PATHS "${ORT_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
message(STATUS "ONNX Runtime: ${ORT_LIB}")

###########
## Build ##
###########

# Plain executable (not an rclcpp component): main.cpp owns SIGINT/SIGTERM so
# Controller::Stop() can publish the shutdown damping before rclcpp::shutdown().
ament_auto_add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/controller.cpp
  src/api_client.cpp
  src/model.cpp
  src/obs_buf.cpp
  src/unilities.cpp
)

target_include_directories(${PROJECT_NAME}_node PRIVATE "${ORT_DIR}/include")
target_link_libraries(${PROJECT_NAME}_node
  nlohmann_json::nlohmann_json
  ${ORT_LIB}
)

# The ORT libraries are installed next to the package libs (install/<pkg>/lib),
# the executable lives in install/<pkg>/lib/<pkg>.
set_target_properties(${PROJECT_NAME}_node PROPERTIES
  BUILD_RPATH "${ORT_DIR}/lib"
  INSTALL_RPATH "$ORIGIN/.."
)

#############
## Install ##
#############

install(
  DIRECTORY "${ORT_DIR}/lib/"
  DESTINATION lib
  FILES_MATCHING PATTERN "libonnxruntime.so*"
)

ament_auto_package(
  INSTALL_TO_SHARE
  model
)
