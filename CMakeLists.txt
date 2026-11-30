cmake_minimum_required(VERSION 3.16)
project(go2_deploy_ros2)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_go REQUIRED)   # unitree_ros2/cyclonedds_ws
find_package(unitree_api REQUIRED)  # unitree_ros2/cyclonedds_ws
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json 3 REQUIRED)

# ONNX Runtime (prebuilt package: include/ + lib/libonnxruntime.so).
# Use the x64 package on PC and the aarch64 package on Jetson; override with
#   colcon build --cmake-args -DORT_DIR=/path/to/onnxruntime
set(ORT_DIR "${CMAKE_CURRENT_LIST_DIR}/library/thirdparty/onnxruntime"
    CACHE PATH "ONNX Runtime root directory")
if(NOT EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
    message(FATAL_ERROR "ONNX Runtime not found in ORT_DIR=${ORT_DIR}")
endif()
find_library(ORT_LIB onnxruntime PATHS "${ORT_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
message(STATUS "ONNX Runtime: ${ORT_LIB}")

add_executable(${PROJECT_NAME}
  src/main.cpp
  src/controller.cpp
  src/api_client.cpp
  src/model.cpp
  src/obs_buf.cpp
  src/unilities.cpp)

target_include_directories(${PROJECT_NAME} PRIVATE
                            "${CMAKE_CURRENT_LIST_DIR}/inc"
                            "${ORT_DIR}/include")
ament_target_dependencies(${PROJECT_NAME}
  rclcpp ament_index_cpp unitree_go unitree_api)
target_link_libraries(${PROJECT_NAME}
  yaml-cpp nlohmann_json::nlohmann_json ${ORT_LIB})

# The ORT libraries are installed next to the package libs (install/<pkg>/lib),
# the executable lives in install/<pkg>/lib/<pkg>.
set_target_properties(${PROJECT_NAME} PROPERTIES
                      BUILD_RPATH "${ORT_DIR}/lib"
                      INSTALL_RPATH "$ORIGIN/..")

install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY "${ORT_DIR}/lib/" DESTINATION lib
        FILES_MATCHING PATTERN "libonnxruntime.so*")
install(DIRECTORY config model launch DESTINATION share/${PROJECT_NAME})

ament_package()
