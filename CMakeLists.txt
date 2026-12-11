cmake_minimum_required(VERSION 3.17)
project(go2_deploy_cpp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Release unless chosen on the command line (cmake .. -DCMAKE_BUILD_TYPE=Debug
# for gdb): the control loop and the depth processing run on the robot.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# All executables in build/: they are run from there and read
# ../<subdir>/config/*.yaml and ../inference/model/ relative to it.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

# Dependencies shared by all subdirectories. Prebuilt packages from
# library/thirdparty are found where they are used (cmake/*.cmake).
find_package(yaml-cpp REQUIRED)
# unitree_sdk2 exports the CycloneDDS it ships with as the imported targets
# ddsc / ddscxx (libs + include dirs); unitree_sdk2 links them transitively.
find_package(unitree_sdk2 REQUIRED)

# Debugging tools (debug/, go2_foxglove_bridge): like go2_depth_pub_real,
# built when their dependency (Foxglove SDK) is found, else skipped. Not
# needed to run the robot; turn off with
#   cmake .. -DBUILD_DEBUG_TOOLS=OFF
option(BUILD_DEBUG_TOOLS "Build debug/ (go2_foxglove_bridge) if the Foxglove SDK is found" ON)

add_subdirectory(inference)   # go2_deploy_cpp (controller + ONNX Runtime)
add_subdirectory(perception)  # go2_depth_pub_real (RealSense publisher)
if(BUILD_DEBUG_TOOLS)
    add_subdirectory(debug)   # go2_foxglove_bridge
else()
    message(STATUS "BUILD_DEBUG_TOOLS=OFF: skipping go2_foxglove_bridge")
endif()
