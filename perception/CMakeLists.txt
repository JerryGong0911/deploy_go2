# perception/: depth image -> network input
#   go2_perception      DepthProcessor / DepthFilter / depth publisher
#   go2_depth_pub_real  RealSense -> depth.real (preprocessing + filters)
# In simulation unitree_mujoco publishes the processed image itself
# (same pipeline in numpy).
add_library(go2_perception STATIC
            src/depth_filter.cpp
            src/depth_processor.cpp
            src/depth_publisher.cpp)
target_include_directories(go2_perception
                           PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/inc")
target_link_libraries(go2_perception PUBLIC unitree_sdk2 yaml-cpp pthread)

# Real robot: built only if librealsense2 is installed (system install, e.g.
# the RealSense apt repo).
find_package(realsense2 QUIET)
if(realsense2_FOUND)
    add_executable(go2_depth_pub_real tools/depth_pub_real.cpp)
    target_link_libraries(go2_depth_pub_real PRIVATE go2_perception
                          realsense2::realsense2)
else()
    message(STATUS "librealsense2 not found: skipping go2_depth_pub_real")
endif()
