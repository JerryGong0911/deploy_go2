# perception/: go2_depth_pub_real, RealSense -> librealsense filters (full
# image) -> sampling + training preprocessing (DepthProcessor) -> depth.topic;
# perception/config/depth_config.yaml. One process (main.cpp, the container),
# one directory per sub-node, each on its own thread:
#   common/   shared by the nodes: DepthConfig (the only YAML reader),
#             DepthProcessor, Node / Mailbox, frame types + DebugSink
#             (frames.hpp), TopicWriter / GridWriter, stats, runtime helpers
#   camera/   CameraNode   (before processing): RealSense driver
#   process/  ProcessNode  (after processing): blind check, librealsense
#             filters, DepthProcessor -> depth.topic, ProcessStats
#   debug/    DebugNode    (depth.real.debug): debug images when subscribed
# Each directory is a static library with inc/ + src/; a node library links
# only perception_common, so the nodes never include each other (frames go
# through Mailboxes / DebugSink, wired up in main.cpp).
# In simulation unitree_mujoco publishes the processed image itself (same
# pipeline in numpy + cv2). Like go2_foxglove_bridge: built if its
# dependencies are found, else skipped (go2_deploy_cpp does not need it).
#   OpenCV 4 (core, imgproc): DepthProcessor (resize, threshold, arithmetic,
#     GaussianBlur); system install, e.g. libopencv-dev
#   librealsense2: camera + filters; system install, e.g. the RealSense apt
#     repo
find_package(OpenCV QUIET COMPONENTS core imgproc)
if(NOT OpenCV_FOUND)
    message(STATUS "OpenCV not found: skipping go2_depth_pub_real")
    return()
endif()
message(STATUS "OpenCV: ${OpenCV_VERSION} (${OpenCV_DIR})")
find_package(realsense2 QUIET)
if(NOT realsense2_FOUND)
    message(STATUS "librealsense2 not found: skipping go2_depth_pub_real")
    return()
endif()

# perception_<dir>: <dir>/src/*.cpp, public headers <dir>/inc.
function(perception_module dir)
    file(GLOB sources CONFIGURE_DEPENDS
         "${CMAKE_CURRENT_SOURCE_DIR}/${dir}/src/*.cpp")
    add_library(perception_${dir} STATIC ${sources})
    target_include_directories(perception_${dir} PUBLIC
                               "${CMAKE_CURRENT_SOURCE_DIR}/${dir}/inc")
endfunction()

perception_module(common)
# PUBLIC: the common headers use OpenCV (depth_processor.hpp), librealsense
# (frames.hpp) and unitree_sdk2 (topic_writer.hpp).
target_link_libraries(perception_common PUBLIC unitree_sdk2 yaml-cpp pthread
                      opencv_core opencv_imgproc realsense2::realsense2)
foreach(node camera process debug)
    perception_module(${node})
    target_link_libraries(perception_${node} PUBLIC perception_common)
endforeach()

add_executable(go2_depth_pub_real main.cpp)
target_link_libraries(go2_depth_pub_real PRIVATE perception_camera
                      perception_process perception_debug)
