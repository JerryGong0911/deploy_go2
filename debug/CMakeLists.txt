# debug/: go2_foxglove_bridge, DDS -> Foxglove (WebSocket / MCAP), subscribe
# only; debug/config/foxglove_config.yaml. Like go2_depth_pub_real: built if
# the Foxglove SDK is found, else skipped (-DBUILD_DEBUG_TOOLS=OFF skips this
# directory entirely).
include("${PROJECT_SOURCE_DIR}/cmake/foxglove.cmake")
if(NOT TARGET foxglove_cpp)
    message(STATUS "Foxglove SDK not found: skipping go2_foxglove_bridge")
    return()
endif()

file(GLOB DEBUG_SOURCES CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
add_executable(go2_foxglove_bridge ${DEBUG_SOURCES})
target_include_directories(go2_foxglove_bridge PRIVATE
                           "${CMAKE_CURRENT_SOURCE_DIR}/inc")
target_link_libraries(go2_foxglove_bridge PRIVATE foxglove_cpp unitree_sdk2
                      yaml-cpp pthread)
