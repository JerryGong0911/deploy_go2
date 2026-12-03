# inference/: controller + ONNX Runtime policy / encoder -> go2_deploy_cpp.
# Receives depth already processed by the perception/ publishers over DDS.
include("${PROJECT_SOURCE_DIR}/cmake/onnxruntime.cmake")

file(GLOB INFERENCE_SOURCES CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
add_executable(go2_deploy_cpp ${INFERENCE_SOURCES})
target_include_directories(go2_deploy_cpp PRIVATE
                           "${CMAKE_CURRENT_SOURCE_DIR}/inc")
target_link_libraries(go2_deploy_cpp PRIVATE unitree_sdk2 yaml-cpp pthread
                      onnxruntime)
set_target_properties(go2_deploy_cpp PROPERTIES
                      BUILD_RPATH "${ORT_DIR}/lib"
                      INSTALL_RPATH "${ORT_DIR}/lib")
