# ONNX Runtime (prebuilt package: include/ + lib/libonnxruntime.so) from
# library/thirdparty/onnxruntime/<arch>, override with
#   cmake .. -DORT_DIR=/path/to/onnxruntime
# Defines the imported target onnxruntime; ORT_DIR/lib goes into the RPATH of
# what links it (see inference/CMakeLists.txt).
include_guard(GLOBAL)
include("${CMAKE_CURRENT_LIST_DIR}/thirdparty.cmake")

set(ORT_DIR "${THIRDPARTY_ROOT}/onnxruntime/${THIRDPARTY_ARCH}"
    CACHE PATH "ONNX Runtime root directory")
if(NOT EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
    message(FATAL_ERROR "ONNX Runtime not found in ORT_DIR=${ORT_DIR}")
endif()
# Search ORT_DIR again on every configure (find_library caches its result).
unset(ORT_LIB CACHE)
find_library(ORT_LIB onnxruntime PATHS "${ORT_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
message(STATUS "ONNX Runtime: ${ORT_LIB}")

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
                      IMPORTED_LOCATION "${ORT_LIB}"
                      INTERFACE_INCLUDE_DIRECTORIES "${ORT_DIR}/include")
