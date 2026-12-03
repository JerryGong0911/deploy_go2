# Foxglove SDK (prebuilt C++ package: include/ + lib/libfoxglove.a + src/ of
# the C++ wrapper) from library/thirdparty/foxglove/<arch>, override with
#   cmake .. -DFOXGLOVE_DIR=/path/to/foxglove
# Optional: target foxglove_cpp exists only if the package is found, and is
# built only when something links it. Static wrapper without remote access
# (LiveKit/WebRTC, only in the shared libfoxglove.so): the static
# libfoxglove.a also links against glibc < 2.34 (Ubuntu 20.04). The package
# config needs CMake >= 3.17.
include_guard(GLOBAL)
include("${CMAKE_CURRENT_LIST_DIR}/thirdparty.cmake")

set(FOXGLOVE_DIR "${THIRDPARTY_ROOT}/foxglove/${THIRDPARTY_ARCH}"
    CACHE PATH "Foxglove SDK root directory")
# Search FOXGLOVE_DIR again on every configure (find_package caches the
# location it found in foxglove-sdk_DIR, which would ignore a new FOXGLOVE_DIR).
unset(foxglove-sdk_DIR CACHE)
find_package(foxglove-sdk CONFIG QUIET
             PATHS "${FOXGLOVE_DIR}/lib/cmake/foxglove-sdk" NO_DEFAULT_PATH)
if(foxglove-sdk_FOUND)
    foxglove_sdk_add_cpp_library(foxglove_cpp TYPE STATIC REMOTE_ACCESS OFF)
    set_target_properties(foxglove_cpp PROPERTIES EXCLUDE_FROM_ALL ON)
    message(STATUS "Foxglove SDK: ${FOXGLOVE_DIR} (static, remote access off)")
else()
    message(STATUS "Foxglove SDK not found in FOXGLOVE_DIR=${FOXGLOVE_DIR}")
endif()
