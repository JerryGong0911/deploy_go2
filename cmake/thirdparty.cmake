# Prebuilt third-party packages live in
#   library/thirdparty/<package>/{x86_64,aarch64}
# THIRDPARTY_ARCH picks the package for the target architecture. No include
# guard: the variables are directory-scoped, each user includes this file.

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    set(THIRDPARTY_ARCH "x86_64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(THIRDPARTY_ARCH "aarch64")
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(THIRDPARTY_ROOT "${PROJECT_SOURCE_DIR}/library/thirdparty")
