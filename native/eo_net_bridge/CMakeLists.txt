# eo_net_bridge — the project's C ABI over the vendored udp_rtp library.
#
# Builds one shared library, which the udp_rtp backend loads with ctypes:
# `libeo_net_bridge.so` (Linux), `eo_net_bridge.dll` (Windows) or
# `libeo_net_bridge.dylib` (macOS). Build it with `python scripts/build.py`.
# The vendored library is consumed as a subdirectory with its own tests and
# apps disabled here; build those separately from `external/udp_rtp` when the
# vendor suite is wanted as evidence.
cmake_minimum_required(VERSION 3.20)

project(eo_net_bridge VERSION 0.1.0 LANGUAGES CXX)

# Python ships vcruntime140.dll but not msvcp140.dll, so the DLL links the C++
# runtime statically and loads on a machine without the VC++ redistributable.
# Set before add_subdirectory so the vendored static library matches.
if(NOT DEFINED CMAKE_MSVC_RUNTIME_LIBRARY)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

option(EO_NET_BRIDGE_BUILD_TESTS "Build the eo_net_bridge test suite" ON)

set(EO_NET_UDP_RTP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../external/udp_rtp"
    CACHE PATH "Root of the vendored udp_rtp library")

if(NOT EXISTS "${EO_NET_UDP_RTP_ROOT}/CMakeLists.txt")
    message(FATAL_ERROR
        "Vendored udp_rtp library not found at ${EO_NET_UDP_RTP_ROOT}. "
        "Set -DEO_NET_UDP_RTP_ROOT=<path> or restore external/udp_rtp.")
endif()

# The vendored apps and tests are not part of the bridge build.
set(UDP_RTP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(UDP_RTP_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)

# The vendored library builds a static archive with default (non-PIC) codegen,
# which cannot be linked into a shared object on x86-64 ELF. Setting this before
# add_subdirectory rebuilds it position-independent WITHOUT editing vendor
# sources, so `external/udp_rtp` stays byte-identical to what was supplied.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_subdirectory("${EO_NET_UDP_RTP_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/udp_rtp" EXCLUDE_FROM_ALL)

add_library(eo_net_bridge SHARED
    src/eo_net_bridge.cpp
    src/color_convert.cpp
)
add_library(eo_net::bridge ALIAS eo_net_bridge)

target_compile_features(eo_net_bridge PUBLIC cxx_std_20)
set_target_properties(eo_net_bridge PROPERTIES
    CXX_EXTENSIONS OFF
    CXX_VISIBILITY_PRESET hidden       # only the EO_NET_API entry points are exported
    VISIBILITY_INLINES_HIDDEN YES
    POSITION_INDEPENDENT_CODE ON
)
target_include_directories(eo_net_bridge
    PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(eo_net_bridge PRIVATE udp_rtp::udp_rtp)
# Selects dllexport (building) over dllimport (consumers) in eo_net_bridge.h.
target_compile_definitions(eo_net_bridge PRIVATE EO_NET_BRIDGE_BUILDING)

if(MSVC)
    target_compile_options(eo_net_bridge PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(eo_net_bridge PRIVATE
        -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)
endif()

if(EO_NET_BRIDGE_BUILD_TESTS)
    include(CTest)
    # color_convert.cpp is compiled in rather than linked from the shared
    # library on purpose: the library exports ONLY the C ABI, and widening its
    # visibility so a test could reach the internal converters would make the
    # test dictate the public surface.
    add_executable(eo_net_bridge_tests
        tests/eo_net_bridge_tests.cpp
        src/color_convert.cpp
    )
    target_compile_features(eo_net_bridge_tests PRIVATE cxx_std_20)
    set_target_properties(eo_net_bridge_tests PROPERTIES CXX_EXTENSIONS OFF)
    target_include_directories(eo_net_bridge_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
    target_link_libraries(eo_net_bridge_tests PRIVATE eo_net_bridge udp_rtp::udp_rtp)
    if(MSVC)
        target_compile_options(eo_net_bridge_tests PRIVATE /utf-8)
    else()
        target_compile_options(eo_net_bridge_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME eo_net_bridge_tests COMMAND eo_net_bridge_tests)
endif()
