cmake_minimum_required(VERSION 3.20)

project(
    udp_rtp
    VERSION 0.1.0
    DESCRIPTION "Zero-dependency UDP and RFC 4175 building blocks"
    LANGUAGES CXX
)

option(UDP_RTP_BUILD_TESTS "Build the udp_rtp test suite" ON)
option(UDP_RTP_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

function(udp_rtp_enable_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(
            ${target_name}
            PRIVATE
                -Wall
                -Wextra
                -Wpedantic
                -Wconversion
                -Wsign-conversion
        )
    endif()
endfunction()

function(udp_rtp_enable_sanitizers target_name)
    if(NOT UDP_RTP_ENABLE_SANITIZERS)
        return()
    endif()
    if(MSVC)
        message(FATAL_ERROR "UDP_RTP_ENABLE_SANITIZERS requires a GCC or Clang compiler")
    endif()
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        message(FATAL_ERROR "UDP_RTP_ENABLE_SANITIZERS requires a GCC or Clang compiler")
    endif()
    target_compile_options(
        ${target_name}
        PRIVATE
            -fsanitize=address,undefined
            -fno-omit-frame-pointer
    )
    target_link_options(${target_name} PRIVATE -fsanitize=address,undefined)
endfunction()

add_library(
    udp_rtp
    STATIC
    src/common/error.cpp
    src/net/packet_size.cpp
    src/net/udp_socket_common.cpp
    src/net/udp_test_protocol.cpp
    src/rtp/rfc4175.cpp
    src/rtp/rfc4175_packetizer.cpp
    src/rtp/rfc4175_receiver.cpp
    src/rtp/rfc4175_udp.cpp
    src/rtp/rtp_header.cpp
    src/sdp/sdp.cpp
    src/video/video_stream_format.cpp
    src/video/test_pattern.cpp
)
add_library(udp_rtp::udp_rtp ALIAS udp_rtp)

target_compile_features(udp_rtp PUBLIC cxx_std_20)
set_target_properties(
    udp_rtp
    PROPERTIES
        CXX_EXTENSIONS OFF
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN YES
)
target_include_directories(
    udp_rtp
    PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include>"
)
udp_rtp_enable_warnings(udp_rtp)
udp_rtp_enable_sanitizers(udp_rtp)

if(WIN32)
    target_sources(udp_rtp PRIVATE src/net/udp_socket_win32.cpp)
    target_link_libraries(udp_rtp PRIVATE ws2_32)
else()
    target_sources(udp_rtp PRIVATE src/net/udp_socket_posix.cpp)
endif()

foreach(app_name IN ITEMS udp_sender udp_receiver rtp4175_sender rtp4175_receiver)
    add_executable(${app_name} apps/${app_name}.cpp)
    target_compile_features(${app_name} PRIVATE cxx_std_20)
    set_target_properties(${app_name} PROPERTIES CXX_EXTENSIONS OFF)
    target_link_libraries(${app_name} PRIVATE udp_rtp::udp_rtp)
    udp_rtp_enable_warnings(${app_name})
    udp_rtp_enable_sanitizers(${app_name})
endforeach()

if(UDP_RTP_BUILD_TESTS)
    include(CTest)
    add_executable(
        udp_rtp_tests
        tests/test_main.cpp
        tests/rfc4175_packetizer_tests.cpp
        tests/rfc4175_receiver_tests.cpp
        tests/rtp_primitives_tests.cpp
        tests/sdp_tests.cpp
        tests/rtp_integration_tests.cpp
        tests/udp_diagnostic_tests.cpp
        tests/udp_tests.cpp
    )
    target_compile_features(udp_rtp_tests PRIVATE cxx_std_20)
    set_target_properties(udp_rtp_tests PROPERTIES CXX_EXTENSIONS OFF)
    target_link_libraries(udp_rtp_tests PRIVATE udp_rtp::udp_rtp)
    udp_rtp_enable_warnings(udp_rtp_tests)
    udp_rtp_enable_sanitizers(udp_rtp_tests)
    add_test(NAME udp_rtp_tests COMMAND udp_rtp_tests)
endif()
