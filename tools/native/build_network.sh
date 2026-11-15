#!/usr/bin/env bash
# Build the network stack.
#
#   external/udp_rtp        the vendored zero-dependency UDP/RFC 4175 library,
#                           with its own apps and test suite
#   native/eo_net_bridge    this project's C ABI over it, loaded by ctypes
#
# Artifacts land in build/, which is gitignored: they are regenerable and
# platform-specific. Keep generated artifacts out of the distributed source.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_TYPE="${BUILD_TYPE:-Release}"
cd "$ROOT"

# The macOS Webots R2025a application currently runs its controllers under
# Rosetta/x86_64 on Apple Silicon machines.  The tracker process normally runs
# arm64.  Build one universal bridge so ctypes can load the same configured
# artifact from either process; Linux keeps its native build unchanged.
cmake_platform_args=()
if [[ "$(uname -s)" == "Darwin" ]]; then
    cmake_platform_args=(-DCMAKE_OSX_ARCHITECTURES="arm64;x86_64")
fi

echo "=== vendored udp_rtp library, apps and tests ==="
cmake -S external/udp_rtp -B build/udp_rtp \
      -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DUDP_RTP_BUILD_TESTS=ON \
      "${cmake_platform_args[@]}"
cmake --build build/udp_rtp --parallel

echo
echo "=== eo_net_bridge (libeo_net_bridge.so) ==="
cmake -S native/eo_net_bridge -B build/eo_net_bridge -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
      "${cmake_platform_args[@]}"
cmake --build build/eo_net_bridge --parallel

# CMake produces .dylib on macOS while the configuration deliberately uses the
# platform-neutral .so spelling. Keep the symlink alongside the generated
# artifact; it is in ignored build/ and recreated on every build.
if [[ "$(uname -s)" == "Darwin" && ! -e build/eo_net_bridge/libeo_net_bridge.so ]]; then
    ln -s libeo_net_bridge.dylib build/eo_net_bridge/libeo_net_bridge.so
fi

if [[ "${SKIP_TESTS:-0}" != "1" ]]; then
    echo
    echo "=== vendor test suite ==="
    ctest --test-dir build/udp_rtp --output-on-failure
    echo
    echo "=== bridge test suite ==="
    ctest --test-dir build/eo_net_bridge --output-on-failure
fi

echo
echo "Built:"
echo "  $ROOT/build/eo_net_bridge/libeo_net_bridge.so   (network.backends.udp_rtp.library_path)"
echo "  $ROOT/build/udp_rtp/rtp4175_receiver            (independent reference receiver)"
echo "  $ROOT/build/udp_rtp/udp_receiver"
