#!/usr/bin/env python3
"""Build and test the native RTP library and frame-level bridge.

  external/udp_rtp        the vendored zero-dependency UDP/RFC 4175 library,
                          with its own apps and test suite
  native/eo_net_bridge    this project's C ABI over it, loaded by ctypes

Artifacts land in build/, which is gitignored: they are regenerable and
platform-specific. The same command works on Ubuntu (GCC), Windows (MSVC) and
macOS (universal arm64+x86_64 bridge).
"""
import argparse
import subprocess
import sys

from eo_runtime import host
from eo_runtime.paths import project_root
from eo_runtime.preflight import check_build_tools

ROOT = project_root()
PROJECTS = (("external/udp_rtp", "build/udp_rtp", ["-DUDP_RTP_BUILD_TESTS=ON"]),
            ("native/eo_net_bridge", "build/eo_net_bridge", []))


def configure_arguments(destination: str, config: str, platform: str | None = None) -> list[str]:
    """Platform options shared by both CMake projects."""
    arguments = [f"-DCMAKE_BUILD_TYPE={config}"]
    if host.is_windows(platform):
        # Visual Studio generators are multi-config and would otherwise put each
        # artifact under <dir>/<config>/. Pin them where every OS finds them.
        output = (ROOT / destination).as_posix()
        arguments += [f"-DCMAKE_{kind}_OUTPUT_DIRECTORY_{config.upper()}={output}"
                      for kind in ("RUNTIME", "LIBRARY", "ARCHIVE")]
        # Python ships vcruntime140.dll but not msvcp140.dll: link the C++
        # runtime statically so the DLL and tools load on a clean machine.
        arguments.append("-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded$<$<CONFIG:Debug>:Debug>")
    elif host.is_macos(platform):
        # The macOS Webots R2025a application runs controllers under
        # Rosetta/x86_64 on Apple Silicon while the tracker normally runs arm64.
        # One universal bridge loads from either process.
        arguments.append("-DCMAKE_OSX_ARCHITECTURES=arm64;x86_64")
    return arguments


def executable(name: str) -> str:
    return name + (".exe" if host.is_windows() else "")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--jobs', type=int, default=4, help='Parallel compile jobs (default 4).')
    p.add_argument('--config', choices=('Release', 'Debug', 'RelWithDebInfo'), default='Release',
                   help='CMake build configuration (default Release).')
    p.add_argument('--skip-tests', action='store_true', help='Build without running the CTest suites.')
    a = p.parse_args()
    if a.jobs < 1:
        p.error('--jobs must be positive')
    try:
        check_build_tools()
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        p.exit(2, f"Build preflight failed: {error}\n")
    try:
        for source, destination, extra in PROJECTS:
            print(f"=== {source} ===", flush=True)
            subprocess.run(['cmake', '-S', source, '-B', destination,
                            *configure_arguments(destination, a.config), *extra], cwd=ROOT, check=True)
            subprocess.run(['cmake', '--build', destination, '--config', a.config,
                            '--parallel', str(a.jobs)], cwd=ROOT, check=True)
            if not a.skip_tests:
                subprocess.run(['ctest', '--test-dir', destination, '-C', a.config, '--output-on-failure'],
                               cwd=ROOT, check=True)
    except subprocess.CalledProcessError as error:
        p.exit(error.returncode or 1, f"Native build failed: {' '.join(map(str, error.cmd))}\n")
    print("\nBuilt:")
    print(f"  {host.default_bridge_library_path(ROOT)}   (loaded by the udp_rtp backend)")
    print(f"  {ROOT / 'build/udp_rtp' / executable('rtp4175_receiver')}   (independent reference receiver)")
    print(f"  {ROOT / 'build/udp_rtp' / executable('udp_receiver')}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
