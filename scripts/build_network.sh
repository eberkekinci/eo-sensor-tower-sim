#!/usr/bin/env bash
# Compatibility path; all arguments/environment behavior belong to the tool.
set -euo pipefail
exec "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/tools/native/build_network.sh" "$@"
