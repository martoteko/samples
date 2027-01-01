#!/bin/bash
# Builds both applications. Usage: ./build.sh [WMX3 directory]
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
export WMX3_ROOT=${1:-${WMX3_ROOT:-/opt/wmx3}}
cargo test
cargo build --release --features wmx3
cmake -S machine -B build/machine -DWMX3_ROOT="$WMX3_ROOT"
cmake --build build/machine
