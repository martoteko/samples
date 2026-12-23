#!/bin/bash
# Usage: ./build.sh [WMX3 directory] [output directory]
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
sdk=${1:-/opt/wmx3}
out=${2:-$here/build}
[ -f "$sdk/include/WMX3Api.h" ] || { echo "WMX3 not found: $sdk" >&2; exit 1; }
mkdir -p "$out"
g++ -std=c++17 -Wno-deprecated-declarations "$here/motion.cpp" -I"$sdk/include" -L"$sdk/lib" \
    -ladvancedmotionapi -lcoremotionapi -lioapi -leventapi -llogapi -lwmx3api -limdll \
    -pthread -ldl -lrt -Wl,-rpath,"$sdk/lib" -o "$out/motion"
