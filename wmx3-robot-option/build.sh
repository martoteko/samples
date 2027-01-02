#!/bin/bash
# Usage: ./build.sh [WMX3 directory] [output directory]
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
sdk=${1:-/opt/wmx3}
out=${2:-$here/build}
[ -f "$sdk/include/RobotMotionApi.h" ] || { echo "WMX3 Robot Option not found: $sdk" >&2; exit 1; }
mkdir -p "$out"
g++ -std=c++17 -O1 -Wno-deprecated-declarations "$here/robot.cpp" -I"$sdk/include" -L"$sdk/lib" \
    -Wl,--start-group -lrobotmotionapi -lkinematicsapi -lcoordinateapi -ladvancedmotionapi -lcoremotionapi -leventapi -lapibufferapi -llogapi -lwmx3api -limdll -Wl,--end-group \
    -pthread -ldl -lrt -Wl,-rpath,"$sdk/lib" -o "$out/robot"
