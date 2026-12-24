#!/bin/bash
# Usage: ./build.sh [WMX3 directory] [output directory]
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
sdk=${1:-/opt/wmx3}
out=${2:-$here/build}
[ -f "$sdk/include/WMX3Api.h" ] || { echo "WMX3 not found: $sdk" >&2; exit 1; }
mkdir -p "$out"
pids=()
for source in "$here"/*.cpp; do
    g++ -std=c++17 -O1 -Wno-deprecated-declarations -I"$sdk/include" -c "$source" -o "$out/$(basename "$source" .cpp).o" &
    pids+=($!)
done
for pid in "${pids[@]}"; do wait "$pid"; done
objects=()
for source in "$here"/*.cpp; do objects+=("$out/$(basename "$source" .cpp).o"); done
g++ "${objects[@]}" -L"$sdk/lib" \
    -ladvancedmotionapi -lcoremotionapi -lapibufferapi -leventapi -lioapi -lcompensationapi -lcyclicbufferapi \
    -lusermemoryapi -lsimuapi -llogapi -lwmx3api -limdll \
    -pthread -ldl -lrt -Wl,-rpath,"$sdk/lib" -o "$out/motion"
