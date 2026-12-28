#!/bin/sh
set -eu
cd "$(dirname "$0")"
sim=$(cd ../sim-session && pwd)
lib=${WMX3C_LIB_DIR:-../../build}
for source in contract examples/all_apis; do
    v -cc gcc -path "$PWD|@vlib" -cflags "-I$sim" -ldflags "$sim/build/session.o -L$lib -lwmx3c" -o "$sim/build/v-example" "$source.v"
    if [ "$source" = contract ]; then "$sim/build/v-example"; fi
done
../check-linked-api.sh "$sim/build/v-example"
