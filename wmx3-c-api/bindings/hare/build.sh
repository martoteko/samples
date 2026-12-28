#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
lib=$(cd "${WMX3C_LIB_DIR:-../../build}" && pwd)
export LD_LIBRARY_PATH="$lib:${WMX3_ROOT:?Set WMX3_ROOT}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export HAREPATH="$PWD:${HAREPATH:?Set HAREPATH to the Hare standard library}"
hare build -L "$lib" -lwmx3c -o build/contract ./test
hare build -L "$lib" -lwmx3c -o build/all_apis ./examples
../check-linked-api.sh build/all_apis
./build/contract
echo "PASS contract"
