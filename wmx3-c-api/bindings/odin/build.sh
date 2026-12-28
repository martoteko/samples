#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
lib=$(cd "${WMX3C_LIB_DIR:-../../build}" && pwd)
export LD_LIBRARY_PATH="$lib:${WMX3_ROOT:?Set WMX3_ROOT}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
odin build test -out:build/contract -extra-linker-flags:"-L$lib"
odin build examples -out:build/all_apis -extra-linker-flags:"-L$lib"
../check-linked-api.sh build/all_apis
./build/contract
echo "PASS contract"
