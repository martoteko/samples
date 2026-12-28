#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
lib=$(cd "${WMX3C_LIB_DIR:-../../build}" && pwd)
export LD_LIBRARY_PATH="$lib:${WMX3_ROOT:?Set WMX3_ROOT}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ldc2 -of=build/contract raw.d wmx.d test/contract.d "-L-L$lib" -L-lwmx3c
ldc2 -of=build/all_apis raw.d wmx.d examples/all_apis.d "-L-L$lib" -L-lwmx3c
../check-linked-api.sh build/all_apis
./build/contract
echo "PASS contract"
