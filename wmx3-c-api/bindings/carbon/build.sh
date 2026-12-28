#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
lib=$(cd "${WMX3C_LIB_DIR:-../../build}" && pwd)
export LD_LIBRARY_PATH="$lib:${WMX3_ROOT:?Set WMX3_ROOT}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cp wmx.carbon test/contract.carbon examples/all_apis.carbon build/
(
    cd build
    carbon compile "wmx.carbon" "contract.carbon" -- -I"../../../include"
    c++ "wmx.o" "contract.o" -L"$lib" -lwmx3c -o contract
    carbon compile "wmx.carbon" "all_apis.carbon" -- -I"../../../include" -I"../examples"
    c++ -std=c++17 -I"../../../include" "../examples/support.cpp" "all_apis.o" "wmx.o" -L"$lib" -lwmx3c -o all_apis
)
../check-linked-api.sh build/all_apis
./build/contract
echo "PASS contract"
