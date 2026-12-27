#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p obj
cd obj
for main in show_status all_apis tests; do
    gnatmake -q -gnat2022 -gnata -I../src "../examples/$main.adb" \
        -largs "-L${WMX3C_LIB_DIR:-../../../build}" -lwmx3c
done
