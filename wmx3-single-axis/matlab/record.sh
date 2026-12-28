#!/bin/sh
# Dedicated Linux Simulation only. Refuse to overwrite existing captures.
set -eu
cd "$(dirname "$0")"
: "${WMX3_ROOT:?Set WMX3_ROOT to the Simulation SDK directory}"
mkdir capture
record() {
    ../run-unprivileged.sh ../build/motion "$WMX3_ROOT" position "capture/$1.csv" "$2" "$3"
}
record baseline 4000 40000
record speed 8000 40000
record acceleration 4000 80000
