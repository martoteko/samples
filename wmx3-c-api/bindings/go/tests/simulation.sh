#!/bin/sh
# Entry point for run-unprivileged.sh. TestSimulation jogs axis 1.
set -eu
export WMX3_ROOT="${1:?expected Simulation SDK directory}"
export WMX3C_GO_SIMULATION=1
exec "$(dirname "$0")/../bin/simulation" -test.run '^TestSimulation$' -test.v -test.timeout 30s
