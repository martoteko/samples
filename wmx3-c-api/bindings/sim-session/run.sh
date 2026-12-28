#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
: "${WMX3_ROOT:?Set WMX3_ROOT}"
export LD_LIBRARY_PATH="${WMX3C_LIB_DIR:-$PWD/../build}:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
case "$1" in
  javascript) set -- node javascript/examples/all_apis.mjs ;;
  typescript) set -- node typescript/examples/all_apis.mts ;;
  elixir) set -- elixir elixir/examples/all_apis.exs ;;
  haskell|v) set -- "./sim-session/build/$1-example" ;;
  *) exit 2 ;;
esac
exec ../../wmx3-single-axis/run-unprivileged.sh ./sim-session/launch.sh "$WMX3_ROOT" "$@"
