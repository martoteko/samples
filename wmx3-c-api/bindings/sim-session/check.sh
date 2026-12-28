#!/bin/sh
# Build the selected sample and run its contract test without starting WMX3.
set -eu
cd "$(dirname "$0")/.."
: "${WMX3_ROOT:?Set WMX3_ROOT}"
export WMX3C_LIB_DIR="${WMX3C_LIB_DIR:-$PWD/../build}"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./sim-session/build.sh
case "$1" in
  javascript) node javascript/contract.mjs ;;
  typescript) tsc -p typescript; node typescript/contract.mts ;;
  elixir) elixir elixir/contract.exs ;;
  haskell|v) "./$1/build.sh" ;;
  *) exit 2 ;;
esac
echo "PASS $1 contract"
