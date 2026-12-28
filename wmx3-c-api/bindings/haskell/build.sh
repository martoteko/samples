#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
for source in contract examples/all_apis; do
    dir=sim-session/build/hs-${source##*/}
    mkdir -p "$dir"
    ghc -Wall -Werror -threaded -ihaskell -outputdir "$dir" "haskell/$source.hs" sim-session/build/session.o -L"${WMX3C_LIB_DIR:-../build}" -lwmx3c -o "$dir/run"
done
sim-session/build/hs-contract/run
cp sim-session/build/hs-all_apis/run sim-session/build/haskell-example
./check-linked-api.sh sim-session/build/haskell-example
