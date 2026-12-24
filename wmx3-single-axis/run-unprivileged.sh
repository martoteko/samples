#!/bin/bash
# Runs a sample without root: ./run-unprivileged.sh ./build/motion <SDK directory> ...
# For recording simulations only. See "Without root" in README.md.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[ $# -ge 2 ] && [ -x "$2/wmx3_engine" ] || { echo "Usage: $0 <program> <SDK directory> [arguments]" >&2; exit 2; }
sdk=$(cd "$2" && pwd)
state=${WMX3_SHM_DIR:-/tmp/wmx3-$(id -u)}
mkdir -p -m 700 "$state"
# The library is loaded from here, so refuse a directory that another user prepared.
[ -O "$state" ] && [ ! -L "$state" ] || { echo "Not your own directory: $state" >&2; exit 1; }
library=$state/unprivileged.so
if [ "$here/unprivileged.c" -nt "$library" ]; then
    gcc -shared -fPIC -O1 -Wall -Wextra "$here/unprivileged.c" -ldl -o "$library.$$"
    mv "$library.$$" "$library"
fi
export WMX3_SHM_DIR=$state LD_LIBRARY_PATH=$sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
LD_PRELOAD=$library exec "$@"
