#!/bin/bash
# Runs a sample without root: ./run-unprivileged.sh ./build/motion <SDK directory> ...
# For recording simulations only. See "Without root" in README.md.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[ $# -ge 2 ] && [ -x "$2/wmx3_engine" ] || { echo "Usage: $0 <program> <SDK directory> [arguments]" >&2; exit 2; }
state=${WMX3_SHM_DIR:-/tmp/wmx3-$(id -u)}
mkdir -p -m 700 "$state"
library=$state/unprivileged.so
if [ "$here/unprivileged.c" -nt "$library" ]; then
    gcc -shared -fPIC -O1 -Wall -Wextra "$here/unprivileged.c" -ldl -o "$library.$$"
    mv "$library.$$" "$library"
fi
export WMX3_SHM_DIR=$state LD_LIBRARY_PATH=$2/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
LD_PRELOAD=$library exec "$@"
