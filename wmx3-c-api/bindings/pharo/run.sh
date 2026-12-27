#!/bin/sh
set -eu
cd "$(dirname "$0")"
export WMX3_ROOT="$1"
# Load WMX after the Linux Simulation shim, before the VM resolves UFFI symbols.
if [ -n "${WMX3_SHM_DIR:-}" ] && [ -n "${LD_PRELOAD:-}" ]; then
    export LD_PRELOAD="$LD_PRELOAD:libwmx3c.so.1"
fi
exec "${PHARO:-pharo}" --headless "$PHARO_IMAGE" st --quit load.st "examples/${2:-status}.st"
