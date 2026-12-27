#!/bin/sh
# Load before Julia uses RTLD_DEEPBIND so the non-root shim can redirect SDK files.
if [ -n "${WMX3_SHM_DIR:-}" ]; then
    export LD_PRELOAD="${LD_PRELOAD:+$LD_PRELOAD:}libwmx3c.so.1"
fi
exec julia --project="$(dirname "$0")/.." "$(dirname "$0")/all_apis.jl" "$@"
