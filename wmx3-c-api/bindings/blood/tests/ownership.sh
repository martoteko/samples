#!/bin/sh
# A valid control first prevents unrelated compiler failures from passing this check.
set -eu
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
cp *.blood package.lock "$dir/"
mkdir "$dir/lib"
cp lib/libwmx3c.so "$dir/lib/"
cp examples/status.blood "$dir/"
cd "$dir"
probe() {
    printf 'namespace wmx3c\nfn misuse(move d: Device) needs { Native } fails { WmxError } { %s }\n' "$1" > probe.blood
}
reject() {
    probe "$1"
    if blood check > result 2>&1 || ! grep -q "$2" result; then
        cat result >&2
        exit 1
    fi
    echo "Rejected $1 ($2)"
}
probe 'close_quiet(move d)'
blood check
reject 'let _ = d.axis_status(0)?' linear_not_consumed
reject 'close_quiet(move d); close_quiet(move d)' use_after_move
reject 'close_quiet(move d); let _ = d.axis_status(0)?' use_after_move
