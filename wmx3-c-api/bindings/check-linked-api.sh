#!/bin/sh
# Compare actual undefined symbols, not comments or declarations in the source.
set -eu
export LC_ALL=C
dir=$(dirname "$0")
tmp=$(mktemp -d)
trap 'rm -f "$tmp/expected" "$tmp/imports" "$tmp/nm"; rmdir "$tmp"' EXIT
sed -n 's/.*WMX3C_CALL \(wmx3c_[a-z_]*\)(.*/\1/p' "$dir/../include/wmx3c.h" | sort -u >"$tmp/expected"
test -s "$tmp/expected"
nm -D -u "$1" >"$tmp/nm"
awk '$2 ~ /^wmx3c_/ {sub(/@.*/, "", $2); print $2}' "$tmp/nm" | sort -u >"$tmp/imports"
diff -u "$tmp/expected" "$tmp/imports"
echo "PASS $(wc -l <"$tmp/expected") ABI imports"
