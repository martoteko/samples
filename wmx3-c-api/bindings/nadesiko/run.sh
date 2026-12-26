#!/bin/sh
set -eu
cd "$(dirname "$0")"
export WMX3_ROOT="$1"
exec node/node_modules/.bin/cnako3 "examples/${2:-status}.nako3"
