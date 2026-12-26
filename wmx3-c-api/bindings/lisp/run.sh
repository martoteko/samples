#!/bin/sh
set -eu
cd "$(dirname "$0")"
export CL_SOURCE_REGISTRY="$PWD//:${CL_SOURCE_REGISTRY:-}"
exec sbcl --script "examples/${2:-status}.lisp" "$1"
