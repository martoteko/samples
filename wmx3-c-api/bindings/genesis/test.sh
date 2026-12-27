#!/bin/sh
set -eu
cd "$(dirname "$0")"
result=$(./run.sh --offline examples/numbers.𐤁)
test "$result" = "equal 200.0
equal 0.0
PASS"
reject() {
    if ./run.sh --offline "$1" >out/test.log 2>&1; then
        echo "Unexpected success: $1" >&2
        exit 1
    fi
    grep -Fq "$2" out/test.log
}
reject test/mismatch.𐤁 'Numbers differ'
reject test/arity.𐤁 'Wrong argument count'
reject examples/all_apis.𐤁 'Offline mode'
echo 'PASS gematria, zero, mismatch, arity, offline guard'
