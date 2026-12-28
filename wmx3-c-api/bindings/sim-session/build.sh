#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
lib=${WMX3C_LIB_DIR:-../../build}
cc -std=c11 -Wshadow -Wall -Wextra -Werror -I../../include -c session.c -o build/session.o
cc -std=c11 -Wshadow -Wall -Wextra -Werror port.c build/session.o -L"$lib" -lwmx3c -o build/port
../check-linked-api.sh build/port
test "$(printf 'poll\nrelative nan\nclose\n' | build/port)" = "$(printf '%s\n' -1000 -1000 0)"
