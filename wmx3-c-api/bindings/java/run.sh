#!/bin/sh
set -eu
exec java --enable-native-access=ALL-UNNAMED -cp out "${2:-AllApis}" "$1"
