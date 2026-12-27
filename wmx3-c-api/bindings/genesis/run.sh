#!/bin/sh
set -eu
cd "$(dirname "$0")"
exec java -Djava.awt.headless=true --enable-native-access=ALL-UNNAMED \
    -cp out/classes:out/upstream/lib/annotations-20.1.0.jar motion.Motion "$@"
