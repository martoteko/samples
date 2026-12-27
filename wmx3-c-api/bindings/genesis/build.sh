#!/bin/sh
set -eu
cd "$(dirname "$0")"
rev=c74ed393e7d71475f727d230121c206e6c1c3836
repo=${GENESIS_DIR:-out/Genesis}
if [ ! -d "$repo/.git" ]; then
    git init -q "$repo"
    git -C "$repo" fetch --depth=1 https://github.com/elonlit/Genesis.git "$rev"
fi
mkdir -p out/upstream out/classes
git -C "$repo" archive "$rev" src/main/java lib/annotations-20.1.0.jar LICENSE >out/source.tar
tar -xf out/source.tar -C out/upstream
src=out/upstream/src/main/java
# Register the extension in the local build only. Preserve upstream files and notices.
sed -i '/^    PRINT(new Print()/i\    MOTION(new motion.Motion(), "𐤍𐤅𐤏"),' "$src/References/GenesisKeyWords.java"
javac -encoding UTF-8 -cp out/upstream/lib/annotations-20.1.0.jar -d out/classes \
    "$src"/*/*.java ../java/src/wmx3/*.java src/*.java
