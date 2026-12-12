#!/bin/sh
# Optional Apple Silicon acceleration. Build outside Pixi with Apple's toolchain.
set -eu
cd "$(dirname "$0")/.."
lib=SuperBuild/install/lib
mkdir -p "$lib"
tmp=$(mktemp "$lib/.libodm_remap.XXXXXXXX")
trap 'rm -f "$tmp"' EXIT
xcrun --sdk macosx clang++ -std=c++17 -O3 -fobjc-arc -dynamiclib \
    -mmacosx-version-min=14.0 -framework Foundation -framework Metal \
    -install_name @rpath/libodm_remap.dylib opendm/metal/remap.mm -o "$tmp"
chmod 755 "$tmp"
mv "$tmp" "$lib/libodm_remap.dylib"
