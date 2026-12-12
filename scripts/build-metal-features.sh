#!/bin/sh
# Build the private Metal DSP-SIFT library from the installed OpenSfM sources.
# Run from the native macOS shell so xcrun selects Apple's SDK and compiler.
set -eu
cd "$(dirname "$0")/.."
root="$PWD"
src="$root/opendm/metal"
prefix="$root/SuperBuild/install"
opensfm="$prefix/bin/opensfm"
vl="$opensfm/opensfm/src/lib/third_party/vlfeat"
pixi="$root/.pixi/envs/default"
test "$(uname -sm)" = "Darwin arm64" || { echo "Requires native Apple silicon" >&2; exit 1; }
test -x "$pixi/bin/python" && test -f "$pixi/include/eigen3/Eigen/Core" && test -d "$vl/vl" || {
    echo "Build native ODM with Pixi first" >&2
    exit 1
}
# This port follows the pinned detector in SuperBuild/cmake/External-OpenSfM.cmake.
test "$(git -C "$opensfm" rev-parse HEAD)" = 118771173cdf2ece8869f8b4e363d56a3d0b0c5c &&
    git -C "$opensfm" diff --quiet HEAD -- opensfm/src/lib/third_party/vlfeat \
        opensfm/src/lib/features/src/dspsift.cc opensfm/features.py || {
    echo "The local OpenSfM sources differ from the tested DSP-SIFT implementation" >&2
    exit 1
}
mkdir -p "$prefix/lib"
work=$(mktemp -d "$prefix/lib/.odm-features.XXXXXXXX")
trap 'rm -rf "$work"' EXIT
for part in covdet generic imopv mathop host random stringop sift; do
    xcrun --sdk macosx clang -mmacosx-version-min=14.0 -O3 -DNDEBUG \
        -DVL_DISABLE_SSE2 -DVL_DISABLE_AVX -fvisibility=hidden -Wno-logical-not-parentheses \
        -I"$vl" -c "$vl/vl/$part.c" -o "$work/$part.o"
done
# Only the Gaussian detector pyramid calls our optional smoothing hook.
xcrun --sdk macosx clang -mmacosx-version-min=14.0 -O3 -DNDEBUG \
    -DVL_DISABLE_SSE2 -DVL_DISABLE_AVX -fvisibility=hidden -Wno-logical-not-parentheses \
    -Dvl_imsmooth_f=odm_imsmooth_f -I"$vl" -c "$vl/vl/scalespace.c" -o "$work/scalespace.o"
{
    printf '%s\n' 'R"odm_metal('
    cat "$src/features.metal"
    printf '\n%s\n' ')odm_metal"'
} > "$work/features-source.inc"
lib=libodm_features.dylib
xcrun --sdk macosx clang++ -mmacosx-version-min=14.0 -O3 -std=c++17 -fobjc-arc \
    -DVL_DISABLE_SSE2 -DVL_DISABLE_AVX -DNDEBUG -fvisibility=hidden \
    -I"$work" -I"$vl" -I"$pixi/include/eigen3" -c "$src/features.mm" -o "$work/features.o"
xcrun --sdk macosx clang++ -mmacosx-version-min=14.0 -O3 -std=c++17 \
    -DVL_DISABLE_SSE2 -DVL_DISABLE_AVX -I"$vl" -framework Foundation -framework Metal \
    "$src/test-features.cpp" "$work/"*.o -o "$work/test-features"
"$work/test-features"
xcrun --sdk macosx clang++ -mmacosx-version-min=14.0 -dynamiclib \
    -framework Foundation -framework Metal -install_name "@rpath/$lib" "$work/"*.o -o "$work/$lib"
codesign --verify "$work/$lib"
"$pixi/bin/python" -I -B scripts/smoke_metal_features.py --library "$work/$lib"
mv -f "$work/$lib" "$prefix/lib/$lib"
echo "Metal DSP-SIFT available with --metal-features"
