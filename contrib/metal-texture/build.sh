#!/bin/sh
# Build and verify an optional Apple silicon texrecon, without installing
# anything into the production ODM SuperBuild tree.
set -eu
cd "$(dirname "$0")/../.."
root="$PWD"
src="$root/contrib/metal-texture"
lib="$root/.pixi/envs/default"
test "$(uname -sm)" = "Darwin arm64" || { echo "Requires Apple silicon" >&2; exit 1; }
test -x "$lib/bin/python" || { echo "Install the native Pixi environment first" >&2; exit 1; }
test -z "${ODM_NO_GPU:-}" || { echo "Metal tests disabled by ODM_NO_GPU" >&2; exit 1; }
work=$(mktemp -d "${TMPDIR:-/tmp}/odm-metal-texture.XXXXXXXX")
trap 'rm -rf "$work"' EXIT
export SDKROOT="${SDKROOT:-$(xcrun --sdk macosx --show-sdk-path)}"
export CONDA_BUILD_SYSROOT="${CONDA_BUILD_SYSROOT:-$SDKROOT}"
workers="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"

# Mirror SuperBuild's pinned sources and both existing PNG changes.
mve="$work/mve"
tex="$work/mvstexturing"
rev=c5a4d0c9a434553533c6e39d426e349fcfa5f48d
echo "Fetching pinned MVE and mvs-texturing sources"
git clone --quiet --depth 1 --branch 356 https://github.com/OpenDroneMap/mve.git "$mve"
git clone --quiet --no-checkout https://github.com/OpenDroneMap/mvs-texturing.git "$tex"
git -C "$tex" checkout --quiet --detach "$rev"
test "$(git -C "$mve" rev-parse HEAD)" = 90f13c18f92db6089c06c8c2451e283911f5f634
test "$(git -C "$tex" rev-parse HEAD)" = "$rev"
git -C "$mve" apply --index "$root/SuperBuild/cmake/mve-png-iend.patch"
git -C "$tex" apply --index "$root/SuperBuild/cmake/mvstexturing.patch"
git -C "$tex" apply --index "$root/SuperBuild/cmake/mvstexturing-png-level.patch"
git -C "$tex" apply --index --unidiff-zero "$src/mvstexturing-metal.patch"
cp "$src/metal_texture.h" "$tex/libs/tex/"

# Metal source is embedded. The runtime needs neither temporary files nor
# Apple's separate offline Metal compiler tools.
{
    printf '%s\n' 'R"odm_tex('
    cat "$src/texture.metal"
    printf '\n%s\n' ')odm_tex"'
} > "$work/texture-source.inc"
xcrun --sdk macosx clang++ -std=c++17 -O3 -fobjc-arc -mmacosx-version-min=14.0 \
    -I"$work" -c "$src/texture.mm" -o "$work/texture.o"

run_cmake() {
    if ! pixi run --locked cmake "$@" > "$work/cmake.log" 2>&1; then
        tail -60 "$work/cmake.log" >&2
        return 1
    fi
}

echo "Building MVE libraries"
run_cmake -S "$mve" -B "$mve/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$lib"
run_cmake --build "$mve/build" --target mve_dmrecon mve_sfm --parallel "$workers"
echo "Building texrecon and the native texture tests"
run_cmake -S "$tex" -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$lib" \
    -DCMAKE_INSTALL_RPATH="$lib/lib" -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON \
    -DMVE_DMRECON_LIBRARY_RELEASE="$mve/build/libs/dmrecon/libmve_dmrecon.a" \
    -DMVE_MVE_LIBRARY_RELEASE="$mve/build/libs/mve/libmve.a" \
    -DMVE_SFM_LIBRARY_RELEASE="$mve/build/libs/sfm/libmve_sfm.a" \
    -DMVE_UTIL_LIBRARY_RELEASE="$mve/build/libs/util/libmve_util.a" \
    -DODM_METAL_TEXTURE_OBJECT="$work/texture.o" -DODM_METAL_TEXTURE_TEST="$src/test.cpp"
run_cmake --build "$work/build" --target texrecon odm_texture_test --parallel "$workers"
binary="$work/build/apps/texrecon/texrecon"
check="$work/build/libs/tex/odm_texture_test"
codesign --verify "$binary"
"$check"
"$lib/bin/python" -B "$src/smoke.py" --texrecon "$binary"
ODM_METAL_TEXTURE=1 "$lib/bin/python" -B "$root/scripts/smoke_texture_png.py" --texrecon "$binary"

mkdir -p "$src/build"
install -m 755 "$binary" "$src/build/texrecon"
install -m 755 "$check" "$src/build/odm_texture_test"
echo "Optional texrecon ready under contrib/metal-texture/build"
