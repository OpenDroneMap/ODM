#!/bin/sh
# Build the opt-in Metal binary separately from production DensifyPointCloud.
set -eu
cd "$(dirname "$0")/../.."
root="$PWD"
src="$root/contrib/metal-depth"
lib="$root/.pixi/envs/default"
test "$(uname -sm)" = "Darwin arm64" || { echo "Requires an Apple Silicon Mac" >&2; exit 1; }
test -d "$lib/lib" || { echo "Build the native Pixi environment first" >&2; exit 1; }
work=$(mktemp -d "${TMPDIR:-/tmp}/odm-metal.XXXXXXXX")
trap 'rm -rf "$work"' EXIT
export SDKROOT="${SDKROOT:-$(xcrun --sdk macosx --show-sdk-path)}"
export CONDA_BUILD_SYSROOT="${CONDA_BUILD_SYSROOT:-$SDKROOT}"

# Match the sources in SuperBuild/cmake/External-OpenMVS.cmake. Verify the
# commits before applying the small change inside the temporary checkout.
git clone --quiet --depth 1 --branch v2.4.0-odm.2 https://github.com/OpenDroneMap/openMVS.git "$work/openMVS"
git clone --quiet --depth 1 --branch 285 https://github.com/OpenDroneMap/VCG.git "$work/vcg"
test "$(git -C "$work/openMVS" rev-parse HEAD)" = 2b6228e7b2a4acde5beb4e11f5fae7d63a105f37
test "$(git -C "$work/vcg" rev-parse HEAD)" = 3fe55c6fa48ca111dab31eaa594ecab33913a8f1
git -C "$work/vcg" apply --whitespace=nowarn "$root/SuperBuild/cmake/vcg-template-kw.patch"
# The zero-context patch is valid only on the exact source checked above.
git -C "$work/openMVS" apply --index --unidiff-zero "$src/openmvs.patch"

xcrun --sdk macosx clang++ -std=c++17 -O3 -fobjc-arc -mmacosx-version-min=14.0 \
    -c "$src/weights.mm" -o "$work/weights.o"
xcrun --sdk macosx clang++ -std=c++17 -O3 -mmacosx-version-min=14.0 \
    -framework Foundation -framework Metal "$src/test-weights.cpp" "$work/weights.o" -o "$work/test-weights"
"$work/test-weights"

cp "$src/shared.h" "$src/bridge.hpp" "$src/fusion.h" "$src/fusion.hpp" "$work/openMVS/libs/MVS/"
{
    printf '%s\n' 'R"odm_metal('
    cat "$src/shared.h" "$src/prepare.metal" "$src/score.metal" "$src/search.metal"
    printf '\n%s\n' ')odm_metal"'
} > "$work/solver-source.inc"
xcrun --sdk macosx clang++ -std=c++17 -O3 -fobjc-arc -mmacosx-version-min=14.0 \
    -I"$work" -c "$src/solver.mm" -o "$work/solver.o"
xcrun --sdk macosx clang++ -std=c++17 -O3 -mmacosx-version-min=14.0 \
    -framework Foundation -framework Metal "$src/test-solver.cpp" "$work/solver.o" -o "$work/test-solver"
"$work/test-solver"

{
    printf '%s\n' 'R"odm_fusion('
    cat "$src/fusion.h" "$src/fusion.metal"
    printf '\n%s\n' ')odm_fusion"'
} > "$work/fusion-source.inc"
xcrun --sdk macosx clang++ -std=c++17 -O3 -fobjc-arc -mmacosx-version-min=14.0 \
    -I"$work" -c "$src/fusion.mm" -o "$work/fusion.o"
xcrun --sdk macosx clang++ -std=c++17 -O3 -mmacosx-version-min=14.0 \
    -framework Foundation -framework Metal "$src/test-fusion.cpp" "$work/fusion.o" -o "$work/test-fusion"
"$work/test-fusion"

pixi run --locked cmake -S "$work/openMVS" -B "$work/build" \
    -DVCG_ROOT="$work/vcg" -DCMAKE_INSTALL_PREFIX="$work/inst" \
    -DOpenMVS_ENABLE_TESTS=OFF -DOpenMVS_MAX_CUDA_COMPATIBILITY=ON \
    -DINSTALL_USE_SUBDIR=OFF -DOpenMVS_USE_CUDA=OFF -DCMAKE_CUDA_ARCHITECTURES=OFF \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$lib" -DPython3_ROOT_DIR="$lib" \
    -DPython_ROOT_DIR="$lib" -DCMAKE_INSTALL_RPATH="$lib/lib" \
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON -DOpenMVS_USE_SSE=OFF \
    -DODM_METAL_OBJECT="$work/weights.o;$work/solver.o;$work/fusion.o" -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON
pixi run --locked cmake --build "$work/build" --target DensifyPointCloud \
    --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
codesign --verify "$work/build/bin/DensifyPointCloud"
nm -gU "$work/build/bin/DensifyPointCloud" | grep -q ' _odm_solve_depth$'
nm -gU "$work/build/bin/DensifyPointCloud" | grep -q ' _odm_fuse_views$'
mkdir -p "$src/build"
install -m 755 "$work/build/bin/DensifyPointCloud" "$src/build/DensifyPointCloud"
echo "Optional depth and fusion binary ready under contrib/metal-depth/build"
