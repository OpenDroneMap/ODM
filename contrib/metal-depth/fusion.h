// Shared ABI for weighted view fusion. All arrays use scalar alignment.
#ifndef ODM_FUSION_H
#define ODM_FUSION_H
#ifdef __METAL_VERSION__
#include <metal_stdlib>
using namespace metal;
#define IDX32 uint
#else
#include <cstdint>
#define IDX32 uint32_t
#endif

struct FusionCamera {
    float invFx, invFy, cx, cy;
    float rotation[9]; // camera to world, row-major
    float center[3];   // relative to the same origin for all views
};

struct Observation {
    IDX32 view;
    float x, y, depth, weight;
    float normal[3], color[3];
};

struct FusedPoint {
    float position[3], normal[3], color[3];
};

#ifndef __METAL_VERSION__
// Offsets has count+1 entries. Writes a complete batch on success.
extern "C" bool odm_fuse_views(const FusionCamera* cameras, IDX32 numCameras,
                               const Observation* observations, IDX32 numObservations,
                               const IDX32* offsets, IDX32 count, FusedPoint* result);
#endif
#undef IDX32
#endif
