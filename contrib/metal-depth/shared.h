#ifdef __METAL_VERSION__
#include <metal_stdlib>
using namespace metal;
#define U32 uint
#else
#include <cstdint>
#define U32 uint32_t
#endif

struct Params {
    U32 width, height, views, seed;
    U32 iteration, parity, randomIters, hasPrior;
    float dMin, dMax, thRobust, thKeep;
    float minVariance, geometryWeight, depthRatio, angle1;
    float angle2, smoothDepth, smoothNormal, smoothBonus;
    float fx, fy, cx, cy;
    U32 tryConsensus;
};
struct View {
    U32 width, height, offset, hasDepth;
    U32 depthWidth, depthHeight, depthOffset, unused;
    float hl[9], hm[3], hr[9], tl[9], tm[3], tr[9], tn[3];
};
#undef U32
#ifdef __METAL_VERSION__
struct Patch {
    float2 samples[25];
    float sumWeights;
    float normSq;
};
struct Neighbors {
    float4 planes[4];
    float3 points[4];
    uint count;
};
inline float3 ray(int2 xy, constant Params& p) {
    return float3((float(xy.x)-p.cx)/p.fx, (float(xy.y)-p.cy)/p.fy, 1.0f);
}
#endif

// Host-only bridge. Each view image and optional depth image is contiguous.
#ifndef __METAL_VERSION__
struct HostView {
    View camera;
    const float* pixels;
    const float* depths;
};
struct Job {
    Params params;
    const HostView* views;
    const float* reference;
    const float* prior;
    const unsigned char* mask;
    float* depth;
    float* normals;
    float* confidence;
    uint32_t passes;
    bool finalize;
    float finalThreshold;
    void (*audit)(void*, const float*, const float*);
    void* auditContext;
};
extern "C" bool odm_solve_depth(const Job*);
#endif
