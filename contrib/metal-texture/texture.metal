#include <metal_stdlib>
using namespace metal;

// Match the Apple arm64 build of MVE's desaturate_luminance<uint8_t>.
// Explicit fused operations matter for RGB values near half-integers.
kernel void luminance(device const uchar* rgb [[buffer(0)]],
                      device uchar* grey [[buffer(1)]],
                      uint i [[thread_position_in_grid]]) {
    float rg = fma(float(rgb[3*i]), 0.30f, float(rgb[3*i+1])*0.59f);
    grey[i] = uchar(fma(float(rgb[3*i+2]), 0.11f, rg) + 0.5f);
}

kernel void sobel(device const uchar* grey [[buffer(0)]],
                  device uchar* result [[buffer(1)]],
                  constant uint2& size [[buffer(2)]],
                  uint2 xy [[thread_position_in_grid]]) {
    const uint w = size.x;
    const uint i = xy.y*w+xy.x;
    if (xy.x == 0 || xy.y == 0 || xy.x+1 == w || xy.y+1 == size.y) {
        result[i] = 0;
        return;
    }
    int gx = int(grey[i-w+1]) - int(grey[i-w-1])
           + 2*(int(grey[i+1]) - int(grey[i-1]))
           + int(grey[i+w+1]) - int(grey[i+w-1]);
    int gy = int(grey[i+w-1]) - int(grey[i-w-1])
           + 2*(int(grey[i+w]) - int(grey[i-w]))
           + int(grey[i+w+1]) - int(grey[i-w+1]);
    uint n = min(uint(gx*gx+gy*gy), 255u*255u);
    // Correct either side of a perfect square even on approximate sqrt.
    uint g = uint(sqrt(float(n)));
    result[i] = uchar(g - uint(g*g>n) + uint((g+1)*(g+1)<=n));
}

// Each queued index is visited once. The distances are measured in
// eight-connected steps from the original valid texture patches.
constant uint unseen = 0xffffffffu;

kernel void seed_edges(device const uchar* mask [[buffer(0)]],
                       device atomic_uint* distance [[buffer(1)]],
                       device uint* queue [[buffer(2)]],
                       device atomic_uint* counts [[buffer(3)]],
                       constant uint2& size [[buffer(4)]],
                       uint2 xy [[thread_position_in_grid]]) {
    const uint p = xy.y*size.x + xy.x;
    uint d = 0;
    if (mask[p] != 255) {
        if (mask[p] != 0)
            atomic_store_explicit(counts, 1u, memory_order_relaxed);
        d = unseen;
        for (int y=-1; y<=1; ++y) {
            for (int x=-1; x<=1; ++x) {
                uint2 q = uint2(int2(xy) + int2(x,y));
                if (all(q<size) && mask[q.y*size.x+q.x] == 255)
                    d = 1;
            }
        }
        if (d==1) queue[atomic_fetch_add_explicit(counts+1,1u,memory_order_relaxed)] = p;
    }
    atomic_store_explicit(distance+p,d,memory_order_relaxed);
}

// Sum the same floats, in the same order, as TextureAtlas::apply_edge_padding.
// The omitted factor of 1/16 is an exact power of two. Host-generated
// thresholds preserve truncation at integer boundaries without relying on
// GPU division to round the same way as CPU division.
inline uchar quantize(float sum, uint weights, device const float* table) {
    uint q = min(255u, uint((sum*255.f)/float(weights) + 0.5f));
    return uchar(q - uint(sum < table[weights*256+q]));
}

kernel void extend_edges(device uchar* rgb [[buffer(0)]],
                         device atomic_uint* distance [[buffer(1)]],
                         device const uint* current [[buffer(2)]],
                         device uint* next [[buffer(3)]],
                         device atomic_uint* counts [[buffer(4)]],
                         device const float* table [[buffer(5)]],
                         constant uint4& params [[buffer(6)]],
                         uint i [[thread_position_in_grid]],
                         uint step [[threads_per_grid]]) {
    const uint2 size = params.xy;
    const uint layer = params.z;
    const uint count = atomic_load_explicit(counts+layer,memory_order_relaxed);
    for (; i<count; i+=step) {
        uint p = current[i];
        int2 xy = int2(p%size.x,p/size.x);
        float3 sum = 0.f;
        uint weights = 0;
        for (int y=-1; y<=1; ++y) {
            for (int x=-1; x<=1; ++x) {
                uint2 q = uint2(xy+int2(x,y));
                if (any(q>=size)) continue;
                uint j = q.y*size.x+q.x;
                uint d = atomic_load_explicit(distance+j,memory_order_relaxed);
                if (d < layer) {
                    uint w = (x==0 || y==0) ? 2u : 1u;
                    sum += float3(table[rgb[3*j]],table[rgb[3*j+1]],table[rgb[3*j+2]])*float(w);
                    weights += w;
                } else if (d == unseen && layer < params.w) {
                    // Only the successful claimant enqueues this pixel.
                    while (d==unseen) {
                        if (atomic_compare_exchange_weak_explicit(distance+j,&d,layer+1,
                                memory_order_relaxed,memory_order_relaxed)) {
                            uint slot = atomic_fetch_add_explicit(counts+layer+1,1u,memory_order_relaxed);
                            next[slot] = j;
                            break;
                        }
                    }
                }
            }
        }
        if (!weights || weights>12) {
            atomic_store_explicit(counts,1u,memory_order_relaxed);
            continue;
        }
        rgb[3*p]   = quantize(sum.x,weights,table);
        rgb[3*p+1] = quantize(sum.y,weights,table);
        rgb[3*p+2] = quantize(sum.z,weights,table);
    }
}
