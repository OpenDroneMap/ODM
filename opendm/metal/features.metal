// Accelerate the VLFeat 31x31 raw SIFT descriptor used by OpenSfM.
// Adapted from VLFeat mathop.h, imopv.c and sift.c, Copyright (C) 2007-12
// Andrea Vedaldi and Brian Fulkerson. See VLFeat-COPYING for BSD terms.
#include <metal_stdlib>
using namespace metal;

struct Vote {
    float window, xWeight, yWeight;
    uint index;
};

// Keep the two Newton steps and approximation used by vl_fast_sqrt_f.
inline float fastLength(float x) {
    if (x < 1.e-8f) return 0.f;
    float y=as_type<float>(0x5f3759dfu-(as_type<uint>(x)>>1));
    for (uint i=0; i<2; ++i)
        y *= fma(-0.5f*x*y,y,1.5f);
    return x*y;
}

inline float quantizeAngle(float x, float y) {
    float a=fabs(y)+FLT_EPSILON;
    float r=x>=0.f ? (x-a)/(x+a) : (x+a)/(a-x);
    float phi=x>=0.f ? M_PI_4_F : 3.f*M_PI_4_F;
    phi=fma(fma(0.1821f*r,r,-.9675f),r,phi);
    // VLFeat adds 2*pi in double precision before rounding to float.
    // Use a compensated float sum with the residual of the 2*pi constant.
    float signedAngle=y<0.f ? -phi : phi;
    float wrapped=signedAngle+2.f*M_PI_F;
    wrapped+=(signedAngle-(wrapped-2.f*M_PI_F))-1.7484555e-7f;
    if (wrapped>2.f*M_PI_F) wrapped-=2.f*M_PI_F;
    return fma(wrapped,1.27323949f,wrapped*5.1365106e-8f); // 4/pi
}

// The partial sums are private to the current threadgroup. The kernel
// requires 128 lanes grouped by 32, checked by the dispatcher.
inline float normalize(float value, uint lane, threadgroup float* partial) {
    float sum=simd_sum(value*value);
    if (lane%32==0) partial[lane/32]=sum;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    float total=(partial[0]+partial[1])+(partial[2]+partial[3]);
    threadgroup_barrier(mem_flags::mem_threadgroup);
    return value/(fastLength(total)+FLT_EPSILON);
}

kernel void describe(device const float* patches [[buffer(0)]],
                     constant Vote* weights [[buffer(1)]],
                     device float* histograms [[buffer(2)]],
                     uint patch [[threadgroup_position_in_grid]],
                     uint lane [[thread_index_in_threadgroup]]) {
    threadgroup float2 gradients[31*31];
    threadgroup float partial[4];
    device const float* image=patches+patch*31*31;
    // A 6 px bin covers eleven samples per axis, with zero weight at
    // the two outermost samples. Only interior gradients are needed.
    for (uint i=lane; i<29*29; i+=128) {
        uint index=(i/29+1)*31 + (i%29+1);
        float x=(image[index+1]-image[index-1])*.5f;
        float y=(image[index+31]-image[index-31])*.5f;
        gradients[index]=float2(fastLength(fma(x,x,y*y)),quantizeAngle(x,y));
    }
    threadgroup_barrier(mem_flags::mem_threadgroup);

    // One lane per output bin preserves row-major accumulation order and
    // requires no floating-point atomics or intergroup synchronization.
    const uint cell=lane/8, bin=lane%8;
    float value=0.f;
    for (uint i=0; i<121; ++i) {
        Vote v=weights[cell*121+i];
        float2 g=gradients[v.index];
        uint lo=uint(g.y);
        float f=g.y-float(lo);
        float weight=v.window*g.x*v.xWeight*v.yWeight;
        float theta=bin==(lo%8) ? 1.f-f : (bin==((lo+1)%8) ? f : 0.f);
        value=fma(weight,theta,value);
    }
    value=min(normalize(value,lane,partial),.2f);
    histograms[patch*128+lane]=normalize(value,lane,partial);
}

// Pinned VLFeat scale-space smoothing is a vertical pass followed by a
// horizontal pass, both with replicated edges and ascending tap order.
kernel void gaussian(device const float* src [[buffer(0)]],
                     device float* dst [[buffer(1)]],
                     constant float* filter [[buffer(2)]],
                     constant uint4& p [[buffer(3)]],
                     uint2 xy [[thread_position_in_grid]]) {
    if (xy.x>=p.x || xy.y>=p.y) return;
    int radius=int(p.z);
    bool vertical=p.w!=0;
    int coord=int(vertical ? xy.y : xy.x);
    int last=int(vertical ? p.y : p.x)-1;
    uint stride=vertical ? p.x : 1u;
    uint start=vertical ? xy.x : xy.y*p.x;
    float value=0.f;
    for (int k=-radius; k<=radius; ++k) {
        uint j=uint(clamp(coord+k,0,last));
        value=fma(src[start+j*stride],filter[radius-k],value);
    }
    dst[xy.x+xy.y*p.x]=value;
}
