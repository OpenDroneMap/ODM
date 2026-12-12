// Standalone Apple silicon depth solver. Fall back on failure and
// never expose partially written GPU buffers to the OpenMVS stage.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>
#include "shared.h"

namespace {
constexpr char source[] =
#include "solver-source.inc"
;
static_assert(sizeof(Params)==100 && sizeof(View)==212);

struct Runtime {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> init, refine, finish;

    Runtime() {
        device=MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        NSError *error=nil;
        auto options=[MTLCompileOptions new];
        #if __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
        if (@available(macOS 15.0, *)) options.mathMode=MTLMathModeSafe;
        else
        #endif
            options.fastMathEnabled=NO;
        auto library=[device newLibraryWithSource:[NSString stringWithUTF8String:source]
                                        options:options error:&error];
        auto build = [&](NSString* name) -> id<MTLComputePipelineState> {
            auto function=[library newFunctionWithName:name];
            if (!function) return nil;
            return [device newComputePipelineStateWithFunction:function error:&error];
        };
        init=build(@"initialize");
        refine=build(@"refine");
        finish=build(@"finalize");
        if (init && refine && finish) queue=[device newCommandQueue];
        else NSLog(@"ODM Metal depth shader compilation: %@",error.localizedDescription);
    }
};

bool compute(const Job& job, const Runtime& rt) {
    Params p=job.params;
    p.tryConsensus=0;
    const size_t n=size_t(p.width)*p.height;
    if (!rt.queue || !p.views || p.views>16 || p.width<9 || p.height<9 ||
        n>INT32_MAX || n>rt.device.maxBufferLength/16 || !job.passes || job.passes>UINT32_MAX-6u ||
        !job.views || !job.reference || !job.depth || !job.normals ||
        !job.confidence || (p.hasPrior && !job.prior) || !job.mask) return false;

    std::vector<View> views(p.views);
    size_t total=0;
    for (unsigned i=0;i<p.views;++i) {
        const HostView& src=job.views[i];
        View& v=views[i];
        v=src.camera;
        if (!src.pixels || v.width<3 || v.height<3 ||
            size_t(v.width)*v.height>INT32_MAX) return false;
        v.offset=uint32_t(total);
        total+=size_t(v.width)*v.height;
        if (total>INT32_MAX) return false;
        v.depthOffset=uint32_t(total);
        if (v.hasDepth) {
            if (!src.depths || v.depthWidth<3 || v.depthHeight<3 ||
                size_t(v.depthWidth)*v.depthHeight>INT32_MAX) return false;
            total+=size_t(v.depthWidth)*v.depthHeight;
            if (total>INT32_MAX) return false;
        }
    }
    // Limit working allocations as well as the size of any single MTLBuffer.
    if (total>rt.device.maxBufferLength/4 ||
        4*total + 29*n > rt.device.recommendedMaxWorkingSetSize/2) return false;
    auto reserve=[&](size_t bytes) {
        return [rt.device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
    };
    auto pixels=reserve(4*total), ref=reserve(n*4), seeds=reserve(n*16),
         scores=reserve(n*4), prior=reserve(job.prior ? n*4 : 4), mask=reserve(n);
    if (!pixels || !ref || !seeds || !scores || !prior || !mask) return false;
    float* all=(float*)pixels.contents;
    for (unsigned i=0;i<p.views;++i) {
        const View& v=views[i];
        std::memcpy(all+v.offset,job.views[i].pixels,size_t(v.width)*v.height*4);
        if (v.hasDepth)
            std::memcpy(all+v.depthOffset,job.views[i].depths,size_t(v.depthWidth)*v.depthHeight*4);
    }
    std::memcpy(ref.contents,job.reference,n*4);
    std::memcpy(mask.contents,job.mask,n);
    if (job.prior) std::memcpy(prior.contents,job.prior,n*4);
    else *(float*)prior.contents=0;
    float *planes=(float*)seeds.contents, *cost=(float*)scores.contents;
    for (size_t i=0;i<n;++i) {
        std::memcpy(planes+i*4,job.normals+3*i,3*sizeof(float));
        planes[i*4+3]=job.depth[i];
    }

    auto dispatch=[&](id<MTLComputePipelineState> state, unsigned width) {
        @autoreleasepool {
            auto cmd=[rt.queue commandBuffer];
            auto enc=[cmd computeCommandEncoder];
            if (!enc) return false;
            [enc setComputePipelineState:state];
            [enc setBytes:&p length:sizeof(p) atIndex:0];
            [enc setBytes:views.data() length:views.size()*sizeof(View) atIndex:1];
            [enc setBuffer:pixels offset:0 atIndex:2];
            [enc setBuffer:ref offset:0 atIndex:3];
            [enc setBuffer:prior offset:0 atIndex:4];
            [enc setBuffer:seeds offset:0 atIndex:5];
            [enc setBuffer:scores offset:0 atIndex:6];
            [enc setBuffer:mask offset:0 atIndex:7];
            const NSUInteger lanes=state.threadExecutionWidth;
            const NSUInteger rows=std::min<NSUInteger>(4,state.maxTotalThreadsPerThreadgroup/lanes);
            [enc dispatchThreads:MTLSizeMake(width,p.height,1)
                threadsPerThreadgroup:MTLSizeMake(lanes,rows,1)];
            [enc endEncoding];
            [cmd commit];
            [cmd waitUntilCompleted];
            if (cmd.status==MTLCommandBufferStatusCompleted) return true;
            NSLog(@"ODM Metal depth dispatch: %@", cmd.error.localizedDescription);
            return false;
        }
    };
    if (!dispatch(rt.init,p.width)) return false;
    if (job.audit) job.audit(job.auditContext,planes,cost);
    // An adjacent checkerboard sweep transports a candidate at most two
    // pixels. Spread successful proposals without extra random restarts.
    // Geometric jobs get just one search iteration, so allow more travel.
    const unsigned propagateOnly = job.params.iteration ? 6 : 3;
    for (unsigned pass=0; pass<job.passes+propagateOnly; ++pass, ++p.iteration) {
        if (pass==job.passes) p.randomIters=0;
        // Use a four-plane candidate only once nearby estimates have settled,
        // in the last three deterministic sweeps of a geometric solve.
        p.tryConsensus=job.params.iteration>0 && pass>=job.passes+propagateOnly-3;
        // Completion of each command makes the previous parity visible.
        for (p.parity=0;p.parity<2;++p.parity)
            if (!dispatch(rt.refine,(p.width+1)/2)) return false;
    }
    if (job.finalize) {
        p.thKeep=job.finalThreshold;
        if (!dispatch(rt.finish,p.width)) return false;
    }
    size_t good=0;
    for (size_t i=0;i<n;++i) {
        const float* v=planes+4*i;
        if (!std::isfinite(v[3]) || !std::isfinite(cost[i]) || cost[i]<0 ||
            cost[i]>(job.finalize?1.f:2.f) || v[3]<0) return false;
        if (v[3]==0) continue;
        const float len=v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
        if (!job.mask[i] || v[3]<p.dMin || v[3]>p.dMax || !(std::abs(len-1.f)<0.01f))
            return false;
        ++good;
    }
    if (!good) return false;
    for (size_t i=0;i<n;++i) {
        job.depth[i]=planes[4*i+3];
        std::memcpy(job.normals+i*3,planes+4*i,3*sizeof(float));
    }
    std::memcpy(job.confidence,cost,n*sizeof(float));
    return true;
}
} // namespace

extern "C" bool odm_solve_depth(const Job* job) {
    @autoreleasepool {
        @try {
            static const Runtime gpu;
            return job && compute(*job,gpu);
        } @catch (NSException* error) {
            NSLog(@"ODM Metal depth: %@",error.reason);
            return false;
        }
    }
}
