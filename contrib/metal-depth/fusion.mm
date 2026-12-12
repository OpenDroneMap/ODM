#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include "fusion.h"

namespace {
static_assert(sizeof(FusionCamera)==64 && sizeof(Observation)==44 && sizeof(FusedPoint)==36);
constexpr char fusionSource[] =
#include "fusion-source.inc"
;

struct FusionRuntime {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> kernel;
    FusionRuntime() {
        device=MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        NSError *error=nil;
        auto options=[MTLCompileOptions new];
        #if __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
        if (@available(macOS 15.0, *)) options.mathMode=MTLMathModeSafe;
        else
        #endif
            options.fastMathEnabled=NO;
        auto library=[device newLibraryWithSource:[NSString stringWithUTF8String:fusionSource]
                                        options:options error:&error];
        auto function=[library newFunctionWithName:@"weightedFusion"];
        if (function) kernel=[device newComputePipelineStateWithFunction:function error:&error];
        if (kernel) queue=[device newCommandQueue];
        else NSLog(@"ODM Metal fusion shader: %@",error.localizedDescription);
    }
};

bool valid(const FusedPoint& p) {
    float length2=0;
    for (int k=0;k<3;++k) {
        if (!std::isfinite(p.position[k]) || !(p.color[k]>=-.001f && p.color[k]<=255.001f))
            return false;
        length2+=p.normal[k]*p.normal[k];
    }
    return std::abs(length2-1.f)<.001f;
}
} // namespace

extern "C" bool odm_fuse_views(const FusionCamera* cameras, uint32_t numCameras,
                               const Observation* observations, uint32_t n,
                               const uint32_t* offsets, uint32_t count, FusedPoint* result) {
    if (!cameras || !numCameras || !observations || !n || !offsets || !count ||
        count>n || count>65536 || n>1048576 || numCameras>65536 || !result ||
        offsets[0]!=0 || offsets[count]!=n) return false;
    for (uint32_t i=0;i<count;++i)
        if (offsets[i]>=offsets[i+1]) return false;
    for (uint32_t j=0;j<n;++j)
        if (observations[j].view>=numCameras || !(observations[j].weight>0) ||
            !(observations[j].depth>0)) return false;

    @autoreleasepool {
        @try {
            static const FusionRuntime rt;
            if (!rt.queue) return false;
            auto copy=[&](const void* bytes, size_t len) {
                return [rt.device newBufferWithBytes:bytes length:len options:MTLResourceStorageModeShared];
            };
            auto c=copy(cameras,numCameras*sizeof(*cameras));
            auto v=copy(observations,n*sizeof(*observations));
            auto indices=copy(offsets,(count+1)*sizeof(*offsets));
            auto out=[rt.device newBufferWithLength:count*sizeof(*result) options:MTLResourceStorageModeShared];
            if (!c || !v || !indices || !out) return false;
            auto cmd=[rt.queue commandBuffer];
            auto encoder=[cmd computeCommandEncoder];
            if (!encoder) return false;
            [encoder setComputePipelineState:rt.kernel];
            [encoder setBuffer:c offset:0 atIndex:0];
            [encoder setBuffer:v offset:0 atIndex:1];
            [encoder setBuffer:indices offset:0 atIndex:2];
            [encoder setBuffer:out offset:0 atIndex:3];
            [encoder dispatchThreads:MTLSizeMake(count,1,1)
                threadsPerThreadgroup:MTLSizeMake(std::min<NSUInteger>(128,rt.kernel.maxTotalThreadsPerThreadgroup),1,1)];
            [encoder endEncoding];
            [cmd commit];
            [cmd waitUntilCompleted];
            if (cmd.status!=MTLCommandBufferStatusCompleted) return false;
            const auto* points=static_cast<const FusedPoint*>(out.contents);
            for (uint32_t i=0;i<count;++i)
                if (!valid(points[i])) return false;
            std::memcpy(result,points,count*sizeof(*result));
            return true;
        } @catch (NSException* e) {
            NSLog(@"ODM Metal fusion: %@",e.reason);
            return false;
        }
    }
}
