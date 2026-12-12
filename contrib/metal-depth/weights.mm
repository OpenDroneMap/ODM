// Experimental weighted NCC patch preparation for OpenMVS v2.4.0-odm.2.
// This file is linked only into the separate macOS prototype executable.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <cstdint>
#include <unistd.h>

namespace {
constexpr char program[] = R"metal(
#include <metal_stdlib>
using namespace metal;

// Same layout and evaluation order as WeightedPatchFix<25> and
// DepthEstimator::FillPixelPatch. The calling code checks the C++ layout.
struct Patch {
    float2 samples[25];
    float sumWeights;
    float normSq;
};
struct Params {
    uint width, first, stop, padding;
    float sigmaColor, sigmaSpatial;
};
kernel void prepare_patch(device const float *gray [[buffer(0)]],
                          device float *out [[buffer(1)]],
                          constant Params &p [[buffer(2)]],
                          uint2 pos [[thread_position_in_grid]]) {
    uint idx = (pos.y + 4) * p.width + pos.x + 4;
    if (idx >= p.stop) return;
    device Patch &patch = *(device Patch *)(out + p.padding + (idx - p.first) * 52);
    float center = gray[idx];
    float2 entries[25];
    float sum = 0.0f, weighted = 0.0f;
    int k = 0;
    for (int dy = -4; dy <= 4; dy += 2) {
        for (int dx = -4; dx <= 4; dx += 2) {
            float value = gray[int(idx) + dy * int(p.width) + dx];
            float delta = value - center;
            float spatial = float(dx * dx + dy * dy) * p.sigmaSpatial;
            float w = precise::exp(fma(delta * delta, p.sigmaColor, spatial));
            entries[k++] = float2(w, value);
            weighted = fma(value, w, weighted);
            sum += w;
        }
    }
    float mean = weighted / sum;
    float variance = 0.0f;
    for (int i = 0; i < 25; ++i) {
        float residual = entries[i].y - mean;
        float adjusted = entries[i].x * residual;
        variance = fma(adjusted, residual, variance);
        patch.samples[i] = float2(entries[i].x, adjusted);
    }
    patch.sumWeights = sum;
    patch.normSq = variance;
}
)metal";

struct Runtime {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> pipeline;
    Runtime() {
        device = MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        NSError *error = nil;
        MTLCompileOptions *options = [MTLCompileOptions new];
        options.fastMathEnabled = NO;
        id<MTLLibrary> library = [device newLibraryWithSource:[NSString stringWithUTF8String:program]
                                                     options:options error:&error];
        id<MTLFunction> kernel = [library newFunctionWithName:@"prepare_patch"];
        if (kernel) pipeline = [device newComputePipelineStateWithFunction:kernel error:&error];
        if (pipeline) queue = [device newCommandQueue];
        if (error && !pipeline) NSLog(@"ODM Metal depth: %@", error.localizedDescription);
    }
};
}

extern "C" bool odm_depth_weights(const float *gray, void *weights, uint32_t w,
                                  uint32_t h, size_t count) {
    // Use only complete pages owned by the destination array. OpenMVS
    // fills the last partial page and any zero-variance patches on demand.
    constexpr size_t stride = 52 * sizeof(float);
    if (!gray || !weights || w < 128 || h < 9 || uint64_t(w)*h > INT32_MAX ||
        count > UINT32_MAX / 52 || count != size_t(w)*h - (w + 1)*4) return false;
    const uintptr_t page = getpagesize();
    const uintptr_t addr = reinterpret_cast<uintptr_t>(weights);
    const uint32_t first = 4 * (w + 1);
    const uintptr_t start = (addr + first*stride) & ~(page - 1);
    const uintptr_t end = (addr + count*stride) & ~(page - 1);
    if (start < addr || start >= end || addr % 8 != 0) return false;
    const size_t length = end - start;
    @autoreleasepool {
        @try {
            static const Runtime rt;
            if (!rt.queue || length > rt.device.maxBufferLength) return false;
            id<MTLBuffer> input = [rt.device newBufferWithBytes:gray length:size_t(w)*h*sizeof(float)
                                                        options:MTLResourceStorageModeShared];
            id<MTLBuffer> output = [rt.device newBufferWithBytesNoCopy:reinterpret_cast<void *>(start)
                                   length:length options:MTLResourceStorageModeShared deallocator:nil];
            if (!input || !output) return false;
            id<MTLCommandBuffer> cmd = [rt.queue commandBuffer];
            id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
            if (!enc) return false;
            [enc setComputePipelineState:rt.pipeline];
            struct Params {
                uint32_t width, first, stop, padding;
                float sigmaColor, sigmaSpatial;
            } p = {w, first, uint32_t((end - addr) / stride),
                   uint32_t((addr + first * stride - start) / sizeof(float)),
                   -1.f/(2.f*(0.1f*0.1f)), -1.f/18.f};
            [enc setBuffer:input offset:0 atIndex:0];
            [enc setBuffer:output offset:0 atIndex:1];
            [enc setBytes:&p length:sizeof(p) atIndex:2];
            [enc dispatchThreads:MTLSizeMake(w-8, h-8, 1)
                threadsPerThreadgroup:MTLSizeMake(rt.pipeline.threadExecutionWidth, 4, 1)];
            [enc endEncoding];
            [cmd commit];
            [cmd waitUntilCompleted];
            return cmd.status == MTLCommandBufferStatusCompleted;
        } @catch (NSException *) {
            return false;
        }
    }
}
