// Optional Apple silicon backend for MVE view gradients and atlas edge fill.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include "metal_texture.h"

namespace {
constexpr char source[] =
#include "texture-source.inc"
;

constexpr unsigned tileSide = 4096;
constexpr unsigned maxLayers = 256;
// One workspace is reused by all OpenMP workers. Serialize just the Metal
// work and its copies so 8 readers cannot allocate 8 copies of a 48 MP job.
std::mutex workspace;

struct Runtime {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> luminance, sobel, seed, extend;
    id<MTLBuffer> colors, mask, temporary, front, back, counts, thresholds;

    Runtime() {
        device = MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        NSError* error = nil;
        auto options = [MTLCompileOptions new];
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
        if (@available(macOS 15.0,*)) options.mathMode = MTLMathModeSafe;
        else
#endif
            options.fastMathEnabled = NO;
        auto library = [device newLibraryWithSource:[NSString stringWithUTF8String:source]
                                           options:options error:&error];
        auto build = [&](NSString* name) -> id<MTLComputePipelineState> {
            auto fn = [library newFunctionWithName:name];
            if (!fn) return nil;
            return [device newComputePipelineStateWithFunction:fn error:&error];
        };
        luminance = build(@"luminance");
        sobel = build(@"sobel");
        seed = build(@"seed_edges");
        extend = build(@"extend_edges");
        if (luminance && sobel && seed && extend) queue = [device newCommandQueue];
        else NSLog(@"Metal texture compilation: %@", error.localizedDescription);
    }

    bool fit(id<MTLBuffer> __strong& buffer, size_t n) {
        if (buffer.length >= n) return true;
        if (n > device.maxBufferLength) return false;
        buffer = nil;
        buffer = [device newBufferWithLength:n options:MTLResourceStorageModeShared];
        return buffer != nil;
    }

    bool setupPadding(size_t n) {
        if (16*n > device.recommendedMaxWorkingSetSize/3 ||
            !fit(colors,3*n) || !fit(mask,n) || !fit(temporary,4*n) ||
            !fit(front,4*n) || !fit(back,4*n) || !fit(counts,(maxLayers+1)*4)) return false;
        if (thresholds) return true;
        if (!fit(thresholds,13*256*sizeof(float))) return false;
        auto table = static_cast<float*>(thresholds.contents);
        for (int i=0; i<256; ++i) table[i] = float(i)/255.f;
        // For each possible Gaussian weight sum, find the first float
        // whose original CPU normalization truncates to the requested byte.
        for (int w=1; w<=12; ++w) {
            table[256*w] = 0;
            for (int value=1; value<256; ++value) {
                float t = float(value*w)/255.f;
                while (t/w*255.f < value) t = std::nextafter(t,INFINITY);
                while (std::nextafter(t,0.f)/w*255.f >= value) t = std::nextafter(t,0.f);
                table[256*w+value] = t;
            }
        }
        return true;
    }
};

Runtime& runtime() {
    static Runtime r;
    return r;
}

void dispatch(id<MTLComputeCommandEncoder> enc, id<MTLComputePipelineState> pipeline,
              unsigned width, unsigned height = 1) {
    [enc setComputePipelineState:pipeline];
    const NSUInteger lanes = pipeline.threadExecutionWidth;
    const NSUInteger rows = std::min<NSUInteger>(height, std::min<NSUInteger>(4,
        pipeline.maxTotalThreadsPerThreadgroup/lanes));
    [enc dispatchThreads:MTLSizeMake(width,height,1) threadsPerThreadgroup:MTLSizeMake(lanes,rows,1)];
}

bool finish(id<MTLCommandBuffer> cmd, id<MTLComputeCommandEncoder> enc) {
    [enc endEncoding];
    [cmd commit];
    [cmd waitUntilCompleted];
    if (cmd.status == MTLCommandBufferStatusCompleted) return true;
    NSLog(@"Metal texture dispatch: %@",cmd.error.localizedDescription);
    return false;
}

bool gradient(Runtime& r, const unsigned char* rgb, unsigned char* output,
              unsigned width, unsigned height, unsigned char* grey) {
    const size_t n = size_t(width)*height;
    if (!r.queue || n > UINT32_MAX/3 || 5*n > r.device.recommendedMaxWorkingSetSize/3 ||
        !r.fit(r.colors,3*n) || !r.fit(r.mask,n) || !r.fit(r.temporary,n)) return false;
    std::memcpy(r.colors.contents,rgb,3*n);
    auto cmd = [r.queue commandBuffer];
    auto enc = [cmd computeCommandEncoder];
    if (!enc) return false;
    [enc setBuffer:r.colors offset:0 atIndex:0];
    [enc setBuffer:r.mask offset:0 atIndex:1];
    dispatch(enc,r.luminance,unsigned(n));
    [enc memoryBarrierWithScope:MTLBarrierScopeBuffers];
    const uint32_t size[] = { width,height };
    [enc setBuffer:r.mask offset:0 atIndex:0];
    [enc setBuffer:r.temporary offset:0 atIndex:1];
    [enc setBytes:size length:sizeof(size) atIndex:2];
    dispatch(enc,r.sobel,width,height);
    if (!finish(cmd,enc)) return false;
    std::memcpy(output,r.temporary.contents,n);
    if (grey) std::memcpy(grey,r.mask.contents,n);
    return true;
}

bool fillTile(Runtime& r, unsigned width, unsigned height, unsigned layers) {
    @autoreleasepool {
        auto cmd = [r.queue commandBuffer];
        auto enc = [cmd computeCommandEncoder];
        if (!enc) return false;
        const uint32_t size[] = { width,height };
        std::memset(r.counts.contents,0,(layers+1)*4);
        [enc setBuffer:r.mask offset:0 atIndex:0];
        [enc setBuffer:r.temporary offset:0 atIndex:1];
        [enc setBuffer:r.front offset:0 atIndex:2];
        [enc setBuffer:r.counts offset:0 atIndex:3];
        [enc setBytes:size length:sizeof(size) atIndex:4];
        dispatch(enc,r.seed,width,height);
        [enc setBuffer:r.colors offset:0 atIndex:0];
        [enc setBuffer:r.counts offset:0 atIndex:4];
        [enc setBuffer:r.thresholds offset:0 atIndex:5];
        const unsigned lanes = std::min(65536u,width*height);
        for (unsigned layer=1; layer<=layers; ++layer) {
            const uint32_t params[] = { width,height,layer,layers };
            [enc memoryBarrierWithScope:MTLBarrierScopeBuffers];
            [enc setBuffer:(layer%2 ? r.front : r.back) offset:0 atIndex:2];
            [enc setBuffer:(layer%2 ? r.back : r.front) offset:0 atIndex:3];
            [enc setBytes:params length:sizeof(params) atIndex:6];
            dispatch(enc,r.extend,lanes);
        }
        if (!finish(cmd,enc)) return false;
        return static_cast<const uint32_t*>(r.counts.contents)[0] == 0;
    }
}

bool pad(Runtime& r, unsigned char* rgb, const unsigned char* valid,
         unsigned width, unsigned height, unsigned layers) {
    // A pixel can only depend on seeds within 'layers' steps. Include
    // those halos in every tile and copy just the central rectangle back.
    const unsigned span = tileSide + 2*layers;
    if (!r.queue || !r.setupPadding(size_t(std::min(width,span))*std::min(height,span))) return false;
    auto pixels = static_cast<unsigned char*>(r.colors.contents);
    auto mask = static_cast<unsigned char*>(r.mask.contents);
    for (unsigned y=0; y<height; y+=tileSide) {
        const unsigned top = y>layers ? y-layers : 0;
        const unsigned bottom = std::min(height,y+tileSide);
        const unsigned h = std::min(height,bottom+layers)-top;
        for (unsigned x=0; x<width; x+=tileSide) {
            const unsigned left = x>layers ? x-layers : 0;
            const unsigned right = std::min(width,x+tileSide);
            const unsigned w = std::min(width,right+layers)-left;
            for (unsigned i=0; i<h; ++i) {
                const size_t p = size_t(i+top)*width+left;
                std::memcpy(pixels+3*i*w,rgb+3*p,3*w);
                std::memcpy(mask+i*w,valid+p,w);
            }
            if (!fillTile(r,w,h,layers)) return false;
            // Originally valid pixels are never queued. If a later tile
            // fails the CPU reruns the whole fill with the original mask.
            for (unsigned i=y; i<bottom; ++i)
                std::memcpy(rgb+3*(size_t(i)*width+x),pixels+3*((i-top)*w+x-left),3*(right-x));
        }
    }
    return true;
}
} // namespace

bool odm_texture_gradient(const unsigned char* rgb, unsigned char* magnitude,
                          int width, int height, unsigned char* grey_check) {
    if (!rgb || !magnitude || width<=0 || height<=0 || !odm_texture_enabled()) return false;
    std::lock_guard<std::mutex> lock(workspace);
    @autoreleasepool {
        @try {
            return gradient(runtime(),rgb,magnitude,width,height,grey_check);
        } @catch (NSException* e) {
            NSLog(@"Metal texture gradient: %@",e.reason);
            return false;
        }
    }
}

bool odm_texture_padding(unsigned char* rgb, const unsigned char* mask,
                         int width, int height, unsigned padding) {
    if (!rgb || !mask || width<=0 || height<=0 || padding>=maxLayers ||
        !odm_texture_enabled()) return false;
    std::lock_guard<std::mutex> lock(workspace);
    @autoreleasepool {
        @try {
            // The original loop is inclusive (n=0 through padding).
            return pad(runtime(),rgb,mask,width,height,padding+1);
        } @catch (NSException* e) {
            NSLog(@"Metal texture padding: %@",e.reason);
            return false;
        }
    }
}
