// Optional macOS backend for cv2.remap on packed, same-size, three-channel
// uint8 images. Callers own all four contiguous arrays until the call returns.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <mach/mach.h>
#include <mach/mach_vm.h>
#include <unistd.h>
#include <cstring>

namespace {
constexpr auto source = R"metal(
#include <metal_stdlib>
using namespace metal;

inline uint3 pixel(device const packed_uchar3 *src, int2 p, uint2 size) {
    if (any(uint2(p) >= size)) return uint3(0);
    return uint3(uchar3(src[uint(p.y) * size.x + uint(p.x)]));
}

kernel void remap_rgb(device const packed_uchar3 *src [[buffer(0)]],
                      device const float *mapx [[buffer(1)]],
                      device const float *mapy [[buffer(2)]],
                      device packed_uchar3 *dst [[buffer(3)]],
                      constant uint2 &size [[buffer(4)]],
                      uint2 pos [[thread_position_in_grid]]) {
    uint i = pos.y * size.x + pos.x;
    // Match OpenCV's 5-bit fractional coordinates and round-to-even cvRound.
    // ARM converts a NaN coordinate to 0. Clamp infinities well outside the frame.
    float2 xy = float2(mapx[i], mapy[i]);
    xy = select(xy, float2(0), isnan(xy));
    int2 fixed = int2(rint(clamp(xy, -32768.0f, 32767.0f) * 32.0f));
    int2 p = fixed >> 5;
    uint2 f = uint2(fixed & 31);
    uint3 a = pixel(src, p, size) * (32u - f.x)
            + pixel(src, p + int2(1, 0), size) * f.x;
    uint3 b = pixel(src, p + int2(0, 1), size) * (32u - f.x)
            + pixel(src, p + int2(1, 1), size) * f.x;
    dst[i] = packed_uchar3(uchar3((a * (32u - f.y) + b * f.y + 512u) >> 10));
}
)metal";

struct Context {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> pipeline;

    Context() {
        device = MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        MTLCompileOptions *options = [MTLCompileOptions new];
        options.fastMathEnabled = NO;
        NSError *error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:[NSString stringWithUTF8String:source]
                                                     options:options error:&error];
        id<MTLFunction> kernel = [library newFunctionWithName:@"remap_rgb"];
        if (kernel) pipeline = [device newComputePipelineStateWithFunction:kernel error:&error];
        if (pipeline) queue = [device newCommandQueue];
        if (error && !pipeline) NSLog(@"ODM Metal remap: %@", error.localizedDescription);
    }
};

// Metal accepts a single mapped region with a page-aligned address and length.
// The last page may contain padding. The grid only accesses the requested pixels.
bool mapped(void *ptr, size_t length) {
    mach_vm_address_t start = reinterpret_cast<mach_vm_address_t>(ptr);
    auto address = start;
    mach_vm_size_t size = 0;
    vm_region_basic_info_data_64_t info{};
    mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
    mach_port_t object = MACH_PORT_NULL;
    auto status = mach_vm_region(mach_task_self(), &address, &size, VM_REGION_BASIC_INFO_64,
                                 reinterpret_cast<vm_region_info_t>(&info), &count, &object);
    if (object != MACH_PORT_NULL) mach_port_deallocate(mach_task_self(), object);
    return status == KERN_SUCCESS && address <= start && address + size >= start + length
        && (info.protection & VM_PROT_READ) && (info.protection & VM_PROT_WRITE);
}

id<MTLBuffer> buffer(id<MTLDevice> device, const void *ptr, size_t length, bool output = false) {
    static const size_t page = getpagesize();
    size_t rounded = (length + page - 1) & ~(page - 1);
    if (rounded > device.maxBufferLength) return nil;
    void *bytes = const_cast<void *>(ptr);
    if (reinterpret_cast<uintptr_t>(ptr) % page == 0 && mapped(bytes, rounded)) {
        id<MTLBuffer> shared = [device newBufferWithBytesNoCopy:bytes length:rounded
                                   options:MTLResourceStorageModeShared deallocator:nil];
        if (shared) return shared;
    }
    if (output) return [device newBufferWithLength:length options:MTLResourceStorageModeShared];
    return [device newBufferWithBytes:ptr length:length options:MTLResourceStorageModeShared];
}
} // namespace

extern "C" int odm_metal_remap(const unsigned char *src, const float *mapx, const float *mapy,
                              unsigned char *dst, int width, int height) {
    if (!src || !mapx || !mapy || !dst || src == dst ||
        width < 1 || height < 1 || width >= 32767 || height >= 32767) return 1;
    @autoreleasepool {
        @try {
            // Initialization is thread-safe. Each call owns its command buffer and encoder.
            static const Context gpu;
            if (!gpu.queue) return 2;
            size_t n = size_t(width) * height;
            id<MTLBuffer> input = buffer(gpu.device, src, n * 3);
            id<MTLBuffer> x = buffer(gpu.device, mapx, n * sizeof(float));
            id<MTLBuffer> y = buffer(gpu.device, mapy, n * sizeof(float));
            id<MTLBuffer> output = buffer(gpu.device, dst, n * 3, true);
            if (!input || !x || !y || !output) return 3;
            id<MTLCommandBuffer> command = [gpu.queue commandBuffer];
            id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
            if (!encoder) return 4;
            [encoder setComputePipelineState:gpu.pipeline];
            [encoder setBuffer:input offset:0 atIndex:0];
            [encoder setBuffer:x offset:0 atIndex:1];
            [encoder setBuffer:y offset:0 atIndex:2];
            [encoder setBuffer:output offset:0 atIndex:3];
            uint32_t size[] = {uint32_t(width), uint32_t(height)};
            [encoder setBytes:size length:sizeof(size) atIndex:4];
            NSUInteger lanes = gpu.pipeline.threadExecutionWidth;
            [encoder dispatchThreads:MTLSizeMake(width, height, 1)
                threadsPerThreadgroup:MTLSizeMake(lanes, 8, 1)];
            [encoder endEncoding];
            [command commit];
            [command waitUntilCompleted];
            if (command.status != MTLCommandBufferStatusCompleted) return 4;
            if (output.contents != dst) std::memcpy(dst, output.contents, n * 3);
            return 0;
        } @catch (NSException *) {
            return 5;
        }
    }
}
