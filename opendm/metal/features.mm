// Optional Root DSP-SIFT accelerator for the pinned OpenSfM detector.
// The VLFeat calls and descriptor convention follow OpenSfM dspsift.cc.
// The SIFT spatial weights follow VLFeat sift.c, Copyright (C) 2007-12
// Andrea Vedaldi and Brian Fulkerson. See VLFeat-COPYING for BSD terms.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>
extern "C" {
#include <vl/covdet.h>
#include <vl/imopv.h>
#include <vl/sift.h>
}

namespace {
constexpr char shader[] =
#include "features-source.inc"
;
constexpr int stride=31, pixels=stride*stride, bins=128, scales=10, batch=256;
struct Vote {
    float window, xWeight, yWeight;
    uint32_t index;
};
static_assert(sizeof(Vote)==16);

// The centered 31x31 patch, magnification of three and sigma of two in
// OpenSfM fix all spatial weights. Generate the VLFeat exp table once.
void fillWeights(Vote* entries) {
    double table[257];
    for (int i=0;i<=256;++i) table[i]=std::exp(-i*(25./256.));
    for (int cell=0;cell<16;++cell) {
        int cx=6*(1+cell%4), cy=6*(1+cell/4);
        for (int y=cy-5;y<=cy+5;++y) {
            for (int x=cx-5;x<=cx+5;++x) {
                float nx=(x-15)/6.f, ny=(y-15)/6.f;
                double t=(nx*nx+ny*ny)*(256./(8.*25.));
                int i=int(t);
                float window=float(table[i]+(t-i)*(table[i+1]-table[i]));
                *entries++={window,1.f-std::abs(nx-(cx-15)/6.f),
                            1.f-std::abs(ny-(cy-15)/6.f),uint32_t(y*stride+x)};
            }
        }
    }
}

struct Runtime {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> pipeline;
    id<MTLComputePipelineState> gaussian;
    id<MTLBuffer> weights;

    Runtime() {
        device=MTLCreateSystemDefaultDevice();
        if (!device.hasUnifiedMemory) return;
        auto options=[MTLCompileOptions new];
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
        if (@available(macOS 15.0, *)) options.mathMode=MTLMathModeSafe;
        else
#endif
            options.fastMathEnabled=NO;
        NSError* error=nil;
        auto library=[device newLibraryWithSource:[NSString stringWithUTF8String:shader]
                                          options:options error:&error];
        auto function=[library newFunctionWithName:@"describe"];
        if (function)
            pipeline=[device newComputePipelineStateWithFunction:function error:&error];
        if (!pipeline) {
            NSLog(@"ODM Metal descriptor compilation failed: %@",error.localizedDescription);
            return;
        }
        if (pipeline.threadExecutionWidth!=32 || pipeline.maxTotalThreadsPerThreadgroup<bins)
            return;
        auto blur=[library newFunctionWithName:@"gaussian"];
        if (blur) gaussian=[device newComputePipelineStateWithFunction:blur error:&error];
        weights=[device newBufferWithLength:16*121*sizeof(Vote) options:MTLResourceStorageModeShared];
        if (!weights) return;
        fillWeights(static_cast<Vote*>(weights.contents));
        queue=[device newCommandQueue];
    }

    id<MTLCommandBuffer> dispatch(id<MTLBuffer> patches, id<MTLBuffer> histograms, int count) const {
        @autoreleasepool {
            auto command=[queue commandBuffer];
            auto encoder=[command computeCommandEncoder];
            if (!encoder) return nil;
            [encoder setComputePipelineState:pipeline];
            [encoder setBuffer:patches offset:0 atIndex:0];
            [encoder setBuffer:weights offset:0 atIndex:1];
            [encoder setBuffer:histograms offset:0 atIndex:2];
            [encoder dispatchThreadgroups:MTLSizeMake(count*scales,1,1)
                    threadsPerThreadgroup:MTLSizeMake(bins,1,1)];
            [encoder endEncoding];
            [command commit];
            return command;
        }
    }
};

const Runtime& runtime() {
    static const Runtime gpu;
    return gpu;
}

thread_local int gpuScales=0;

// Only the private VLFeat scalespace.c is compiled with a smoothing hook.
// VLFeat still chooses each level, its dimensions, and its smoothing sigma.
bool smooth(float* dst,const float* src,vl_size width,vl_size height,double sigma) {
    if (!dst || !src || width<=0 || height<=0 || width>64000000 || height>64000000 ||
        size_t(width)*height>64000000) return false;
    const auto& gpu=runtime();
    const size_t bytes=size_t(width)*height*sizeof(float);
    if (!gpu.gaussian || !gpu.queue || !gpu.gaussian.threadExecutionWidth ||
        bytes>gpu.device.maxBufferLength || bytes>gpu.device.recommendedMaxWorkingSetSize/32 ||
        !(sigma>0. && sigma<=10.)) return false;

    // Match the VLFeat float filter, including float rounding at each
    // mass update. See VLFeat-COPYING for the BSD terms of imopv.c.
    const int radius=int(std::ceil(3.*sigma));
    float filter[61], mass=1.f;
    filter[radius]=1.f;
    for (int k=1;k<=radius;++k) {
        const double x=k/sigma, g=std::exp(-.5*x*x);
        mass+=g+g;
        filter[radius-k]=filter[radius+k]=float(g);
    }
    for (int i=0;i<=2*radius;++i) filter[i]/=mass;

    auto image=[gpu.device newBufferWithBytes:src length:bytes options:MTLResourceStorageModeShared];
    auto scratch=[gpu.device newBufferWithLength:bytes options:MTLResourceStorageModePrivate];
    auto cmd=[gpu.queue commandBuffer];
    if (!image || !scratch || !cmd) return false;
    const NSUInteger lanes=gpu.gaussian.threadExecutionWidth;
    const NSUInteger rows=std::min<NSUInteger>(8,gpu.gaussian.maxTotalThreadsPerThreadgroup/lanes);
    if (!rows) return false;
    for (int pass=0;pass<2;++pass) {
        auto encoder=[cmd computeCommandEncoder];
        if (!encoder) return false;
        const uint32_t shape[]={uint32_t(width),uint32_t(height),uint32_t(radius),uint32_t(!pass)};
        [encoder setComputePipelineState:gpu.gaussian];
        [encoder setBuffer:pass?scratch:image offset:0 atIndex:0];
        [encoder setBuffer:pass?image:scratch offset:0 atIndex:1];
        [encoder setBytes:filter length:(2*radius+1)*sizeof(float) atIndex:2];
        [encoder setBytes:shape length:sizeof(shape) atIndex:3];
        [encoder dispatchThreads:MTLSizeMake(width,height,1)
             threadsPerThreadgroup:MTLSizeMake(lanes,rows,1)];
        [encoder endEncoding];
    }
    [cmd commit];
    [cmd waitUntilCompleted];
    if (cmd.status!=MTLCommandBufferStatusCompleted) return false;
    std::memcpy(dst,image.contents,bytes);
    return true;
}

using Matrix=Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;

// Near half-integer quantization even tiny CPU/GPU differences can move
// a descriptor byte. Recheck only these rows with the VLFeat reference.
bool encode(const float* hist, const float* patch, uint8_t* out, int& rechecked) {
    Eigen::Map<const Matrix> data(hist,scales,bins);
    Matrix pooled=data.colwise().mean();
    for (int attempt=0;attempt<2;++attempt) {
        const float total=pooled.row(0).lpNorm<1>();
        if (!(total>0.f) || !std::isfinite(total) || (pooled.array()<0.f).any()) return false;
        pooled*=1.f/total;
        pooled=pooled.array().sqrt();
        bool ambiguous=false;
        for (int j=0;j<bins;++j) {
            float x=512.f*pooled(0,j);
            float code=std::round(x);
            ambiguous |= std::abs(x-code)>.4999f;
            out[j]=uint8_t(std::min(code,255.f));
        }
        if (attempt || !ambiguous) break;

        // vl_sift_new initializes a shared exponential table. Initialize
        // once, then only use raw descriptors, which take a const filter.
        static const std::unique_ptr<VlSiftFilt,decltype(&vl_sift_delete)> reference(
            vl_sift_new(16,16,1,3,0),vl_sift_delete);
        if (!reference) return false;
        float gradient[2*pixels];
        Matrix corrected(scales,bins);
        for (int s=0;s<scales;++s) {
            vl_imgradient_polar_f(gradient,gradient+1,2,2*stride,
                                  patch+s*pixels,stride,stride,stride);
            vl_sift_calc_raw_descriptor(reference.get(),gradient,corrected.row(s).data(),
                                        stride,stride,15,15,2.,0.);
        }
        pooled=corrected.colwise().mean();
        ++rechecked;
    }
    return true;
}

struct Slot {
    id<MTLBuffer> patches;
    id<MTLBuffer> histograms;
    id<MTLCommandBuffer> pending;
    int begin, count;

    bool finish(uint8_t* output,int& rechecked) {
        if (!pending) return true;
        [pending waitUntilCompleted];
        if (pending.status!=MTLCommandBufferStatusCompleted) return false;
        pending=nil;
        auto hist=static_cast<const float*>(histograms.contents);
        auto patch=static_cast<const float*>(patches.contents);
        for (int i=0;i<count;++i) {
            if (!encode(hist+i*scales*bins,patch+i*scales*pixels,
                        output+(begin+i)*bins,rechecked)) return false;
        }
        return true;
    }
};

int extract(const Runtime& gpu, const uint8_t* image, int width, int height,
            int target, float peak, float edge, float* points, uint8_t* descriptors, int& rechecked) {
    if (!gpu.queue || !image || !points || !descriptors || width<32 || height<32 ||
        size_t(width)*height>64000000 || target<1 || target>100000 ||
        !std::isfinite(peak) || !std::isfinite(edge) || peak<=0 || edge<=0) return -1;

    // Match the OpenSfM DSPSIFT configuration, including its adaptive
    // threshold and selection among ties after orientation estimation.
    std::unique_ptr<VlCovDet,decltype(&vl_covdet_delete)> detector(
        vl_covdet_new(VL_COVDET_METHOD_DOG),vl_covdet_delete);
    auto d=detector.get();
    if (!d) return -1;
    vl_covdet_set_first_octave(d,0);
    vl_covdet_set_octave_resolution(d,3);
    vl_covdet_set_edge_threshold(d,edge);
    {
        std::vector<float> normalized(size_t(width)*height);
        for (size_t i=0;i<normalized.size();++i) normalized[i]=image[i]/255.f;
        if (vl_covdet_put_image(d,normalized.data(),width,height)) return -1;
    }
    vl_size detected=0;
    for (;;) {
        vl_size previous=detected;
        vl_covdet_set_peak_threshold(d,peak);
        vl_covdet_detect(d,target);
        detected=vl_covdet_get_num_features(d);
        if (detected>=target || peak<=.0001 || detected<=previous) break;
        peak=peak*2.f/3.f;
    }
    if (detected<=0) return int(detected);
    vl_covdet_extract_orientations(d);
    auto features=vl_covdet_get_features(d);
    if (!features || vl_covdet_get_num_features(d)<detected) return -1;
    std::sort(features,features+detected,[](const auto& a, const auto& b) {
        return a.o!=b.o ? a.o>b.o : a.s>b.s;
    });
    int count=int(std::min(vl_size(target),detected));
    int capacity=std::min(count,batch);
    // Prepare the next batch on the CPU while the previous one is in
    // flight. A slot is never reused before its command completes.
    Slot slots[2]{};
    const float start=1./6., step=(3.-1./6.)/scales;
    for (int base=0;base<count;base+=batch) {
        Slot& slot=slots[(base/batch)%2];
        if (!slot.finish(descriptors,rechecked)) return -1;
        if (!slot.patches) {
            slot.patches=[gpu.device newBufferWithLength:capacity*scales*pixels*sizeof(float)
                                                 options:MTLResourceStorageModeShared];
            slot.histograms=[gpu.device newBufferWithLength:capacity*scales*bins*sizeof(float)
                                                    options:MTLResourceStorageModeShared];
            if (!slot.patches || !slot.histograms) return -1;
        }
        int n=std::min(batch,count-base);
        float* patch=static_cast<float*>(slot.patches.contents);
        for (int i=0;i<n;++i) {
            auto frame=features[base+i].frame;
            auto point=points+(base+i)*4;
            point[0]=frame.x;
            point[1]=frame.y;
            point[2]=std::sqrt(std::abs(frame.a11*frame.a22-frame.a12*frame.a21));
            point[3]=std::atan2(frame.a21,frame.a11)*180.f/M_PI;
            for (int s=0;s<scales;++s) {
                auto scaled=frame;
                double factor=start+s*step;
                scaled.a11*=factor; scaled.a12*=factor;
                scaled.a21*=factor; scaled.a22*=factor;
                if (vl_covdet_extract_patch_for_frame(d,patch,15,7.5,1.,scaled)) return -1;
                patch+=pixels;
            }
        }
        slot.begin=base; slot.count=n;
        slot.pending=gpu.dispatch(slot.patches,slot.histograms,n);
        if (!slot.pending) return -1;
    }
    for (Slot& slot:slots)
        if (!slot.finish(descriptors,rechecked)) return -1;
    return count;
}
} // namespace

// Also exercised directly by the native pre-installation test. Neither
// the test hook nor any VLFeat symbols are exported from the dylib.
bool odm_try_gaussian(float* dst,const float* src,vl_size width,vl_size height,double sigma) {
    @autoreleasepool {
        @try {
            return smooth(dst,src,width,height,sigma);
        } @catch (NSException* error) {
            NSLog(@"ODM Metal pyramid: %@",error.reason);
            return false;
        }
    }
}

// The build redirects only the private scalespace.o smoothing calls.
// Small levels keep the original implementation to avoid dispatch overhead.
extern "C" void odm_imsmooth_f(float* dst,vl_size pitch,const float* src,vl_size width,vl_size height,
                              vl_size strideIn,double sx,double sy) {
    if (pitch==width && strideIn==width && sx==sy && width*height>=65536 &&
        odm_try_gaussian(dst,src,width,height,sx)) {
        ++gpuScales;
        return;
    }
    vl_imsmooth_f(dst,pitch,src,width,height,strideIn,sx,sy);
}

// Output arrays are private to this call. A failure discards the entire
// image on the Python side and retries it with installed OpenSfM.
extern "C" __attribute__((visibility("default")))
int odm_dspsift_v2(const uint8_t* image,int width,int height,int target,float peak,float edge,
                   float* points,uint8_t* descriptors,int* rechecked,int* levels) {
    if (!rechecked || !levels) return -1;
    *levels=gpuScales=0;
    *rechecked=0;
    @autoreleasepool {
        @try {
            try {
                int count=extract(runtime(),image,width,height,target,peak,edge,points,descriptors,*rechecked);
                *levels=gpuScales;
                return count;
            } catch (const std::bad_alloc&) {
                return -1;
            }
        } @catch (NSException* error) {
            NSLog(@"ODM Metal descriptor dispatch failed: %@",error.reason);
            return -1;
        }
    }
}
