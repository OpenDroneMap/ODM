// Included only in the pinned benchmark's SceneDensify.cpp.
#pragma once
#include "shared.h"
#include <vector>
#include <new>
#include <cmath>
#include <algorithm>

namespace {
using namespace MVS;

// Compare the initial scores on identical proposed planes, before either
// propagation or random refinement. Only used in separate diagnostics.
void AuditScores(void* opaque, const float* planes, const float* costs) {
    auto& e = *static_cast<DepthEstimator*>(opaque);
    size_t count=0, changed=0, cpuOnly=0, gpuOnly=0;
    double sum=0;
    float high=0;
    for (size_t i=0; i<e.coords.size(); i+=std::max<size_t>(1,e.coords.size()/4000)) {
        const ImageRef x=e.coords[i];
        const size_t k=size_t(x.y)*e.size.width+x.x;
        const float* v=planes+4*k;
        const bool cpuValid=e.PreparePixelPatch(x) && e.FillPixelPatch();
        if (!cpuValid || v[3]<=0) {
            cpuOnly+=cpuValid;
            gpuOnly+=(v[3]>0);
            continue;
        }
        const float cpu=e.ScorePixel(v[3], Normal(v[0],v[1],v[2]));
        const float error=std::abs(cpu-costs[k]);
        sum+=error;
        high=std::max(high,error);
        changed+=((costs[k]<OPTDENSE::fNCCThresholdKeep)!=(cpu<OPTDENSE::fNCCThresholdKeep));
        ++count;
    }
    std::fprintf(stderr,"Metal frozen scores count=%zu sum=%.9g max=%.8g crossings=%zu cpu_only=%zu gpu_only=%zu\n",
        count,sum,high,changed,cpuOnly,gpuOnly);
}

bool TryMetalSolver(DepthEstimator& e, unsigned passes, bool finalScale, bool relax, bool check) try {
    static_assert(sizeof(Normal)==12 && sizeof(Depth)==4);
    const auto& ref=e.image0.image;
    auto sameGrid=[&](const auto& map) {
        return map.cols==e.size.width && map.rows==e.size.height && map.isContinuous();
    };
    if (!sameGrid(ref) || !sameGrid(e.depthMap0) ||
        !sameGrid(e.normalMap0) || !sameGrid(e.confMap0) ||
        (!e.lowResDepthMap.empty() && !sameGrid(e.lowResDepthMap)) ||
        e.images.empty() || e.images.size()>16) return false;
    Job job{};
    auto& p=job.params;
    p.width=e.size.width; p.height=e.size.height; p.views=e.images.size();
    p.seed=0x842dc6a1u ^ (e.image0.GetID()*2654435761u);
    p.iteration=e.nIteration; p.randomIters=OPTDENSE::nRandomIters;
    p.hasPrior=!e.lowResDepthMap.empty();
    p.dMin=e.dMin; p.dMax=e.dMax; p.thRobust=e.thRobust; p.thKeep=OPTDENSE::fNCCThresholdKeep;
    p.minVariance=e.thMagnitudeSq; p.geometryWeight=OPTDENSE::fEstimationGeometricWeight;
    p.depthRatio=OPTDENSE::fRandomDepthRatio;
    p.angle1=e.angle1Range; p.angle2=e.angle2Range;
    p.smoothDepth=e.smoothSigmaDepth; p.smoothNormal=e.smoothSigmaNormal;
    p.smoothBonus=e.smoothBonusDepth;
    const auto& K=e.image0.camera.K;
    if (K(0,1)!=0 || K(1,0)!=0 || K(0,0)<=0 || K(1,1)<=0) return false;
    p.fx=K(0,0); p.fy=K(1,1); p.cx=K(0,2); p.cy=K(1,2);

    std::vector<HostView> targets(p.views);
    for (size_t i=0;i<targets.size();++i) {
        auto& v=targets[i].camera;
        const auto& img=e.images[i];
        if (!img.image.isContinuous()) return false;
        targets[i].pixels=img.image.ptr<float>();
        v.width=img.image.cols; v.height=img.image.rows;
        std::copy_n(img.Hl.val,9,v.hl);
        std::copy_n(img.Hm.val,3,v.hm);
        std::copy_n(img.Hr.val,9,v.hr);
        if (!img.depthMap.empty()) {
            if (!img.depthMap.isContinuous()) return false;
            v.hasDepth=1; v.depthWidth=img.depthMap.cols; v.depthHeight=img.depthMap.rows;
            targets[i].depths=img.depthMap.ptr<float>();
            std::copy_n(img.Tl.val,9,v.tl);
            std::copy_n(img.Tm.ptr(),3,v.tm);
            std::copy_n(img.Tr.val,9,v.tr);
            std::copy_n(img.Tn.ptr(),3,v.tn);
        }
    }
    std::vector<unsigned char> valid(size_t(p.width)*p.height);
    for (const auto& coord:e.coords)
        valid[size_t(coord.y)*p.width+coord.x]=1;
    job.views=targets.data();
    job.reference=ref.ptr<float>();
    job.prior=p.hasPrior ? e.lowResDepthMap.ptr<float>() : nullptr;
    job.mask=valid.data();
    job.depth=e.depthMap0.ptr<float>();
    job.normals=e.normalMap0.ptr<float>();
    job.confidence=e.confMap0.ptr<float>();
    job.passes=passes;
    job.finalize=finalScale;
    job.finalThreshold=p.thKeep*(relax ? 1.333f : 1.f);
    if (check) {
        job.audit=AuditScores;
        job.auditContext=&e;
    }
    return odm_solve_depth(&job);
} catch (const std::bad_alloc&) {
    return false;
}
} // namespace
