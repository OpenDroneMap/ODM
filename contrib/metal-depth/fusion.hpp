// Included only by the pinned OpenMVS build. The order-dependent matching
// and occlusion tests stay on the CPU. Defer the independent reductions
// until enough accepted observations are available to fill a batch.
#pragma once
#include "fusion.h"
#include <vector>
#include <new>
#include <cmath>
#include <cstring>
#include <cstdlib>

namespace {
using namespace MVS;

class MetalFusion {
    static constexpr size_t Batch=32768, Hits=Batch*5;
    const ImageArr& images;
    PointCloud& cloud;
    Point3 origin;
    std::vector<FusionCamera> cameras;
    std::vector<Observation> hits;
    std::vector<uint32_t> offsets;
    std::vector<FusedPoint> out;
    size_t handled=0;
    bool enabled=false;

    // Recompute a rejected batch from its saved observations. Do not expose
    // an incomplete point cloud, even on a mid-run GPU failure.
    void recover(size_t start) {
        for (size_t t=0;t+1<offsets.size();++t) {
            Point3 X(0,0,0);
            Pixel32F C=Pixel32F::BLACK;
            Normal N(0,0,0);
            REAL total=0;
            for (uint32_t k=offsets[t];k<offsets[t+1];++k) {
                const auto& h=hits[k];
                const auto& camera=images[h.view].camera;
                X+=camera.TransformPointI2W(Point3(h.x,h.y,h.depth))*REAL(h.weight);
                C+=Pixel32F(h.color[0],h.color[1],h.color[2])*h.weight;
                N+=Normal(h.normal[0],h.normal[1],h.normal[2])*h.weight;
                total+=h.weight;
            }
            cloud.points[start+t]=X*(REAL(1)/total);
            cloud.colors[start+t]=(C*float(REAL(1)/total)).cast<uint8_t>();
            cloud.normals[start+t]=normalized(N*float(REAL(1)/total));
        }
    }

    void flush() {
        const size_t count=offsets.size()-1;
        if (!count) return;
        const size_t start=cloud.points.size()-count;
        if (odm_fuse_views(cameras.data(),uint32_t(cameras.size()),hits.data(),
                          uint32_t(hits.size()),offsets.data(),uint32_t(count),out.data())) {
            for (size_t t=0;t<count;++t) {
                const auto& p=out[t];
                cloud.points[start+t]=origin+Point3(p.position[0],p.position[1],p.position[2]);
                cloud.normals[start+t]=Normal(p.normal[0],p.normal[1],p.normal[2]);
                cloud.colors[start+t]=Pixel32F(p.color[0],p.color[1],p.color[2]).cast<uint8_t>();
            }
            handled+=count;
        } else {
            std::fprintf(stderr,"Metal fusion fallback to CPU after %zu points\n",handled);
            recover(start);
            enabled=false;
        }
        hits.clear();
        offsets.resize(1);
    }
public:
    MetalFusion(const ImageArr& imgs, PointCloud& points, bool attributes)
        : images(imgs), cloud(points) {
        const char* opt=std::getenv("ODM_METAL_FUSION");
        const char* off=std::getenv("ODM_NO_GPU");
        if (!opt || std::strcmp(opt,"1")!=0 || (off && *off)) return;
        if (!attributes || imgs.empty() || imgs.size()>65536) {
            std::fprintf(stderr,"Metal fusion fallback to CPU: unsupported attributes or camera count\n");
            return;
        }
        try {
            cameras.resize(imgs.size());
            out.resize(Batch);
            offsets.reserve(Batch+1);
            offsets.push_back(0);
            hits.reserve(Hits+imgs.size());
        } catch (const std::bad_alloc&) {
            std::fprintf(stderr,"Metal fusion fallback to CPU: allocation failed\n");
            return;
        }
        bool first=true;
        for (size_t i=0;i<imgs.size();++i) {
            if (!imgs[i].IsValid()) continue;
            const auto& c=imgs[i].camera;
            if (first) { origin=c.C; first=false; }
            auto& dst=cameras[i];
            // Work close to the cameras to avoid cancellation with large
            // georeferenced coordinates in single-precision GPU arithmetic.
            if (!(c.K(0,0)>0 && c.K(1,1)>0 && norm(c.C-origin)<2048.)) {
                std::fprintf(stderr,"Metal fusion fallback to CPU: camera extent or calibration\n");
                return;
            }
            dst.invFx=float(1./c.K(0,0)); dst.invFy=float(1./c.K(1,1));
            dst.cx=float(c.K(0,2)); dst.cy=float(c.K(1,2));
            for (int j=0;j<3;++j) {
                dst.center[j]=float(c.C.ptr()[j]-origin.ptr()[j]);
                for (int k=0;k<3;++k) dst.rotation[3*j+k]=float(c.R(k,j));
            }
        }
        enabled=!first;
    }

    bool active() const { return enabled; }

    void add(IIndex id, const ImageRef& x, Depth depth, float weight, const Normal& normal) {
        const auto& c=images[id].image(x);
        hits.push_back({uint32_t(id),float(x.x),float(x.y),depth,weight,
                        {normal.x,normal.y,normal.z},{float(c.r),float(c.g),float(c.b)}});
    }
    void discard() { hits.resize(offsets.back()); }
    void accept() {
        cloud.colors.emplace_back();
        cloud.normals.emplace_back();
        offsets.push_back(uint32_t(hits.size()));
        if (offsets.size()>Batch || hits.size()>=Hits) flush();
    }
    void finish() {
        if (enabled) flush();
        if (handled)
            std::fprintf(stderr,"Metal fusion reduced %zu of %zu accepted points\n",handled,size_t(cloud.points.size()));
    }
};
} // namespace
