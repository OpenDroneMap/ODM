// Standalone regression test for the experimental Metal depth solver.
#include "shared.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {
constexpr int w=105, h=81, n=w*h; // odd dimensions exercise both parity tails
constexpr float z=10.f;
constexpr int shift=4;
using Image=std::vector<float>;

void check(bool ok, const char* what, int i=-1) {
    if (ok) return;
    std::fprintf(stderr, "Metal depth test failed: %s", what);
    if (i>=0) std::fprintf(stderr, " at (%d,%d)", i%w, i/w);
    std::fprintf(stderr, "\n");
    std::exit(EXIT_FAILURE);
}

bool identical(const Image& a, const Image& b) {
    return !std::memcmp(a.data(), b.data(), a.size()*sizeof(float));
}

void stereo(bool inclined) {
    // Parallel cameras on the X axis. The reference plane Z=z gives 4 px
    // disparity. Test a second plane Z=z+aX+bY with a wider baseline.
    const float a=inclined ? .35f : 0.f, b=inclined ? -.25f : 0.f;
    const float baseline=inclined ? 1.6f : .4f, length=std::sqrt(1.f+a*a+b*b);
    Image reference(n), target(n), depth(n), normals(3*n), confidence(n);
    std::vector<unsigned char> mask(n);

    Job job{};
    Params& p=job.params;
    p.width=w; p.height=h; p.views=1; p.seed=47; p.randomIters=6;
    p.dMin=6.f; p.dMax=14.f; p.thRobust=1.2f; p.thKeep=.9f;
    p.minVariance=.0001f; p.geometryWeight=.1f; p.depthRatio=.003f;
    p.angle1=.279253f; p.angle2=.174533f;
    p.smoothDepth=-1250.f; p.smoothNormal=-9.7f; p.smoothBonus=.07f;
    p.fx=p.fy=100.f; p.cx=w/2; p.cy=h/2;

    auto truth=[&](int x,int y,float cameraX=0.f) {
        return (z+a*cameraX)/(1.f-a*(x-p.cx)/p.fx-b*(y-p.cy)/p.fy);
    };
    // Intersect rays from each camera independently. Evaluate continuous
    // texture in world space, without using the solver's interpolation.
    auto texture=[&](int x,int y,float cameraX) {
        const float d=truth(x,y,cameraX);
        const float X=cameraX+d*(x-p.cx)/p.fx, Y=d*(y-p.cy)/p.fy;
        return .5f+.14f*std::sin(6.4f*X+2.6f*Y)+.12f*std::cos(3.9f*Y-3.8f*X)
                  +.1f*std::sin(3.4f*X-6.3f*Y)+.1f*std::cos(7.3f*X+7.5f*Y);
    };
    uint32_t rng=24;
    for (int i=0;i<n;++i) {
        mask[i]=i%53!=0;
        if (inclined) {
            reference[i]=texture(i%w,i/w,0.f);
            target[i]=texture(i%w,i/w,baseline);
        } else {
            rng=rng*1664525u+1013904223u;
            reference[i]=.3f+.4f*float(rng>>8)*0x1p-24f;
            if (i%w>=shift) target[i-shift]=reference[i];
        }
    }

    HostView view{};
    View& v=view.camera;
    v.width=w; v.height=h;
    v.hl[0]=p.fx; v.hl[4]=p.fy; v.hl[2]=p.cx; v.hl[5]=p.cy; v.hl[8]=1;
    v.hr[0]=1/p.fx; v.hr[4]=1/p.fy; v.hr[2]=-p.cx/p.fx; v.hr[5]=-p.cy/p.fy; v.hr[8]=1;
    v.hm[0]=-baseline*p.fx;
    view.pixels=target.data();
    job.reference=reference.data(); job.views=&view; job.mask=mask.data();
    job.depth=depth.data(); job.normals=normals.data(); job.confidence=confidence.data();
    job.passes=3; job.finalize=true; job.finalThreshold=p.thKeep;

    auto solve=[&]() {
        std::fill(depth.begin(),depth.end(),0.f);
        std::fill(normals.begin(),normals.end(),0.f);
        std::fill(confidence.begin(),confidence.end(),-1.f);
        // Only 4% of pixels have a seed. Success requires propagation.
        for (int y=0;y<h;y+=5) for (int x=0;x<w;x+=5) {
            const int i=y*w+x;
            depth[i]=truth(x,y);
            normals[3*i]=a/length;
            normals[3*i+1]=b/length;
            normals[3*i+2]=-1.f/length;
        }
        check(odm_solve_depth(&job),"GPU solve");
    };
    solve();
    int overlap=0, kept=0, accurate=0, oriented=0;
    for (int i=0;i<n;++i) {
        const int x=i%w, y=i/w;
        const float* normal=&normals[3*i];
        const bool eligible=mask[i] && x>=4 && x<w-4 && y>=4 && y<h-4;
        check(eligible || depth[i]==0.f,"masked pixel or patch border retained",i);
        // Project the entire patch and leave one pixel for interpolation.
        // Evaluate the tilted plane only at pixels that were never seeded.
        const float d=truth(x,y), u=x-p.fx*baseline/d;
        const float radius=4.f*(1.f+baseline*(std::abs(a)+std::abs(b))/z);
        const bool inside=eligible && u-radius>=1 && u+radius<=w-2 && y>=5 && y<h-5 &&
                          (!inclined || x%5 || y%5);
        overlap+=inside;
        if (depth[i]==0.f) {
            check(!normal[0] && !normal[1] && !normal[2] && !confidence[i],"stale invalid pixel",i);
            continue;
        }
        check(depth[i]>=p.dMin && depth[i]<=p.dMax,"depth out of bounds",i);
        check(confidence[i]>0.f && confidence[i]<=1.f,"confidence out of bounds",i);
        const float length2=normal[0]*normal[0]+normal[1]*normal[1]+normal[2]*normal[2];
        check(std::abs(length2-1.f)<1.e-4f,"non-unit normal",i);
        check(normal[0]*(x-p.cx)/p.fx+normal[1]*(y-p.cy)/p.fy+normal[2]<0.f,"back-facing normal",i);
        if (inside) {
            ++kept;
            // The tilted plane has fractional disparity and interpolation error.
            accurate+=std::abs(depth[i]-d)<(inclined ? .01f*d : .01f);
            oriented+=(a*normal[0]+b*normal[1]-normal[2])/length>.98480775f; // cos(10 deg)
        }
    }
    if (inclined) {
        std::printf("Metal tilted: %d unseeded, %d kept, %d within 1%% depth, %d within 10 deg\n",
                    overlap,kept,accurate,oriented);
        check(overlap>0 && accurate>=.90*overlap && oriented>=.90*overlap,"tilted accuracy");
        return;
    }
    std::printf("Metal stereo: %d overlapping, %d kept, %d within 1 cm of 10 m\n",overlap,kept,accurate);
    check(overlap>0 && accurate>=.95*overlap,"insufficient accurate coverage");

    const Image firstDepth=depth, firstNormals=normals, firstConfidence=confidence;
    auto unchanged=[&]() {
        return identical(depth,firstDepth) && identical(normals,firstNormals) &&
               identical(confidence,firstConfidence);
    };
    solve();
    check(unchanged(),"identical inputs produced different results");

    // Both a rejected request and a completed but empty GPU result must
    // leave the input/output arrays available for the CPU fallback.
    p.views=0;
    check(!odm_solve_depth(&job) && unchanged(),"invalid view count");
    p.views=1;
    std::fill(mask.begin(),mask.end(),0);
    check(!odm_solve_depth(&job) && unchanged(),"empty mask");
    std::puts("Metal stereo: border, mask, normals, repeatability and fallback passed");

    // Isolate the initial multiview cost before any refinement. For a
    // co-located camera, geometry must reproject back to the same pixel.
    Image same(n,z), occluded(n,z+2.f), inverse(n);
    std::fill(mask.begin(),mask.end(),1);
    for (int i=0;i<n;++i) {
        reference[i]=.5f+.003f*(i%w-p.cx);
        inverse[i]=1.f-reference[i];
    }
    HostView views[3]{};
    for (auto& t:views) {
        t=view;
        auto& c=t.camera;
        c.hm[0]=0;
        c.depthWidth=w; c.depthHeight=h; c.hasDepth=1;
        std::copy_n(c.hl,9,c.tl);
        c.tr[0]=c.tr[4]=c.tr[8]=1.f; // K_ref * inverse(K_target)
        t.depths=same.data();
        t.pixels=reference.data();
    }
    views[1].depths=occluded.data();
    views[2].pixels=inverse.data();
    job.views=views; p.views=3; p.iteration=3; job.passes=1;
    float cost=-1.f;
    job.auditContext=&cost;
    job.audit=[](void* out,const float*,const float* scores) {
        *static_cast<float*>(out)=scores[(h/2)*w+w/2];
    };
    auto centerCost=[&](bool prior) {
        std::fill(depth.begin(),depth.end(),z);
        std::fill(normals.begin(),normals.end(),0.f);
        for (int i=0;i<n;++i) normals[3*i+2]=-1.f;
        p.hasPrior=prior; job.prior=prior ? same.data() : nullptr;
        cost=-1.f;
        check(odm_solve_depth(&job),"geometric pass");
        return cost;
    };
    // Costs are 0, 4*0.1, and 2. Only the best two contribute. A matching
    // coarse prior should lower the cost on this low-contrast ramp.
    const float base=centerCost(false), guided=centerCost(true);
    std::printf("Metal multiview: %.6f expected 0.2, with prior %.6f\n",base,guided);
    check(std::abs(base-.2f)<.005f,"multiview or occlusion cost");
    check(guided>0.f && guided<.04f,"low-contrast prior");
}
} // namespace

int main() {
    stereo(false);
    stereo(true);
    return 0;
}
