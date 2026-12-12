// Standalone weighted multi-view reconstruction fixture.
#include "fusion.h"
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <cstdio>

static void require(bool condition) {
    if (!condition) {
        std::fprintf(stderr,"Metal weighted fusion regression\n");
        std::exit(EXIT_FAILURE);
    }
}

int main() {
    FusionCamera cams[2]{};
    for (auto& c:cams) {
        c.invFx=.01f; c.invFy=.02f; c.cx=50; c.cy=40;
        c.rotation[0]=c.rotation[4]=c.rotation[8]=1.f;
    }
    cams[1].center[0]=.4f;
    // Same point in two cameras with a 0.4 m baseline and a four-pixel
    // disparity at ten metres. Second track has a depth discrepancy and
    // asymmetric weights to test all three components of the average.
    Observation obs[] = {
        {0,50,40,10,1,{0,0,-1},{10,20,30}},
        {1,46,40,10,1,{0,0,-1},{30,20,10}},
        {0,60,45,10,1,{0,0,-1},{0,30,10}},
        {1,55,45,12,3,{.6f,0,-.8f},{80,50,30}},
    };
    uint32_t offsets[]={0,2,4};
    FusedPoint result[2]{};
    auto run=[&]() { return odm_fuse_views(cams,2,obs,4,offsets,2,result); };
    require(run());
    const float length=std::sqrt(1.8f*1.8f+3.4f*3.4f);
    const FusedPoint expected[] = {
        {{0,0,10},{0,0,-1},{20,20,20}},
        {{1,1.15f,11.5f},{1.8f/length,0,-3.4f/length},{60,45,25}},
    };
    for (unsigned i=0;i<2;++i) for (unsigned j=0;j<3;++j) {
        require(std::abs(result[i].position[j]-expected[i].position[j])<1e-5f);
        require(std::abs(result[i].normal[j]-expected[i].normal[j])<1e-5f);
        require(std::abs(result[i].color[j]-expected[i].color[j])<1e-5f);
    }
    FusedPoint saved[2];
    std::memcpy(saved,result,sizeof(result));
    offsets[1]=4;
    require(!run());
    offsets[1]=2;
    obs[0].view=2;
    require(!run());
    obs[0].view=0;
    obs[0].depth=0;
    require(!run());
    obs[0].depth=10;
    obs[2].color[0]=NAN;
    require(!run());
    require(!std::memcmp(saved,result,sizeof(result)));
    std::puts("Metal fusion: calibrated tracks, reductions and failure atomicity passed");
}
