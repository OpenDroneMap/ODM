// Numerical and bounds checks for the optional OpenMVS Metal weight cache.
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

extern "C" bool odm_depth_weights(const float*, void*, uint32_t, uint32_t, size_t);

int main() {
    constexpr unsigned w=375, h=169, stride=52;
    const size_t n=w*h-4*(w+1);
    std::vector<float> image(w*h);
    constexpr float sentinel=-721.f;
    std::vector<float> result(n*stride+32,sentinel);
    float* patches=result.data()+16;
    std::mt19937 rng(4);
    std::uniform_real_distribution<float> gray(0.f,1.f);
    for (unsigned y=0; y<h; ++y)
        for (unsigned x=0; x<w; ++x)
            image[y*w+x]= x < 100 ? 0.96f : (x < 250 ? gray(rng) : 0.9f+gray(rng)*0.03f);

    assert(!odm_depth_weights(image.data(), patches, w,h,n-1));
    assert(!odm_depth_weights(nullptr, patches, w,h,n));
    assert(odm_depth_weights(image.data(), patches, w,h,n));
    for (int k=0; k<16; ++k)
        assert(result[k]==sentinel && patches[n*stride+k]==sentinel);
    size_t evaluated=0;
    float maxerr=0.f;
    for (size_t i=0; i<n; ++i) {
        const unsigned x=i%w,y=i/w;
        const float* p=patches+i*stride;
        if (x<4 || y<4 || x+4>=w || y+4>=h || p[51]==sentinel) {
            for (int j=0; j<stride; ++j) assert(p[j]==sentinel);
            continue;
        }
        ++evaluated;
        float ref[stride]={};
        unsigned k=0;
        for (int dy=-4;dy<=4;dy+=2) {
            for (int dx=-4;dx<=4;dx+=2) {
                const float v=image[(int(y)+dy)*w+int(x)+dx];
                const float d=v-image[i];
                const float weight=std::exp(d*d*(-1.f/(2.f*(.1f*.1f)))+(dx*dx+dy*dy)*(-1.f/18.f));
                ref[k++]=weight;
                ref[k++]=v;
                ref[50]+=weight;
                ref[51]+=v*weight;
            }
        }
        const float mean=ref[51]/ref[50];
        ref[51]=0.f;
        for (k=0; k<50; k+=2) {
            const float r=ref[k+1]-mean;
            ref[k+1]=r*ref[k];
            ref[51]+=ref[k+1]*r;
        }
        for (k=0; k<stride; ++k) {
            const float err=std::abs(p[k]-ref[k]);
            assert(std::isfinite(p[k]) && err<1e-5f);
            maxerr=std::max(maxerr,err);
        }
    }
    assert(evaluated>0.99*(w-8)*(h-8));
    std::printf("Checked %zu patches, maximum absolute error %g\n", evaluated, maxerr);
}
