// Compare the same object file used by the Metal library against VLFeat.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>
extern "C" {
#include <vl/imopv.h>
}

bool odm_try_gaussian(float*,const float*,vl_size,vl_size,double);

int main() {
    uint32_t rng=29071;
    size_t samples=0;
    for (auto size:{std::pair<int,int>{289,413},{520,720},{513,513},{333,1001}}) {
        const int w=size.first, h=size.second;
        std::vector<float> image(w*h), expected(w*h), actual(w*h);
        for (float& v:image) {
            rng=1103515245u*rng+12345u;
            v=(rng>>24)/255.f;
        }
        for (double sigma:{0.5,0.996,1.52023498,2.,2.855,4.31,6.1,9.75}) {
            vl_imsmooth_f(expected.data(),w,image.data(),w,h,w,sigma,sigma);
            for (bool inPlace:{false,true}) {
                actual=image;
                auto source=inPlace ? actual.data() : image.data();
                if (!odm_try_gaussian(actual.data(),source,w,h,sigma) ||
                    std::memcmp(actual.data(),expected.data(),actual.size()*sizeof(float))) {
                    std::fprintf(stderr,"Gaussian mismatch or fallback at %dx%d sigma %g, inPlace=%d\n",
                                 w,h,sigma,int(inPlace));
                    return 1;
                }
                samples+=actual.size();
            }
        }
    }
    std::printf("Metal Gaussian pyramid matched %zu VLFeat samples\n",samples);
    return 0;
}
