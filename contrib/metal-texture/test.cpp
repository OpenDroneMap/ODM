// Native regression tests for the exact MVE build linked to texrecon.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
#include <mve/image_tools.h>
#include <mve/image_io.h>
#include <tex/texture_atlas.h>
#include <tex/metal_texture.h>

namespace {
using Bytes = std::vector<unsigned char>;
using Clock = std::chrono::steady_clock;

void require(bool ok, const char* label) {
    if (!ok) {
        std::fprintf(stderr,"Texture test failed: %s\n",label);
        std::exit(1);
    }
}

void same(const unsigned char* a, const unsigned char* b, size_t n, const char* label) {
    for (size_t i=0; i<n; ++i) {
        if (a[i]!=b[i]) {
            std::fprintf(stderr,"%s at byte %zu: CPU %u, Metal %u\n",label,i,a[i],b[i]);
            std::exit(1);
        }
    }
}

void gradient(mve::ByteImage::ConstPtr source) {
    const int w = source->width(), h = source->height();
    const size_t n = size_t(w)*h;
    require(source->channels()==3,"expected RGB");
    Bytes out(n), grey(n);
    const auto start = Clock::now();
    auto luminance = mve::image::desaturate<uint8_t>(source,mve::image::DESATURATE_LUMINANCE);
    auto reference = mve::image::sobel_edge<uint8_t>(luminance);
    const auto mid = Clock::now();
    require(odm_texture_gradient(source->get_data_pointer(),out.data(),w,h,grey.data()),"Sobel dispatch");
    const auto end = Clock::now();
    same(luminance->get_data_pointer(),grey.data(),n,"luminance");
    same(reference->get_data_pointer(),out.data(),n,"Sobel");
    std::printf("Metal texture check: %dx%d gradients match, CPU %.3fs, GPU %.3fs\n",w,h,
        std::chrono::duration<double>(mid-start).count(),std::chrono::duration<double>(end-mid).count());
}

// Full scalar sweep instead of either implementation's queue or set.
void referenceFill(Bytes& rgb, Bytes mask, int w, int h, int padding) {
    for (int layer=0; layer<=padding; ++layer) {
        Bytes next = mask;
        for (int y=0; y<h; ++y) {
            for (int x=0; x<w; ++x) {
                int p = y*w+x;
                if (mask[p]) continue;
                float norm = 0.f, sum[3]{};
                for (int j=-1; j<=1; ++j) {
                    for (int i=-1; i<=1; ++i) {
                        if (x+i<0 || x+i>=w || y+j<0 || y+j>=h) continue;
                        int q = p+j*w+i;
                        if (!mask[q]) continue;
                        float weight = (i==0 || j==0) ? .125f : .0625f;
                        norm += weight;
                        for (int c=0; c<3; ++c) sum[c] += rgb[3*q+c]/255.f*weight;
                    }
                }
                if (!norm) continue;
                next[p] = 255;
                for (int c=0; c<3; ++c) rgb[3*p+c] = uint8_t(sum[c]/norm*255.f);
            }
        }
        if (mask==next) break;
        mask.swap(next);
    }
}

void padding(int w, int h, int radius, unsigned density) {
    std::mt19937 rng(47);
    Bytes mask(w*h), pixels(3*w*h);
    for (auto& q:pixels) q = uint8_t(rng());
    for (auto& q:mask) q = rng()%100 < density ? 255 : 0;
    if (radius>=100) {
        mask[w*(h/2)+w/2] = 255;
        mask[0] = mask[w-1] = 255;
    }
    Bytes cpu = pixels;
    referenceFill(cpu,mask,w,h,radius);
    require(odm_texture_padding(pixels.data(),mask.data(),w,h,radius),"edge dispatch");
    same(cpu.data(),pixels.data(),pixels.size(),"scalar padding");
}

// Exercise the real TextureAtlas CPU and GPU paths on identical patches.
void atlas(int size) {
    const int side = size - 2*(size>>7);
    auto img = mve::FloatImage::create(side,side,3);
    auto patch = TexturePatch::create(1,{}, {}, img);
    auto mask = std::const_pointer_cast<mve::ByteImage>(patch->get_validity_mask());
    std::mt19937 rng(17);
    for (int i=0; i<side*side; ++i) {
        for (int c=0; c<3; ++c) img->at(i,c) = float(rng()&255)/255.f;
        const int x=i%side, y=i/side;
        mask->at(i) = ((x%243)<170 && (y%163)<116) ? 255 : 0;
    }
    auto run = [&](bool enable) {
        setenv("ODM_METAL_TEXTURE",enable ? "1" : "0",1);
        auto atlas = TextureAtlas::create(size,mve::IMAGE_TYPE_UINT8,false);
        require(atlas->insert(patch),"atlas insertion");
        auto start = Clock::now();
        atlas->finalize();
        std::printf("TextureAtlas::finalize %dx%d %s %.4fs\n",size,size,enable?"Metal":"CPU",
            std::chrono::duration<double>(Clock::now()-start).count());
        return std::dynamic_pointer_cast<mve::ByteImage>(atlas->get_image());
    };
    auto cpu=run(false);
    auto gpu=run(true);
    same(cpu->get_data_pointer(),gpu->get_data_pointer(),size_t(size)*size*3,"TextureAtlas");
}
}

int main(int argc, char** argv) {
    const char* disabled=std::getenv("ODM_NO_GPU");
    require(!disabled || !*disabled,"ODM_NO_GPU is set");
    unsigned char pixel[3]{}, out=23, mask=0;
    setenv("ODM_METAL_TEXTURE","1",1);
    setenv("ODM_NO_GPU","1",1);
    require(!odm_texture_gradient(pixel,&out,1,1) && out==23,"GPU override");
    require(!odm_texture_padding(pixel,&mask,1,1,0),"disabled padding");
    unsetenv("ODM_NO_GPU");
    require(!odm_texture_padding(pixel,&mask,1,1,256),"unsupported padding");
    require(!odm_texture_gradient(nullptr,&out,1,1),"null pixels");
    gradient(mve::ByteImage::create(1,1,3));
    if (argc==2 && !std::strcmp(argv[1],"--atlas")) {
        atlas(4096);
        return 0;
    }
    if (argc==2) {
        gradient(mve::image::load_file(argv[1]));
        return 0;
    }

    // Permute all 2^24 inputs. Verify both intermediate luminance and
    // the Sobel result computed by this compiler's actual MVE headers.
    auto rgb = mve::ByteImage::create(4096,4096,3);
    for (uint32_t i=0; i<1u<<24; ++i) {
        const uint32_t hash = (i*2654435761u) & 0xffffffu;
        for (int c=0; c<3; ++c) rgb->at(i,c) = uint8_t(hash>>(8*c));
    }
    gradient(rgb);
    rgb.reset();
    padding(19,11,0,36);
    padding(159,197,4,0);
    padding(255,99,4,100);
    padding(271,265,5,41);
    padding(507,17,192,0);
    padding(4201,31,32,1);
    padding(25,4141,32,1);
    mask=128;
    require(!odm_texture_padding(pixel,&mask,1,1,0),"non-binary mask");
    atlas(1024);
    std::puts("Metal texture checks passed");
    return 0;
}
