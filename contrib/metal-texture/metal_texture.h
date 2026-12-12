#pragma once
#include <cstdlib>
#include <cstring>

inline bool odm_texture_enabled() {
    const char* mode = std::getenv("ODM_METAL_TEXTURE");
    const char* disabled = std::getenv("ODM_NO_GPU");
    return mode && std::strcmp(mode,"1")==0 && !(disabled && *disabled);
}

bool odm_texture_gradient(const unsigned char* rgb, unsigned char* magnitude,
                          int width, int height, unsigned char* grey_check = nullptr);

// Only invalid pixels may be filled, and the mask is never changed. If a
// later tile fails, the CPU must rerun padding on the entire atlas.
bool odm_texture_padding(unsigned char* rgb, const unsigned char* mask,
                         int width, int height, unsigned padding);
