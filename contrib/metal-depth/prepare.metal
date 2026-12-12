// Bilateral reference-patch terms. Recompute on chip for each pass,
// avoiding a 208-byte cache allocation per full-resolution pixel.
inline void prepare(device const float *ref, int2 xy, constant Params& p, thread Patch& patch) {
    int center = xy.y * int(p.width) + xy.x;
    float c = ref[center];
    float sum = 0, weighted = 0;
    uint k = 0;
    for (int j = -4; j <= 4; j += 2) {
        for (int i = -4; i <= 4; i += 2) {
            float v = ref[center + j * int(p.width) + i];
            float d = v - c;
            float w = precise::exp(fma(d * d, -1.f/(2.f*(0.1f*0.1f)), float(i*i+j*j)*(-1.f/18.f)));
            patch.samples[k++] = float2(w,v);
            sum += w;
            weighted = fma(w,v,weighted);
        }
    }
    float mean = weighted / sum;
    float variance = 0;
    for (uint i=0; i<25; ++i) {
        float d = patch.samples[i].y - mean;
        patch.samples[i].y = patch.samples[i].x * d;
        variance = fma(patch.samples[i].y,d,variance);
    }
    patch.sumWeights = sum;
    patch.normSq = variance;
}
