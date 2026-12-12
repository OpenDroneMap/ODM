// Associations, ownership and occlusion decisions stay in OpenMVS.
// Each thread reconstructs one accepted track from its source pixels.
inline float3 readVector(device const float* a) {
    return float3(a[0],a[1],a[2]);
}
inline void writeVector(device float* out, float3 v) {
    out[0]=v.x; out[1]=v.y; out[2]=v.z;
}

kernel void weightedFusion(device const FusionCamera* cams [[buffer(0)]],
                           device const Observation* views [[buffer(1)]],
                           device const uint* offsets [[buffer(2)]],
                           device FusedPoint* output [[buffer(3)]],
                           uint i [[thread_position_in_grid]]) {
    float total=0.f;
    float3 xyz(0.f), rgb(0.f), normal(0.f);
    for (uint j=offsets[i]; j<offsets[i+1]; ++j) {
        device const Observation& v=views[j];
        device const FusionCamera& c=cams[v.view];
        float3 camera=float3((v.x-c.cx)*c.invFx,(v.y-c.cy)*c.invFy,1.f)*v.depth;
        float3 point=readVector(c.center)+float3(
            dot(readVector(c.rotation),camera),
            dot(readVector(c.rotation+3),camera),
            dot(readVector(c.rotation+6),camera));
        xyz+=point*v.weight;
        normal+=readVector(v.normal)*v.weight;
        rgb+=readVector(v.color)*v.weight;
        total+=v.weight;
    }
    writeVector(output[i].position,xyz/total);
    writeVector(output[i].color,rgb/total);
    writeVector(output[i].normal,normalize(normal));
}
