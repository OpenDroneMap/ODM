// In-place red/black PatchMatch. The host serializes the two parity passes.
// Every neighbor offset has odd Manhattan distance, including the long jumps.
#define SEARCH_INPUTS \
    constant Params& p [[buffer(0)]], constant View* views [[buffer(1)]], \
    device const float* pixels [[buffer(2)]], device const float* ref [[buffer(3)]], \
    device const float* priorDepth [[buffer(4)]], device float4* planes [[buffer(5)]], \
    device float* scores [[buffer(6)]], device const uchar* mask [[buffer(7)]], \
    uint2 pos [[thread_position_in_grid]]

// PCG RXS-M-XS. State is private to the pixel, independent of dispatch order.
inline float random01(thread uint& state) {
    state = state * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return float(((word >> 22u) ^ word) >> 8u) * 0x1p-24f;
}

inline float3 directionNormal(float2 a) {
    return float3(cos(a.x)*sin(a.y), sin(a.x)*sin(a.y), cos(a.y));
}

inline float3 randomNormal(float3 r, thread uint& rng) {
    float azimuth = random01(rng) * M_PI_F;
    float polar = (1.f + random01(rng)) * M_PI_2_F;
    float3 n = directionNormal(float2(azimuth, polar));
    if (dot(n, r) > 0.f)
        n = -n;
    return dot(n, r) < -1.e-6f ? n : float3(0.f, 0.f, -1.f);
}

inline float4 randomPlane(float3 r, constant Params& p, thread uint& rng) {
    float z = mix(sqrt(p.dMin), sqrt(p.dMax), random01(rng));
    return float4(randomNormal(r, rng), clamp(z*z, p.dMin, p.dMax));
}

kernel void initialize(SEARCH_INPUTS) {
    if (pos.x >= p.width || pos.y >= p.height)
        return;
    uint i = pos.y * p.width + pos.x;
    int2 xy = int2(pos);
    if (mask[i] && pos.x >= 4 && pos.y >= 4 &&
        pos.x + 4 < p.width && pos.y + 4 < p.height) {
        Patch patch;
        prepare(ref, xy, p, patch);
        float prior = p.hasPrior ? priorDepth[i] : 0.f;
        if (patch.normSq >= p.minVariance || prior > 0.f) {
            // Give rejected pixels a fresh proposal on every geometric pass.
            uint rng = i ^ p.seed ^ (p.iteration * 0x85ebca6bu) ^ (p.width * 0xc2b2ae35u);
            float3 r = ray(xy, p);
            float4 plane = planes[i];
            if (!(plane.w >= p.dMin && plane.w < p.dMax))
                plane = randomPlane(r, p, rng);
            else if (!(dot(plane.xyz, r) < -1.e-6f))
                plane.xyz = randomNormal(r, rng);
            else
                plane.xyz = normalize(plane.xyz);
            Neighbors neighbors;
            neighbors.count = 0;
            planes[i] = plane;
            scores[i] = score(xy, plane, prior, patch, neighbors, p, views, pixels);
            return;
        }
    }
    planes[i] = float4(0.f);
    scores[i] = 2.f;
}

// Sparse initial estimates travel slowly in a parallel checkerboard. On
// the first iteration also try the best reliable distant plane on each axis.
inline int2 longNeighbor(int2 xy, int2 axis, constant Params& p, device const float* scores) {
    float best = p.thKeep;
    int2 source = xy;
    for (int d = 3; d <= 23; d += 2) {
        for (int sign = -1; sign <= 1; sign += 2) {
            int2 q = xy + axis * (sign*d);
            if (uint(q.x) >= p.width || uint(q.y) >= p.height)
                continue;
            float cost = scores[uint(q.y) * p.width + uint(q.x)];
            if (cost < best) {
                best = cost;
                source = q;
            }
        }
    }
    return source;
}

// Match DepthEstimator::InterpolatePixel in the pinned OpenMVS build.
// Interpolate in the changing axis only, then correct the full normal.
inline float4 propagate(float4 plane, float3 sourceRay, float3 r, bool vertical, constant Params& p) {
    uint axis = vertical ? 1u : 0u;
    float denom = plane.z + r[axis]*plane[axis];
    if (abs(denom) >= .0001f) {
        float z = plane.w * (plane.z + sourceRay[axis]*plane[axis]) / denom;
        if (z >= p.dMin && z < p.dMax)
            plane.w = z;
    }
    float facing = dot(r, plane.xyz);
    if (facing >= -1.e-6f)
        plane.xyz = normalize(plane.xyz - r*((facing + .001f)/dot(r,r)));
    return plane;
}

kernel void refine(SEARCH_INPUTS) {
    pos.x = 2u * pos.x + ((pos.y ^ p.parity) & 1u);
    if (pos.x >= p.width || pos.y >= p.height)
        return;
    uint i = pos.y * p.width + pos.x;
    float4 best = planes[i];
    if (best.w <= 0.f)
        return; // initialization already cleared masked, border and flat pixels
    float cost = scores[i];
    int2 xy = int2(pos);
    float3 r = ray(xy, p);
    float prior = p.hasPrior ? priorDepth[i] : 0.f;
    Patch patch;
    prepare(ref, xy, p, patch);

    const int2 steps[] = {int2(-1,0), int2(0,-1), int2(1,0), int2(0,1)};
    Neighbors neighbors;
    neighbors.count = 0;
    for (uint j = 0; j < 4; ++j) {
        int2 q = xy + steps[j];
        float4 plane = planes[uint(q.y) * p.width + uint(q.x)];
        if (plane.w > 0.f) {
            uint k = neighbors.count++;
            neighbors.planes[k] = plane;
            neighbors.points[k] = ray(q, p) * plane.w;
        }
    }

    // Predict the same center from nearby planes. All four
    // directions must agree in angle and depth. This is an extra
    // hypothesis scored against the images, never an output smoothing pass.
    float4 consensus(0.f);
    uint count = 0;
    if (p.tryConsensus && neighbors.count == 4u) {
        // Cap the relative depth band at 0.8% even on coarse grids.
        const float limit = clamp(5.f / p.fx, .0015f, .008f) * best.w;
        for (uint k = 0; k < neighbors.count; ++k) {
            float3 n = neighbors.planes[k].xyz;
            float denom = dot(n, r);
            if (denom > -.01f || dot(best.xyz, n) < .9f)
                continue;
            float z = dot(n, neighbors.points[k]) / denom;
            if (abs(z - best.w) > limit || z < p.dMin || z >= p.dMax)
                continue;
            consensus += float4(n, z);
            ++count;
        }
    }

    // One score call site keeps the bilateral multi-view shader compact.
    // Propagate, restart weak estimates globally, then perturb locally.
    uint rng = (i ^ p.seed) + (p.iteration + 1u) * 0x9e3779b9u;
    uint sources = p.iteration == 0u ? 6u : 4u;
    float restart = 1.1f * p.thKeep;
    float scale = 0.f, depthRange = 0.f;
    float2 angles = float2(0.f);
    uint globalCount = 0, localCount = 0;
    for (uint j = 0; ; ++j) {
        float4 candidate;
        float2 trialAngles = float2(0.f);
        if (j < sources) {
            int2 q;
            if (j < 4u)
                q = xy + steps[j];
            else {
                q = longNeighbor(xy, steps[j-4u], p, scores);
                if (all(q == xy))
                    continue;
            }
            uint k = uint(q.y) * p.width + uint(q.x);
            if (scores[k] >= p.thKeep || planes[k].w <= 0.f)
                continue;
            candidate = propagate(planes[k], ray(q, p), r, q.x == xy.x, p);
        } else if (j == sources && count == 4u) {
            candidate = float4(normalize(consensus.xyz), consensus.w / float(count));
        } else if (cost >= restart) {
            if (globalCount++ >= p.randomIters)
                break;
            neighbors.count = 0;
            candidate = randomPlane(r, p, rng);
        } else {
            if (localCount++ >= p.randomIters)
                break;
            if (localCount == 1u) {
                scale = cost <= .66f*p.thKeep ? .25f : (cost <= .9f*p.thKeep ? .5f : 1.f);
                depthRange = best.w * p.depthRatio;
                angles = float2(atan2(best.y, best.x), acos(clamp(best.z, -1.f, 1.f)));
            }
            float z = best.w + (2.f*random01(rng)-1.f) * depthRange * scale;
            if (z < p.dMin || z >= p.dMax)
                continue;
            trialAngles.x = angles.x + (2.f*random01(rng)-1.f) * p.angle1 * scale;
            trialAngles.y = angles.y + (2.f*random01(rng)-1.f) * p.angle2 * scale;
            candidate = float4(directionNormal(trialAngles), z);
            if (dot(candidate.xyz, r) >= -1.e-6f)
                continue;
        }
        float value = score(xy, candidate, prior, patch, neighbors, p, views, pixels);
        if (value < cost) {
            cost = value;
            best = candidate;
            if (localCount != 0u) {
                angles = trialAngles;
                scale *= .5f;
            }
        }
    }
    planes[i] = best;
    scores[i] = cost;
}

// Only the last pyramid level converts matching cost to confidence.
// The host applies the geometry-pass adjustment to thKeep before dispatch.
kernel void finalize(SEARCH_INPUTS) {
    if (pos.x >= p.width || pos.y >= p.height)
        return;
    uint i = pos.y * p.width + pos.x;
    float cost = scores[i];
    if (planes[i].w > 0.f && cost < p.thKeep) {
        scores[i] = saturate(1.f - cost);
    } else {
        planes[i] = float4(0.f);
        scores[i] = 0.f;
    }
}

#undef SEARCH_INPUTS
