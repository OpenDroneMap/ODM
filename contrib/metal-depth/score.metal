
// OpenMVS DepthEstimator::ScorePixelImage and ScorePixel (weighted NCC,
// plane smoothness and min-mean aggregation). All matrices are row-major.
inline float3 pmScoreVec(constant float* a) {
    return float3(a[0], a[1], a[2]);
}

inline float3 pmScoreMul(constant float* a, float3 v) {
    return float3(dot(pmScoreVec(a), v), dot(pmScoreVec(a + 3), v),
                  dot(pmScoreVec(a + 6), v));
}

inline bool pmScoreInside(float2 uv, uint width, uint height) {
    // Inclusive one-pixel border. The positive tests also reject NaNs.
    return all(uv >= 1.0f) && all(uv <= float2(width, height) - 2.0f);
}

inline float4 pmScoreQuad(device const float* data, uint width, float2 uv) {
    const uint i = uint(uv.y) * width + uint(uv.x);
    return float4(data[i], data[i+1], data[i+width], data[i+width+1]);
}

inline float pmScoreBilinear(float4 q, float2 uv) {
    const float2 t = uv - floor(uv);
    const float a = fma(q.x, 1.0f-t.x, q.y*t.x);
    const float b = fma(q.z, 1.0f-t.x, q.w*t.x);
    return fma(a, 1.0f-t.y, b*t.y);
}

inline float pmScoreGeometry(int2 xy, float3 point, constant View& view,
                             device const float* pixels) {
    const float3 target = pmScoreMul(view.tl, point) + pmScoreVec(view.tm);
    if (!(target.z > 0.0f)) return 4.0f;
    const float2 uv = target.xy / target.z;
    if (!pmScoreInside(uv, view.depthWidth, view.depthHeight)) return 4.0f;
    const float4 q = pmScoreQuad(pixels + view.depthOffset, view.depthWidth, uv);
    const bool4 ok = abs(target.z - q) / target.z < 0.03f;
    if (!any(ok)) return 4.0f;
    // TImage::sample(functor) replaces rejected corners in this order:
    // horizontal, vertical, diagonal. It does not renormalize the weights.
    const float4 d = float4(
        ok.x ? q.x : (ok.y ? q.y : (ok.z ? q.z : q.w)),
        ok.y ? q.y : (ok.x ? q.x : (ok.w ? q.w : q.z)),
        ok.z ? q.z : (ok.w ? q.w : (ok.x ? q.x : q.y)),
        ok.w ? q.w : (ok.z ? q.z : (ok.y ? q.y : q.x)));
    const float depth = pmScoreBilinear(d, uv);
    const float3 back = pmScoreMul(view.tr, float3(uv*depth, depth)) + pmScoreVec(view.tn);
    if (back.z == 0.0f) return 4.0f;
    const float dist = length(float2(xy) - back.xy / back.z);
    return isfinite(dist) ? min(4.0f, sqrt(dist*(dist+2.0f))) : 4.0f;
}

inline float pmScoreView(int2 xy, float3 refRay, float4 plane, float invPlane,
                         float4 smooth, float2 priorMix, thread const Patch& patch,
                         constant Params& p, constant View& v, device const float* pixels) {
    // Evaluate (Hl + Hm n^T / (n^T ray * d)) Hr in a local frame.
    // At the center Hr*[x,y,1] = ray, so the normal cancels. This avoids
    // subtracting nearly equal large terms for grazing plane hypotheses.
    const float3 hm = pmScoreVec(v.hm);
    const float3 colX(v.hr[0], v.hr[3], v.hr[6]);
    const float3 colY(v.hr[1], v.hr[4], v.hr[7]);
    const float3 dx = 2.0f * (pmScoreMul(v.hl, colX) + hm * (dot(plane.xyz, colX)*invPlane));
    const float3 dy = 2.0f * (pmScoreMul(v.hl, colY) + hm * (dot(plane.xyz, colY)*invPlane));
    float3 center = pmScoreMul(v.hl, refRay) + hm / plane.w;
    if (v.hr[1] != 0.0f || v.hr[3] != 0.0f || v.hr[6] != 0.0f || v.hr[7] != 0.0f) {
        // Non-diagonal intrinsics require the full inverse at the center.
        const float3 r = pmScoreMul(v.hr, float3(float2(xy), 1.0f));
        center = pmScoreMul(v.hl, r) + hm * (dot(plane.xyz, r)*invPlane);
    }
    float3 base = center - 2.0f * (dx + dy);
    float sum = 0.0f, sumSq = 0.0f, num = 0.0f;
    for (uint row = 0; row < 5; ++row, base += dy) {
        float3 x = base;
        for (uint col = 0; col < 5; ++col, x += dx) {
            if (x.z == 0.0f) return p.thRobust;
            const float2 uv = x.xy / x.z;
            if (!pmScoreInside(uv, v.width, v.height)) return p.thRobust;
            const float val = pmScoreBilinear(pmScoreQuad(pixels + v.offset, v.width, uv), uv);
            const float2 w = patch.samples[5*row + col];
            const float vw = val*w.x;
            sum += vw;
            sumSq = fma(val, vw, sumSq);
            num = fma(val, w.y, num);
        }
    }
    const float normSq = patch.normSq * (sumSq - (sum*sum)/patch.sumWeights);
    if (!(normSq > 1.0e-16f) || !isfinite(normSq) || !isfinite(num)) return p.thRobust;
    float cost = 1.0f - clamp(num / sqrt(normSq), -1.0f, 1.0f);
    cost = ((cost*smooth.x)*smooth.y)*smooth.z*smooth.w;
    if (v.hasDepth)
        cost = fma(p.geometryWeight, pmScoreGeometry(xy, refRay*plane.w, v, pixels), cost);
    cost = fma(priorMix.x, cost, priorMix.y);
    return isfinite(cost) ? min(2.0f, cost) : p.thRobust;
}

inline float score(int2 xy, float4 plane, float prior, thread const Patch& patch,
                   thread const Neighbors& neighbors, constant Params& p,
                   constant View* views, device const float* pixels) {
    if (!p.views || !(plane.w > 0.0f) || !all(isfinite(plane)) ||
        !(patch.sumWeights > 0.0f) || !(patch.normSq > 0.0f)) return p.thRobust;
    const float3 refRay = ray(xy, p);
    const float planeDot = dot(plane.xyz, refRay) * plane.w;
    if (planeDot == 0.0f || !isfinite(planeDot)) return p.thRobust;
    const float invPlane = 1.0f / planeDot;
    if (!isfinite(invPlane)) return p.thRobust;
    // Neighbor multipliers and prior are common to all valid target views.
    float4 smooth(1.0f);
    for (uint k = 0; k < min(neighbors.count, 4u); ++k) {
        const float3 n = neighbors.planes[k].xyz;
        const float n2 = dot(plane.xyz, plane.xyz) * dot(n, n);
        if (!(n2 > 0.0f)) continue;
        const float dist = (dot(plane.xyz, neighbors.points[k]) - planeDot) / plane.w;
        const float angle = acos(clamp(dot(plane.xyz, n) / sqrt(n2), -1.0f, 1.0f));
        const float fd = exp((dist*dist)*p.smoothDepth);
        const float fn = exp((angle*angle)*p.smoothNormal);
        smooth[k] = (1.0f - p.smoothBonus*fd) * (1.0f - (p.smoothBonus*0.96f)*fn);
    }
    float2 priorMix(1.0f, 0.0f);
    if (prior > 0.0f && isfinite(prior)) {
        const float factor = exp(-50.0f*patch.normSq);
        priorMix = float2(1.0f-factor, factor*min(abs(prior-plane.w)/prior, 0.5f));
    }
    float best = INFINITY, second = INFINITY;
    for (uint j = 0; j < p.views; ++j) {
        const float cost = pmScoreView(xy, refRay, plane, invPlane, smooth, priorMix,
                                       patch, p, views[j], pixels);
        second = min(second, max(best, cost));
        best = min(best, cost);
    }
    // Keep the best even if above threshold. Equal scores count as two views.
    return second < p.thRobust ? (best + second)*0.5f : best;
}
