export module worldforge.texture;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;

export namespace wf {

struct Texture {
    Image<std::uint8_t> atlas;                            // BGR
    std::vector<std::array<std::array<float, 2>, 4>> uv;  // per quad corner; origin bottom-left
    std::vector<int> source;                              // per quad: index of its best view, or -1
    std::size_t flat = 0;                    // observed quads filled with the mean colour of views that saw the spot
    std::size_t filled = 0;                  // inferred quads coloured from their neighbours
    std::vector<std::array<float, 3>> gain;  // per view, BGR: colour correction applied
};

struct TextureParams {
    int texels = 8;  // per quad side: output resolution
    int blend = 4;   // views blended per quad: memory and paint time grow with it
};

namespace detail {
inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
}

// `f` is the field `m` was reconstructed from: a view sees a point where its depth agrees within the
// band that fused readings into the surface, out to the depth the field trusts.
// `views` is called twice (select, then paint) and must yield the same views in the same order.
Texture texture(const Mesh& m, const EvidenceField& f, const std::function<std::generator<View>()>& views,
                const TextureParams& p = {}) {
    using namespace detail;
    const std::size_t n = m.quads.size();
    const std::vector<Vec3> normal = quad_normals(m);
    std::vector<Vec3> center(n);
    for (std::size_t i = 0; i < n; ++i)
        for (int j : m.quads[i])
            for (int k = 0; k < 3; ++k) center[i][k] += m.vertices[j][k] / 4;
    auto observed = [&](std::size_t i) { return m.kind[i] == FaceKind::observed; };
    const float tau = f.truncation(), far = f.max_range(), side = f.params().voxel_size;

    // Select: the best views per observed quad, with the colour each saw at the quad's centre.
    struct Pick {
        float score;
        int view;
        std::array<float, 3> bgr;
    };
    std::vector<std::vector<Pick>> picks(n);                            // best first
    std::vector<std::array<float, 4>> spot(n, std::array<float, 4>{});  // BGR sum, count
    Texture t;
    int vi = 0;
    for (const View& v : views()) {
        if (!v.color.empty() && !v.depth.empty()) {
            const Pose cam_from_world = v.world_from_camera.inverse();
            const Vec3 eye = v.world_from_camera.translation();
            const auto& k = v.intrinsics;
            for (std::size_t i = 0; i < n; ++i) {
                if (!observed(i)) continue;
                const Vec3 pc = cam_from_world * center[i];
                if (pc[2] <= 0 || pc[2] > far) continue;
                const int u = int(k.fx * pc[0] / pc[2] + k.cx), w = int(k.fy * pc[1] / pc[2] + k.cy);
                if (u < 0 || w < 0 || u >= v.depth.width || w >= v.depth.height) continue;
                const float d = v.depth.at(u, w);
                if (d <= 0) continue;
                const Vec3 to_eye = sub(eye, center[i]);
                const float dist = std::sqrt(dot(to_eye, to_eye)), cos = dot(normal[i], to_eye) / dist;
                std::array<float, 3> bgr;
                for (int c = 0; c < 3; ++c) bgr[c] = v.color.at(u, w, std::min(c, v.color.channels - 1));
                // Foreshortened to under a pixel: the view saw the spot, not this face of it.
                if (cos * side * std::min(k.fx, k.fy) < pc[2]) {
                    if (std::abs(d - pc[2]) <= tau) {
                        for (int c = 0; c < 3; ++c) spot[i][c] += bgr[c];
                        ++spot[i][3];
                    }
                    continue;
                }
                if (std::abs(d - pc[2]) > tau / cos) continue;  // a gap along the normal grows by 1/cos
                auto& pk = picks[i];
                const Pick pick{cos / (dist * dist), vi, bgr};  // image samples per unit of surface
                if (int(pk.size()) == p.blend && pk.back().score >= pick.score) continue;
                if (int(pk.size()) == p.blend) pk.pop_back();
                pk.insert(std::ranges::upper_bound(pk, pick.score, std::greater{}, &Pick::score), pick);
            }
        }
        ++vi;
    }
    const int nviews = vi;
    t.source.resize(n);
    for (std::size_t i = 0; i < n; ++i) t.source[i] = picks[i].empty() ? -1 : picks[i].front().view;

    // Exposure is a factor per view, so logs add: log I_qv + e_v ≈ log A_q for every quad q seen by
    // several views; least squares by alternating means, with mean e = 0. Clipped samples say
    // nothing, and a gain change under one 8-bit level cannot show.
    t.gain.assign(nviews, {1, 1, 1});
    for (int c = 0; c < 3; ++c) {
        auto usable = [&](const Pick& pk) { return pk.bgr[c] > 0 && pk.bgr[c] < 255; };
        std::vector<double> e(nviews);
        for (double change = 1; change > 1. / 255;) {
            std::vector<double> sum(nviews);
            std::vector<int> cnt(nviews);
            for (const auto& pk : picks) {
                double a = 0;
                int seen = 0;
                for (const auto& x : pk)
                    if (usable(x)) a += std::log(x.bgr[c]) + e[x.view], ++seen;
                if (seen < 2) continue;
                a /= seen;
                for (const auto& x : pk)
                    if (usable(x)) sum[x.view] += a - std::log(x.bgr[c]), ++cnt[x.view];
            }
            double mean = 0;
            int solved = 0;
            for (int v = 0; v < nviews; ++v)
                if (cnt[v]) mean += sum[v] / cnt[v], ++solved;
            change = 0;
            for (int v = 0; v < nviews; ++v)
                if (cnt[v]) {
                    const double next = sum[v] / cnt[v] - mean / solved;
                    change = std::max(change, std::abs(next - e[v]));
                    e[v] = next;
                }
        }
        for (int v = 0; v < nviews; ++v) t.gain[v][c] = float(std::exp(e[v]));
    }

    // Appearance completion: inferred quads take the colour of the nearest coloured ones, ring by ring
    // (geometry stays inferred).
    std::vector<std::vector<std::size_t>> vertex_quads(m.vertices.size());
    for (std::size_t i = 0; i < n; ++i)
        for (int j : m.quads[i]) vertex_quads[j].push_back(i);
    std::vector<int> ring(n, -1);  // 0: coloured from views
    std::vector<std::vector<std::size_t>> rings(1);
    for (std::size_t i = 0; i < n; ++i)
        if (!picks[i].empty() || spot[i][3] > 0) ring[i] = 0, rings[0].push_back(i);
    for (std::size_t r = 1; !rings.back().empty(); ++r) {
        rings.emplace_back();
        for (std::size_t i : rings[r - 1])
            for (int j : m.quads[i])
                for (std::size_t k : vertex_quads[j])
                    if (ring[k] < 0 && m.kind[k] == FaceKind::inferred) ring[k] = int(r), rings[r].push_back(k);
    }

    // Atlas: tile 0 is the shared neutral tile; coloured quads get tiles 1..N in quad order.
    const int T = p.texels, P = T + 2;  // 1-texel border so bilinear filtering never bleeds
    std::vector<int> tile(n, 0);
    int tiles = 1;
    for (std::size_t i = 0; i < n; ++i)
        if (ring[i] >= 0) tile[i] = tiles++;
    const int cols = int(std::ceil(std::sqrt(double(tiles)))), rows = (tiles + cols - 1) / cols;
    t.atlas = {cols * P, rows * P, 3, std::vector<std::uint8_t>(std::size_t(cols) * P * rows * P * 3, 128)};
    t.uv.resize(n);
    auto tile_px = [&](std::size_t i, int x, int y) {
        return &t.atlas.pixels[((std::size_t(tile[i] / cols) * P + y) * t.atlas.width + tile[i] % cols * P + x) * 3];
    };
    for (std::size_t i = 0; i < n; ++i) {
        const int tx = tile[i] % cols * P, ty = tile[i] / cols * P;
        constexpr int cu[4] = {0, 1, 1, 0}, cv[4] = {0, 0, 1, 1};
        for (int c = 0; c < 4; ++c)
            t.uv[i][c] = {float(tx + 1 + cu[c] * T) / t.atlas.width, 1 - float(ty + 1 + cv[c] * T) / t.atlas.height};
    }
    auto fill = [&](std::size_t i, const std::array<float, 3>& bgr) {
        for (int y = 0; y < P; ++y)
            for (int x = 0; x < P; ++x)
                for (int c = 0; c < 3; ++c)
                    tile_px(i, x, y)[c] = std::uint8_t(std::lround(std::clamp(bgr[c], 0.f, 255.f)));
    };
    for (std::size_t i = 0; i < n; ++i)
        if (picks[i].empty() && spot[i][3] > 0) {
            ++t.flat;
            fill(i, {spot[i][0] / spot[i][3], spot[i][1] / spot[i][3], spot[i][2] / spot[i][3]});
        }

    // Paint: a quad's tile accumulates from each of its views, and is written out and freed after
    // the last of them.
    std::vector<std::vector<std::size_t>> by_view(nviews);
    std::vector<int> last(n, -1);
    for (std::size_t i = 0; i < n; ++i)
        for (const auto& pk : picks[i]) by_view[pk.view].push_back(i), last[i] = std::max(last[i], pk.view);
    std::vector<std::unique_ptr<std::array<float, 4>[]>> open(tiles);  // tile -> P*P (BGR, weight)
    vi = 0;
    for (const View& v : views()) {
        const int view = vi++;
        if (by_view[view].empty()) continue;
        const Pose cam_from_world = v.world_from_camera.inverse();
        const Vec3 eye = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        const auto& img = v.color;
        const auto& g = t.gain[view];
        auto sample = [&](float x, float y, int ch) {  // bilinear, clamped
            x = std::clamp(x - .5f, 0.f, img.width - 1.f), y = std::clamp(y - .5f, 0.f, img.height - 1.f);
            const int x0 = int(x), y0 = int(y), x1 = std::min(x0 + 1, img.width - 1),
                      y1 = std::min(y0 + 1, img.height - 1);
            const float fx = x - x0, fy = y - y0;
            const int c = std::min(ch, img.channels - 1);
            return (1 - fy) * ((1 - fx) * img.at(x0, y0, c) + fx * img.at(x1, y0, c)) +
                   fy * ((1 - fx) * img.at(x0, y1, c) + fx * img.at(x1, y1, c));
        };
        for (std::size_t i : by_view[view]) {
            auto& acc = open[tile[i]];
            if (!acc) acc = std::make_unique<std::array<float, 4>[]>(std::size_t(P) * P);
            const auto& q = m.quads[i];
            const auto &a = m.vertices[q[0]], &b = m.vertices[q[1]], &c = m.vertices[q[2]], &d = m.vertices[q[3]];
            for (int y = 0; y < P; ++y)
                for (int x = 0; x < P; ++x) {
                    const float s = (x - .5f) / T, r = (y - .5f) / T;  // quad parameters of the texel centre
                    Vec3 w;
                    for (int j = 0; j < 3; ++j)
                        w[j] = (1 - s) * (1 - r) * a[j] + s * (1 - r) * b[j] + s * r * c[j] + (1 - s) * r * d[j];
                    const Vec3 pc = cam_from_world * w;
                    if (pc[2] <= 0 || pc[2] > far) continue;
                    const float u = k.fx * pc[0] / pc[2] + k.cx, vv = k.fy * pc[1] / pc[2] + k.cy;
                    if (u < 0 || vv < 0 || u >= img.width || vv >= img.height) continue;
                    const Vec3 to_eye = sub(eye, w);
                    const float dist = std::sqrt(dot(to_eye, to_eye)), cos = dot(normal[i], to_eye) / dist;
                    if (cos * side * std::min(k.fx, k.fy) < pc[2]) continue;
                    const float depth = v.depth.at(int(u), int(vv));
                    if (depth <= 0 || std::abs(depth - pc[2]) > tau / cos) continue;  // this texel is hidden
                    const float weight = cos / (dist * dist);
                    auto& px = acc[std::size_t(y) * P + x];
                    for (int ch = 0; ch < 3; ++ch) px[ch] += weight * g[ch] * sample(u, vv, ch);
                    px[3] += weight;
                }
            if (last[i] != view) continue;
            std::array<float, 4> mean{};  // texels no view saw take the tile's mean
            for (const auto& px : std::span(acc.get(), std::size_t(P) * P))
                if (px[3] > 0)
                    for (int ch = 0; ch < 4; ++ch) mean[ch] += ch < 3 ? px[ch] / px[3] : 1;
            if (mean[3] == 0) {  // nothing survived the per-texel checks: the centre samples
                const auto& pk = picks[i].front();
                fill(i,
                     {pk.bgr[0] * t.gain[pk.view][0], pk.bgr[1] * t.gain[pk.view][1], pk.bgr[2] * t.gain[pk.view][2]});
            } else
                for (int y = 0; y < P; ++y)
                    for (int x = 0; x < P; ++x) {
                        const auto& px = acc[std::size_t(y) * P + x];
                        for (int ch = 0; ch < 3; ++ch)
                            tile_px(i, x, y)[ch] = std::uint8_t(
                                std::lround(std::clamp(px[3] > 0 ? px[ch] / px[3] : mean[ch] / mean[3], 0.f, 255.f)));
                    }
            acc.reset();
        }
    }

    std::vector<std::array<float, 3>> mean(n);
    for (std::size_t i : rings[0])
        for (int y = 1; y <= T; ++y)
            for (int x = 1; x <= T; ++x)
                for (int ch = 0; ch < 3; ++ch) mean[i][ch] += tile_px(i, x, y)[ch] / float(T * T);
    for (std::size_t r = 1; r < rings.size(); ++r)
        for (std::size_t i : rings[r]) {
            std::array<float, 4> c{};
            for (int j : m.quads[i])
                for (std::size_t k : vertex_quads[j])
                    if (ring[k] >= 0 && ring[k] < int(r))
                        for (int ch = 0; ch < 4; ++ch) c[ch] += ch < 3 ? mean[k][ch] : 1;
            for (int ch = 0; ch < 3; ++ch) mean[i][ch] = c[ch] / c[3];
            fill(i, mean[i]);
            ++t.filled;
        }
    return t;
}

}
