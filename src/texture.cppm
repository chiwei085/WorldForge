export module worldforge.texture;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;

export namespace wf {

struct Texture {
    Image<std::uint8_t> atlas;                            // BGR
    std::vector<std::array<std::array<float, 2>, 3>> uv;  // per triangle corner; origin bottom-left
    std::vector<int> source;                              // per triangle: best view index; -1 if none
    std::size_t flat = 0;    // observed triangles filled from centre samples instead of projected texture
    std::size_t filled = 0;  // inferred triangles coloured from their neighbours
    std::vector<std::array<float, 3>> gain;  // per view, BGR: colour correction applied
};

struct TextureParams {
    int texels = 8;  // texels along each leg of a triangle's atlas tile
    int blend = 4;   // maximum views blended per triangle
};

namespace detail {
inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
}

// `f` must be the field used to reconstruct `m`; its band and range determine visibility tolerance.
// `views` is called twice and must yield the same views in the same order.
Texture texture(const Mesh& m, const EvidenceField& f, const std::function<std::generator<View>()>& views,
                const TextureParams& p = {}) {
    using namespace detail;
    const std::size_t n = m.triangles.size();
    const std::vector<Vec3> normal = face_normals(m);
    std::vector<Vec3> center(n);
    for (std::size_t i = 0; i < n; ++i)
        for (int j : m.triangles[i])
            for (int k = 0; k < 3; ++k) center[i][k] += m.vertices[j][k] / 3;
    auto observed = [&](std::size_t i) { return m.kind[i] == FaceKind::observed; };
    std::vector<int> levels(n);
    std::vector<float> diameter(n);
    for (std::size_t i = 0; i < n; ++i) {
        levels[i] = f.precision_level_at(center[i]);
        const auto& face = m.triangles[i];
        for (int j = 0; j < 3; ++j) {
            const auto d = sub(m.vertices[face[j]], m.vertices[face[(j + 1) % 3]]);
            diameter[i] = std::max(diameter[i], std::sqrt(dot(d, d)));
        }
    }

    struct Pick {
        float score;
        int view;
        std::array<float, 3> bgr;
        float pixels;
    };
    std::vector<std::vector<Pick>> picks(n);                            // best first
    std::vector<std::array<float, 4>> spot(n, std::array<float, 4>{});  // BGR sum, count
    Texture t;
    int vi = 0;
    for (const View& v : views()) {
        std::array<float, EvidenceField::max_surface_level + 1> ranges;
        for (int l = 0; l <= EvidenceField::max_surface_level; ++l) ranges[l] = f.max_range(v, l);
        if (!v.color.empty() && !v.depth.empty()) {
            const Pose cam_from_world = v.world_from_camera.inverse();
            const Vec3 eye = v.world_from_camera.translation();
            const auto& k = v.intrinsics;
            for (std::size_t i = 0; i < n; ++i) {
                if (!observed(i)) continue;
                const int level = levels[i];
                const float far = ranges[level], tau = f.truncation(level), side = f.size(level);
                const Vec3 pc = cam_from_world * center[i];
                if (pc[2] <= 0 || pc[2] > far) continue;
                const int u = int(k.fx * pc[0] / pc[2] + k.cx), w = int(k.fy * pc[1] / pc[2] + k.cy);
                if (u < 0 || w < 0 || u >= v.depth.width || w >= v.depth.height) continue;
                const float d = v.depth.at(u, w);
                if (!f.valid_depth(v, d) || d > far) continue;
                const Vec3 to_eye = sub(eye, center[i]);
                const float dist = std::sqrt(dot(to_eye, to_eye)), cos = dot(normal[i], to_eye) / dist;
                std::array<float, 3> bgr;
                for (int c = 0; c < 3; ++c) bgr[c] = v.color.at(u, w, std::min(c, v.color.channels - 1));
                // Subpixel faces provide a centre colour but cannot support projected texture.
                if (cos * (f.adaptive() ? diameter[i] : side) * std::min(k.fx, k.fy) < pc[2]) {
                    if (std::abs(d - pc[2]) <= tau) {
                        for (int c = 0; c < 3; ++c) spot[i][c] += bgr[c];
                        ++spot[i][3];
                    }
                    continue;
                }
                if (std::abs(d - pc[2]) > tau / cos) continue;  // a gap along the normal grows by 1/cos
                auto& pk = picks[i];
                const Pick pick{cos / (dist * dist), vi, bgr,
                                diameter[i] * std::max(k.fx, k.fy) / pc[2]};  // image samples per unit of surface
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

    // Fit log I_qv + e_v ≈ log A_q with mean e = 0 to fix exposure scale.
    // Clipped samples cannot constrain gains; changes below one 8-bit level are negligible.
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

    // Colour propagation does not change inferred geometry labels.
    std::vector<std::vector<std::size_t>> vertex_faces(m.vertices.size());
    for (std::size_t i = 0; i < n; ++i)
        for (int j : m.triangles[i]) vertex_faces[j].push_back(i);
    std::vector<int> ring(n, -1);  // 0: coloured from views
    std::vector<std::vector<std::size_t>> rings(1);
    for (std::size_t i = 0; i < n; ++i)
        if (!picks[i].empty() || spot[i][3] > 0) ring[i] = 0, rings[0].push_back(i);
    for (std::size_t r = 1; !rings.back().empty(); ++r) {
        rings.emplace_back();
        for (std::size_t i : rings[r - 1])
            for (int j : m.triangles[i])
                for (std::size_t k : vertex_faces[j])
                    if (ring[k] < 0 && m.kind[k] == FaceKind::inferred) ring[k] = int(r), rings[r].push_back(k);
    }

    // Pack variable square tiles. Flat and inferred colors need only one texel; projected faces retain
    // the image detail supported by their size and selected views. Each tile has a one-texel border.
    struct Tile {
        int texels, x = 0, y = 0;
    };
    std::vector<Tile> tiles{{1}};  // shared neutral tile
    std::vector<int> tile(n, 0);
    std::uint64_t area = 9;
    int max_side = 3;
    for (std::size_t i = 0; i < n; ++i) {
        if (ring[i] < 0) continue;
        int T = picks[i].empty() ? 1 : p.texels;
        if (f.adaptive() && !picks[i].empty()) {
            const float pixels = std::ranges::max(picks[i], {}, &Pick::pixels).pixels;
            const float target =
                std::min(pixels, p.texels * diameter[i] / (std::numbers::sqrt2_v<float> * f.params().voxel_size));
            while (T < target && T < p.texels * (1 << EvidenceField::max_surface_level)) T *= 2;
        }
        tile[i] = int(tiles.size());
        tiles.push_back({T});
        area += std::uint64_t(T + 2) * (T + 2);
        max_side = std::max(max_side, T + 2);
    }
    std::vector<std::size_t> order(tiles.size());
    std::iota(order.begin(), order.end(), std::size_t(0));
    std::ranges::sort(order, std::greater{}, [&](std::size_t i) { return tiles[i].texels; });
    const int width = std::max(max_side, int(std::ceil(std::sqrt(double(area)))));
    int x = 0, y = 0, row = 0;
    for (auto i : order) {
        auto& t = tiles[i];
        const int P = t.texels + 2;
        if (x + P > width) x = 0, y += row, row = 0;
        t.x = x, t.y = y;
        x += P;
        row = std::max(row, P);
    }
    const int height = y + row;
    t.atlas = {width, height, 3, std::vector<std::uint8_t>(std::size_t(width) * height * 3, 128)};
    t.uv.resize(n);
    auto tile_px = [&](std::size_t i, int x, int y) {
        const auto& rect = tiles[tile[i]];
        return &t.atlas.pixels[((std::size_t(rect.y) + y) * t.atlas.width + rect.x + x) * 3];
    };
    for (std::size_t i = 0; i < n; ++i) {
        const auto& rect = tiles[tile[i]];
        constexpr int cu[3] = {0, 1, 0}, cv[3] = {0, 0, 1};
        for (int c = 0; c < 3; ++c)
            t.uv[i][c] = {float(rect.x + 1 + cu[c] * rect.texels) / t.atlas.width,
                          1 - float(rect.y + 1 + cv[c] * rect.texels) / t.atlas.height};
    }
    auto fill = [&](std::size_t i, const std::array<float, 3>& bgr) {
        const int P = tiles[tile[i]].texels + 2;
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

    // Release tile accumulators after their last view to limit memory use.
    std::vector<std::vector<std::size_t>> by_view(nviews);
    std::vector<int> last(n, -1);
    for (std::size_t i = 0; i < n; ++i)
        for (const auto& pk : picks[i]) by_view[pk.view].push_back(i), last[i] = std::max(last[i], pk.view);
    std::vector<std::unique_ptr<std::array<float, 4>[]>> open(tiles.size());  // tile -> P*P (BGR, weight)
    vi = 0;
    for (const View& v : views()) {
        std::array<float, EvidenceField::max_surface_level + 1> ranges;
        for (int l = 0; l <= EvidenceField::max_surface_level; ++l) ranges[l] = f.max_range(v, l);
        const int view = vi++;
        if (by_view[view].empty()) continue;
        const Pose cam_from_world = v.world_from_camera.inverse();
        const Vec3 eye = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        const auto& img = v.color;
        const auto& g = t.gain[view];
        auto sample = [&](float x, float y, int ch) {
            x = std::clamp(x - .5f, 0.f, img.width - 1.f), y = std::clamp(y - .5f, 0.f, img.height - 1.f);
            const int x0 = int(x), y0 = int(y), x1 = std::min(x0 + 1, img.width - 1),
                      y1 = std::min(y0 + 1, img.height - 1);
            const float fx = x - x0, fy = y - y0;
            const int c = std::min(ch, img.channels - 1);
            return (1 - fy) * ((1 - fx) * img.at(x0, y0, c) + fx * img.at(x1, y0, c)) +
                   fy * ((1 - fx) * img.at(x0, y1, c) + fx * img.at(x1, y1, c));
        };
        for (std::size_t i : by_view[view]) {
            const int level = levels[i];
            const float far = ranges[level], tau = f.truncation(level), side = f.size(level);
            const int T = tiles[tile[i]].texels, P = T + 2;
            auto& acc = open[tile[i]];
            if (!acc) acc = std::make_unique<std::array<float, 4>[]>(std::size_t(P) * P);
            const auto& q = m.triangles[i];
            const auto &a = m.vertices[q[0]], &b = m.vertices[q[1]], &c = m.vertices[q[2]];
            // Texels past the diagonal extend the triangle's plane: the border the filter reads.
            for (int y = 0; y < P; ++y)
                for (int x = 0; x < P; ++x) {
                    const float s = (x - .5f) / T, r = (y - .5f) / T;  // along a->b and a->c
                    Vec3 w;
                    for (int j = 0; j < 3; ++j) w[j] = a[j] + s * (b[j] - a[j]) + r * (c[j] - a[j]);
                    const Vec3 pc = cam_from_world * w;
                    if (pc[2] <= 0 || pc[2] > far) continue;
                    const float u = k.fx * pc[0] / pc[2] + k.cx, vv = k.fy * pc[1] / pc[2] + k.cy;
                    if (u < 0 || vv < 0 || u >= img.width || vv >= img.height) continue;
                    const Vec3 to_eye = sub(eye, w);
                    const float dist = std::sqrt(dot(to_eye, to_eye)), cos = dot(normal[i], to_eye) / dist;
                    if (cos * (f.adaptive() ? diameter[i] : side) * std::min(k.fx, k.fy) < pc[2]) continue;
                    const float depth = v.depth.at(int(u), int(vv));
                    if (!f.valid_depth(v, depth) || depth > far || std::abs(depth - pc[2]) > tau / cos) continue;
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
            if (mean[3] == 0) {  // Fall back to the best view's centre sample if no texel survives.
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
    for (std::size_t i : rings[0]) {
        const int T = tiles[tile[i]].texels;
        for (int y = 1; y <= T; ++y)
            for (int x = 1; x <= T; ++x)
                for (int ch = 0; ch < 3; ++ch) mean[i][ch] += tile_px(i, x, y)[ch] / float(T * T);
    }
    for (std::size_t r = 1; r < rings.size(); ++r)
        for (std::size_t i : rings[r]) {
            std::array<float, 4> c{};
            for (int j : m.triangles[i])
                for (std::size_t k : vertex_faces[j])
                    if (ring[k] >= 0 && ring[k] < int(r))
                        for (int ch = 0; ch < 4; ++ch) c[ch] += ch < 3 ? mean[k][ch] : 1;
            for (int ch = 0; ch < 3; ++ch) mean[i][ch] = c[ch] / c[3];
            fill(i, mean[i]);
            ++t.filled;
        }
    return t;
}

}
