export module worldforge.texture;

import std;
import worldforge.observation;
import worldforge.reconstruction;

export namespace wf {

struct Texture {
    Image<std::uint8_t> atlas;                            // BGR
    std::vector<std::array<std::array<float, 2>, 4>> uv;  // per quad corner; origin bottom-left
    std::vector<int> source;                              // per quad: index of its best view, or -1
    std::size_t flat = 0;  // quads filled with mean colour instead of a projected texture
};

struct TextureParams {
    int texels = 8;         // per quad side
    float occlusion = .1f;  // depth tolerance along the normal, metres
    float min_cos = .2f;    // views more grazing than this are not used
    int blend = 4;          // views blended per quad
};

namespace detail {
inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
}

// `views` is called twice (select, then paint) and must yield the same views in the same order.
Texture texture(const Mesh& m, const std::function<std::generator<View>()>& views, const TextureParams& p = {}) {
    using namespace detail;
    const std::size_t n = m.quads.size();
    std::vector<Vec3> center(n), normal(n);
    for (std::size_t i = 0; i < n; ++i) {
        const auto& q = m.quads[i];
        const auto &a = m.vertices[q[0]], &b = m.vertices[q[1]], &c = m.vertices[q[2]], &d = m.vertices[q[3]];
        for (int k = 0; k < 3; ++k) center[i][k] = (a[k] + b[k] + c[k] + d[k]) / 4;
        normal[i] = cross(sub(c, a), sub(d, b));
    }
    // Average normals over the 2-ring to suppress voxel staircase bias.
    std::vector<Vec3> vn(m.vertices.size(), Vec3{});
    for (std::size_t i = 0; i < n; ++i)
        for (int j : m.quads[i])
            for (int k = 0; k < 3; ++k) vn[j][k] += normal[i][k];
    for (std::size_t i = 0; i < n; ++i) {
        Vec3 nn{};
        for (int j : m.quads[i])
            for (int k = 0; k < 3; ++k) nn[k] += vn[j][k];
        const float len = std::sqrt(dot(nn, nn));
        for (int k = 0; k < 3; ++k) normal[i][k] = len > 0 ? nn[k] / len : 0;
    }

    Texture t;
    t.source.assign(n, -1);
    using Pick = std::pair<float, int>;                                 // score, view
    std::vector<std::vector<Pick>> picks(n);                            // best first, at most p.blend
    std::vector<std::array<float, 4>> mean(n, std::array<float, 4>{});  // BGR sum, count
    int vi = 0;
    for (const View& v : views()) {
        if (!v.color.empty() && !v.depth.empty()) {
            const Pose cam_from_world = v.world_from_camera.inverse();
            const Vec3 eye = v.world_from_camera.translation();
            const auto& k = v.intrinsics;
            for (std::size_t i = 0; i < n; ++i) {
                if (!m.observed[i]) continue;
                const Vec3 pc = cam_from_world * center[i];
                if (pc[2] <= .1f) continue;
                const int u = int(k.fx * pc[0] / pc[2] + k.cx), w = int(k.fy * pc[1] / pc[2] + k.cy);
                if (u < 0 || w < 0 || u >= v.depth.width || w >= v.depth.height) continue;
                const Vec3 to_eye = sub(eye, center[i]);
                const float dist = std::sqrt(dot(to_eye, to_eye)), cos = dot(normal[i], to_eye) / dist;
                const float d = v.depth.at(u, w);
                if (d <= 0) continue;
                if (cos < p.min_cos) {  // saw the spot, not this face of it: colour evidence only
                    if (std::abs(d - pc[2]) <= p.occlusion) {
                        for (int c = 0; c < 3; ++c) mean[i][c] += v.color.at(u, w, std::min(c, v.color.channels - 1));
                        ++mean[i][3];
                    }
                    continue;
                }
                if (std::abs(d - pc[2]) > p.occlusion / cos) continue;  // gap along the normal grows by 1/cos
                auto& pk = picks[i];
                const Pick pick{cos / dist, vi};
                if (int(pk.size()) == p.blend && pk.back().first >= pick.first) continue;
                if (int(pk.size()) == p.blend) pk.pop_back();
                pk.insert(std::ranges::upper_bound(pk, pick, std::greater{}), pick);
            }
        }
        ++vi;
    }

    for (std::size_t i = 0; i < n; ++i)
        if (!picks[i].empty()) t.source[i] = picks[i].front().second;

    // Tile 0 is shared by quads without colour evidence.
    const int T = p.texels, P = T + 2;  // 1-texel border so bilinear filtering never bleeds
    std::vector<int> tile(n, 0);
    int tiles = 1;
    for (std::size_t i = 0; i < n; ++i)
        if (t.source[i] >= 0 || mean[i][3] > 0) tile[i] = tiles++;
    const int cols = int(std::ceil(std::sqrt(double(tiles)))), rows = (tiles + cols - 1) / cols;
    t.atlas = {cols * P, rows * P, 3, std::vector<std::uint8_t>(std::size_t(cols) * P * rows * P * 3, 128)};
    t.uv.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const int tx = tile[i] % cols * P, ty = tile[i] / cols * P;
        constexpr int cu[4] = {0, 1, 1, 0}, cv[4] = {0, 0, 1, 1};
        for (int c = 0; c < 4; ++c)
            t.uv[i][c] = {float(tx + 1 + cu[c] * T) / t.atlas.width, 1 - float(ty + 1 + cv[c] * T) / t.atlas.height};
    }

    for (std::size_t i = 0; i < n; ++i) {
        if (t.source[i] >= 0 || mean[i][3] == 0) continue;
        ++t.flat;
        const int tx = tile[i] % cols * P, ty = tile[i] / cols * P;
        for (int y = 0; y < P; ++y)
            for (int x = 0; x < P; ++x)
                for (int c = 0; c < 3; ++c)
                    t.atlas.pixels[((std::size_t(ty) + y) * t.atlas.width + tx + x) * 3 + c] =
                        std::uint8_t(std::lround(mean[i][c] / mean[i][3]));
    }

    std::vector<std::vector<std::pair<std::size_t, float>>> by_view(vi);
    for (std::size_t i = 0; i < n; ++i)
        for (auto [score, view] : picks[i]) by_view[view].push_back({i, score});
    std::vector<std::array<float, 4>> acc(std::size_t(t.atlas.width) * t.atlas.height, std::array<float, 4>{});
    vi = 0;
    for (const View& v : views()) {
        const auto& todo = by_view[vi++];
        if (todo.empty()) continue;
        const Pose cam_from_world = v.world_from_camera.inverse();
        const auto& k = v.intrinsics;
        const auto& img = v.color;
        auto sample = [&](float x, float y, int ch) {
            x = std::clamp(x - .5f, 0.f, img.width - 1.f), y = std::clamp(y - .5f, 0.f, img.height - 1.f);
            const int x0 = int(x), y0 = int(y), x1 = std::min(x0 + 1, img.width - 1),
                      y1 = std::min(y0 + 1, img.height - 1);
            const float fx = x - x0, fy = y - y0;
            const int c = std::min(ch, img.channels - 1);
            return (1 - fy) * ((1 - fx) * img.at(x0, y0, c) + fx * img.at(x1, y0, c)) +
                   fy * ((1 - fx) * img.at(x0, y1, c) + fx * img.at(x1, y1, c));
        };
        for (auto [i, weight] : todo) {
            const auto& q = m.quads[i];
            const auto &a = m.vertices[q[0]], &b = m.vertices[q[1]], &c = m.vertices[q[2]], &d = m.vertices[q[3]];
            const int tx = tile[i] % cols * P, ty = tile[i] / cols * P;
            for (int y = 0; y < P; ++y)
                for (int x = 0; x < P; ++x) {
                    const float s = (x - .5f) / T, r = (y - .5f) / T;
                    Vec3 w;
                    for (int j = 0; j < 3; ++j)
                        w[j] = (1 - s) * (1 - r) * a[j] + s * (1 - r) * b[j] + s * r * c[j] + (1 - s) * r * d[j];
                    const Vec3 pc = cam_from_world * w;
                    const float u = k.fx * pc[0] / pc[2] + k.cx, vv = k.fy * pc[1] / pc[2] + k.cy;
                    auto& a4 = acc[(std::size_t(ty) + y) * t.atlas.width + tx + x];
                    for (int ch = 0; ch < 3; ++ch) a4[ch] += weight * sample(u, vv, ch);
                    a4[3] += weight;
                }
        }
    }
    for (std::size_t j = 0; j < acc.size(); ++j)
        if (acc[j][3] > 0)
            for (int ch = 0; ch < 3; ++ch)
                t.atlas.pixels[j * 3 + ch] = std::uint8_t(std::lround(acc[j][ch] / acc[j][3]));
    return t;
}

}
