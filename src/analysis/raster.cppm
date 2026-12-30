export module worldforge.raster;

import std;
import worldforge.observation;
import worldforge.mesh;

export namespace wf {

struct Raster {
    std::vector<float> depth;
    std::vector<int> face;
    std::vector<Vec3> barycentric;
};

// Double precision preserves the opposite signs of a shared edge under FMA contraction.
inline double edge(const Vec3& a, const Vec3& b, float x, float y) {
    return double(a[0] - x) * (b[1] - y) - double(a[1] - y) * (b[0] - x);
}

Raster rasterize(const Mesh& m, const Pose& world_from_camera, const Intrinsics& k, bool weights = false,
                 bool cull = false) {
    const auto& [vertices, triangles, kind] = m;
    constexpr float near = .001f;  // m
    const int W = k.width, H = k.height;
    if (W <= 0 || H <= 0 || !std::isfinite(k.fx) || !std::isfinite(k.fy) || !(k.fx > 0 && k.fy > 0))
        throw std::invalid_argument("invalid raster camera");
    const std::size_t count = std::size_t(W) * H;
    Raster r{std::vector<float>(count, std::numeric_limits<float>::infinity()), std::vector<int>(count, -1), {}};
    if (weights) r.barycentric.resize(count);
    const Pose camera_from_world = world_from_camera.inverse();
    std::vector<Vec3> camera;
    camera.reserve(vertices.size());
    for (const auto& v : vertices) camera.push_back(camera_from_world * v);
    struct Corner {
        Vec3 p, bary;
    };
    for (std::size_t qi = 0; qi < triangles.size(); ++qi) {
        std::array<Corner, 3> source;
        for (int i = 0; i < 3; ++i) {
            source[i] = {camera[triangles[qi][i]], {}};
            source[i].bary[i] = 1;
        }
        std::array<Corner, 4> polygon;
        int n = 0;
        for (int i = 0; i < 3; ++i) {
            const auto& a = source[i];
            const auto& b = source[(i + 1) % 3];
            const bool inside = a.p[2] >= near, next = b.p[2] >= near;
            if (inside) polygon[n++] = a;
            if (inside != next) {
                const float t = (near - a.p[2]) / (b.p[2] - a.p[2]);
                Corner c;
                for (int j = 0; j < 3; ++j) {
                    c.p[j] = std::lerp(a.p[j], b.p[j], t);
                    c.bary[j] = std::lerp(a.bary[j], b.bary[j], t);
                }
                c.p[2] = near;
                polygon[n++] = c;
            }
        }
        for (int j = 1; j + 1 < n; ++j) {
            const std::array<Corner, 3> q{polygon[0], polygon[j], polygon[j + 1]};
            std::array<Vec3, 3> p;
            for (int i = 0; i < 3; ++i) {
                const auto& c = q[i].p;
                p[i] = {k.fx * c[0] / c[2] + k.cx, k.fy * c[1] / c[2] + k.cy, c[2]};
            }
            const auto &a = p[0], &b = p[1], &c = p[2];
            const double area = edge(a, b, c[0], c[1]);
            if (area == 0 || !std::isfinite(area) || (cull && area > 0)) continue;
            const float lo_x = std::max(0.f, std::ceil(std::min({a[0], b[0], c[0]})));
            const float hi_x = std::min(float(W - 1), std::floor(std::max({a[0], b[0], c[0]})));
            const float lo_y = std::max(0.f, std::ceil(std::min({a[1], b[1], c[1]})));
            const float hi_y = std::min(float(H - 1), std::floor(std::max({a[1], b[1], c[1]})));
            if (lo_x > hi_x || lo_y > hi_y) continue;
            for (int y = int(lo_y); y <= int(hi_y); ++y)
                for (int x = int(lo_x); x <= int(hi_x); ++x) {
                    const std::array<double, 3> w{edge(b, c, x, y) / area, edge(c, a, x, y) / area,
                                                  edge(a, b, x, y) / area};
                    if (std::ranges::any_of(w, [](double v) { return v < 0; })) continue;
                    const float z = float(1 / (w[0] / a[2] + w[1] / b[2] + w[2] / c[2]));
                    const std::size_t px = std::size_t(y) * W + x;
                    if (z >= r.depth[px]) continue;
                    r.depth[px] = z;
                    r.face[px] = int(qi);
                    if (weights) {
                        auto& bary = r.barycentric[px];
                        bary = {};
                        for (int i = 0; i < 3; ++i)
                            for (int l = 0; l < 3; ++l) bary[l] += float(z * w[i] / p[i][2]) * q[i].bary[l];
                    }
                }
        }
    }
    return r;
}

}
