export module worldforge.residual;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;

namespace wf {
// Twice the signed area of (a, b, p) in pixels (Pineda's edge function). Swapping a and b must negate it
// exactly, so a pixel on an edge two triangles share is never rejected by both. In double the products of
// float differences are exact (24 + 24 significand bits <= 53), leaving one rounding, so FMA contraction
// cannot break the symmetry.
double edge(const Vec3& a, const Vec3& b, float x, float y) {
    return double(a[0] - x) * (b[1] - y) - double(a[1] - y) * (b[0] - x);
}
}

export namespace wf {

struct Residual {
    std::size_t readings = 0;  // depth readings within the field's trusted range
    float covered = 0;         // share of them whose ray meets the mesh
    float median = 0;          // m: median distance from reading to mesh along its normal; positive: mesh behind
    float within_local = 0;    // share within the local evidence resolution
    float within_voxel = 0;    // share of the covered readings no farther than a voxel from the mesh
    float in_front = 0;        // share with the mesh over a voxel before the reading: surface that is not there
    float behind = 0;          // share with it over a voxel past the reading: surface that was lost
};

// With the reconstruction's input views, this measures self-consistency rather than ground-truth accuracy.
Residual residual(const Mesh& m, const EvidenceField& f, std::generator<View> views) {
    const std::vector<Vec3> normal = face_normals(m);
    const float s = f.params().voxel_size;
    Residual r;
    std::vector<float> dist;
    std::size_t within_local = 0;
    for (const View& v : views) {
        if (v.depth.empty()) continue;
        const float far = f.max_range(v);
        const int W = v.depth.width, H = v.depth.height;
        const auto& k = v.intrinsics;
        const Pose cam_from_world = v.world_from_camera.inverse();
        std::vector<float> zbuf(std::size_t(W) * H, std::numeric_limits<float>::infinity());
        std::vector<int> face(std::size_t(W) * H, -1);
        for (std::size_t qi = 0; qi < m.triangles.size(); ++qi) {
            std::array<Vec3, 3> p;  // pixel x, pixel y, depth
            bool ahead = true;
            for (int i = 0; i < 3; ++i) {
                const Vec3 c = cam_from_world * m.vertices[m.triangles[qi][i]];
                ahead &= c[2] > 0;
                p[i] = {k.fx * c[0] / c[2] + k.cx, k.fy * c[1] / c[2] + k.cy, c[2]};
            }
            // shortcut: skip triangles crossing the camera plane, add clipping if coverage suffers.
            if (!ahead) continue;
            {
                const Vec3 &a = p[0], &b = p[1], &c = p[2];
                const float area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                if (area == 0) continue;
                const int x0 = std::max(0, int(std::ceil(std::min({a[0], b[0], c[0]})))),
                          x1 = std::min(W - 1, int(std::floor(std::max({a[0], b[0], c[0]}))));
                const int y0 = std::max(0, int(std::ceil(std::min({a[1], b[1], c[1]})))),
                          y1 = std::min(H - 1, int(std::floor(std::max({a[1], b[1], c[1]}))));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        const double w0 = edge(b, c, x, y) / area, w1 = edge(c, a, x, y) / area,
                                     w2 = edge(a, b, x, y) / area;
                        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                        const float z = float(1 / (w0 / a[2] + w1 / b[2] + w2 / c[2]));  // perspective-correct
                        const std::size_t px = std::size_t(y) * W + x;
                        if (z < zbuf[px]) zbuf[px] = z, face[px] = int(qi);
                    }
            }
        }
        const auto& R = v.world_from_camera.m;
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x) {
                const float d = v.depth.at(x, y);
                if (!f.valid_depth(v, d) || d > far) continue;
                ++r.readings;
                const std::size_t px = std::size_t(y) * W + x;
                if (face[px] < 0) continue;
                const Vec3 ray{(x - k.cx) / k.fx, (y - k.cy) / k.fy, 1};  // per unit of depth, camera frame
                const Vec3& n = normal[face[px]];
                float along_normal = 0;
                for (int i = 0; i < 3; ++i)
                    along_normal += n[i] * (R[i * 4] * ray[0] + R[i * 4 + 1] * ray[1] + R[i * 4 + 2] * ray[2]);
                const float error = (zbuf[px] - d) * std::abs(along_normal);
                dist.push_back(error);
                const auto p = v.world_from_camera * Vec3{ray[0] * d, ray[1] * d, d};
                within_local += std::abs(error) <= std::min(f.precision_at(p), f.size(f.measurement_level(v, d)));
            }
    }
    if (dist.empty()) return r;
    r.covered = float(dist.size()) / r.readings;
    r.within_local = float(within_local) / dist.size();
    r.within_voxel = float(std::ranges::count_if(dist, [&](float d) { return std::abs(d) <= s; })) / dist.size();
    r.in_front = float(std::ranges::count_if(dist, [&](float d) { return d < -s; })) / dist.size();
    r.behind = float(std::ranges::count_if(dist, [&](float d) { return d > s; })) / dist.size();
    std::ranges::nth_element(dist, dist.begin() + dist.size() / 2);
    r.median = dist[dist.size() / 2];
    return r;
}

}
