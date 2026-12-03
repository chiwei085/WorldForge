export module worldforge.residual;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;

export namespace wf {

struct Residual {
    std::size_t readings = 0;  // depth readings within the field's trusted range
    float covered = 0;         // share of them whose ray meets the mesh
    float median = 0;          // m: median distance from reading to mesh along its normal; positive: mesh behind
    float within_voxel = 0;    // share of the covered readings no farther than a voxel from the mesh
};

// How well the mesh reproduces depth images, typically the ones it was built from: self-consistency,
// not accuracy against ground truth.
Residual residual(const Mesh& m, const EvidenceField& f, std::generator<View> views) {
    const std::vector<Vec3> normal = quad_normals(m);
    const float s = f.params().voxel_size, far = f.max_range();
    Residual r;
    std::vector<float> dist;
    for (const View& v : views) {
        if (v.depth.empty()) continue;
        const int W = v.depth.width, H = v.depth.height;
        const auto& k = v.intrinsics;
        const Pose cam_from_world = v.world_from_camera.inverse();
        std::vector<float> zbuf(std::size_t(W) * H, std::numeric_limits<float>::infinity());
        std::vector<int> face(std::size_t(W) * H, -1);
        for (std::size_t qi = 0; qi < m.quads.size(); ++qi) {
            std::array<Vec3, 4> p;  // pixel x, pixel y, depth
            bool ahead = true;
            for (int i = 0; i < 4; ++i) {
                const Vec3 c = cam_from_world * m.vertices[m.quads[qi][i]];
                ahead &= c[2] > 0;
                p[i] = {k.fx * c[0] / c[2] + k.cx, k.fy * c[1] / c[2] + k.cy, c[2]};
            }
            if (!ahead) continue;  // shortcut: quads crossing the camera plane are skipped, clip them if it shows
            for (auto [i0, i1, i2] : {std::array{0, 1, 2}, std::array{0, 2, 3}}) {
                const Vec3 &a = p[i0], &b = p[i1], &c = p[i2];
                const float area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                if (area == 0) continue;
                const int x0 = std::max(0, int(std::ceil(std::min({a[0], b[0], c[0]})))),
                          x1 = std::min(W - 1, int(std::floor(std::max({a[0], b[0], c[0]}))));
                const int y0 = std::max(0, int(std::ceil(std::min({a[1], b[1], c[1]})))),
                          y1 = std::min(H - 1, int(std::floor(std::max({a[1], b[1], c[1]}))));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        const float w0 = ((b[0] - x) * (c[1] - y) - (b[1] - y) * (c[0] - x)) / area;
                        const float w1 = ((c[0] - x) * (a[1] - y) - (c[1] - y) * (a[0] - x)) / area;
                        const float w2 = 1 - w0 - w1;
                        if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                        const float z = 1 / (w0 / a[2] + w1 / b[2] + w2 / c[2]);  // perspective-correct
                        const std::size_t px = std::size_t(y) * W + x;
                        if (z < zbuf[px]) zbuf[px] = z, face[px] = int(qi);
                    }
            }
        }
        const auto& R = v.world_from_camera.m;
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x) {
                const float d = v.depth.at(x, y);
                if (d <= 0 || d > far) continue;
                ++r.readings;
                const std::size_t px = std::size_t(y) * W + x;
                if (face[px] < 0) continue;
                const Vec3 ray{(x - k.cx) / k.fx, (y - k.cy) / k.fy, 1};  // per unit of depth, camera frame
                const Vec3& n = normal[face[px]];
                float along_normal = 0;
                for (int i = 0; i < 3; ++i)
                    along_normal += n[i] * (R[i * 4] * ray[0] + R[i * 4 + 1] * ray[1] + R[i * 4 + 2] * ray[2]);
                dist.push_back((zbuf[px] - d) * std::abs(along_normal));
            }
    }
    if (dist.empty()) return r;
    r.covered = float(dist.size()) / r.readings;
    r.within_voxel = float(std::ranges::count_if(dist, [&](float d) { return std::abs(d) <= s; })) / dist.size();
    std::ranges::nth_element(dist, dist.begin() + dist.size() / 2);
    r.median = dist[dist.size() / 2];
    return r;
}

}
