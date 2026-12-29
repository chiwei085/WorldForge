export module worldforge.residual;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;
import worldforge.raster;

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
Residual residual(const Mesh& m, const EvidenceField& f, std::generator<View> views,
                  std::span<const float> face_precision = {}) {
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
        auto k_image = k;
        k_image.width = W;
        k_image.height = H;
        const auto raster = rasterize(m.vertices, m.triangles, v.world_from_camera, k_image);
        const auto& zbuf = raster.depth;
        const auto& face = raster.face;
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
                const float precision = face_precision.empty() ? f.precision_at(p) : face_precision[face[px]];
                within_local += std::abs(error) <= std::min(precision, f.size(f.measurement_level(v, d)));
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
