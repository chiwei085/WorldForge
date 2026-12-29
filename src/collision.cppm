module;
#include <boost/unordered/unordered_flat_map.hpp>
#include <pcl/surface/marching_cubes.h>
#include <rtabmap/core/util3d_filtering.h>

export module worldforge.collision;

import std;
import worldforge.observation;
import worldforge.evidence;
import worldforge.reconstruction;

export namespace wf {

struct TriMesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 3>> triangles;  // counter-clockwise seen from outside the solid
};

struct CollisionParams {
    // Minimum triangles for pieces without repeated surface evidence.
    std::size_t min_component = 50;
};

struct Collision {
    TriMesh mesh;
    std::size_t dropped = 0;  // triangles in unsupported pieces below min_component
    // Floor plane [a, b, c, d]: a*x + b*y + c*z + d = 0, c > 0, every camera above it.
    std::optional<std::array<float, 4>> ground;
};

// TSDF zero crossings retain subvoxel depth detail. Only cubes with eight known distances are meshed;
// the result may be open, which static triangle-mesh colliders allow.
// shortcut: no height crop, add one if geometry below the floor or above the robot interferes.
Collision collision(const EvidenceField& f, std::span<const Vec3> cameras, const CollisionParams& p = {}) {
    // Corner order must match pcl::MarchingCubes tables; cubes span voxel centres.
    auto corner = [](const Voxel& c, int i) {
        return Voxel{c[0] + ((i & 1) ^ (i >> 1 & 1)), c[1] + (i >> 2 & 1), c[2] + (i >> 1 & 1)};
    };
    constexpr int edge[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                 {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    std::unordered_set<std::uint64_t> cubes;  // Surface cubes must have an inside corner.
    for (auto [v, e] : f.samples(true)) {
        const auto d = f.distance(e);
        if (!d || *d >= 0) continue;
        for (int i = 0; i < 8; ++i) cubes.insert(voxel_key({v[0] - (i & 1), v[1] - (i >> 1 & 1), v[2] - (i >> 2 & 1)}));
    }

    TriMesh m;
    std::vector<bool> measured;
    boost::unordered_flat_map<std::uint64_t, int> at;  // edge, by its midpoint in half voxels -> vertex
    for (auto k : cubes) {
        const Voxel c = voxel_unkey(k);
        std::array<float, 8> d;
        bool known = true;
        for (int i = 0; i < 8 && known; ++i)
            if (const auto x = f.distance(corner(c, i)))
                d[i] = *x;
            else
                known = false;
        if (!known) continue;
        int index = 0;
        for (int i = 0; i < 8; ++i) index |= (d[i] < 0) << i;
        // Both cubes sharing an edge must reuse its vertex.
        auto vertex = [&](int i, int j) {
            const Voxel a = corner(c, i), b = corner(c, j);
            auto [it, fresh] =
                at.try_emplace(voxel_key({a[0] + b[0], a[1] + b[1], a[2] + b[2]}), int(m.vertices.size()));
            if (fresh) {
                const float t = d[i] / (d[i] - d[j]);
                const Vec3 pa = f.center(a), pb = f.center(b);
                m.vertices.push_back(
                    {pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1]), pa[2] + t * (pb[2] - pa[2])});
                const auto e = f.evidence(d[i] < 0 ? a : b);
                measured.push_back(f.surface_supported(e) || (e.behind >= 2 && e.behind >= e.front));
            }
            return it->second;
        };
        for (int i = 0; pcl::triTable[index][i] != -1; i += 3) {
            std::array<int, 3> t;
            for (int j = 0; j < 3; ++j) {
                const auto& e = edge[pcl::triTable[index][i + j]];
                t[j] = vertex(e[0], e[1]);
            }
            m.triangles.push_back(t);
        }
    }

    // Components connect through shared vertices, even if they share no edge.
    std::vector<int> root(m.vertices.size());
    std::iota(root.begin(), root.end(), 0);
    auto find = [&](int x) {
        while (root[x] != x) x = root[x] = root[root[x]];
        return x;
    };
    for (const auto& t : m.triangles) root[find(t[1])] = find(t[0]), root[find(t[2])] = find(t[0]);
    std::vector<std::size_t> size(m.vertices.size());
    for (const auto& t : m.triangles) ++size[find(t[0])];
    std::vector<bool> confirmed(m.vertices.size());
    for (std::size_t i = 0; i < measured.size(); ++i)
        if (measured[i]) confirmed[find(int(i))] = true;

    Collision r;
    std::vector<int> remap(m.vertices.size(), -1);
    for (const auto& t : m.triangles) {
        const int component = find(t[0]);
        if (size[component] < p.min_component && !confirmed[component]) {
            ++r.dropped;
            continue;
        }
        std::array<int, 3> u;
        for (int j = 0; j < 3; ++j) {
            if (remap[t[j]] < 0) remap[t[j]] = int(r.mesh.vertices.size()), r.mesh.vertices.push_back(m.vertices[t[j]]);
            u[j] = remap[t[j]];
        }
        r.mesh.triangles.push_back(u);
    }
    // Restrict RANSAC to within one voxel of the floor so walls and reflections cannot dominate.
    // Half-voxel inlier tolerance matches the floor estimate's resolution.
    if (const auto layer = floor_layer(f, cameras)) {
        const float s = f.params().voxel_size, h = (*layer + 1) * s;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto& v : r.mesh.vertices)
            if (std::abs(v[2] - h) <= s) cloud->push_back({v[0], v[1], v[2]});
        pcl::ModelCoefficients plane;
        if (cloud->size() >= 3 &&
            !rtabmap::util3d::extractPlane(cloud, f.params().voxel_size / 2, 100, &plane)->empty() &&
            plane.values.size() == 4 && plane.values[2] != 0) {
            std::array<float, 4> g{plane.values[0], plane.values[1], plane.values[2], plane.values[3]};
            if (g[2] < 0)
                for (auto& x : g) x = -x;
            if (std::ranges::all_of(cameras,
                                    [&](const Vec3& c) { return g[0] * c[0] + g[1] * c[1] + g[2] * c[2] + g[3] > 0; }))
                r.ground = g;
        }
    }
    coarsen(r.mesh.vertices, r.mesh.triangles, f);
    return r;
}

}
