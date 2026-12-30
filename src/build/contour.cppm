module;
#include <boost/unordered/unordered_flat_map.hpp>
#include <pcl/surface/marching_cubes.h>

export module worldforge.contour;

import std;
import worldforge.geometry;
import worldforge.mesh;
import worldforge.evidence;

export namespace wf {

// Marching Cubes over the finest lattice; cubes span voxel centres.
class Contour {
   public:
    // Corner order must match pcl::MarchingCubes tables.
    static Voxel corner(const Voxel& c, int i) {
        return {c[0] + ((i & 1) ^ (i >> 1 & 1)), c[1] + (i >> 2 & 1), c[2] + (i >> 1 & 1)};
    }

    void add_cubes_around(const Voxel& v) {
        for (int i = 0; i < 8; ++i)
            cubes_.push_back(voxel_key({v[0] - (i & 1), v[1] - (i >> 1 & 1), v[2] - (i >> 2 & 1)}));
    }

    // `inside(cube)` returns a bit per inside corner, or 0 to skip the cube. `place(a, b)` returns the vertex on
    // the edge between two voxels, once per edge. `added(triangle)` follows each new triangle.
    void extract(Mesh& m, auto&& inside, auto&& place, auto&& added) {
        std::ranges::sort(cubes_);
        cubes_.erase(std::ranges::unique(cubes_).begin(), cubes_.end());
        constexpr int edge[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                     {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        boost::unordered_flat_map<std::uint64_t, int> at;  // edge, by its midpoint in half voxels -> vertex
        for (auto k : cubes_) {
            const Voxel c = voxel_unkey(k);
            const int index = inside(c);
            if (index == 0 || index == 255) continue;
            for (int i = 0; pcl::triTable[index][i] != -1; i += 3) {
                std::array<int, 3> t;
                for (int j = 0; j < 3; ++j) {
                    const auto& e = edge[pcl::triTable[index][i + j]];
                    const Voxel a = corner(c, e[0]), b = corner(c, e[1]);
                    const auto [it, fresh] =
                        at.try_emplace(voxel_key({a[0] + b[0], a[1] + b[1], a[2] + b[2]}), int(m.vertices.size()));
                    if (fresh) m.vertices.push_back(place(a, b));
                    t[j] = it->second;
                }
                m.triangles.push_back(t);
                added(t);
            }
        }
    }

   private:
    std::vector<std::uint64_t> cubes_;  // with repeats until extraction
};

inline Vec3 between(const Vec3& a, const Vec3& b, float t) {
    return {a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])};
}

}
