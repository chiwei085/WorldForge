module;
#include <boost/unordered/unordered_flat_map.hpp>
#include <pcl/surface/marching_cubes.h>

export module worldforge.reconstruction;

import std;
import worldforge.observation;
import worldforge.evidence;

export namespace wf {

enum class FaceKind : std::uint8_t {
    observed,  // against measured surface
    inferred,  // closes off space no sensor saw
};

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 3>> triangles;  // counter-clockwise seen from the free side
    std::vector<FaceKind> kind;                 // per triangle
};

// Unit normals, toward the free side; zero for degenerate triangles.
std::vector<Vec3> face_normals(const Mesh& m) {
    std::vector<Vec3> n(m.triangles.size());
    for (std::size_t i = 0; i < n.size(); ++i) {
        const auto &a = m.vertices[m.triangles[i][0]], &b = m.vertices[m.triangles[i][1]],
                   &c = m.vertices[m.triangles[i][2]];
        const Vec3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, w{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        const Vec3 x{u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]};
        const float len = std::hypot(x[0], x[1], x[2]);
        for (int k = 0; k < 3; ++k) n[i][k] = len > 0 ? x[k] / len : 0;
    }
    return n;
}

struct ReconstructParams {
    bool close_gaps = true;        // close free space thinner than 3 voxels
    std::optional<float> ceiling;  // metres; default: nearest observed ceiling across the open floor plan
};

struct Reconstruction {
    Mesh mesh;
    std::optional<float> floor;    // metres, to within half a voxel
    std::optional<float> ceiling;  // median ceiling seen (m); requires a floor
    std::size_t free = 0;
    std::size_t below_floor = 0;
    std::size_t orphaned = 0;  // unreachable from any camera
    std::size_t gaps = 0;
    std::size_t completed = 0;  // unknown voxels completed as free
    std::size_t uncapped = 0;   // open columns no seen ceiling connects to, left as observed
};

// Assumes one horizontal floor below every camera; ramps and multiple levels are unsupported.
// Returns the occupied layer with the most free voxels directly above it, or nullopt if none exists.
std::optional<int> floor_layer(const EvidenceField& f, std::span<const Vec3> cameras) {
    if (cameras.empty()) return std::nullopt;
    const int lo = f.voxel_of(*std::ranges::min_element(cameras, {}, [](const Vec3& c) { return c[2]; }))[2];
    std::map<int, std::size_t> layers;
    for (auto [v, e] : f.cells())
        if (v[2] < lo && f.state(e) == Occupancy::occupied && f.state(Voxel{v[0], v[1], v[2] + 1}) == Occupancy::free)
            ++layers[v[2]];
    if (layers.empty()) return std::nullopt;
    return std::ranges::max_element(layers, {}, [](const auto& l) { return l.second; })->first;
}

// Below-floor readings are treated as reflections; unreachable free space is discarded.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, const ReconstructParams& p = {}) {
    using enum Occupancy;
    using Set = std::unordered_set<std::uint64_t>;
    const auto floor = floor_layer(f, cameras);
    auto under = [&](const Voxel& v) { return floor && v[2] <= *floor; };
    constexpr std::array<Voxel, 6> nbr{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    auto add = [](Voxel v, const Voxel& d) { return Voxel{v[0] + d[0], v[1] + d[1], v[2] + d[2]}; };
    auto has = [](const Set& set, const Voxel& v) { return set.contains(voxel_key(v)); };

    auto flood = [&](auto ok) {
        Set out;
        std::vector<Voxel> todo;
        auto visit = [&](const Voxel& v) {
            if (ok(v) && out.insert(voxel_key(v)).second) todo.push_back(v);
        };
        for (const auto& c : cameras) visit(f.voxel_of(c));
        while (!todo.empty()) {
            auto v = todo.back();
            todo.pop_back();
            for (const auto& d : nbr) visit(add(v, d));
        }
        return out;
    };

    Set space = flood([&](const Voxel& v) { return !under(v) && f.state(v) == free; });

    Reconstruction r;
    const float s = f.params().voxel_size;
    if (floor) r.floor = (*floor + 1) * s;
    for (auto [v, e] : f.cells())
        if (f.state(e) == free) ++r.free, r.below_floor += under(v);
    r.orphaned = r.free - r.below_floor - space.size();

    // Preserve camera positions as free seeds during morphological opening.
    if (p.close_gaps) {
        Set core;
        for (auto k : space) {
            const Voxel v = voxel_unkey(k);
            if (std::ranges::all_of(nbr, [&](const Voxel& d) { return has(space, add(v, d)); })) core.insert(k);
        }
        for (const auto& c : cameras)
            if (has(space, f.voxel_of(c))) core.insert(voxel_key(f.voxel_of(c)));
        Set opened = flood([&](const Voxel& v) {
            return has(space, v) &&
                   (has(core, v) || std::ranges::any_of(nbr, [&](const Voxel& d) { return has(core, add(v, d)); }));
        });
        r.gaps = space.size() - opened.size();
        space = std::move(opened);
    }

    // Without an override, only observed surfaces above every camera seed ceiling completion.
    // shortcut: propagate individual column heights without averaging, pool if ceilings become rough.
    if (floor && !space.empty()) {
        boost::unordered_flat_map<std::uint64_t, int> column_top;  // (x, y, 0) -> highest open z
        for (auto k : space) {
            Voxel v = voxel_unkey(k);
            const int z = v[2];
            v[2] = 0;
            auto [it, fresh] = column_top.try_emplace(voxel_key(v), z);
            if (!fresh) it->second = std::max(it->second, z);
        }
        boost::unordered_flat_map<std::uint64_t, int> ceiling;  // column -> first solid layer above
        std::vector<std::uint64_t> queue;
        if (p.ceiling) {
            r.ceiling = p.ceiling;
            for (auto [k, z] : column_top) ceiling.emplace(k, int(std::floor(*p.ceiling / s)));
        } else {
            int eye = std::numeric_limits<int>::min();
            for (const auto& c : cameras) eye = std::max(eye, f.voxel_of(c)[2]);
            std::vector<int> seen;
            for (auto [k, z] : column_top) {
                Voxel v = voxel_unkey(k);
                v[2] = z + 1;
                if (v[2] > eye && f.state(v) == occupied)
                    ceiling.emplace(k, v[2]), queue.push_back(k), seen.push_back(v[2]);
            }
            if (!seen.empty()) {
                std::ranges::nth_element(seen, seen.begin() + seen.size() / 2);
                r.ceiling = seen[seen.size() / 2] * s;
            }
        }
        for (std::size_t i = 0; i < queue.size(); ++i) {  // breadth-first: the nearest ceiling arrives first
            const Voxel v = voxel_unkey(queue[i]);
            const int c = ceiling.at(queue[i]);
            for (const auto& d : nbr | std::views::take(4)) {
                const auto k = voxel_key(add(v, d));
                if (column_top.contains(k) && ceiling.try_emplace(k, c).second) queue.push_back(k);
            }
        }
        for (auto [k, z] : column_top) {
            const auto it = ceiling.find(k);
            if (it == ceiling.end()) {
                ++r.uncapped;
                continue;
            }
            Voxel v = voxel_unkey(k);
            for (v[2] = z + 1; v[2] < it->second && f.state(v) == unknown; ++v[2])
                space.insert(voxel_key(v)), ++r.completed;
        }
    }

    // Everything outside carved free space is inside, so unknown regions close the surface.
    // Corner order must match pcl::MarchingCubes tables; cubes span voxel centres.
    auto corner = [](const Voxel& c, int i) {
        return Voxel{c[0] + ((i & 1) ^ (i >> 1 & 1)), c[1] + (i >> 2 & 1), c[2] + (i >> 1 & 1)};
    };
    constexpr int edge[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                 {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    Set cubes;
    for (auto k : space) {
        const Voxel v = voxel_unkey(k);
        for (int i = 0; i < 8; ++i) cubes.insert(voxel_key({v[0] - (i & 1), v[1] - (i >> 1 & 1), v[2] - (i >> 2 & 1)}));
    }
    auto inside = [&](const Voxel& v) { return !has(space, v); };
    Mesh& m = r.mesh;
    boost::unordered_flat_map<std::uint64_t, int> at;  // edge, by its midpoint in half voxels -> vertex
    std::vector<bool> seen;  // per vertex: placed by the distance, or its inside corner was measured
    for (auto k : cubes) {
        const Voxel c = voxel_unkey(k);
        int index = 0;
        for (int i = 0; i < 8; ++i) index |= inside(corner(c, i)) << i;
        if (index == 0 || index == 255) continue;
        // Both cubes sharing an edge compute the same point.
        auto vertex = [&](int i, int j) {
            Voxel a = corner(c, i), b = corner(c, j);
            if (inside(a)) std::swap(a, b);  // a outside, b inside
            auto [it, fresh] =
                at.try_emplace(voxel_key({a[0] + b[0], a[1] + b[1], a[2] + b[2]}), int(m.vertices.size()));
            if (fresh) {
                float t = .5f;
                const auto da = f.distance(a), db = f.distance(b);
                // Clamp the TSDF zero to the edge; use its midpoint if distance does not decrease inward.
                const bool measured = da && db && *da > *db;
                if (measured) t = std::clamp(*da / (*da - *db), 0.f, 1.f);
                const Vec3 pa = f.center(a), pb = f.center(b);
                m.vertices.push_back(
                    {pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1]), pa[2] + t * (pb[2] - pa[2])});
                seen.push_back(measured || (under(b) ? f.state(b) != unknown : f.state(b) == occupied));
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
            m.kind.push_back(seen[t[0]] && seen[t[1]] && seen[t[2]] ? FaceKind::observed : FaceKind::inferred);
        }
    }
    return r;
}

}
