module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.reconstruction;

import std;
import worldforge.observation;
import worldforge.evidence;

export namespace wf {

// Where a face's geometry comes from.
enum class FaceKind : std::uint8_t {
    observed,  // against measured surface
    inferred,  // closes off space no sensor saw
};

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 4>> quads;  // counter-clockwise seen from the free side
    std::vector<FaceKind> kind;             // per quad
};

std::vector<Vec3> quad_normals(const Mesh& m) {
    const std::size_t n = m.quads.size();
    std::vector<Vec3> qn(n), vn(m.vertices.size(), Vec3{});
    for (std::size_t i = 0; i < n; ++i) {
        const auto& q = m.quads[i];
        const auto &a = m.vertices[q[0]], &b = m.vertices[q[1]], &c = m.vertices[q[2]], &d = m.vertices[q[3]];
        const Vec3 u{c[0] - a[0], c[1] - a[1], c[2] - a[2]}, w{d[0] - b[0], d[1] - b[1], d[2] - b[2]};
        const Vec3 x{u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]};
        for (int j : q)
            for (int k = 0; k < 3; ++k) vn[j][k] += x[k];
    }
    for (std::size_t i = 0; i < n; ++i) {
        Vec3 x{};
        for (int j : m.quads[i])
            for (int k = 0; k < 3; ++k) x[k] += vn[j][k];
        const float len = std::hypot(x[0], x[1], x[2]);
        for (int k = 0; k < 3; ++k) qn[i][k] = len > 0 ? x[k] / len : 0;
    }
    return qn;
}

struct ReconstructParams {
    int smoothing = 5;             // Laplacian iterations for vertices the TSDF does not place
    bool close_gaps = true;        // close free space thinner than 3 voxels (seen through a slit)
    std::optional<float> ceiling;  // metres, everywhere; default: the nearest ceiling seen (see reconstruct)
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

// The solid layer under the floor's surface: at or below the highest body origin (the robot stands
// on the floor), the layer with the most surface facing up.
// Assumes one horizontal floor; ramps and multiple levels are unsupported.
std::optional<int> floor_layer(const EvidenceField& f, std::span<const Vec3> bodies) {
    if (bodies.empty()) return std::nullopt;
    const int hi = f.voxel_of(*std::ranges::max_element(bodies, {}, [](const Vec3& b) { return b[2]; }))[2];
    std::map<int, std::size_t> layers;
    for (auto [v, e] : f.cells())
        if (v[2] <= hi && f.state(e) == Occupancy::occupied && f.state(Voxel{v[0], v[1], v[2] + 1}) == Occupancy::free)
            ++layers[v[2]];
    if (layers.empty()) return std::nullopt;
    return std::ranges::max_element(layers, {}, [](const auto& l) { return l.second; })->first;
}

// Below-floor readings are treated as reflections; unreachable free space is discarded.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, std::span<const Vec3> bodies,
                           const ReconstructParams& p = {}) {
    using enum Occupancy;
    using Set = std::unordered_set<std::uint64_t>;
    const auto floor = floor_layer(f, bodies);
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

    // Morphological opening preserves camera positions as known free space.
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

    // Ceiling, from positive evidence only: where a column's open space ends at observed surface above
    // every camera, that is the ceiling there. Other columns take the ceiling of the nearest such
    // column across the open floor plan, and are completed up to it through unknown voxels.
    // shortcut: one column's reading stands for its neighbourhood unaveraged, pool if lids come out rough.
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

    // Faces between open space and the rest; the TSDF zero crossing between the two voxel centres
    // offsets each face along its axis, and vertices take the mean offset per axis.
    Mesh& m = r.mesh;
    boost::unordered_flat_map<std::uint64_t, int> corner;  // lattice corner -> vertex
    std::vector<std::array<float, 3>> shift_sum;
    std::vector<std::array<int, 3>> shift_n;
    auto vertex = [&](const Voxel& c) {
        auto [it, fresh] = corner.try_emplace(voxel_key(c), int(m.vertices.size()));
        if (fresh) m.vertices.push_back({c[0] * s, c[1] * s, c[2] * s}), shift_sum.push_back({}), shift_n.push_back({});
        return it->second;
    };
    for (auto k : space) {
        const Voxel v = voxel_unkey(k);
        for (int a = 0; a < 3; ++a)
            for (int dir : {-1, 1}) {
                Voxel n = v;
                n[a] += dir;
                if (has(space, n)) continue;
                const int b = (a + 1) % 3, c = (a + 2) % 3;
                Voxel o = v;
                o[a] += dir > 0;
                std::array<int, 4> q;
                constexpr int du[4] = {0, 1, 1, 0}, dv[4] = {0, 0, 1, 1};
                for (int i = 0; i < 4; ++i) {
                    Voxel p = o;
                    p[b] += du[i], p[c] += dv[i];
                    q[i] = vertex(p);
                }
                if (dir > 0) std::ranges::reverse(q);  // CCW about +a; normal must face v, i.e. -dir
                m.quads.push_back(q);
                const bool seen = under(n) ? f.state(n) != unknown : f.state(n) == occupied;
                m.kind.push_back(seen ? FaceKind::observed : FaceKind::inferred);
                const Evidence ea = f.evidence(v), eb = f.evidence(n);
                if (ea.sdf_weight == 0 || eb.sdf_weight == 0 || ea.sdf <= eb.sdf) continue;
                const float t = std::clamp(ea.sdf / (ea.sdf - eb.sdf), 0.f, 1.f);
                for (int j : q) shift_sum[j][a] += (t - .5f) * s * dir, ++shift_n[j][a];
            }
    }

    for (std::size_t i = 0; i < m.vertices.size(); ++i)
        for (int a = 0; a < 3; ++a)
            if (shift_n[i][a]) m.vertices[i][a] += shift_sum[i][a] / shift_n[i][a];

    // Smooth the staircase along every axis no measurement placed (inferred closure, and the
    // free axes of measured vertices), within half a voxel of the lattice corner.
    std::vector<std::vector<int>> adj(m.vertices.size());
    for (const auto& q : m.quads)
        for (int i = 0; i < 4; ++i) adj[q[i]].push_back(q[(i + 1) % 4]), adj[q[(i + 1) % 4]].push_back(q[i]);
    const auto lattice = m.vertices;
    for (int it = 0; it < p.smoothing; ++it) {
        auto next = m.vertices;
        for (std::size_t i = 0; i < next.size(); ++i) {
            Vec3 mean{};
            for (int j : adj[i])
                for (int a = 0; a < 3; ++a) mean[a] += m.vertices[j][a] / adj[i].size();
            for (int a = 0; a < 3; ++a)
                if (!shift_n[i][a]) next[i][a] = std::clamp(mean[a], lattice[i][a] - s / 2, lattice[i][a] + s / 2);
        }
        m.vertices = std::move(next);
    }
    return r;
}

}
