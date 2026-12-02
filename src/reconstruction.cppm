// Observation-aware reconstruction: the scene is the boundary of the free space the sensor
// actually moved through and looked across. Where that boundary meets measured surface it is
// observed; where it meets space nobody saw it is inferred closure, kept and labelled so repair,
// physics and verification know which geometry is evidence and which is a guess.
export module worldforge.reconstruction;

import std;
import worldforge.observation;
import worldforge.evidence;

export namespace wf {

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 4>> quads;  // counter-clockwise seen from the free side
    std::vector<bool> observed;             // per quad: faces measured surface, or closes off unknown space
};

struct Reconstruction {
    Mesh mesh;
    std::optional<float> floor;    // height of the support surface, if found
    std::size_t free = 0;          // voxels the evidence calls free
    std::size_t below_floor = 0;   // ...of which lie under the floor: seen only in reflections
    std::size_t orphaned = 0;      // ...of which are unreachable from any viewpoint: phantom space
};

// The floor the platform stood on: the voxel layer near the platform's height holding the most
// occupied voxels. ponytail: one horizontal support plane (fits 2D/3DoF maps); per-node support
// patches when trajectories climb ramps or change levels.
std::optional<int> floor_layer(const EvidenceField& f, std::span<const Vec3> bodies) {
    if (bodies.empty()) return std::nullopt;
    float z = 0;
    for (const auto& b : bodies) z += b[2] / bodies.size();
    const float s = f.params().voxel_size;
    const int lo = int(std::floor((z - .5f) / s)), hi = int(std::floor((z + .2f) / s));
    std::map<int, int> layers;
    for (auto [v, e] : f.cells())
        if (v[2] >= lo && v[2] <= hi && f.state(e) == Occupancy::occupied) ++layers[v[2]];
    if (layers.empty()) return std::nullopt;
    return std::ranges::max_element(layers, {}, &std::pair<const int, int>::second)->first;
}

// `cameras`: where the sensor was; free space not connected to them is treated as solid.
// `bodies`: where the platform was; locates the floor. Space under it is treated as solid: an
// optical ray only gets there by bouncing off the floor, so evidence there is a reflection, and
// it becomes evidence for the floor instead.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, std::span<const Vec3> bodies,
                           int smoothing = 5) {
    using enum Occupancy;
    const auto floor = floor_layer(f, bodies);
    auto under = [&](const Voxel& v) { return floor && v[2] < *floor; };
    constexpr std::array<Voxel, 6> nbr{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    auto add = [](Voxel v, const Voxel& d) { return Voxel{v[0] + d[0], v[1] + d[1], v[2] + d[2]}; };

    // 1. Free space reachable from the viewpoints (6-connected flood fill).
    std::unordered_set<std::uint64_t> reach;
    std::vector<Voxel> todo;
    auto visit = [&](const Voxel& v) {
        if (!under(v) && f.state(v) == free && reach.insert(voxel_key(v)).second) todo.push_back(v);
    };
    for (const auto& p : cameras) visit(f.voxel_of(p));
    while (!todo.empty()) {
        auto v = todo.back();
        todo.pop_back();
        for (const auto& d : nbr) visit(add(v, d));
    }

    Reconstruction r;
    const float s = f.params().voxel_size;
    if (floor) r.floor = *floor * s;
    for (auto [v, e] : f.cells())
        if (f.state(e) == free) ++r.free, r.below_floor += under(v);
    r.orphaned = r.free - r.below_floor - reach.size();

    // 2. A quad on every face between reachable free space and anything else.
    //    Its neighbour is occupied (observed), under the floor (observed if any ray, i.e. a
    //    reflection, reached it) or unknown (inferred); free ones were all reached.
    Mesh& m = r.mesh;
    std::unordered_map<std::uint64_t, int> corner;  // lattice corner -> vertex
    auto vertex = [&](const Voxel& c) {
        auto [it, fresh] = corner.try_emplace(voxel_key(c), int(m.vertices.size()));
        if (fresh) m.vertices.push_back({c[0] * s, c[1] * s, c[2] * s});
        return it->second;
    };
    for (auto k : reach) {
        const Voxel v = voxel_unkey(k);
        for (int a = 0; a < 3; ++a)
            for (int dir : {-1, 1}) {
                Voxel n = v;
                n[a] += dir;
                if (reach.contains(voxel_key(n))) continue;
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
                m.observed.push_back(under(n) ? f.state(n) != unknown : f.state(n) == occupied);
            }
    }

    // 3. Smooth the voxel staircase, keeping every vertex within half a voxel of its lattice corner.
    std::vector<std::vector<int>> adj(m.vertices.size());
    for (const auto& q : m.quads)
        for (int i = 0; i < 4; ++i) adj[q[i]].push_back(q[(i + 1) % 4]), adj[q[(i + 1) % 4]].push_back(q[i]);
    const auto lattice = m.vertices;
    for (int it = 0; it < smoothing; ++it) {
        auto next = m.vertices;
        for (std::size_t i = 0; i < next.size(); ++i) {
            Vec3 mean{};
            for (int j : adj[i])
                for (int a = 0; a < 3; ++a) mean[a] += m.vertices[j][a] / adj[i].size();
            for (int a = 0; a < 3; ++a) next[i][a] = std::clamp(mean[a], lattice[i][a] - s / 2, lattice[i][a] + s / 2);
        }
        m.vertices = std::move(next);
    }
    return r;
}

}  // namespace wf
