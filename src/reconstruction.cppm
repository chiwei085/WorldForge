export module worldforge.reconstruction;

import std;
import worldforge.observation;
import worldforge.evidence;

export namespace wf {

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 4>> quads;  // counter-clockwise seen from the free side
    std::vector<bool> observed;             // per quad: measured surface vs inferred closure
};

struct ReconstructParams {
    int smoothing = 5;             // constrained Laplacian iterations
    bool close_gaps = true;        // close free space thinner than 3 voxels (seen through a slit)
    std::optional<float> ceiling;  // metres; default: top of the observed free space (a lower bound)
};

struct Reconstruction {
    Mesh mesh;
    std::optional<float> floor;
    std::optional<float> ceiling;  // completion height; requires a floor
    std::size_t free = 0;
    std::size_t below_floor = 0;
    std::size_t orphaned = 0;  // unreachable from any camera
    std::size_t gaps = 0;
    std::size_t completed = 0;  // unknown voxels completed as free
};

// Assumes one horizontal floor; ramps and multiple levels are unsupported.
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

// Below-floor readings are treated as reflections; unreachable free space is discarded.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, std::span<const Vec3> bodies,
                           const ReconstructParams& p = {}) {
    using enum Occupancy;
    using Set = std::unordered_set<std::uint64_t>;
    const auto floor = floor_layer(f, bodies);
    auto under = [&](const Voxel& v) { return floor && v[2] < *floor; };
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
    if (floor) r.floor = *floor * s;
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

    if (floor && !space.empty()) {
        int top;
        if (p.ceiling)
            top = int(std::floor(*p.ceiling / s)) - 1;
        else {  // highest layer still holding 5% of the busiest layer's open voxels
            std::map<int, std::size_t> layers;
            for (auto k : space) ++layers[voxel_unkey(k)[2]];
            const auto peak = std::ranges::max(layers | std::views::values);
            top = std::ranges::max(layers | std::views::filter([&](auto& l) { return l.second * 20 >= peak; }) |
                                   std::views::keys);
        }
        r.ceiling = (top + 1) * s;
        std::unordered_map<std::uint64_t, int> column_top;  // (x, y, 0) -> highest open z
        for (auto k : space) {
            Voxel v = voxel_unkey(k);
            const int z = v[2];
            v[2] = 0;
            auto [it, fresh] = column_top.try_emplace(voxel_key(v), z);
            if (!fresh) it->second = std::max(it->second, z);
        }
        for (auto [k, z] : column_top) {
            Voxel v = voxel_unkey(k);
            for (v[2] = z + 1; v[2] <= top && f.state(v) == unknown; ++v[2]) space.insert(voxel_key(v)), ++r.completed;
        }
    }

    Mesh& m = r.mesh;
    std::unordered_map<std::uint64_t, int> corner;  // lattice corner -> vertex
    auto vertex = [&](const Voxel& c) {
        auto [it, fresh] = corner.try_emplace(voxel_key(c), int(m.vertices.size()));
        if (fresh) m.vertices.push_back({c[0] * s, c[1] * s, c[2] * s});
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
                m.observed.push_back(under(n) ? f.state(n) != unknown : f.state(n) == occupied);
            }
    }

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
            for (int a = 0; a < 3; ++a) next[i][a] = std::clamp(mean[a], lattice[i][a] - s / 2, lattice[i][a] + s / 2);
        }
        m.vertices = std::move(next);
    }
    return r;
}

}
