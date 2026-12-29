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

// Taubin (1995) smoothing: evens out voxel-scale steps; the negative pass keeps the volume.
void smooth(Mesh& m, int passes = 3) {
    std::vector<std::vector<int>> adjacent(m.vertices.size());
    for (const auto& t : m.triangles)
        for (int i = 0; i < 3; ++i) adjacent[t[i]].push_back(t[(i + 1) % 3]), adjacent[t[i]].push_back(t[(i + 2) % 3]);
    for (auto& a : adjacent) {
        std::ranges::sort(a);
        a.erase(std::ranges::unique(a).begin(), a.end());
    }
    auto next = m.vertices;
    for (int pass = 0; pass < 2 * passes; ++pass) {
        const float factor = pass % 2 ? -.53f : .5f;
        for (std::size_t i = 0; i < adjacent.size(); ++i) {
            if (adjacent[i].empty()) continue;
            Vec3 delta{};
            for (int j : adjacent[i])
                for (int k = 0; k < 3; ++k) delta[k] += m.vertices[j][k] - m.vertices[i][k];
            for (int k = 0; k < 3; ++k) next[i][k] = m.vertices[i][k] + factor * delta[k] / adjacent[i].size();
        }
        m.vertices.swap(next);
    }
}

// Contract edges only where the evidence resolution permits it, preserving mesh topology and face labels.
void coarsen(std::vector<Vec3>& vertices, std::vector<std::array<int, 3>>& triangles, const EvidenceField& f,
             std::vector<FaceKind>* labels = nullptr) {
    if (!f.adaptive() || triangles.empty()) return;
    std::vector<float> scale, radius(vertices.size());
    scale.reserve(vertices.size());
    for (const auto& p : vertices) scale.push_back(f.precision_at(p));
    const float finest = f.params().voxel_size;
    const float max_span = f.size(EvidenceField::max_surface_level);
    auto distance = [](const Vec3& a, const Vec3& b) { return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]); };
    auto normal = [](const Vec3& a, const Vec3& b, const Vec3& c) {
        const Vec3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
        return Vec3{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    };
    // Area-weighted quadric error (Garland and Heckbert 1997) against the original incident planes.
    struct Quadric {
        std::array<double, 10> coefficients{};
        double weight = 0;
        void plane(const Vec3& n, const Vec3& p, double area) {
            const std::array<double, 4> q{n[0] / area, n[1] / area, n[2] / area,
                                          -(double(n[0]) * p[0] + double(n[1]) * p[1] + double(n[2]) * p[2]) / area};
            int k = 0;
            for (int i = 0; i < 4; ++i)
                for (int j = i; j < 4; ++j) coefficients[k++] += area * q[i] * q[j];
            weight += area;
        }
        double error(const Vec3& p, const Quadric& other) const {
            const std::array<double, 4> q{p[0], p[1], p[2], 1};
            double error = 0;
            int k = 0;
            for (int i = 0; i < 4; ++i)
                for (int j = i; j < 4; ++j, ++k)
                    error += (i == j ? 1 : 2) * (coefficients[k] + other.coefficients[k]) * q[i] * q[j];
            return std::max(0., error) / (weight + other.weight);
        }
        void add(const Quadric& other) {
            for (std::size_t i = 0; i < coefficients.size(); ++i) coefficients[i] += other.coefficients[i];
            weight += other.weight;
        }
    };
    std::vector<Quadric> quadrics(vertices.size());
    for (const auto& t : triangles) {
        const auto n = normal(vertices[t[0]], vertices[t[1]], vertices[t[2]]);
        const double area = std::hypot(n[0], n[1], n[2]);
        if (area > 0)
            for (int v : t) quadrics[v].plane(n, vertices[t[0]], area);
    }
    for (int round = 0; round < 6 * EvidenceField::max_surface_level; ++round) {
        std::vector<std::size_t> offsets(vertices.size() + 1);
        for (const auto& t : triangles)
            for (int v : t) ++offsets[v + 1];
        std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
        std::vector<int> faces(offsets.back());
        auto cursor = offsets;
        for (std::size_t i = 0; i < triangles.size(); ++i)
            for (int v : triangles[i]) faces[cursor[v]++] = int(i);
        auto incident = [&](int v) {
            return std::span<const int>{faces.data() + offsets[v], offsets[v + 1] - offsets[v]};
        };
        std::vector<bool> claimed(vertices.size());
        std::vector<int> replace(vertices.size());
        std::iota(replace.begin(), replace.end(), 0);
        bool changed = false;
        std::vector<int> ra, rb, common;
        auto ring = [&](int v, std::vector<int>& out) {
            out.clear();
            for (int i : incident(v))
                for (int j : triangles[i])
                    if (j != v) out.push_back(j);
            std::ranges::sort(out);
        };
        for (const auto& triangle : triangles)
            for (int j = 0; j < 3; ++j) {
                const int a = triangle[j], b = triangle[(j + 1) % 3];
                if (a >= b || claimed[a] || claimed[b]) continue;
                const float h = std::min(scale[a], scale[b]);
                const auto &p = vertices[a], &q = vertices[b];
                const Vec3 mid{(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2};
                const float movement = std::max(radius[a] + distance(p, mid), radius[b] + distance(q, mid));
                if (movement > max_span / 2) continue;
                const auto kind = labels ? (*labels)[incident(a).front()] : FaceKind::observed;
                const float tolerance = kind == FaceKind::inferred ? std::max(h / 4, finest / 2) : h / 4;
                if (quadrics[a].weight + quadrics[b].weight <= 0 ||
                    quadrics[a].error(mid, quadrics[b]) > tolerance * tolerance)
                    continue;
                ring(a, ra);
                ring(b, rb);
                auto manifold_ring = [](const std::vector<int>& r) {
                    if (r.size() % 2) return false;
                    for (std::size_t i = 0; i < r.size(); i += 2)
                        if (r[i] != r[i + 1] || (i && r[i] == r[i - 1])) return false;
                    return true;
                };
                if (!manifold_ring(ra) || !manifold_ring(rb)) continue;
                ra.erase(std::ranges::unique(ra).begin(), ra.end());
                rb.erase(std::ranges::unique(rb).begin(), rb.end());
                if (std::ranges::any_of(ra, [&](int v) { return claimed[v]; }) ||
                    std::ranges::any_of(rb, [&](int v) { return claimed[v]; }))
                    continue;
                common.clear();
                std::ranges::set_intersection(ra, rb, std::back_inserter(common));
                if (common.size() != 2) continue;  // link condition for contraction of a manifold interior edge
                auto link_edge = [&](int v) {
                    return std::ranges::any_of(incident(v), [&](int i) {
                        const auto& t = triangles[i];
                        return std::ranges::find(t, common[0]) != t.end() && std::ranges::find(t, common[1]) != t.end();
                    });
                };
                if (link_edge(a) && link_edge(b)) continue;  // contraction would duplicate the opposite face
                auto valid = [&](int i) {
                    if (labels && (*labels)[i] != kind) return false;
                    const auto& t = triangles[i];
                    if (std::ranges::find(t, a) != t.end() && std::ranges::find(t, b) != t.end()) return true;
                    const auto old = normal(vertices[t[0]], vertices[t[1]], vertices[t[2]]);
                    auto point = [&](int v) -> const Vec3& { return v == a || v == b ? mid : vertices[v]; };
                    const auto next = normal(point(t[0]), point(t[1]), point(t[2]));
                    const float dot = old[0] * next[0] + old[1] * next[1] + old[2] * next[2];
                    return dot > .1f * std::hypot(old[0], old[1], old[2]) * std::hypot(next[0], next[1], next[2]);
                };
                if (!std::ranges::all_of(incident(a), valid) || !std::ranges::all_of(incident(b), valid)) continue;
                // Disjoint one-rings keep all accepted contractions valid until the faces are remapped.
                for (int v : ra) claimed[v] = true;
                for (int v : rb) claimed[v] = true;
                claimed[a] = claimed[b] = true;
                vertices[a] = mid;
                radius[a] = movement;
                scale[a] = h;
                quadrics[a].add(quadrics[b]);
                replace[b] = a;
                changed = true;
            }
        if (!changed) break;
        std::size_t n = 0;
        for (std::size_t i = 0; i < triangles.size(); ++i) {
            auto t = triangles[i];
            for (int& v : t) v = replace[v];
            if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) continue;
            triangles[n] = t;
            if (labels) (*labels)[n] = (*labels)[i];
            ++n;
        }
        triangles.resize(n);
        if (labels) labels->resize(n);
    }
    std::vector<int> remap(vertices.size(), -1);
    std::vector<Vec3> kept;
    for (auto& t : triangles)
        for (int& v : t) {
            if (remap[v] < 0) remap[v] = int(kept.size()), kept.push_back(vertices[v]);
            v = remap[v];
        }
    vertices = std::move(kept);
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
    for (auto [v, e] : f.samples(true))
        if (v[2] < lo && f.state(e) == Occupancy::occupied && f.state(Voxel{v[0], v[1], v[2] + 1}) == Occupancy::free)
            ++layers[v[2]];
    if (layers.empty()) return std::nullopt;
    return std::ranges::max_element(layers, {}, [](const auto& l) { return l.second; })->first;
}

namespace detail {

// Topology uses the finest lattice, but uniform open regions need only one bit per location.
class VoxelMask {
   public:
    bool contains(std::uint64_t key) const {
        const auto v = voxel_unkey(key);
        const auto [b, bit] = address(v);
        const auto it = blocks_.find(b);
        return it != blocks_.end() && (it->second[bit >> 6] & (std::uint64_t(1) << (bit & 63)));
    }
    bool insert(std::uint64_t key) {
        const auto [b, bit] = address(voxel_unkey(key));
        auto& word = blocks_[b][bit >> 6];
        const auto mask = std::uint64_t(1) << (bit & 63);
        if (word & mask) return false;
        word |= mask;
        ++count_;
        return true;
    }
    std::size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }
    std::generator<std::uint64_t> keys() const {
        for (const auto& [key, words] : blocks_) {
            const Voxel b = voxel_unkey(key);
            for (int i = 0; i < 8; ++i) {
                auto word = words[i];
                while (word) {
                    const int bit = std::countr_zero(word);
                    word &= word - 1;
                    co_yield voxel_key({8 * b[0] + i, 8 * b[1] + (bit >> 3), 8 * b[2] + (bit & 7)});
                }
            }
        }
    }

   private:
    static std::pair<std::uint64_t, int> address(const Voxel& v) {
        return {voxel_key({v[0] >> 3, v[1] >> 3, v[2] >> 3}), (v[0] & 7) * 64 + (v[1] & 7) * 8 + (v[2] & 7)};
    }
    boost::unordered_flat_map<std::uint64_t, std::array<std::uint64_t, 8>> blocks_;
    std::size_t count_ = 0;
};

}

// Below-floor readings are treated as reflections; unreachable free space is discarded.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, const ReconstructParams& p = {}) {
    using enum Occupancy;
    using Set = detail::VoxelMask;
    const auto floor = floor_layer(f, cameras);
    auto under = [&](const Voxel& v) { return floor && v[2] <= *floor; };
    constexpr std::array<Voxel, 6> nbr{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    auto add = [](Voxel v, const Voxel& d) { return Voxel{v[0] + d[0], v[1] + d[1], v[2] + d[2]}; };
    auto has = [](const Set& set, const Voxel& v) { return set.contains(voxel_key(v)); };

    auto flood = [&](auto ok) {
        Set out;
        std::vector<Voxel> todo;
        auto visit = [&](const Voxel& v) {
            const auto key = voxel_key(v);
            if (!out.contains(key) && ok(v) && out.insert(key)) todo.push_back(v);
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
    for (auto [v, e] : f.samples())
        if (f.state(e) == free) ++r.free, r.below_floor += under(v);
    r.orphaned = r.free - r.below_floor - space.size();

    // Preserve camera positions as free seeds during morphological opening.
    if (p.close_gaps) {
        Set core;
        for (auto k : space.keys()) {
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
        for (auto k : space.keys()) {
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
    std::unordered_set<std::uint64_t> cubes;
    for (auto k : space.keys()) {
        const Voxel v = voxel_unkey(k);
        if (std::ranges::all_of(nbr, [&](const Voxel& d) { return has(space, add(v, d)); })) continue;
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
    coarsen(r.mesh.vertices, r.mesh.triangles, f, &r.mesh.kind);
    return r;
}

}
