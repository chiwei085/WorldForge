module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.reconstruction;

import std;
import worldforge.geometry;
import worldforge.mesh;
import worldforge.evidence;
import worldforge.contour;
import worldforge.simplify;

export namespace wf {

struct Reconstruction {
    Mesh mesh;
    std::optional<float> floor;  // metres, to within half a voxel
};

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

// Below-floor readings are treated as reflections; unreachable free space is discarded, and free space
// thinner than 3 voxels is closed. `ceiling_z` (m) defaults to the nearest observed one across the open floor plan.
Reconstruction reconstruct(const EvidenceField& f, std::span<const Vec3> cameras, std::optional<float> ceiling_z = {}) {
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

    // Preserve camera positions as free seeds during morphological opening.
    {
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
        if (ceiling_z) {
            for (auto [k, z] : column_top) ceiling.emplace(k, int(std::floor(*ceiling_z / s)));
        } else {
            int eye = std::numeric_limits<int>::min();
            for (const auto& c : cameras) eye = std::max(eye, f.voxel_of(c)[2]);
            for (auto [k, z] : column_top) {
                Voxel v = voxel_unkey(k);
                v[2] = z + 1;
                if (v[2] > eye && f.state(v) == occupied) ceiling.emplace(k, v[2]), queue.push_back(k);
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
            if (it == ceiling.end()) continue;  // no seen ceiling connects: left as observed
            Voxel v = voxel_unkey(k);
            for (v[2] = z + 1; v[2] < it->second && f.state(v) == unknown; ++v[2]) space.insert(voxel_key(v));
        }
    }

    // Everything outside carved free space is inside, so unknown regions close the surface.
    Contour contour;
    for (auto k : space.keys()) {
        const Voxel v = voxel_unkey(k);
        if (!std::ranges::all_of(nbr, [&](const Voxel& d) { return has(space, add(v, d)); }))
            contour.add_cubes_around(v);
    }
    auto inside = [&](const Voxel& v) { return !has(space, v); };
    Mesh& m = r.mesh;
    // Per vertex: placed by the distance, or its inside corner was measured; and whether that corner is solid.
    std::vector<std::uint8_t> seen, solid;
    contour.extract(
        m,
        [&](const Voxel& c) {
            int index = 0;
            for (int i = 0; i < 8; ++i) index |= inside(Contour::corner(c, i)) << i;
            return index;
        },
        [&](Voxel a, Voxel b) {
            if (inside(a)) std::swap(a, b);  // a outside, b inside
            const auto da = f.distance(a), db = f.distance(b);
            // Clamp the TSDF zero to the edge; use its midpoint if distance does not decrease inward.
            const bool measured = da && db && *da > *db;
            solid.push_back(under(b) ? f.state(b) != unknown : f.state(b) == occupied);
            seen.push_back(measured || solid.back());
            return between(f.center(a), f.center(b), measured ? std::clamp(*da / (*da - *db), 0.f, 1.f) : .5f);
        },
        [&](const std::array<int, 3>& t) {
            m.kind.push_back(seen[t[0]] && seen[t[1]] && seen[t[2]] ? FaceKind::observed : FaceKind::inferred);
        });
    // Surfaces against unseen space plug holes in measured ones (Curless and Levoy, 1996). A closed piece without any
    // measured surface plugs none: it is a pocket that no ray crossed, or a gap closed above, left floating in the room.
    const auto component = components(m);
    std::vector<std::uint8_t> supported(m.vertices.size());
    for (std::size_t i = 0; i < solid.size(); ++i)
        if (solid[i]) supported[component[i]] = true;
    keep_triangles(m, [&](std::size_t i) { return supported[component[m.triangles[i][0]]]; });
    coarsen(m, f);
    return r;
}

}
