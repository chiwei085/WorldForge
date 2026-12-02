// The evidence field: what the observations say about every piece of space.
// Each depth reading is a ray: space it crosses was seen empty, the voxel it ends in was seen
// solid, space behind it and never crossed stays unknown. Raw per-voxel tallies are kept so
// later stages (repair, physics, verification) can apply their own policy to the same evidence.
export module worldforge.evidence;

import std;
import worldforge.observation;

export namespace wf {

using Voxel = std::array<std::int32_t, 3>;

// Voxel <-> 64-bit key, 21 bits per axis: ±1M voxels (±52 km at 5 cm).
inline std::uint64_t voxel_key(const Voxel& v) {
    constexpr std::int64_t B = 1 << 20;
    return std::uint64_t(v[0] + B) << 42 | std::uint64_t(v[1] + B) << 21 | std::uint64_t(v[2] + B);
}
inline Voxel voxel_unkey(std::uint64_t k) {
    constexpr std::int64_t B = 1 << 20;
    constexpr std::uint64_t m = (1u << 21) - 1;
    return {int((k >> 42 & m) - B), int((k >> 21 & m) - B), int((k & m) - B)};
}

enum class Occupancy { unknown, free, occupied };

struct EvidenceParams {
    float voxel_size = 0.05f;  // metres
    float max_range = 4.0f;    // trusted depth (m); farther readings only clear space up to here
    int stride = 2;            // use every stride-th pixel in u and v
    float misses_per_hit = 2;  // passes needed to outweigh one hit (≈ OctoMap's p_hit .7 / p_miss .4)
};

// Tallies count views, not rays: a view adds at most one hit or one pass per voxel,
// and a hit wins over a pass from the same view.
struct Evidence {
    std::uint32_t hits = 0;    // views whose reading ended in this voxel
    std::uint32_t passes = 0;  // views that saw through it
};

class EvidenceField {
public:
    explicit EvidenceField(EvidenceParams p = {}) : p_(p) {}

    const EvidenceParams& params() const { return p_; }

    void integrate(const View& v) {
        const auto o = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        for (int y = 0; y < v.depth.height; y += p_.stride)
            for (int x = 0; x < v.depth.width; x += p_.stride) {
                float z = v.depth.at(x, y);
                if (z <= 0) continue;  // no reading says nothing, not even "empty"
                const bool trusted = z <= p_.max_range;
                const float zc = trusted ? z : p_.max_range;
                trace(o, v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc}, trusted);
            }
        ++view_;
    }

    Voxel voxel_of(const Vec3& p) const {
        return {int(std::floor(p[0] / p_.voxel_size)), int(std::floor(p[1] / p_.voxel_size)),
                int(std::floor(p[2] / p_.voxel_size))};
    }
    Vec3 center(const Voxel& v) const {
        return {(v[0] + .5f) * p_.voxel_size, (v[1] + .5f) * p_.voxel_size, (v[2] + .5f) * p_.voxel_size};
    }

    Evidence evidence(const Voxel& v) const {
        auto it = cells_.find(voxel_key(v));
        return it == cells_.end() ? Evidence{} : it->second.e;
    }
    Occupancy state(const Evidence& e) const {
        if (e.hits + e.passes == 0) return Occupancy::unknown;
        return e.hits * p_.misses_per_hit > e.passes ? Occupancy::occupied : Occupancy::free;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }

    std::size_t observed() const { return cells_.size(); }
    int views() const { return view_; }

    // Every observed voxel with its evidence.
    auto cells() const {
        return cells_ | std::views::transform([](const auto& kv) { return std::pair{voxel_unkey(kv.first), kv.second.e}; });
    }

private:
    struct Cell {
        Evidence e;
        int last_view = -1;
        bool last_hit = false;
    };

    void mark(const Voxel& v, bool hit) {
        Cell& c = cells_[voxel_key(v)];
        if (c.last_view != view_) {
            c.last_view = view_, c.last_hit = hit;
            ++(hit ? c.e.hits : c.e.passes);
        } else if (hit && !c.last_hit) {
            c.last_hit = true, --c.e.passes, ++c.e.hits;
        }
    }

    // Amanatides–Woo walk from o to e: every voxel before e's is passed; e's is hit or passed.
    void trace(const Vec3& o, const Vec3& e, bool hit) {
        Voxel v = voxel_of(o);
        const Voxel end = voxel_of(e);
        std::array<int, 3> step{};
        std::array<float, 3> t_max, t_delta;
        for (int i = 0; i < 3; ++i) {
            const float d = e[i] - o[i];
            step[i] = d > 0 ? 1 : d < 0 ? -1 : 0;
            if (!step[i]) {
                t_max[i] = t_delta[i] = std::numeric_limits<float>::infinity();
                continue;
            }
            const float boundary = (v[i] + (step[i] > 0)) * p_.voxel_size;
            t_max[i] = (boundary - o[i]) / d;
            t_delta[i] = p_.voxel_size / std::abs(d);
        }
        while (v != end) {
            mark(v, false);
            const int i = int(std::ranges::min_element(t_max) - t_max.begin());
            if (t_max[i] > 1) break;  // float round-off: stepped past e's voxel
            v[i] += step[i];
            t_max[i] += t_delta[i];
        }
        mark(end, hit);
    }

    EvidenceParams p_;
    // ponytail: one hash entry per voxel; switch to a blocked/VDB tree when scenes outgrow RAM
    std::unordered_map<std::uint64_t, Cell> cells_;
    int view_ = 0;
};

}  // namespace wf
