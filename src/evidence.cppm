module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.evidence;

import std;
import worldforge.observation;

export namespace wf {

using Voxel = std::array<std::int32_t, 3>;

// Voxel <-> 64-bit key, 21 bits per axis: ±1M voxels (±26 km at 2.5 cm).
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

// Everything else follows from these two: the resolution asked for and the sensor's noise.
struct EvidenceParams {
    float voxel_size = 0.05f;  // metres
    // 1/m: depth std-dev is depth_noise * z^2, as triangulation gives (disparity noise / focal length /
    // baseline). A property of the sensor: the default is Kinect-class (Nguyen et al. 2012: 0.0019).
    float depth_noise = 0.002f;
};

struct Evidence {
    float hits = 0;    // weight of views whose reading ended in this voxel
    float passes = 0;  // weight of views that saw through it
    float sdf = 0;
    float sdf_weight = 0;  // 0: no surface within the band
};

class EvidenceField {
   public:
    explicit EvidenceField(EvidenceParams p = {}) : p_(p) {}

    const EvidenceParams& params() const { return p_; }

    // TSDF band half-width (m): the voxel diagonal, the least that holds the voxel centres on both
    // sides of a surface whatever the ray direction.
    float truncation() const { return std::numbers::sqrt3_v<float> * p_.voxel_size; }
    // Depth (m) at which the noise outgrows the band: readings beyond cannot place a surface, and
    // only clear space up to here. Infinite for a noiseless sensor.
    float max_range() const { return std::sqrt(truncation() / p_.depth_noise); }
    // Weight of a reading at depth z: the probability that it ends in the voxel holding its surface.
    // shortcut: passes carry their reading's weight too, improve with a per-voxel pass likelihood.
    float weight(float z) const {
        return std::erf(p_.voxel_size / (2 * std::numbers::sqrt2_v<float> * p_.depth_noise * z * z));
    }

    void integrate(const View& v) {
        const auto o = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        const float tau = truncation(), far = max_range();
        const float nyquist = p_.voxel_size * std::min(k.fx, k.fy) / 2;  // pixels per half voxel, at 1 m
        for (int y = 0; y < v.depth.height; ++y)
            for (int x = 0; x < v.depth.width; ++x) {
                const float z = v.depth.at(x, y);
                if (z <= 0) continue;  // no reading says nothing, not even "empty"
                // Two rays per voxel at the reading's depth sample the field fully; tallies count
                // views, so denser rays add nothing.
                if (const int stride = int(nyquist / z); stride > 1 && (x % stride || y % stride)) continue;
                const bool surface = z <= far;
                const float zc = surface ? z : far, w = weight(zc);
                const Vec3 e = v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc};
                const Voxel end = voxel_of(e);
                walk(o, e, [&](const Voxel& c) {
                    if (c != end) mark(cell(c), false, w);
                });
                mark(cell(end), surface, w);
                if (!surface) continue;

                Vec3 dir{e[0] - o[0], e[1] - o[1], e[2] - o[2]};
                const float len = std::hypot(dir[0], dir[1], dir[2]);
                for (auto& d : dir) d /= len;
                const float from = std::max(0.f, len - tau), to = len + tau;
                walk(Vec3{o[0] + dir[0] * from, o[1] + dir[1] * from, o[2] + dir[2] * from},
                     Vec3{o[0] + dir[0] * to, o[1] + dir[1] * to, o[2] + dir[2] * to}, [&](const Voxel& c) {
                         const Vec3 m = center(c);
                         const float along = (m[0] - o[0]) * dir[0] + (m[1] - o[1]) * dir[1] + (m[2] - o[2]) * dir[2];
                         const float sd = std::clamp(len - along, -tau, tau);
                         Cell& cl = cell(c);
                         cl.e.sdf = (cl.e.sdf * cl.e.sdf_weight + sd * w) / (cl.e.sdf_weight + w);
                         cl.e.sdf_weight += w;
                     });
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
        auto it = blocks_.find(voxel_key(block_of(v)));
        return it == blocks_.end() ? Evidence{} : (*it->second)[local(v)].e;
    }
    Occupancy state(const Evidence& e) const {
        // Weights are probabilities: observed once a correct reading is more likely than not, then
        // the majority decides.
        if (e.hits + e.passes < .5f) return Occupancy::unknown;
        return e.hits > e.passes ? Occupancy::occupied : Occupancy::free;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }

    std::size_t observed() const { return observed_; }  // voxels with any hit or pass, however weak
    std::size_t blocks() const { return blocks_.size(); }
    int views() const { return view_; }

    // Every observed voxel with its evidence.
    auto cells() const {
        return blocks_ | std::views::transform([](const auto& kv) {
                   const auto& [key, block] = kv;
                   const Voxel b = voxel_unkey(key);
                   const Block* blk = block.get();
                   return std::views::iota(0, N * N * N) | std::views::filter([blk](int i) {
                              const auto& e = (*blk)[i].e;
                              return e.hits + e.passes > 0;
                          }) |
                          std::views::transform([b, blk](int i) {
                              return std::tuple{Voxel{b[0] * N + (i >> 6), b[1] * N + (i >> 3 & 7), b[2] * N + (i & 7)},
                                                (*blk)[i].e};
                          });
               }) |
               std::views::join;
    }

   private:
    struct Cell {
        Evidence e;
        float last_w = 0;  // weight the current view gave this cell; negative: a hit
        std::int32_t last_view = -1;
    };
    static constexpr int N = 8;  // block edge, voxels
    using Block = std::array<Cell, N * N * N>;

    static Voxel block_of(const Voxel& v) { return {v[0] >> 3, v[1] >> 3, v[2] >> 3}; }
    static int local(const Voxel& v) { return (v[0] & 7) << 6 | (v[1] & 7) << 3 | (v[2] & 7); }

    // Rays are coherent: most lookups hit the block of the previous one.
    Cell& cell(const Voxel& v) {
        const auto k = voxel_key(block_of(v));
        if (k != last_key_) {
            auto& b = blocks_[k];
            if (!b) b = std::make_unique<Block>();
            last_ = b.get(), last_key_ = k;
        }
        return (*last_)[local(v)];
    }

    void mark(Cell& c, bool hit, float w) {
        if (c.last_view != view_) {
            if (c.e.hits + c.e.passes == 0) ++observed_;
            c.last_view = view_, c.last_w = hit ? -w : w;
            (hit ? c.e.hits : c.e.passes) += w;
        } else if (hit && c.last_w > 0) {
            c.e.passes -= c.last_w, c.e.hits += w, c.last_w = -w;
        }
    }

    // Amanatides–Woo traversal: f(voxel) for every voxel the segment a-b crosses, a's to b's.
    void walk(const Vec3& a, const Vec3& b, auto&& f) const {
        Voxel v = voxel_of(a);
        const Voxel end = voxel_of(b);
        std::array<int, 3> step{};
        std::array<float, 3> t_max, t_delta;
        for (int i = 0; i < 3; ++i) {
            const float d = b[i] - a[i];
            step[i] = d > 0 ? 1 : d < 0 ? -1 : 0;
            if (!step[i]) {
                t_max[i] = t_delta[i] = std::numeric_limits<float>::infinity();
                continue;
            }
            const float boundary = (v[i] + (step[i] > 0)) * p_.voxel_size;
            t_max[i] = (boundary - a[i]) / d;
            t_delta[i] = p_.voxel_size / std::abs(d);
        }
        while (v != end) {
            f(v);
            const int i = int(std::ranges::min_element(t_max) - t_max.begin());
            if (t_max[i] > 1) break;  // float round-off: stepped past b's voxel
            v[i] += step[i];
            t_max[i] += t_delta[i];
        }
        f(end);
    }

    EvidenceParams p_;
    boost::unordered_flat_map<std::uint64_t, std::unique_ptr<Block>> blocks_;
    std::uint64_t last_key_ = ~0ull;  // no voxel_key has the top bit set
    Block* last_ = nullptr;
    std::size_t observed_ = 0;
    int view_ = 0;
};

}
