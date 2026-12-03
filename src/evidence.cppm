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

// What the views say about a voxel's centre, each view counted by its reading's weight.
struct Evidence {
    float front = 0;       // views that saw the centre in front of their surface
    float behind = 0;      // views that saw it at or behind their surface, within the band
    float sdf = 0;         // m: mean distance to the surface over the views that had it within the band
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
    // Weight of a reading at depth z: the probability that its error stays within a voxel.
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
                // Two rays per voxel at the reading's depth sample the field fully; a view measures
                // a voxel once, so denser rays add nothing.
                if (const int stride = int(nyquist / z); stride > 1 && (x % stride || y % stride)) continue;
                const bool surface = z <= far;
                const float zc = surface ? z : far, w = weight(zc);
                const Vec3 e = v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc};
                Vec3 dir{e[0] - o[0], e[1] - o[1], e[2] - o[2]};
                const float len = std::hypot(dir[0], dir[1], dir[2]);
                for (auto& d : dir) d /= len;
                // Before the band the surface is at least tau away; past it the ray says nothing.
                const float reach = surface ? len + tau : len;
                walk(o, Vec3{o[0] + dir[0] * reach, o[1] + dir[1] * reach, o[2] + dir[2] * reach}, [&](const Voxel& c) {
                    const Vec3 m = center(c), d{m[0] - o[0], m[1] - o[1], m[2] - o[2]};
                    const float along = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
                    const float off = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along;
                    sample(cell(c), surface ? std::clamp(len - along, -tau, tau) : tau, w, off);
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
        return it == blocks_.end() ? Evidence{} : read((*it->second)[local(v)]);
    }
    // Observed once a correct reading is more likely than not (weights are probabilities); then the
    // side most views saw the centre on: the sign of the median distance, which stray readings that
    // overshoot (reflections) cannot drag the way they drag a mean.
    Occupancy state(const Evidence& e) const {
        if (e.front + e.behind < .5f) return Occupancy::unknown;
        return e.front > e.behind ? Occupancy::free : Occupancy::occupied;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }

    std::size_t observed() const { return observed_; }  // voxels with any measurement, however weak
    std::size_t blocks() const { return blocks_.size(); }
    int views() const { return view_; }

    // Every observed voxel with its evidence.
    auto cells() const {
        return blocks_ | std::views::transform([](const auto& kv) {
                   const auto& [key, block] = kv;
                   const Voxel b = voxel_unkey(key);
                   const Block* blk = block.get();
                   return std::views::iota(0, N * N * N) |
                          std::views::filter([blk](int i) { return (*blk)[i].e.front + (*blk)[i].e.behind > 0; }) |
                          std::views::transform([b, blk](int i) {
                              return std::tuple{Voxel{b[0] * N + (i >> 6), b[1] * N + (i >> 3 & 7), b[2] * N + (i & 7)},
                                                read((*blk)[i])};
                          });
               }) |
               std::views::join;
    }

   private:
    struct Cell {
        Evidence e;                    // sdf holds the weighted sum until read
        float off = 0, sd = 0, w = 0;  // the latest view's sample: squared ray-to-centre distance, value, weight
        std::int32_t view = -1;
    };
    static Evidence read(const Cell& c) {
        Evidence e = c.e;
        if (e.sdf_weight > 0) e.sdf /= e.sdf_weight;
        return e;
    }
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

    // A view measures a voxel once, by the ray passing nearest its centre: one that only clips a
    // corner says little about the centre.
    void sample(Cell& c, float sd, float w, float off) {
        const float tau = truncation();
        auto add = [&](float sd, float w) {
            (sd > 0 ? c.e.front : c.e.behind) += w;
            if (sd < tau) c.e.sdf += w * sd, c.e.sdf_weight += w;
        };
        if (c.view == view_) {
            if (off >= c.off) return;
            add(c.sd, -c.w);
        } else if (c.e.front + c.e.behind == 0) {
            ++observed_;
        }
        c.view = view_, c.off = off, c.sd = sd, c.w = w;
        add(sd, w);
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
