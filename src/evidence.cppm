module;
#include <boost/unordered/unordered_flat_map.hpp>

export module worldforge.evidence;

import std;
import worldforge.observation;

export namespace wf {

using Voxel = std::array<std::int32_t, 3>;

// Keys use 21 bits per axis; coordinates must be in [-2^20, 2^20).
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
    // 1/m: depth standard deviation is depth_noise * z^2; default approximates Kinect noise
    // (Nguyen et al. 2012: 0.0019).
    float depth_noise = 0.002f;
};

// Each view contributes at most one probability-weighted vote per voxel centre.
struct Evidence {
    float front = 0;       // views that saw the centre in front of their surface
    float behind = 0;      // views that saw it at or behind their surface, within the band
    float sdf = 0;         // m: mean distance to the surface over the views that had it within the band
    float sdf_weight = 0;  // sum of the readings' inverse variances, 1/z^4 up to the noise constant; 0: none
};

class EvidenceField {
   public:
    explicit EvidenceField(EvidenceParams p = {}) : p_(p) {}

    const EvidenceParams& params() const { return p_; }

    // TSDF band half-width (m): a voxel diagonal covers centres on both sides of any surface orientation.
    float truncation() const { return std::numbers::sqrt3_v<float> * p_.voxel_size; }
    // Depth limit (m): farther readings only clear space up to this range; infinite for a noiseless sensor.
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
                if (z <= 0) continue;  // Missing depth is not evidence of free space.
                // Sample two rays per voxel at the measured depth; denser rays cannot add votes within a view.
                if (const int stride = int(nyquist / z); stride > 1 && (x % stride || y % stride)) continue;
                const bool surface = z <= far;
                // Inverse-variance distance weights scale as 1/z^4; the sensor noise constant cancels.
                const float zc = surface ? z : far, w = weight(zc), iv = 1 / (zc * zc * zc * zc);
                const Vec3 e = v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc};
                Vec3 dir{e[0] - o[0], e[1] - o[1], e[2] - o[2]};
                const float len = std::hypot(dir[0], dir[1], dir[2]);
                for (auto& d : dir) d /= len;
                // A ray provides no evidence beyond the surface's truncation band.
                const float reach = surface ? len + tau : len;
                walk(o, Vec3{o[0] + dir[0] * reach, o[1] + dir[1] * reach, o[2] + dir[2] * reach}, [&](const Voxel& c) {
                    const Vec3 m = center(c), d{m[0] - o[0], m[1] - o[1], m[2] - o[2]};
                    const float along = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
                    const float off = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along;
                    sample(cell(c), surface ? std::clamp(len - along, -tau, tau) : tau, w, iv, off);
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
    // Require at least 0.5 total vote weight, then use the weighted median sign to resist reflections.
    Occupancy state(const Evidence& e) const {
        if (e.front + e.behind < .5f) return Occupancy::unknown;
        return e.front > e.behind ? Occupancy::free : Occupancy::occupied;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }
    // Signed distance (m): band mean, +truncation() for carved free space, or nullopt without either.
    std::optional<float> distance(const Evidence& e) const {
        if (e.sdf_weight > 0) return e.sdf;
        if (state(e) == Occupancy::free) return truncation();
        return std::nullopt;
    }
    std::optional<float> distance(const Voxel& v) const { return distance(evidence(v)); }

    std::size_t observed() const { return observed_; }  // voxels with any measurement, however weak
    std::size_t blocks() const { return blocks_.size(); }
    int views() const { return view_; }

    // Lazy range over measured voxels, including those below the state() threshold; borrows this field.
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
        Evidence e;  // sdf holds the weighted sum until read
        // The latest view's sample: squared ray-to-centre distance, value, vote weight, inverse variance.
        float off = 0, sd = 0, w = 0, iv = 0;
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

    // Coherent rays usually reuse the previous block.
    Cell& cell(const Voxel& v) {
        const auto k = voxel_key(block_of(v));
        if (k != last_key_) {
            auto& b = blocks_[k];
            if (!b) b = std::make_unique<Block>();
            last_ = b.get(), last_key_ = k;
        }
        return (*last_)[local(v)];
    }

    // Keep one ray per view per voxel; the nearest to its centre best represents the voxel.
    void sample(Cell& c, float sd, float w, float iv, float off) {
        const float tau = truncation();
        auto add = [&](float sd, float w, float iv) {
            (sd > 0 ? c.e.front : c.e.behind) += w;
            if (sd < tau) c.e.sdf += iv * sd, c.e.sdf_weight += iv;
        };
        if (c.view == view_) {
            if (off >= c.off) return;
            add(c.sd, -c.w, -c.iv);
        } else if (c.e.front + c.e.behind == 0) {
            ++observed_;
        }
        c.view = view_, c.off = off, c.sd = sd, c.w = w, c.iv = iv;
        add(sd, w, iv);
    }

    // Amanatides–Woo traversal, including both endpoint voxels in a-to-b order.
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
