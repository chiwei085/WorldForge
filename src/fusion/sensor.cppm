export module worldforge.sensor;

import std;
import worldforge.observation;

export namespace wf {

using Voxel = std::array<std::int32_t, 3>;

// Keys use 21 bits per axis; coordinates must be in [-2^20, 2^20).
inline std::uint64_t voxel_key(const Voxel& v) {
    constexpr std::int64_t B = 1 << 20;
    for (int x : v)
        if (x < -B || x >= B) throw std::out_of_range("voxel coordinate exceeds the spatial key range");
    return std::uint64_t(v[0] + B) << 42 | std::uint64_t(v[1] + B) << 21 | std::uint64_t(v[2] + B);
}
inline Voxel voxel_unkey(std::uint64_t k) {
    constexpr std::int64_t B = 1 << 20;
    constexpr std::uint64_t m = (1u << 21) - 1;
    return {int((k >> 42 & m) - B), int((k >> 21 & m) - B), int((k & m) - B)};
}

struct EvidenceParams {
    float voxel_size = 0.05f;                 // metres
    float depth_noise = default_depth_noise;  // 1/m
    // m: farther readings are ignored, even as free space; set it to the sensor's rated range when it reports
    // phantom depths beyond that.
    float max_depth = std::numeric_limits<float>::infinity();
};

// Octree cells of 2^level finest voxels.
class Lattice {
   public:
    static constexpr int max_level = 5;          // free-space octants up to 32 finest cells across
    static constexpr int max_surface_level = 3;  // surface scales within each spatial hierarchy

    explicit Lattice(float voxel_size) {
        for (int l = 0; l <= max_level; ++l) sizes_[l] = std::ldexp(voxel_size, l);
    }

    inline float size(int level = 0) const { return sizes_[level]; }
    inline float truncation(int level = 0) const { return std::numbers::sqrt3_v<float> * size(level); }
    inline Voxel voxel_of(const Vec3& p) const {
        Voxel v;
        for (int k = 0; k < 3; ++k) {
            const float x = std::floor(p[k] / size());
            if (!(x >= -(1 << 20) && x < (1 << 20)))
                throw std::out_of_range("point exceeds the voxel coordinate range");
            v[k] = int(x);
        }
        return v;
    }
    inline Vec3 center(const Voxel& v, int level = 0) const {
        const float half = float(1 << level) / 2;
        return {(v[0] + half) * size(), (v[1] + half) * size(), (v[2] + half) * size()};
    }
    inline Vec3 lower(const Voxel& v) const { return {v[0] * size(), v[1] * size(), v[2] * size()}; }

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
            const float boundary = (v[i] + (step[i] > 0)) * size();
            t_max[i] = (boundary - a[i]) / d;
            t_delta[i] = size() / std::abs(d);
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

   private:
    std::array<float, max_level + 1> sizes_;
};

// What a depth reading can resolve: its trusted range, its weight and the cell size that fits it.
class SensorModel : public Lattice {
   public:
    explicit SensorModel(EvidenceParams p = {}) : Lattice(p.voxel_size), p_(p) {
        if (!std::isfinite(p.voxel_size) || p.voxel_size <= 0 || !std::isfinite(p.depth_noise) || p.depth_noise < 0 ||
            !(p.max_depth > 0))
            throw std::invalid_argument("invalid evidence parameters");
    }

    const EvidenceParams& params() const { return p_; }
    inline float noise(const View& v) const { return v.depth_noise.value_or(p_.depth_noise); }
    inline float max_range(const View& v, int level) const {
        return std::min(v.max_depth.value_or(p_.max_depth), std::sqrt(truncation(level) / noise(v)));
    }
    inline float max_range(const View& v) const { return max_range(v, max_surface_level); }
    inline bool valid_depth(const View& v, float z) const {
        return v.valid_depth(z) && (v.max_depth || z <= p_.max_depth);
    }
    // Weight of a reading at depth z: the probability that its error stays within a voxel.
    inline float weight(float z, float noise, int level = 0) const {
        return std::erf(size(level) / (2 * std::numbers::sqrt2_v<float> * noise * z * z));
    }

    inline int measurement_level(const View& v, float z) const {
        const float sigma = noise(v) * z * z;
        int level = footprint_level(v, z);
        while (level < max_surface_level && sigma > truncation(level)) ++level;
        return level;
    }
    inline int footprint_level(const View& v, float z) const {
        const float footprint = z / std::min(v.intrinsics.fx, v.intrinsics.fy);
        int level = 0;
        while (level < max_surface_level && size(level + 1) <= footprint) ++level;
        return level;
    }

   private:
    EvidenceParams p_;
};

}
