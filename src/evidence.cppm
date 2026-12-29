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
    for (int x : v)
        if (x < -B || x >= B) throw std::out_of_range("voxel coordinate exceeds the spatial key range");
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
    // m: farther readings are ignored, even as free space; set it to the sensor's rated range when it reports
    // phantom depths beyond that.
    float max_depth = std::numeric_limits<float>::infinity();
};

// Each view contributes at most one probability-weighted vote per voxel centre.
struct Evidence {
    float front = 0;       // views that saw the centre in front of their surface
    float behind = 0;      // views that saw it at or behind their surface, within the band
    float sdf = 0;         // m: mean distance to the surface over the views that had it within the band
    float sdf_weight = 0;  // sum of the readings' inverse variances; 0: none
    float surface = 0;     // weighted views measuring a surface inside the voxel, away from its centre
    float clear = 0;       // weighted views seeing through that surface's location
    float span = 0;        // m: spread of the supporting camera positions
    Vec3 gradient{};       // derivative of the signed distance in world coordinates
    int level = 0;         // leaf edge = 2^level finest voxels
    bool interpolated = false;
};

namespace detail {

struct DepthSpan {
    float lo = std::numeric_limits<float>::infinity(), hi = 0, safe = std::numeric_limits<float>::infinity();
    bool complete = false;
};

// Conservative min/max queries; a tile intersecting the rectangle may include extra pixels.
class DepthPyramid {
   public:
    DepthPyramid(const View& v, float far, float clear_far, float noise, auto valid) {
        Level base{v.depth.width, v.depth.height, {}};
        base.data.resize(std::size_t(base.w) * base.h);
        for (int y = 0; y < base.h; ++y)
            for (int x = 0; x < base.w; ++x) {
                const float z = v.depth.at(x, y);
                if (valid(z)) {
                    const float d = z <= far ? z : clear_far;
                    base.data[std::size_t(y) * base.w + x] = {d, d, d - 2 * noise * d * d, true};
                }
            }
        const int stride = base.w + 1;
        invalid_.resize(std::size_t(stride) * (base.h + 1));
        for (int y = 0; y < base.h; ++y) {
            std::uint32_t row = 0;
            for (int x = 0; x < base.w; ++x) {
                row += !base.data[std::size_t(y) * base.w + x].complete;
                invalid_[std::size_t(y + 1) * stride + x + 1] = invalid_[std::size_t(y) * stride + x + 1] + row;
            }
        }
        levels_.push_back(std::move(base));
        while (levels_.back().w > 1 || levels_.back().h > 1) {
            const auto& prev = levels_.back();
            Level next{(prev.w + 1) / 2, (prev.h + 1) / 2, {}};
            next.data.resize(std::size_t(next.w) * next.h);
            for (int y = 0; y < next.h; ++y)
                for (int x = 0; x < next.w; ++x) {
                    auto& d = next.data[std::size_t(y) * next.w + x];
                    d.complete = true;
                    for (int j = 0; j < 2; ++j)
                        for (int i = 0; i < 2; ++i) {
                            const int u = 2 * x + i, w = 2 * y + j;
                            if (u < prev.w && w < prev.h) merge(d, prev.data[std::size_t(w) * prev.w + u]);
                        }
                }
            levels_.push_back(std::move(next));
        }
    }

    float farthest() const { return levels_.back().data.empty() ? 0 : levels_.back().data.front().hi; }

    DepthSpan query(int x0, int y0, int x1, int y1) const {
        const int span = std::min(x1 - x0 + 1, y1 - y0 + 1);
        int level = std::min(int(levels_.size()) - 1, int(std::bit_width(unsigned(span))) - 1);
        const auto& l = levels_[level];
        DepthSpan out;
        for (int y = y0 >> level; y <= y1 >> level; ++y)
            for (int x = x0 >> level; x <= x1 >> level; ++x) merge(out, l.data[std::size_t(y) * l.w + x]);
        const int stride = levels_.front().w + 1;
        auto prefix = [&](int x, int y) { return invalid_[std::size_t(y) * stride + x]; };
        out.complete = prefix(x1 + 1, y1 + 1) + prefix(x0, y0) == prefix(x0, y1 + 1) + prefix(x1 + 1, y0);
        return out;
    }

   private:
    struct Level {
        int w, h;
        std::vector<DepthSpan> data;
    };
    static void merge(DepthSpan& a, const DepthSpan& b) {
        a.lo = std::min(a.lo, b.lo), a.hi = std::max(a.hi, b.hi), a.safe = std::min(a.safe, b.safe),
        a.complete &= b.complete;
    }
    std::vector<Level> levels_;
    std::vector<std::uint32_t> invalid_;
};

struct BoxObservation {
    float near_z, far_z;
    DepthSpan depth;
};

struct ProjectedView {
    const View& view;
    Pose camera_from_world;
    DepthPyramid pyramid;

    std::optional<BoxObservation> box(const Vec3& lower, float side) const {
        float z0 = std::numeric_limits<float>::infinity(), z1 = -z0, x0 = z0, x1 = -z0, y0 = z0, y1 = -z0;
        const auto& k = view.intrinsics;
        for (int i = 0; i < 8; ++i) {
            const auto p = camera_from_world * Vec3{lower[0] + (i & 1) * side, lower[1] + (i >> 1 & 1) * side,
                                                    lower[2] + (i >> 2 & 1) * side};
            z0 = std::min(z0, p[2]), z1 = std::max(z1, p[2]);
            if (p[2] <= 0) continue;
            const float x = k.fx * p[0] / p[2] + k.cx, y = k.fy * p[1] / p[2] + k.cy;
            x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
        }
        if (z1 <= 0) return std::nullopt;
        const int w = view.depth.width, h = view.depth.height;
        if (z0 <= 0) x0 = y0 = -.5f, x1 = w - .5f, y1 = h - .5f;
        if (x1 < -.5f || y1 < -.5f || x0 > w - .5f || y0 > h - .5f) return std::nullopt;
        const bool complete = z0 > 0 && x0 >= -.5f && y0 >= -.5f && x1 <= w - .5f && y1 <= h - .5f;
        const int u0 = int(std::clamp(x0 + .5f, 0.f, float(w - 1))), u1 = int(std::clamp(x1 + .5f, 0.f, float(w - 1))),
                  v0 = int(std::clamp(y0 + .5f, 0.f, float(h - 1))), v1 = int(std::clamp(y1 + .5f, 0.f, float(h - 1)));
        auto d = pyramid.query(u0, v0, u1, v1);
        if (d.hi == 0) return std::nullopt;
        d.complete &= complete;
        return BoxObservation{z0, z1, d};
    }
};

}

class EvidenceField {
   public:
    explicit EvidenceField(EvidenceParams p = {}) : p_(p) {
        if (!std::isfinite(p.voxel_size) || p.voxel_size <= 0 || !std::isfinite(p.depth_noise) || p.depth_noise < 0 ||
            !(p.max_depth > 0))
            throw std::invalid_argument("invalid evidence parameters");
    }

    const EvidenceParams& params() const { return p_; }

    static EvidenceField measurement_model(EvidenceParams p) {
        EvidenceField field(p);
        field.adaptive_ = true;
        return field;
    }

    static constexpr int max_level = 5;          // free-space octants up to 32 finest cells across
    static constexpr int max_surface_level = 3;  // surface scales within each spatial hierarchy

    float size(int level = 0) const { return std::ldexp(p_.voxel_size, level); }
    float truncation(int level = 0) const { return std::numbers::sqrt3_v<float> * size(level); }
    float max_range(float noise) const {
        return std::min(p_.max_depth, std::sqrt(truncation(adaptive_ ? max_surface_level : 0) / noise));
    }
    float max_range() const { return max_range(p_.depth_noise); }
    float noise(const View& v) const { return v.depth_noise.value_or(p_.depth_noise); }
    float max_range(const View& v, int level) const {
        return std::min(v.max_depth.value_or(p_.max_depth), std::sqrt(truncation(level) / noise(v)));
    }
    float max_range(const View& v) const { return max_range(v, adaptive_ ? max_surface_level : 0); }
    bool valid_depth(const View& v, float z) const { return v.valid_depth(z) && (v.max_depth || z <= p_.max_depth); }
    // Weight of a reading at depth z: the probability that its error stays within a voxel.
    float weight(float z, float noise, int level = 0) const {
        return std::erf(size(level) / (2 * std::numbers::sqrt2_v<float> * noise * z * z));
    }
    float weight(float z) const { return weight(z, p_.depth_noise); }

    int measurement_level(const View& v, float z) const {
        if (!adaptive_) return 0;
        const float sigma = noise(v) * z * z;
        int level = footprint_level(v, z);
        while (level < max_surface_level && sigma > truncation(level)) ++level;
        return level;
    }

    // Plan all leaf sizes before integrating, so recording order cannot change the spatial partition.
    std::vector<Vec3> allocate(const std::function<std::generator<View>()>& views) {
        if (view_ || !roots_.empty()) throw std::invalid_argument("adaptive allocation requires an empty field");
        adaptive_ = true;
        std::vector<Vec3> cameras;
        for (const View& v : views()) {
            if (v.depth.empty()) continue;
            const auto p = project(v);
            if (p.pyramid.farthest() == 0) continue;
            cameras.push_back(v.world_from_camera.translation());
            const auto [lo, hi] = root_bounds(p);
            for (int x = lo[0]; x <= hi[0]; ++x)
                for (int y = lo[1]; y <= hi[1]; ++y)
                    for (int z = lo[2]; z <= hi[2]; ++z) {
                        const Voxel root{x, y, z}, origin = scaled(root, max_level);
                        const auto b = p.box(lower(origin), size(max_level));
                        if (!b || outside(v, *b)) continue;
                        plan(p, root_node(root), origin, max_level, *b);
                    }
            seed_ray(v, [&](const Voxel& cell) { ensure(cell, 0); });
        }
        compact_plan();
        return cameras;
    }

    void integrate_adaptive(const std::function<std::generator<View>()>& views) {
        if (!adaptive_ || view_) throw std::invalid_argument("allocate adaptive leaves before integration");
        for (const View& v : views()) {
            if (!v.depth.empty()) {
                const auto p = project(v);
                const auto eye = v.world_from_camera.translation();
                const auto& k = v.intrinsics;
                const float n = noise(v), nyquist = size() * std::min(k.fx, k.fy) / 2;
                for (int y = 0; y < v.depth.height; ++y)
                    for (int x = 0; x < v.depth.width; ++x) {
                        const float z = v.depth.at(x, y);
                        if (!valid_depth(v, z)) continue;
                        const int stride =
                            int(std::min(nyquist / z, float(std::max(v.depth.width, v.depth.height) + 1)));
                        if (stride > 1 && (x % stride || y % stride)) continue;
                        const bool trusted = z <= max_range(v);
                        const int native = measurement_level(v, trusted ? z : max_range(v, 0));
                        const float far = trusted ? max_range(v, native) : max_range(v, 0);
                        const bool surface = trusted && z <= far;
                        const float zc = surface ? z : far, sigma = std::max(n, 1e-6f) * zc * zc;
                        const float iv = 1 / (sigma * sigma);
                        const auto endpoint =
                            v.world_from_camera * Vec3{(x - k.cx) * zc / k.fx, (y - k.cy) * zc / k.fy, zc};
                        Vec3 dir{endpoint[0] - eye[0], endpoint[1] - eye[1], endpoint[2] - eye[2]};
                        const float len = std::hypot(dir[0], dir[1], dir[2]);
                        if (!(len > 0)) continue;
                        for (float& d : dir) d /= len;
                        const float reach = surface ? len + truncation(native) : len;
                        std::optional<Vec3> gradient;
                        std::array<float, max_level + 1> weights;
                        for (int l = 0; l <= max_level; ++l) weights[l] = weight(zc, n, std::max(l, native));
                        walk_adaptive(eye,
                                      Vec3{eye[0] + dir[0] * reach, eye[1] + dir[1] * reach, eye[2] + dir[2] * reach},
                                      [&](const Location& loc) {
                                          if (loc.index == invalid || (!nodes_[loc.index].active && loc.level)) return;
                                          const Vec3 c = center(loc.origin, loc.level),
                                                     d{c[0] - eye[0], c[1] - eye[1], c[2] - eye[2]};
                                          const float along = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
                                          const float tau = truncation(loc.level), delta = len - along;
                                          if (surface && native > loc.level &&
                                              delta < -tau - std::numbers::sqrt3_v<float> * size(loc.level) / 2)
                                              return;
                                          const float sd = surface ? std::clamp(delta, -tau, tau) : tau;
                                          const bool fallback =
                                              native > loc.level &&
                                              !(delta > tau + 2 * n * zc * zc &&
                                                footprint_level(v, std::max(0.f, along * zc / len)) <= loc.level);
                                          const auto& prev = read_data(loc.index);
                                          if (fallback && measured(prev.e) && !prev.fallback) return;
                                          const float off = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - along * along;
                                          if (prev.view == view_ && (fallback || !prev.fallback) && off >= prev.off)
                                              return;
                                          auto& cell = write_data(loc.index);
                                          if (loc.level && sd >= tau) {
                                              if (std::abs(cell.clear_view) != view_ + 1) {
                                                  const auto b = p.box(lower(loc.origin), size(loc.level));
                                                  cell.clear_view = (b && b->depth.complete ? 1 : -1) * (view_ + 1);
                                              }
                                              if (cell.clear_view < 0) return;
                                          }
                                          if (loc.level && surface && sd < tau && !gradient)
                                              gradient = depth_gradient(v, x, y, z, native, len / zc);
                                          sample(cell, sd, weights[loc.level], iv, off, loc.level,
                                                 loc.level && gradient ? *gradient : Vec3{}, fallback);
                                      });
                    }
            }
            ++view_;
        }
    }

    void integrate(const View& v) {
        if (adaptive_) throw std::invalid_argument("adaptive integration requires replaying observations");
        reset_surface_evidence();
        const auto o = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        const float n = noise(v), tau = truncation(), far = max_range(v);
        const float nyquist = p_.voxel_size * std::min(k.fx, k.fy) / 2;  // pixels per half voxel, at 1 m
        for (int y = 0; y < v.depth.height; ++y)
            for (int x = 0; x < v.depth.width; ++x) {
                const float z = v.depth.at(x, y);
                if (!valid_depth(v, z)) continue;
                // Sample two rays per voxel at the measured depth; denser rays cannot add votes within a view.
                if (const int stride = int(nyquist / z); stride > 1 && (x % stride || y % stride)) continue;
                const bool surface = z <= far;
                const float zc = surface ? z : far, w = weight(zc, n);
                // A finite variance floor permits noiseless synthetic observations.
                const float sigma = std::max(n, 1e-6f) * zc * zc, iv = 1 / (sigma * sigma);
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

    // After integrating all views, test measured surface locations inside voxels whose centres are free or unknown. Replay the views
    // to count both support and contradiction at the same location, including views recorded before it.
    void refine(const std::function<std::generator<View>()>& views) {
        reset_surface_evidence();
        struct Candidate {
            Vec3 point{}, mean_eye{};
            float offset = std::numeric_limits<float>::infinity();
            float support = 0, clear = 0, variance = 0;
            int level = 0;
        };
        boost::unordered_flat_map<std::uint64_t, Candidate> candidates;
        for (const View& v : views()) {
            const float n = noise(v);
            for (int y = 0; y < v.depth.height; ++y)
                for (int x = 0; x < v.depth.width; ++x) {
                    const float z = v.depth.at(x, y);
                    if (!valid_depth(v, z) || z > max_range(v)) continue;
                    const Vec3 p = *v.point(x, y);
                    auto loc = locate(voxel_of(p));
                    if (adaptive_ && loc.index == invalid) continue;
                    if (!adaptive_) loc.origin = voxel_of(p), loc.level = 0;
                    if (adaptive_) nodes_[loc.index].surface_near = true;
                    const float s = size(loc.level), half = s / 2;
                    if (n * z * z > half || measurement_level(v, z) > loc.level) continue;
                    const auto e = loc.index == invalid ? Evidence{} : read(read_data(loc.index), loc.level);
                    if (state(e) == Occupancy::occupied || (e.sdf_weight > 0 && e.sdf <= half)) continue;
                    const auto centre = center(loc.origin, loc.level);
                    const int stride = 1 << loc.level;
                    Voxel sub{};
                    Vec3 middle{};
                    for (int k = 0; k < 3; ++k) {
                        const bool upper = p[k] >= centre[k];
                        sub[k] = 2 * loc.origin[k] + (upper ? stride : 0);
                        middle[k] = centre[k] + (upper ? s / 4 : -s / 4);
                    }
                    const float off = std::hypot(p[0] - middle[0], p[1] - middle[1], p[2] - middle[2]);
                    auto& c = candidates[voxel_key(sub)];
                    if (off < c.offset || (off == c.offset && p < c.point))
                        c.point = p, c.offset = off, c.level = loc.level;
                }
        }
        if (candidates.empty()) return;
        for (const View& v : views()) {
            if (v.depth.empty()) continue;
            const auto camera_from_world = v.world_from_camera.inverse();
            const auto eye = v.world_from_camera.translation();
            const auto& k = v.intrinsics;
            const float n = noise(v);
            for (auto& [key, c] : candidates) {
                const auto p = camera_from_world * c.point;
                const float s = size(c.level), half = s / 2;
                const float far = std::min(max_range(v, c.level), std::sqrt(half / n));
                if (p[2] <= 0 || p[2] > far || measurement_level(v, p[2]) > c.level) continue;
                const float u = k.fx * p[0] / p[2] + k.cx, w = k.fy * p[1] / p[2] + k.cy;
                if (u <= -.5f || w <= -.5f || u >= v.depth.width - .5f || w >= v.depth.height - .5f) continue;
                const int x = int(std::lround(u)), y = int(std::lround(w));
                if (std::hypot((x - u) * p[2] / k.fx, (y - w) * p[2] / k.fy) > half) continue;
                const float z = v.depth.at(x, y);
                if (!valid_depth(v, z)) continue;
                const float delta = z - p[2], tol = std::clamp(2 * n * p[2] * p[2], s / 4, half);
                const float confidence = weight(p[2], n, c.level);
                if (delta > tol)
                    c.clear += confidence;
                else if (std::abs(delta) <= tol && z <= far) {
                    const float total = c.support + confidence;
                    // Weighted spatial variance discounts repeated measurements from the same location.
                    for (int k = 0; k < 3; ++k) {
                        const float delta = eye[k] - c.mean_eye[k];
                        c.variance += confidence * c.support / total * delta * delta;
                        c.mean_eye[k] += delta * confidence / total;
                    }
                    c.support = total;
                }
            }
        }
        for (const auto& [key, c] : candidates) {
            if (c.support < 1 || c.support <= c.clear) continue;
            const float span = 2 * std::sqrt(c.variance / c.support);
            if (span < size(c.level)) continue;
            const auto index = ensure(voxel_of(c.point), c.level);
            auto& e = write_data(index).e;
            if (c.support - c.clear <= e.surface - e.clear) continue;
            if (e.surface == 0) {
                refined_.push_back(index);
                if (!measured(e)) ++observed_;
            }
            e.surface = c.support, e.clear = c.clear, e.span = span;
        }
    }

    Voxel voxel_of(const Vec3& p) const {
        Voxel v;
        for (int k = 0; k < 3; ++k) {
            const float x = std::floor(p[k] / size());
            if (!(x >= -(1 << 20) && x < (1 << 20)))
                throw std::out_of_range("point exceeds the voxel coordinate range");
            v[k] = int(x);
        }
        return v;
    }
    Vec3 center(const Voxel& v, int level = 0) const {
        const float half = float(1 << level) / 2;
        return {(v[0] + half) * size(), (v[1] + half) * size(), (v[2] + half) * size()};
    }

    Evidence evidence(const Voxel& v) const {
        const auto loc = locate(v);
        return loc.index == invalid ? Evidence{} : interpolate(read(read_data(loc.index), loc.level), loc.origin, v);
    }
    int level_at(const Voxel& v) const {
        const auto loc = locate(v);
        return loc.index == invalid || !measured(read_data(loc.index).e) ? 0 : loc.level;
    }
    int resolution_level_at(const Vec3& p) const {
        const auto v = voxel_of(p);
        const auto loc = locate(v);
        if (loc.index != invalid && measured(read_data(loc.index).e)) return std::min(loc.level, max_surface_level);
        int level = max_surface_level + 1;
        for (int i = 0; i < 3; ++i)
            for (int sign : {-1, 1}) {
                auto next = v;
                next[i] += sign;
                const auto neighbour = locate(next);
                if (neighbour.index != invalid && measured(read_data(neighbour.index).e))
                    level = std::min(level, std::min(neighbour.level, max_surface_level));
            }
        return level <= max_surface_level ? level : 0;
    }
    float resolution_at(const Vec3& p) const { return size(resolution_level_at(p)); }
    int precision_level_at(const Vec3& p) const {
        const auto loc = locate(voxel_of(p));
        if (loc.index != invalid && read_data(loc.index).e.interpolated) return 0;
        return resolution_level_at(p);
    }
    float precision_at(const Vec3& p) const { return size(precision_level_at(p)); }
    bool surface_supported(const Evidence& e) const {
        return e.surface >= 1 && e.surface > e.clear && e.span >= size(e.level);
    }
    Occupancy state(const Evidence& e) const {
        if (surface_supported(e)) return Occupancy::occupied;
        if (e.front + e.behind < .5f) return Occupancy::unknown;
        if (e.interpolated) return e.sdf > 0 ? Occupancy::free : Occupancy::occupied;
        return e.front > e.behind ? Occupancy::free : Occupancy::occupied;
    }
    Occupancy state(const Voxel& v) const { return state(evidence(v)); }
    std::optional<float> distance(const Evidence& e) const {
        // shortcut: an off-centre surface occupies its leaf; use a finer target to represent its exact extent.
        if (surface_supported(e)) return -size(e.level) / 2;
        if (e.sdf_weight > 0) return e.sdf;
        if (state(e) == Occupancy::free) return truncation(e.level);
        return std::nullopt;
    }
    std::optional<float> distance(const Voxel& v) const { return distance(evidence(v)); }

    std::size_t observed() const { return observed_; }
    std::size_t allocated_nodes() const { return nodes_.size(); }
    std::size_t storage_bytes() const { return nodes_.capacity() * sizeof(Node) + data_.capacity() * sizeof(Cell); }
    std::size_t supported_surfaces() const { return refined_.size(); }
    std::size_t blocks() const { return roots_.size(); }
    int views() const { return view_; }
    bool adaptive() const { return adaptive_; }

    // Cache only finished evidence, in a checked leaf representation independent of node layout.
    void save(std::ostream& out) const {
        auto write = [&](const auto& value) { out.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
        write(view_);
        write(std::uint64_t(observed_));
        for (const auto& [v, e] : cells()) {
            const auto loc = locate(v);
            const auto& raw = read_data(loc.index).e;
            write(v);
            write(std::int32_t(e.level));
            write(std::array<float, 10>{raw.front, raw.behind, raw.sdf, raw.sdf_weight, raw.surface, raw.clear,
                                        raw.span, raw.gradient[0], raw.gradient[1], raw.gradient[2]});
            write(std::uint8_t(raw.interpolated));
        }
        if (!out) throw std::runtime_error("cannot write fusion cache");
    }

    static EvidenceField restore(EvidenceParams p, std::istream& in, std::uint64_t bytes) {
        EvidenceField f(p);
        f.adaptive_ = true;
        auto read = [&](auto& value) {
            if (!in.read(reinterpret_cast<char*>(&value), sizeof(value)))
                throw std::runtime_error("truncated fusion cache");
        };
        std::uint64_t count;
        read(f.view_);
        read(count);
        constexpr auto record_size = sizeof(Voxel) + sizeof(std::int32_t) + sizeof(std::array<float, 10>) + 1;
        if (f.view_ < 0 || count > bytes / record_size) throw std::runtime_error("invalid fusion cache size");
        for (std::uint64_t i = 0; i < count; ++i) {
            Voxel v;
            std::int32_t level;
            std::array<float, 10> raw;
            std::uint8_t interpolated;
            read(v);
            read(level);
            read(raw);
            read(interpolated);
            if (level < 0 || level > max_level || interpolated > 1 ||
                !std::ranges::all_of(raw, [](float x) { return std::isfinite(x); }))
                throw std::runtime_error("invalid fusion cache cell");
            for (int x : v)
                if (x < -(1 << 25) || x >= (1 << 25) || x % (1 << level))
                    throw std::runtime_error("invalid fusion cache coordinate");
            const auto old = f.locate(v);
            if (old.index != invalid && (old.level < level || measured(f.read_data(old.index).e)))
                throw std::runtime_error("overlapping fusion cache cells");
            const auto index = f.ensure(v, level);
            auto& e = f.write_data(index).e;
            e = {raw[0], raw[1],
                 raw[2], raw[3],
                 raw[4], raw[5],
                 raw[6], {raw[7], raw[8], raw[9]},
                 level,  bool(interpolated)};
            if (!measured(e)) throw std::runtime_error("unmeasured fusion cache cell");
            if (e.surface > 0) f.refined_.push_back(index);
            ++f.observed_;
        }
        return f;
    }

    // Coarsen only where the complete finest-grid classification and signed distances remain valid.
    void compact_evidence() {
        if (!adaptive_) return;
        for (const auto& [key, index] : roots_) merge_evidence(index, scaled(voxel_unkey(key), max_level), max_level);
        std::vector<std::uint64_t> empty_roots;
        for (const auto& [key, index] : roots_)
            if (!prune_unmeasured(index)) empty_roots.push_back(key);
        for (auto key : empty_roots) roots_.erase(key);
        compact_storage(true);
    }

    // Actual observed leaves, identified by their finest-grid origin and evidence level.
    std::generator<std::tuple<Voxel, Evidence>> cells() const {
        // Stable spatial order keeps downstream meshing independent of cache insertion order.
        std::vector<std::uint64_t> keys;
        keys.reserve(roots_.size());
        for (const auto& [key, index] : roots_) keys.push_back(key);
        std::ranges::sort(keys);
        for (auto key : keys)
            for (const auto& e : leaves(roots_.at(key), scaled(voxel_unkey(key), max_level), max_level)) co_yield e;
    }
    // shortcut: sample the hierarchy on the finest lattice for the existing watertight topology and
    // Marching Cubes algorithms; replace with hierarchical topology/contouring for large fine-grid scenes.
    std::generator<std::tuple<Voxel, Evidence>> samples(bool surface_only = false) const {
        for (const auto& [origin, e] : cells()) {
            if (surface_only && !e.sdf_weight && !surface_supported(e)) continue;
            const int n = 1 << e.level;
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y)
                    for (int z = 0; z < n; ++z) {
                        const Voxel v{origin[0] + x, origin[1] + y, origin[2] + z};
                        co_yield std::tuple{v, interpolate(e, origin, v)};
                    }
        }
    }

   private:
    static constexpr std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();
    struct Cell {
        Evidence e;  // sdf and gradient hold weighted sums until read
        float off = 0, sd = 0, w = 0, iv = 0;
        Vec3 last_gradient{};
        int view = -1;
        int clear_view = 0;
        bool fallback = false;
    };
    struct Node {
        std::uint32_t cell = invalid;
        std::uint32_t children = 0;  // eight consecutive nodes; zero denotes a leaf
        bool free_proven = false;
        bool surface_near = false;
        bool active = false;
    };
    struct Location {
        std::uint32_t index;
        Voxel origin;
        int level;
    };

    static bool measured(const Evidence& e) { return e.front + e.behind + e.surface > 0; }
    static Evidence read(const Cell& c, int level) {
        Evidence e = c.e;
        e.level = level;
        if (e.sdf_weight > 0) {
            e.sdf /= e.sdf_weight;
            for (auto& g : e.gradient) g /= e.sdf_weight;
        }
        return e;
    }
    static Voxel scaled(const Voxel& v, int level) {
        const int n = 1 << level;
        return {v[0] * n, v[1] * n, v[2] * n};
    }
    static Voxel root_of(const Voxel& v) { return {v[0] >> max_level, v[1] >> max_level, v[2] >> max_level}; }
    static Voxel child_origin(const Voxel& v, int level, int i) {
        const int n = 1 << level;
        return {v[0] + (i & 1) * n, v[1] + (i >> 1 & 1) * n, v[2] + (i >> 2 & 1) * n};
    }
    static int child_at(const Voxel& v, int level) {
        return (v[0] >> level & 1) | (v[1] >> level & 1) << 1 | (v[2] >> level & 1) << 2;
    }
    Vec3 lower(const Voxel& v) const { return {v[0] * size(), v[1] * size(), v[2] * size()}; }
    std::uint32_t root_node(const Voxel& root) {
        if (nodes_.size() >= invalid - 8) throw std::length_error("adaptive evidence node limit reached");
        auto [it, fresh] = roots_.try_emplace(voxel_key(root), std::uint32_t(nodes_.size()));
        if (fresh) nodes_.emplace_back();
        return it->second;
    }
    std::uint32_t split(std::uint32_t index) {
        if (!nodes_[index].children) {
            if (nodes_.size() >= invalid - 8) throw std::length_error("adaptive evidence node limit reached");
            const auto n = std::uint32_t(nodes_.size());
            nodes_[index].children = n;
            nodes_.resize(nodes_.size() + 8);
        }
        return nodes_[index].children;
    }
    Location locate(const Voxel& v) const {
        const auto root = root_of(v);
        const auto it = roots_.find(voxel_key(root));
        if (it == roots_.end()) return {invalid, v, 0};
        Location loc{it->second, scaled(root, max_level), max_level};
        while (nodes_[loc.index].children) {
            const int child = child_at(v, --loc.level);
            loc.origin = child_origin(loc.origin, loc.level, child);
            loc.index = nodes_[loc.index].children + child;
        }
        return loc;
    }
    std::uint32_t ensure(const Voxel& v, int level) {
        auto index = root_node(root_of(v));
        nodes_[index].active = true;
        for (int l = max_level - 1; l >= level; --l) {
            index = split(index) + child_at(v, l);
            nodes_[index].active = true;
        }
        return index;
    }
    const Cell& read_data(std::uint32_t index) const {
        static const Cell empty;
        const auto at = nodes_[index].cell;
        return at == invalid ? empty : data_[at];
    }
    Cell& write_data(std::uint32_t index) {
        auto& at = nodes_[index].cell;
        if (at == invalid) {
            if (data_.size() >= invalid) throw std::length_error("adaptive evidence cell limit reached");
            at = std::uint32_t(data_.size());
            data_.emplace_back();
        }
        return data_[at];
    }
    Cell& cell(const Voxel& v) { return write_data(ensure(v, 0)); }

    int footprint_level(const View& v, float z) const {
        const float footprint = z / std::min(v.intrinsics.fx, v.intrinsics.fy);
        int level = 0;
        while (level < max_surface_level && size(level + 1) <= footprint) ++level;
        return level;
    }
    detail::ProjectedView project(const View& v) const {
        return {v, v.world_from_camera.inverse(),
                detail::DepthPyramid(v, max_range(v), max_range(v, 0), noise(v),
                                     [&](float z) { return valid_depth(v, z); })};
    }
    std::pair<Voxel, Voxel> root_bounds(const detail::ProjectedView& p) const {
        const auto& v = p.view;
        const auto& k = v.intrinsics;
        const float far = p.pyramid.farthest() + truncation(max_surface_level);
        Vec3 a = v.world_from_camera.translation(), b = a;
        for (float x : {-.5f, v.depth.width - .5f})
            for (float y : {-.5f, v.depth.height - .5f}) {
                const auto q = v.world_from_camera * Vec3{(x - k.cx) * far / k.fx, (y - k.cy) * far / k.fy, far};
                for (int i = 0; i < 3; ++i) a[i] = std::min(a[i], q[i]), b[i] = std::max(b[i], q[i]);
            }
        return {root_of(voxel_of(a)), root_of(voxel_of(b))};
    }
    bool outside(const View& v, const detail::BoxObservation& b) const {
        return b.near_z > b.depth.hi + truncation(measurement_level(v, b.depth.hi));
    }
    bool fully_free(const View& v, const detail::BoxObservation& b) const {
        return b.depth.complete && b.far_z + truncation(measurement_level(v, b.depth.lo)) < b.depth.safe;
    }
    void plan(const detail::ProjectedView& p, std::uint32_t index, const Voxel& origin, int level,
              const detail::BoxObservation& b) {
        nodes_[index].active = true;
        if (fully_free(p.view, b)) {
            nodes_[index].free_proven = true;
            return;
        }
        const bool near = b.far_z >= b.depth.lo - truncation(measurement_level(p.view, b.depth.lo));
        if (nodes_[index].free_proven && !near) return;
        int desired = measurement_level(p.view, b.depth.lo);
        if (!b.depth.complete || b.depth.hi - b.depth.lo > size(level) + 2 * noise(p.view) * b.depth.hi * b.depth.hi)
            desired = std::min(desired, footprint_level(p.view, std::max(size(), b.near_z)));
        if (level <= desired) {
            nodes_[index].surface_near |= near;
            return;
        }
        const auto first = split(index);
        for (int i = 0; i < 8; ++i) {
            const auto o = child_origin(origin, level - 1, i);
            const auto child = p.box(lower(o), size(level - 1));
            if (child && !outside(p.view, *child)) plan(p, first + i, o, level - 1, *child);
        }
    }

    // A complete free-space observation resolves partial visibility from other views, unless a surface
    // somewhere below the node calls for detail. Prune before any measurements are integrated.
    bool prune(std::uint32_t index, bool inherited_free = false) {
        auto& node = nodes_[index];
        const bool free = inherited_free || node.free_proven;
        bool surface = node.surface_near;
        if (node.children)
            for (int i = 0; i < 8; ++i) surface |= prune(node.children + i, free);
        if (free && !surface) node.children = 0;
        return surface;
    }
    void compact_plan() {
        for (const auto& [key, index] : roots_) prune(index);
        compact_storage(false);
    }
    bool prune_unmeasured(std::uint32_t index) {
        auto& node = nodes_[index];
        bool any = measured(read_data(index).e);
        if (node.children)
            for (int i = 0; i < 8; ++i) any |= prune_unmeasured(node.children + i);
        if (!any) node.children = 0;
        node.active = any;
        return any;
    }
    void compact_storage(bool keep_evidence) {
        std::vector<Node> packed;
        std::vector<Cell> packed_data;
        if (keep_evidence) packed_data.reserve(observed_);
        refined_.clear();
        auto copy = [&](auto&& self, std::uint32_t old, std::uint32_t fresh) -> void {
            packed[fresh].active = nodes_[old].active;
            if (keep_evidence && measured(read_data(old).e)) {
                packed[fresh].cell = std::uint32_t(packed_data.size());
                packed_data.push_back(read_data(old));
                packed[fresh].surface_near = nodes_[old].surface_near;
                if (packed_data.back().e.surface > 0) refined_.push_back(fresh);
            }
            if (const auto children = nodes_[old].children) {
                const auto next = std::uint32_t(packed.size());
                packed[fresh].children = next;
                packed.resize(packed.size() + 8);
                for (int i = 0; i < 8; ++i) self(self, children + i, next + i);
            }
        };
        for (auto& [key, index] : roots_) {
            const auto fresh = std::uint32_t(packed.size());
            packed.emplace_back();
            copy(copy, index, fresh);
            index = fresh;
        }
        nodes_.swap(packed);
        data_.swap(packed_data);
    }

    void merge_evidence(std::uint32_t index, const Voxel& origin, int level) {
        const auto first = nodes_[index].children;
        if (!first) return;
        bool leaf_children = true, all_free = true, plane = level <= max_surface_level, surface = false;
        std::array<Evidence, 8> children;
        for (int i = 0; i < 8; ++i) {
            merge_evidence(first + i, child_origin(origin, level - 1, i), level - 1);
            const auto& child = nodes_[first + i];
            leaf_children &= !child.children;
            surface |= child.surface_near;
            auto& e = children[i];
            e = read(read_data(first + i), level - 1);
            const auto occupancy = state(e);
            all_free &= occupancy == Occupancy::free && e.sdf_weight == 0 && e.surface == 0;
            plane &= e.sdf_weight > 0 && e.surface == 0 && occupancy != Occupancy::unknown &&
                     (occupancy == Occupancy::occupied) == (e.sdf <= 0);
        }
        auto& node = nodes_[index];
        node.surface_near |= surface;
        if (!leaf_children) return;
        Evidence parent;
        parent.level = level;
        if (all_free && !node.surface_near) {
            // The entire parent is confirmed free; retain the weakest child confidence.
            parent.front = std::numeric_limits<float>::infinity();
            for (const auto& e : children) parent.front = std::min(parent.front, e.front);
        } else if (plane) {
            for (int i = 0; i < 8; ++i) {
                const auto& e = children[i];
                parent.front += e.front / 8, parent.behind += e.behind / 8;
                parent.sdf += e.sdf / 8, parent.sdf_weight += e.sdf_weight / 8;
                for (int k = 0; k < 3; ++k) parent.gradient[k] += (i >> k & 1 ? 1 : -1) * e.sdf / (4 * size(level - 1));
            }
            parent.interpolated = true;
            // Affine SDF restriction. Preserve all finest sample signs and bound their residual.
            const int n = 1 << (level - 1);
            for (int i = 0; i < 8; ++i) {
                const auto o = child_origin(origin, level - 1, i);
                for (int x = 0; x < n; ++x)
                    for (int y = 0; y < n; ++y)
                        for (int z = 0; z < n; ++z) {
                            const Voxel v{o[0] + x, o[1] + y, o[2] + z};
                            const auto a = interpolate(children[i], o, v), b = interpolate(parent, origin, v);
                            if (state(a) != state(b) || std::abs(a.sdf - b.sdf) > size() / 4) return;
                        }
            }
            parent.sdf *= parent.sdf_weight;
            for (auto& g : parent.gradient) g *= parent.sdf_weight;
        } else
            return;
        node.children = 0;
        write_data(index).e = parent;
        observed_ -= 7;
    }

    Vec3 depth_gradient(const View& v, int x, int y, float z, int native, float ray_length) const {
        const float threshold = 2 * std::max(size(native), noise(v) * z * z);
        auto slope = [&](int dx, int dy) {
            float sum = 0;
            int count = 0;
            for (int sign : {-1, 1}) {
                const int a = x + dx * sign, b = y + dy * sign;
                if (a < 0 || b < 0 || a >= v.depth.width || b >= v.depth.height) continue;
                const float d = v.depth.at(a, b);
                if (!valid_depth(v, d) || std::abs(d - z) > threshold) continue;
                sum += sign * (d - z), ++count;
            }
            return count ? sum / count : 0.f;
        };
        const auto& k = v.intrinsics;
        const float du = slope(1, 0), dv = slope(0, 1);
        const Vec3 g{ray_length * du * k.fx / z, ray_length * dv * k.fy / z,
                     -ray_length * (1 + (du * (x - k.cx) + dv * (y - k.cy)) / z)};
        Vec3 world{};
        const auto& R = v.world_from_camera.m;
        for (int i = 0; i < 3; ++i) world[i] = R[4 * i] * g[0] + R[4 * i + 1] * g[1] + R[4 * i + 2] * g[2];
        return world;
    }

    // Traverse dyadic leaves along the original measurement ray. Reuse the common octree path between
    // consecutive leaves; empty roots are traversed at their full extent.
    void walk_adaptive(const Vec3& a, const Vec3& b, auto&& visit) const {
        Voxel v = voxel_of(a), previous = v, last_root{};
        const auto end = voxel_of(b);
        const std::array<double, 3> d{double(b[0]) - a[0], double(b[1]) - a[1], double(b[2]) - a[2]};
        const double h = size();
        std::array<std::uint32_t, max_level + 1> path{};
        Location last{invalid, v, max_level};
        bool first = true;
        double t = 0;
        for (;;) {
            const auto root = root_of(v);
            Location loc{invalid, scaled(root, max_level), max_level};
            if (first || root != last_root) {
                if (const auto it = roots_.find(voxel_key(root)); it != roots_.end()) loc.index = it->second;
                path[max_level] = loc.index;
            } else if (last.index != invalid) {
                const unsigned diff =
                    unsigned(v[0] ^ previous[0]) | unsigned(v[1] ^ previous[1]) | unsigned(v[2] ^ previous[2]);
                loc.level = std::max(last.level, int(std::bit_width(diff)));
                loc.index = path[loc.level];
                const int n = 1 << loc.level;
                loc.origin = {v[0] & -n, v[1] & -n, v[2] & -n};
            }
            if (loc.index != invalid) {
                while (nodes_[loc.index].children) {
                    const int child = child_at(v, --loc.level);
                    loc.origin = child_origin(loc.origin, loc.level, child);
                    loc.index = nodes_[loc.index].children + child;
                    path[loc.level] = loc.index;
                }
                visit(loc);
            }
            previous = v, last = loc, last_root = root, first = false;
            const int n = 1 << loc.level;
            if (end[0] >= loc.origin[0] && end[0] < loc.origin[0] + n && end[1] >= loc.origin[1] &&
                end[1] < loc.origin[1] + n && end[2] >= loc.origin[2] && end[2] < loc.origin[2] + n)
                break;
            double exit = std::numeric_limits<double>::infinity();
            int axis = 0;
            for (int i = 0; i < 3; ++i) {
                if (d[i] == 0) continue;
                const double boundary = (loc.origin[i] + (d[i] > 0 ? n : 0)) * h;
                const double next = (boundary - a[i]) / d[i];
                if (next < exit) exit = next, axis = i;
            }
            if (exit > 1) {
                const auto loc_end = locate(end);
                if (loc_end.index != invalid && loc_end.index != loc.index) visit(loc_end);
                break;
            }
            t = std::max(t, exit);
            for (int i = 0; i < 3; ++i) {
                if (i == axis)
                    v[i] = loc.origin[i] + (d[i] > 0 ? n : -1);
                else
                    v[i] = std::clamp(int(std::floor((a[i] + d[i] * t) / h)), loc.origin[i], loc.origin[i] + n - 1);
            }
        }
    }

    Evidence interpolate(Evidence e, const Voxel& origin, const Voxel& sample) const {
        if (!e.level || !e.sdf_weight || surface_supported(e) || state(e) == Occupancy::unknown) return e;
        const bool occupied = state(e) == Occupancy::occupied;
        if (occupied != (e.sdf <= 0)) return e;
        const auto a = center(origin, e.level), b = center(sample);
        for (int i = 0; i < 3; ++i) e.sdf += e.gradient[i] * (b[i] - a[i]);
        e.sdf = std::clamp(e.sdf, -truncation(e.level), truncation(e.level));
        e.interpolated = true;
        return e;
    }
    std::generator<std::tuple<Voxel, Evidence>> leaves(std::uint32_t index, Voxel origin, int level) const {
        if (const auto first = nodes_[index].children) {
            for (int i = 0; i < 8; ++i)
                for (const auto& e : leaves(first + i, child_origin(origin, level - 1, i), level - 1)) co_yield e;
        } else if (measured(read_data(index).e))
            co_yield std::tuple{origin, read(read_data(index), level)};
    }
    void reset_surface_evidence() {
        for (auto index : refined_) {
            auto& e = write_data(index).e;
            if (e.front + e.behind == 0) --observed_;
            e.surface = e.clear = e.span = 0;
        }
        refined_.clear();
    }

    // Connect the optical centre to projectively measured cells using an actual free ray.
    void seed_ray(const View& v, auto visit) const {
        const auto eye = v.world_from_camera.translation();
        const auto& k = v.intrinsics;
        float best = std::numeric_limits<float>::infinity();
        Vec3 point = eye;
        const int cx = int(std::clamp(k.cx, 0.f, float(v.depth.width - 1))),
                  cy = int(std::clamp(k.cy, 0.f, float(v.depth.height - 1)));
        if (valid_depth(v, v.depth.at(cx, cy)))
            point = *v.point(cx, cy);
        else
            for (int y = 0; y < v.depth.height; ++y)
                for (int x = 0; x < v.depth.width; ++x) {
                    const float off = (x - k.cx) * (x - k.cx) + (y - k.cy) * (y - k.cy);
                    if (off >= best || !valid_depth(v, v.depth.at(x, y))) continue;
                    best = off;
                    point = *v.point(x, y);
                }
        const Vec3 d{point[0] - eye[0], point[1] - eye[1], point[2] - eye[2]};
        const float len = std::hypot(d[0], d[1], d[2]);
        const float t = len > 0 ? std::clamp((len - truncation()) / len, 0.f, 4 * size() / len) : 0;
        walk(eye, Vec3{eye[0] + t * d[0], eye[1] + t * d[1], eye[2] + t * d[2]}, visit);
    }

    // Keep one ray per view per voxel; the nearest to its centre best represents the voxel.
    void sample(Cell& c, float sd, float w, float iv, float off, int level = 0, const Vec3& gradient = {},
                bool fallback = false) {
        if (!(w > 0)) return;
        const bool had = measured(c.e);
        if (had && !c.fallback && fallback) return;
        if (had && c.fallback && !fallback) c.e = {}, c.view = -1;
        const float tau = truncation(level);
        auto add = [&](float sd, float w, float iv, const Vec3& g) {
            (sd > 0 ? c.e.front : c.e.behind) += w;
            if (sd < tau) {
                c.e.sdf += iv * sd;
                c.e.sdf_weight += iv;
                for (int k = 0; k < 3; ++k) c.e.gradient[k] += iv * g[k];
            }
        };
        if (c.view == view_) {
            if (off >= c.off) return;
            add(c.sd, -c.w, -c.iv, c.last_gradient);
        } else if (!had)
            ++observed_;
        c.view = view_, c.off = off, c.sd = sd, c.w = w, c.iv = iv, c.last_gradient = gradient, c.fallback = fallback;
        add(sd, w, iv, gradient);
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
    boost::unordered_flat_map<std::uint64_t, std::uint32_t> roots_;
    std::vector<Node> nodes_;
    std::vector<Cell> data_;
    std::vector<std::uint32_t> refined_;
    bool adaptive_ = false;
    std::size_t observed_ = 0;
    int view_ = 0;
};

// Integrate a complete replayable observation set into an empty field.
std::vector<Vec3> fuse(EvidenceField& field, const std::function<std::generator<View>()>& views) {
    if (field.views() != 0) throw std::invalid_argument("fuse requires an empty evidence field");
    auto cameras = field.allocate(views);
    field.integrate_adaptive(views);
    field.refine(views);
    field.compact_evidence();
    return cameras;
}

}
