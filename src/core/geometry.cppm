export module worldforge.geometry;

import std;

export namespace wf {

using Vec3 = std::array<float, 3>;

inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline float norm(const Vec3& a) { return std::hypot(a[0], a[1], a[2]); }

// Zero for no points.
inline std::pair<Vec3, Vec3> bounds(std::span<const Vec3> points) {
    if (points.empty()) return {};
    auto lo = points.front(), hi = lo;
    for (const auto& p : points)
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
    return {lo, hi};
}

// Rigid transform [R|t], row-major 3x4. `a_from_b` maps points in frame b into frame a.
struct Pose {
    std::array<float, 12> m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

    Vec3 translation() const { return {m[3], m[7], m[11]}; }
    Pose inverse() const {
        Pose r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.m[i * 4 + j] = m[j * 4 + i];
        for (int i = 0; i < 3; ++i)
            r.m[i * 4 + 3] = -(r.m[i * 4] * m[3] + r.m[i * 4 + 1] * m[7] + r.m[i * 4 + 2] * m[11]);
        return r;
    }
    Pose operator*(const Pose& b) const {
        Pose r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 4; ++j)
                r.m[i * 4 + j] = m[i * 4] * b.m[j] + m[i * 4 + 1] * b.m[4 + j] + m[i * 4 + 2] * b.m[8 + j] +
                                 (j == 3 ? m[i * 4 + 3] : 0);
        return r;
    }
    Vec3 operator*(const Vec3& p) const {
        return {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
                m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
    }
};

// Intrinsics are in pixels.
struct Intrinsics {
    float fx = 0, fy = 0, cx = 0, cy = 0;
    int width = 0, height = 0;
};

}
