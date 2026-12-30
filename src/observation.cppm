export module worldforge.observation;

import std;

export namespace wf {

using Vec3 = std::array<float, 3>;

inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline float dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline float norm(const Vec3& a) { return std::hypot(a[0], a[1], a[2]); }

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

// Row-major, channel-interleaved.
template <class T>
struct Image {
    int width = 0, height = 0, channels = 1;
    std::vector<T> pixels;

    bool empty() const { return pixels.empty(); }
    const T& at(int x, int y, int c = 0) const { return pixels[(std::size_t(y) * width + x) * channels + c]; }
};

// Camera frame is optical: x right, y down, z forward.
struct View {
    int node_id = 0;
    int camera = 0;  // index within the node's rig
    Pose world_from_camera;
    Intrinsics intrinsics;      // shared by color and depth (same resolution)
    Image<std::uint8_t> color;  // BGR (3 ch) or gray (1 ch); may be empty
    Image<float> depth;         // metres along z; 0 = no measurement
    std::size_t source = 0;
    std::optional<float> depth_noise;  // 1/m, for calibrated depth
    std::optional<float> max_depth;    // m, for calibrated depth

    bool valid_depth(float z) const { return std::isfinite(z) && z > 0 && (!max_depth || z <= *max_depth); }

    std::optional<Vec3> point(int u, int v) const {
        float z = depth.at(u, v);
        if (!valid_depth(z)) return std::nullopt;
        const auto& k = intrinsics;
        return world_from_camera * Vec3{(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z};
    }
};

struct DepthCalibration {
    float scale = 1;
    std::optional<float> max_depth;  // m, after scaling; default inherits the observation
    std::optional<float> noise;      // 1/m, after scaling; default inherits the observation

    void validate() const {
        if (!std::isfinite(scale) || scale <= 0 || (max_depth && !(*max_depth > 0)) ||
            (noise && (!std::isfinite(*noise) || *noise < 0)))
            throw std::invalid_argument("invalid depth calibration");
    }

    void apply(View& v) const {
        auto effective = *this;
        if (!max_depth && v.max_depth) effective.max_depth = *v.max_depth * scale;
        if (!noise && v.depth_noise) effective.noise = *v.depth_noise / scale;
        effective.validate();
        v.depth_noise = effective.noise;
        v.max_depth = effective.max_depth;
        for (float& z : v.depth.pixels) {
            z *= scale;
            if (!v.valid_depth(z)) z = 0;
        }
    }
};

// A replayable recording in its own frame. Calibration overrides are indexed by rig camera.
struct ObservationSource {
    std::function<std::generator<View>()> read;
    Pose world_from_source;  // place each source in the common frame before combining
    DepthCalibration calibration;
    std::map<int, DepthCalibration> cameras;

    std::generator<View> views(std::size_t source) const {
        for (View&& v : read()) {
            v.source = source;
            v.world_from_camera = world_from_source * v.world_from_camera;
            const auto c = cameras.find(v.camera);
            (c == cameras.end() ? calibration : c->second).apply(v);
            co_yield std::move(v);
        }
    }
};

struct Observations {
    std::vector<ObservationSource> sources;

    std::generator<View> views() const {
        for (std::size_t i = 0; i < sources.size(); ++i)
            for (View&& v : sources[i].views(i)) co_yield std::move(v);
    }

    // Node IDs are local to a recording; sample all of the node's cameras together.
    std::generator<View> sampled(int every) const {
        if (every <= 0) throw std::invalid_argument("sampling interval must be positive");
        std::optional<std::pair<std::size_t, int>> last;
        std::size_t node = 0;
        for (View&& v : views()) {
            const auto id = std::pair{v.source, v.node_id};
            if (!last || last->first != id.first)
                node = 0;
            else if (*last != id)
                ++node;
            last = id;
            if (node % every == 0) co_yield std::move(v);
        }
    }
};

}
