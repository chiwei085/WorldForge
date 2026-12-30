export module worldforge.observation;

import std;
export import worldforge.geometry;
export import worldforge.image;

export namespace wf {

// 1/m: the standard deviation of a depth z is this times z^2; approximates Kinect noise (Nguyen et al. 2012: 0.0019).
constexpr float default_depth_noise = 0.002f;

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

// A replayable recording in its own frame. `read(n)` yields every camera of each nth node. Calibration overrides are indexed by rig camera.
struct ObservationSource {
    std::function<std::generator<View>(int every)> read;
    Pose world_from_source;  // place each source in the common frame before combining
    DepthCalibration calibration;
    std::map<int, DepthCalibration> cameras;

    std::generator<View> views(std::size_t source, int every = 1) const {
        for (View&& v : read(every)) {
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

    // Every nth node of each recording, with all of its cameras.
    std::generator<View> views(int every = 1) const {
        if (every <= 0) throw std::invalid_argument("sampling interval must be positive");
        for (std::size_t i = 0; i < sources.size(); ++i)
            for (View&& v : sources[i].views(i, every)) co_yield std::move(v);
    }
};

}
