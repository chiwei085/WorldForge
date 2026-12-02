// The observation evidence WorldForge compiles from: what a sensor saw, from where.
// Backend-neutral on purpose: no SLAM-library type crosses this interface.
export module worldforge.observation;

import std;

export namespace wf {

using Vec3 = std::array<float, 3>;

// Rigid transform [R|t], row-major 3x4. `a_from_b` maps points in frame b into frame a.
struct Pose {
    std::array<float, 12> m{1, 0, 0, 0,
                            0, 1, 0, 0,
                            0, 0, 1, 0};

    Vec3 translation() const { return {m[3], m[7], m[11]}; }
    Vec3 operator*(const Vec3& p) const {
        return {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
                m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
                m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
    }
};

// Pinhole intrinsics, in pixels of the image they describe.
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

// One camera's observation at one SLAM node: the unit of evidence downstream stages consume.
// Camera frame is optical: x right, y down, z forward.
struct View {
    int node_id = 0;
    int camera = 0;  // index within the node's rig
    double stamp = 0;
    Pose world_from_body;    // the platform (robot base) at this node
    Pose world_from_camera;
    Intrinsics intrinsics;  // shared by color and depth (same resolution)
    Image<std::uint8_t> color;  // BGR (3 ch) or gray (1 ch); may be empty
    Image<float> depth;         // metres along z; 0 = no measurement

    // World point seen at depth pixel (u, v), if it has a measurement.
    std::optional<Vec3> point(int u, int v) const {
        float z = depth.at(u, v);
        if (z <= 0) return std::nullopt;
        const auto& k = intrinsics;
        return world_from_camera * Vec3{(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z};
    }
};

}  // namespace wf
