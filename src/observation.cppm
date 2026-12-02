export module worldforge.observation;

import std;

export namespace wf {

using Vec3 = std::array<float, 3>;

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
    double stamp = 0;
    Pose world_from_body;
    Pose world_from_camera;
    Intrinsics intrinsics;      // shared by color and depth (same resolution)
    Image<std::uint8_t> color;  // BGR (3 ch) or gray (1 ch); may be empty
    Image<float> depth;         // metres along z; 0 = no measurement

    std::optional<Vec3> point(int u, int v) const {
        float z = depth.at(u, v);
        if (z <= 0) return std::nullopt;
        const auto& k = intrinsics;
        return world_from_camera * Vec3{(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z};
    }
};

}
