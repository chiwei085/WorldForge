export module worldforge.collision;

import std;
import worldforge.geometry;
import worldforge.mesh;
import worldforge.evidence;
import worldforge.contour;
import worldforge.simplify;

export namespace wf {

struct Collision {
    Mesh mesh;
    // Corners of the floor plane's patch under the mesh, counter-clockwise from above; empty where no floor
    // was found. It covers floor that was not seen, and lies below every camera.
    std::vector<Vec3> ground;
};

// TSDF zero crossings retain subvoxel depth detail. Only cubes with eight known distances are meshed;
// the result may be open, which static triangle-mesh colliders allow.
// Near `floor`, the distance to it replaces those that agree with it to within the truncation (Dzitsiuk et al. 2017,
// eq. 8): misaligned views leave floors a few centimetres apart, whose fragments stop wheels. Anything lower than the
// truncation becomes floor too.
// shortcut: no height crop, add one if geometry below the floor or above the robot interferes.
inline Mesh collision_mesh(const EvidenceField& f, std::optional<float> floor) {
    constexpr std::size_t min_component = 50;  // triangles
    auto distance = [&](const Voxel& v, const Evidence& e) {
        auto d = f.distance(e);
        if (d && floor) {
            const float h = f.center(v)[2] - *floor, tau = f.truncation();
            if (std::abs(h) < tau && std::abs(h - *d) < tau) {
                // The foot of something that rises out of this layer is not floor.
                const Voxel above{v[0], v[1], v[2] + int(std::ceil((tau - h) / f.size()))};
                if (f.distance(above).value_or(0) >= 0) d = h;
            }
        }
        return d;
    };
    Contour contour;  // Surface cubes must have an inside corner.
    for (auto [v, e] : f.samples(true))
        if (const auto d = distance(v, e); d && *d < 0) contour.add_cubes_around(v);

    Mesh m;
    contour.extract(
        m,
        [&](const Voxel& c) {
            int index = 0;
            for (int i = 0; i < 8; ++i) {
                const Voxel v = Contour::corner(c, i);
                const auto d = distance(v, f.evidence(v));
                if (!d) return 0;
                index |= (*d < 0) << i;
            }
            return index;
        },
        [&](const Voxel& a, const Voxel& b) {
            const float da = *distance(a, f.evidence(a)), db = *distance(b, f.evidence(b));
            return between(f.center(a), f.center(b), da / (da - db));
        },
        [](const auto&) {});

    const auto component = components(m);
    std::vector<std::size_t> size(m.vertices.size());
    for (const auto& t : m.triangles) ++size[component[t[0]]];
    // Real things stand on the floor or touch something larger. Small pieces that do neither are readings that agreed
    // by chance, and would stop a robot in mid-floor. Rising less than the truncation, they may be the floor's own noise.
    constexpr float inf = std::numeric_limits<float>::infinity();
    std::vector<float> bottom(m.vertices.size(), inf), top(m.vertices.size(), -inf);
    for (std::size_t i = 0; i < m.vertices.size(); ++i) {
        const int c = component[i];
        bottom[c] = std::min(bottom[c], m.vertices[i][2]);
        top[c] = std::max(top[c], m.vertices[i][2]);
    }
    const float tau = f.truncation();
    keep_triangles(m, [&](std::size_t i) {
        const int c = component[m.triangles[i][0]];
        return size[c] >= min_component || (floor && bottom[c] < *floor + tau && top[c] - bottom[c] > tau);
    });
    return m;
}

// Height of the horizontal floor that most vertices lie within half a voxel of, the floor estimate's resolution. Free to
// tilt, a plane would join the floors of misaligned views into a ramp.
inline std::optional<float> floor_height(const EvidenceField& f, std::span<const Vec3> cameras, const Mesh& mesh) {
    const auto layer = floor_layer(f, cameras);
    if (!layer) return std::nullopt;
    const float s = f.params().voxel_size, near = (*layer + 1) * s;
    std::vector<float> z;
    for (const auto& v : mesh.vertices)
        if (std::abs(v[2] - near) <= s) z.push_back(v[2]);
    std::ranges::sort(z);
    std::span<const float> most;
    for (auto a = z.begin(), b = a; b != z.end(); ++b) {
        while (*b - *a > s) ++a;
        if (b - a >= std::ssize(most)) most = {a, b + 1};
    }
    if (most.empty()) return std::nullopt;
    return float(std::accumulate(most.begin(), most.end(), 0.) / most.size());
}

Collision collision(const EvidenceField& f, std::span<const Vec3> cameras) {
    Collision r;
    r.mesh = collision_mesh(f, {});
    const auto floor = floor_height(f, cameras, r.mesh);
    if (floor) r.mesh = collision_mesh(f, floor);
    coarsen(r.mesh, f);
    if (floor && !r.mesh.vertices.empty()) {
        const auto [lo, hi] = bounds(r.mesh.vertices);
        r.ground = {{lo[0], lo[1], *floor}, {hi[0], lo[1], *floor}, {hi[0], hi[1], *floor}, {lo[0], hi[1], *floor}};
    }
    return r;
}

}
