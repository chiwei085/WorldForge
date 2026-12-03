import std;
import worldforge;

namespace {
int failures = 0;
void check(bool ok, std::string_view what) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL: {}", what);
}

wf::View wall_at(float x, float z) {  // 5x5 camera at (x, .05, .05) looking down +z, wall z m ahead
    wf::View v;
    v.intrinsics = {5, 5, 2, 2, 5, 5};
    v.depth = {5, 5, 1, std::vector<float>(25, z)};
    v.world_from_camera.m = {1, 0, 0, x, 0, 1, 0, .05f, 0, 0, 1, .05f};
    return v;
}
// Floor at z=0.02; repeated mirror readings punch through the solid layer below it.
void shiny_floor() {
    wf::View down;
    down.intrinsics = {5, 5, 2, 2, 5, 5};
    down.depth = {5, 5, 1, std::vector<float>(25, 1.03f)};
    down.world_from_camera.m = {1, 0, 0, .05f, 0, -1, 0, .05f, 0, 0, -1, 1.05f};
    wf::View mirror = down;
    std::ranges::fill(mirror.depth.pixels, 0.f);
    mirror.depth.pixels[12] = 1.5f;

    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(down), f.integrate(mirror), f.integrate(mirror);
    check(
        f.state(wf::Voxel{2, 0, -1}) == wf::Occupancy::occupied && f.state(wf::Voxel{0, 0, -1}) == wf::Occupancy::free,
        "setup: reflections punch through the floor");

    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}}, body{{{.05f, .05f, 0}}};
    auto naive = wf::reconstruct(f, cam, {}, {.close_gaps = false});
    check(std::ranges::any_of(naive.mesh.vertices, [](auto& p) { return p[2] < -.2f; }),
          "setup: without a floor the mirror world becomes geometry");

    auto r = wf::reconstruct(f, cam, body,
                             {.smoothing = 0, .close_gaps = false});  // exact lattice: the hole's quad is findable
    check(r.floor && std::abs(*r.floor) < 1e-4f, "floor found to within half a voxel");
    check(r.below_floor > 0, "reflected free space is counted");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[2] >= 0; }), "nothing is built below the floor");
    bool hole_observed = false;  // the quad closing the punched-through voxel from below
    for (std::size_t i = 0; i < r.mesh.quads.size(); ++i) {
        bool at_hole = true;
        for (int j : r.mesh.quads[i]) {
            const auto& p = r.mesh.vertices[j];
            at_hole &= p[2] < .05f && p[0] >= 0 && p[0] <= .1f && p[1] >= 0 && p[1] <= .1f;
        }
        if (at_hole) hole_observed = (r.mesh.kind[i] == wf::FaceKind::observed);
    }
    check(hole_observed, "the hole is closed by observed floor: the reflection is evidence of it");
}

wf::View camera(wf::Vec3 at, std::array<float, 9> r, float depth) {
    wf::View v;
    v.intrinsics = {20, 20, 20, 20, 40, 40};
    v.depth = {40, 40, 1, std::vector<float>(1600, depth)};
    v.world_from_camera.m = {r[0], r[1], r[2], at[0], r[3], r[4], r[5], at[1], r[6], r[7], r[8], at[2]};
    return v;
}
constexpr std::array<float, 9> forward{1, 0, 0, 0, 1, 0, 0, 0, 1}, down{1, 0, 0, 0, -1, 0, 0, 0, -1};
void floor_histogram() {
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    const std::array<wf::Vec3, 1> bodies{{{0, 0, .2f}}};
    check(!wf::floor_layer(f, bodies), "no occupied layers means no floor");
    for (int i = 0; i < 2; ++i) {
        auto v = camera({i + .05f, .05f, 1.05f}, down, 1.03f - i * .1f);  // surfaces at z = 0.02 and 0.12
        v.intrinsics = {1, 1, 0, 0, 1, 1};
        v.depth = {1, 1, 1, {1.03f - i * .1f}};
        f.integrate(v);
    }
    check(wf::floor_layer(f, bodies) == -1, "equal floor counts choose the lower layer");
    check(!wf::floor_layer(f, {}), "no body positions means no floor");
    const std::array<wf::Vec3, 2> ridden{{{0, 0, -1}, {1, 0, .15f}}};
    check(wf::floor_layer(f, ridden) == -1, "the floor lies at or below the highest body origin");
    const std::array<wf::Vec3, 1> below{{{0, 0, -1}}};
    check(!wf::floor_layer(f, below), "surfaces above every body origin are not floor");
}

float top(const wf::Mesh& m) {
    return std::ranges::max(m.vertices | std::views::transform([](auto& p) { return p[2]; }));
}

// A wall 1.48 m ahead with a slit the centre pixels see 3 m through.
void slit() {
    auto v = camera({.05f, .05f, .05f}, forward, 1.48f);
    for (int y : {19, 20})
        for (int x : {19, 20}) v.depth.pixels[y * 40 + x] = 3;
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    auto far_z = [](const wf::Mesh& m) {
        return std::ranges::max(m.vertices | std::views::transform([](auto& p) { return p[2]; }));
    };
    check(far_z(wf::reconstruct(f, cam, {}, {.close_gaps = false}).mesh) > 2.5f, "setup: the slit is free space");
    auto r = wf::reconstruct(f, cam, {});
    check(r.gaps > 0 && far_z(r.mesh) < 1.6f,
          std::format("the slit is closed at the wall (gaps {}, far z {})", r.gaps, far_z(r.mesh)));
    check(!r.mesh.quads.empty(), "the room survives gap closing");
}

void ceiling() {
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(camera({.05f, .05f, 1.05f}, down, 1.03f));
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}}, body{{{.05f, .05f, 0}}};

    auto r = wf::reconstruct(f, cam, body, {.smoothing = 0});
    check(!r.ceiling && r.completed == 0, "no ceiling seen: nothing is invented above the seen space");

    // A second spot 2 m along x; looking up from the first sees a ceiling at 2.43 m. The second spot's
    // columns are open only up to the camera, and take the nearest ceiling seen.
    wf::EvidenceField g({.voxel_size = .1f, .depth_noise = 0});
    g.integrate(camera({.05f, .05f, 1.05f}, down, 1.03f));
    g.integrate(camera({2.05f, .05f, 1.05f}, down, 1.03f));
    g.integrate(camera({.05f, .05f, 1.05f}, forward, 1.38f));
    const std::array<wf::Vec3, 2> cams{{{.05f, .05f, 1.05f}, {2.05f, .05f, 1.05f}}};
    r = wf::reconstruct(g, cams, body, {.smoothing = 0});
    check(r.ceiling && std::abs(*r.ceiling - 2.4f) < 1e-4f,
          std::format("default ceiling: the overhead surface seen (got {})", r.ceiling.value_or(0)));
    check(r.completed > 0, "unknown space under the seen ceiling is completed");
    check(top(r.mesh) < 2.5f + 1e-4f, std::format("nothing is built above the seen ceiling (top {})", top(r.mesh)));

    r = wf::reconstruct(f, cam, body, {.smoothing = 0, .ceiling = 1.5f});
    check(std::abs(top(r.mesh) - 1.5f) < 1e-4f, "explicit ceiling height is honoured");
    int lid = 0, lid_observed = 0;
    for (std::size_t i = 0; i < r.mesh.quads.size(); ++i)
        if (std::ranges::all_of(r.mesh.quads[i], [&](int j) { return std::abs(r.mesh.vertices[j][2] - 1.5f) < 1e-4f; }))
            ++lid, lid_observed += (r.mesh.kind[i] == wf::FaceKind::observed);
    // footprint ~19x19 columns, less the 1-2 voxel thin rim near the floor that gap closing trims
    check(lid > 250, std::format("ceiling closes the whole footprint (got {} quads)", lid));
    check(lid_observed == 0, "the completed ceiling is labelled inferred");
}

}

int main() {
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(wall_at(.05f, 2));
    f.integrate(wall_at(10.05f, 2));  // a second, never-visited free region
    const std::array<wf::Vec3, 1> seen{{{.05f, .05f, .05f}}};
    auto r = wf::reconstruct(f, seen, {}, {.close_gaps = false});  // sparse rays: keep them
    const auto& m = r.mesh;

    check(!m.quads.empty() && m.quads.size() == m.kind.size(), "mesh has labelled quads");
    check(r.orphaned > 0 && r.orphaned < r.free, "free space away from the viewpoints is orphaned");
    check(std::ranges::all_of(m.vertices, [](auto& p) { return p[0] < 5; }), "orphaned space yields no geometry");

    std::vector<std::tuple<int, int>> edges, reversed;
    edges.reserve(m.quads.size() * 4);
    reversed.reserve(m.quads.size() * 4);
    for (const auto& q : m.quads)
        for (int i = 0; i < 4; ++i) {
            edges.emplace_back(q[i], q[(i + 1) % 4]);
            reversed.emplace_back(q[(i + 1) % 4], q[i]);
        }
    std::ranges::sort(edges);
    std::ranges::sort(reversed);
    check(edges == reversed, "mesh is watertight and consistently oriented");

    int observed = 0;
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        if (!(m.kind[i] == wf::FaceKind::observed)) continue;
        ++observed;
        for (int j : m.quads[i])
            check(std::abs(m.vertices[j][2] - 2.05f) <= .01f,
                  "observed faces sit on the wall (TSDF), not a voxel boundary");
    }
    check(observed == 25, std::format("one observed face per wall hit (got {})", observed));
    check(observed < int(m.quads.size()), "unseen sides are closed by inferred faces");
    shiny_floor();
    floor_histogram();
    slit();
    ceiling();
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
