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
// Floor at z=0; repeated mirror readings punch a false free voxel below it.
void shiny_floor() {
    wf::View down;
    down.intrinsics = {5, 5, 2, 2, 5, 5};
    down.depth = {5, 5, 1, std::vector<float>(25, 1)};
    down.world_from_camera.m = {1, 0, 0, .05f, 0, -1, 0, .05f, 0, 0, -1, 1.05f};
    wf::View mirror = down;
    std::ranges::fill(mirror.depth.pixels, 0.f);
    mirror.depth.pixels[12] = 1.5f;

    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(down), f.integrate(mirror), f.integrate(mirror);
    check(f.state(wf::Voxel{0, 0, 0}) == wf::Occupancy::free, "setup: reflections punch through the floor");

    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}}, body{{{.05f, .05f, 0}}};
    auto naive = wf::reconstruct(f, cam, {}, {.close_gaps = false});
    check(std::ranges::any_of(naive.mesh.vertices, [](auto& p) { return p[2] < -.2f; }),
          "setup: without a floor the mirror world becomes geometry");

    auto r = wf::reconstruct(f, cam, body,
                             {.smoothing = 0, .close_gaps = false});  // exact lattice: the hole's quad is findable
    check(r.floor && std::abs(*r.floor) < 1e-4f, "floor found at layer 0");
    check(r.below_floor > 0, "reflected free space is counted");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[2] >= 0; }), "nothing is built below the floor");
    bool hole_observed = false;  // the quad closing the punched-through voxel from below
    for (std::size_t i = 0; i < r.mesh.quads.size(); ++i) {
        bool at_hole = true;
        for (int j : r.mesh.quads[i]) {
            const auto& p = r.mesh.vertices[j];
            at_hole &= p[2] == 0 && p[0] >= 0 && p[0] <= .1f && p[1] >= 0 && p[1] <= .1f;
        }
        if (at_hole) hole_observed = r.mesh.observed[i];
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
float top(const wf::Mesh& m) {
    return std::ranges::max(m.vertices | std::views::transform([](auto& p) { return p[2]; }));
}

// A wall 1.5 m ahead with a slit the centre pixels see 3 m through.
void slit() {
    auto v = camera({.05f, .05f, .05f}, forward, 1.5f);
    for (int y : {19, 20})
        for (int x : {19, 20}) v.depth.pixels[y * 40 + x] = 3;
    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    auto far_z = [](const wf::Mesh& m) {
        return std::ranges::max(m.vertices | std::views::transform([](auto& p) { return p[2]; }));
    };
    check(far_z(wf::reconstruct(f, cam, {}, {.close_gaps = false}).mesh) > 2.5f, "setup: the slit is free space");
    auto r = wf::reconstruct(f, cam, {});
    check(r.gaps > 0 && far_z(r.mesh) < 1.6f, "the slit is closed at the wall");
    check(!r.mesh.quads.empty(), "the room survives gap closing");
}

void ceiling() {
    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(camera({.05f, .05f, 1.05f}, down, 1));
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}}, body{{{.05f, .05f, 0}}};

    auto r = wf::reconstruct(f, cam, body, {.smoothing = 0});
    check(r.ceiling && *r.ceiling > .3f && *r.ceiling <= 1.1f + 1e-4f, "default ceiling: top of the seen space");
    check(r.completed > 0, "unknown space under the ceiling is completed");

    r = wf::reconstruct(f, cam, body, {.smoothing = 0, .ceiling = 1.5f});
    check(std::abs(top(r.mesh) - 1.5f) < 1e-4f, "explicit ceiling height is honoured");
    int lid = 0, lid_observed = 0;
    for (std::size_t i = 0; i < r.mesh.quads.size(); ++i)
        if (std::ranges::all_of(r.mesh.quads[i], [&](int j) { return std::abs(r.mesh.vertices[j][2] - 1.5f) < 1e-4f; }))
            ++lid, lid_observed += r.mesh.observed[i];
    // footprint ~19x19 columns, less the 1-2 voxel thin rim near the floor that gap closing trims
    check(lid > 250, std::format("ceiling closes the whole footprint (got {} quads)", lid));
    check(lid_observed == 0, "the completed ceiling is labelled inferred");
}

}

int main() {
    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(wall_at(.05f, 2));
    f.integrate(wall_at(10.05f, 2));  // a second, never-visited free region
    const std::array<wf::Vec3, 1> seen{{{.05f, .05f, .05f}}};
    auto r = wf::reconstruct(f, seen, {}, {.close_gaps = false});  // sparse rays: keep them
    const auto& m = r.mesh;

    check(!m.quads.empty() && m.quads.size() == m.observed.size(), "mesh has labelled quads");
    check(r.orphaned > 0 && r.orphaned < r.free, "free space away from the viewpoints is orphaned");
    check(std::ranges::all_of(m.vertices, [](auto& p) { return p[0] < 5; }), "orphaned space yields no geometry");

    std::map<std::pair<int, int>, int> edges;
    for (const auto& q : m.quads)
        for (int i = 0; i < 4; ++i) ++edges[{q[i], q[(i + 1) % 4]}];
    check(std::ranges::all_of(edges, [&](auto& e) { return edges[{e.first.second, e.first.first}] == e.second; }),
          "mesh is watertight and consistently oriented");

    int observed = 0;
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        if (!m.observed[i]) continue;
        ++observed;
        for (int j : m.quads[i])
            check(std::abs(m.vertices[j][2] - 2) <= .05f + 1e-4f, "observed faces lie on the wall");
    }
    check(observed == 25, std::format("one observed face per wall hit (got {})", observed));
    check(observed < int(m.quads.size()), "unseen sides are closed by inferred faces");
    shiny_floor();
    slit();
    ceiling();
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
