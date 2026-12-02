// Reconstruction on synthetic views: a camera 2 m in front of a wall.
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
// Camera 1 m above a floor (layer 0: z in [0, .1)), looking straight down. The centre pixel also
// reads a mirror image 0.5 m below the floor, often enough that the floor voxel there turns free.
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
    auto naive = wf::reconstruct(f, cam, {});
    check(std::ranges::any_of(naive.mesh.vertices, [](auto& p) { return p[2] < -.2f; }),
          "setup: without a floor the mirror world becomes geometry");

    auto r = wf::reconstruct(f, cam, body, /*smoothing=*/0);  // exact lattice: the hole's quad is findable
    check(r.floor && std::abs(*r.floor) < 1e-4f, "floor found at layer 0");
    check(r.below_floor > 0, "reflected free space is counted");
    check(std::ranges::all_of(r.mesh.vertices, [](auto& p) { return p[2] >= 0; }),
          "nothing is built below the floor");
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

}  // namespace

int main() {
    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(wall_at(.05f, 2));
    f.integrate(wall_at(10.05f, 2));  // a second, never-visited free region
    const std::array<wf::Vec3, 1> seen{{{.05f, .05f, .05f}}};
    auto r = wf::reconstruct(f, seen, {});
    const auto& m = r.mesh;

    check(!m.quads.empty() && m.quads.size() == m.observed.size(), "mesh has labelled quads");
    check(r.orphaned > 0 && r.orphaned < r.free, "free space away from the viewpoints is orphaned");
    check(std::ranges::all_of(m.vertices, [](auto& p) { return p[0] < 5; }), "orphaned space yields no geometry");

    // Closed and consistently oriented: every directed edge is matched by its reverse.
    std::map<std::pair<int, int>, int> edges;
    for (const auto& q : m.quads)
        for (int i = 0; i < 4; ++i) ++edges[{q[i], q[(i + 1) % 4]}];
    check(std::ranges::all_of(edges, [&](auto& e) { return edges[{e.first.second, e.first.first}] == e.second; }),
          "mesh is watertight and consistently oriented");

    int observed = 0;
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        if (!m.observed[i]) continue;
        ++observed;
        for (int j : m.quads[i]) check(std::abs(m.vertices[j][2] - 2) <= .05f + 1e-4f, "observed faces lie on the wall");
    }
    check(observed == 25, std::format("one observed face per wall hit (got {})", observed));
    check(observed < int(m.quads.size()), "unseen sides are closed by inferred faces");
    shiny_floor();
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
