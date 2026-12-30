import std;
import worldforge;
#include "support.hpp"

namespace {
// The floor at z = 0.04 m is off the voxel lattice; a nearer speck forms a separate component.
constexpr float surface = .04f;
const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}};

Fusion scene(int repeats = 1) {
    auto v = camera(cam[0], down, 1.01f);
    for (int y = 4; y < 12; ++y)
        for (int x = 4; x < 12; ++x) v.depth.pixels[y * 40 + x] = .5f;
    return fuse(std::vector(repeats, v));
}

std::ptrdiff_t above_floor(const wf::Mesh& m) {
    return std::ranges::count_if(m.vertices, [](auto& p) { return p[2] > .3f; });
}

// Half the nearest voxel-boundary error (0.04 m), allowing for rays missing voxel centres.
constexpr float tolerance = .02f;

// Returns floor triangle count and upward-facing count.
std::pair<int, int> floor_triangles(const wf::Mesh& m) {
    int top = 0, up = 0;
    for (const auto& t : m.triangles) {
        const auto &a = m.vertices[t[0]], &b = m.vertices[t[1]], &c = m.vertices[t[2]];
        if (std::ranges::any_of(t, [&](int i) { return !near(m.vertices[i][2], surface, tolerance); })) continue;
        ++top;
        up += (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0;
    }
    return {top, up};
}

void surface_placement() {
    const auto r = wf::collision(scene().field, cam);
    const auto [top, up] = floor_triangles(r.mesh);
    float area = 0;
    for (const auto& n : r.mesh.triangles)
        area += wf::norm(wf::cross(wf::sub(r.mesh.vertices[n[1]], r.mesh.vertices[n[0]]),
                                   wf::sub(r.mesh.vertices[n[2]], r.mesh.vertices[n[0]]))) /
                2;
    check(top > 0 && area > 2, std::format("the floor is meshed at its surface ({} triangles, {} m2)", top, area));
    check(up == top, "triangles face out of the solid");
    const auto [lo, hi] = wf::bounds(r.mesh.vertices);
    check(r.ground.size() == 4 && r.ground[0][0] == lo[0] && r.ground[2][1] == hi[1] &&
              std::ranges::all_of(r.ground, [&](const auto& p) { return near(p[2], surface, tolerance); }),
          "the ground is the floor's surface under the whole mesh");
}

void small_pieces() {
    const auto once = scene(), repeated = scene(3);
    check(std::ranges::any_of(once.field.cells(),
                              [&](const auto& c) {
                                  const auto& [v, e] = c;
                                  return once.field.center(v)[2] > .3f && e.behind > 0;
                              }),
          "setup: the speck is measured");
    // A robot would be stopped in mid-floor by a speck that a few noisy views agree on.
    check(above_floor(wf::collision(once.field, cam).mesh) == 0, "a small loose piece seen once is dropped");
    check(above_floor(wf::collision(repeated.field, cam).mesh) == 0, "and one seen repeatedly");
}

// One view of something large that the others see through must not block the space it left.
void vanished_obstacle() {
    const auto there = camera(cam[0], down, .5f), gone = camera(cam[0], down, 1.01f);
    check(above_floor(wf::collision(fuse({there}).field, cam).mesh) > 0, "setup: the obstacle collides");
    check(above_floor(wf::collision(fuse({there, gone, gone}).field, cam).mesh) == 0,
          "space most views see through does not collide");
}

// Two cameras that disagree by 8 cm about where the floor is must not leave a step for wheels.
void one_floor() {
    const std::array<wf::Vec3, 3> cams{{{.05f, .05f, 1.05f}, {.55f, .05f, 1.05f}, {1.55f, .05f, 1.05f}}};
    auto low = camera(cams[0], down, 1.01f), low_too = camera(cams[1], down, 1.01f), high = camera(cams[2], down, .93f);
    for (int y = 4; y < 12; ++y)
        for (int x = 24; x < 32; ++x) high.depth.pixels[y * 40 + x] = .6f;  // a box 41 cm above the lower floor
    const auto r = wf::collision(fuse({low, low_too, high, high}).field, cams);
    float box = 0, step = 0;
    for (const auto& p : r.mesh.vertices)
        if (p[2] > .3f)
            box = std::max(box, p[2]);
        else if (p[0] < 1.4f || p[1] < .2f)  // away from the box
            step = std::max(step, p[2] - r.ground[0][2]);
    check(near(box, .45f, .05f), std::format("what stands on the floor stays ({} m)", box));
    check(step < .02f, std::format("the floors become one plane (step {} m)", step));
}

}

int main(int argc, char** argv) {
    return run({{"surface_placement", surface_placement},
                {"small_pieces", small_pieces},
                {"vanished_obstacle", vanished_obstacle},
                {"one_floor", one_floor}},
               argc, argv);
}
