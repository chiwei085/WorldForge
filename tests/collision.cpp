import std;
import worldforge;
#include "support.hpp"

namespace {
// The floor at z = 0.04 m is off the voxel lattice; a nearer speck forms a separate component.
constexpr float surface = .04f;
const std::array<wf::Vec3, 1> cam{{{.05f, .05f, 1.05f}}};

wf::EvidenceField scene(int repeats = 1) {
    auto v = camera(cam[0], down, 1.01f);
    for (int y = 4; y < 12; ++y)
        for (int x = 4; x < 12; ++x) v.depth.pixels[y * 40 + x] = .5f;
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    for (int i = 0; i < repeats; ++i) f.integrate(v);
    return f;
}

std::ptrdiff_t above_floor(const wf::TriMesh& m) {
    return std::ranges::count_if(m.vertices, [](auto& p) { return p[2] > .3f; });
}

// Half the nearest voxel-boundary error (0.04 m), allowing for rays missing voxel centres.
constexpr float tolerance = .02f;

// Returns floor triangle count and upward-facing count.
std::pair<int, int> floor_triangles(const wf::TriMesh& m) {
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
    const auto r = wf::collision(scene(), cam, {.min_component = 0});
    check(!r.mesh.triangles.empty() && r.dropped == 0, "every piece is kept with no minimum");
    check(above_floor(r.mesh) > 0, "setup: the speck is meshed");
    const auto [top, up] = floor_triangles(r.mesh);
    check(top > 100, std::format("the floor is meshed at its surface ({} triangles)", top));
    check(up == top, "triangles face out of the solid");
    const auto g = r.ground.value_or(std::array<float, 4>{});
    const float ground_z = -(g[0] * cam[0][0] + g[1] * cam[0][1] + g[3]) / g[2];
    check(r.ground && near(ground_z, surface, tolerance),
          std::format("the ground plane is the floor's surface under the camera (got z {})", ground_z));
}

void small_pieces_dropped() {
    const auto f = scene();
    const auto all = wf::collision(f, cam, {.min_component = 0}).mesh;
    const auto r = wf::collision(f, cam);
    check(r.dropped > 0 && above_floor(r.mesh) == 0,
          std::format("the speck is dropped as a small piece ({} triangles dropped)", r.dropped));
    check(floor_triangles(r.mesh).first == floor_triangles(all).first, "the floor is kept");
    check(r.mesh.triangles.size() + r.dropped == all.triangles.size(), "dropped pieces are removed whole");
}

void measured_small_piece() {
    const auto f = scene(3);
    const auto all = wf::collision(f, cam, {.min_component = 0}).mesh;
    const auto r = wf::collision(f, cam);
    check(above_floor(r.mesh) > 0, "a small repeatedly measured object is kept");
    check(r.mesh.triangles.size() == all.triangles.size(), "repeated measurements retain the small component");
}
}

int main(int argc, char** argv) {
    return run({{"surface_placement", surface_placement},
                {"small_pieces_dropped", small_pieces_dropped},
                {"measured_small_piece", measured_small_piece}},
               argc, argv);
}
