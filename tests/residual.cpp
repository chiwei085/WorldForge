import std;
import worldforge;
#include "support.hpp"

namespace {
// A wall 1.02 m ahead, reconstructed; then looked at through a narrower lens, so the widest rays graze
// the frustum's own inferred sides, every pixel reading `depth`.
wf::Residual measure(float depth) {
    const auto v = camera({.05f, .05f, .05f}, forward, 1.02f);
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    const auto m = wf::reconstruct(f, cam).mesh;
    auto views = [&]() -> std::generator<wf::View> {
        auto w = camera({.05f, .05f, .05f}, forward, depth, 40, 40);
        co_yield w;
    };
    return wf::residual(m, f, views());
}

void wall_where_seen() {
    const auto r = measure(1.02f);
    check(r.readings == 1600 && r.covered > .99f, std::format("every reading meets the mesh ({})", r.covered));
    check(std::abs(r.median) < .01f, std::format("the wall is where it was seen (median {} m)", r.median));
    check(r.within_voxel > .9f, std::format("readings lie within a voxel of the mesh ({})", r.within_voxel));
}

void short_reading() {
    const auto r = measure(.72f);
    check(near(r.median, .3f, .02f), std::format("a reading 0.3 m short has the mesh behind it ({} m)", r.median));
    check(r.within_voxel < .1f, "and is not within a voxel");
    check(r.behind > .9f && r.in_front < .1f, "the separate residual signs report the lost surface");
}

void valid_measurements() {
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0, .max_depth = 1});
    auto v = camera({0, 0, 0}, forward, 2, 4, 4);
    auto views = [&]() -> std::generator<wf::View> { co_yield v; };
    const auto invalid = wf::residual({}, f, views());
    check(invalid.readings == 0, "out-of-range readings never enter residuals");
    v.max_depth = 3;
    check(wf::residual({}, f, views()).readings == 16, "camera-specific range overrides the shared default");
}
void near_plane_clipping() {
    const std::vector<wf::Vec3> points{{-1, -1, -.1f}, {1, -1, 1}, {0, 1, 1}};
    const std::vector<std::array<int, 3>> faces{{0, 1, 2}};
    auto r = wf::rasterize(points, faces, wf::Pose{}, wf::Intrinsics{20, 20, 20, 20, 40, 40}, true);
    check(std::ranges::count(r.face, 0) > 0, "triangles crossing the camera plane remain visible");
    for (std::size_t i = 0; i < r.face.size(); ++i)
        if (r.face[i] >= 0) {
            const auto& w = r.barycentric[i];
            check(near(w[0] + w[1] + w[2], 1, 1e-4f), "clipped barycentric weights sum to one");
        }
}

// Two triangles sharing an edge, and a third on that same edge.
void mesh_statistics() {
    const std::vector<wf::Vec3> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0, 0, 5}};
    const std::vector<std::array<int, 3>> faces{{0, 1, 2}, {1, 3, 2}, {1, 2, 4}};
    const auto two = wf::inspect(points, std::span(faces).first(2));
    check(two.area == 1 && two.boundary_edges == 4 && two.nonmanifold_edges == 0, "a square has four open edges");
    const auto all = wf::inspect(points, faces);
    check(all.nonmanifold_edges == 1 && all.nonmanifold_examples.size() == 1, "three faces on one edge");
    const auto high = wf::inspect(points, faces, {}, std::array{0.f, 0.f, 4.f, 1.f, 1.f, 5.f});
    check(high.triangles == 1 && high.vertices == 3 && high.lo[2] == 0, "a region selects triangles, not bounds");
}

void depth_difference() {
    const wf::TriMesh a{{{-9, -9, 2}, {9, -9, 2}, {0, 9, 2}}, {{0, 1, 2}}};
    auto b = a;
    for (auto& p : b.vertices) p[2] = 2.5f;
    const auto v = wf::look_at({0, 0, 0}, {0, 0, 1}, 16, 16);
    const auto d = wf::depth_delta(a, b, v, .1f);
    check(d.common == 256 && d.within == 0 && near(float(d.mean), .5f, 1e-5f), "parallel planes 0.5 m apart");
    check(d.image.at(8, 8, 2) == 255 && d.image.at(8, 8, 1) == 0, "beyond tolerance is red");
    const auto missing = wf::depth_delta(a, wf::TriMesh{}, v, .1f);
    check(missing.only_a == 256 && missing.common == 0, "a surface in one scene only");
}

}

int main(int argc, char** argv) {
    return run({{"wall_where_seen", wall_where_seen},
                {"short_reading", short_reading},
                {"valid_measurements", valid_measurements},
                {"near_plane_clipping", near_plane_clipping},
                {"mesh_statistics", mesh_statistics},
                {"depth_difference", depth_difference}},
               argc, argv);
}
