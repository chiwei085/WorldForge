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

}

int main(int argc, char** argv) {
    return run({{"wall_where_seen", wall_where_seen},
                {"short_reading", short_reading},
                {"valid_measurements", valid_measurements},
                {"near_plane_clipping", near_plane_clipping}},
               argc, argv);
}
