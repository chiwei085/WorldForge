import std;
import worldforge;

namespace {
int failures = 0;
void check(bool ok, std::string_view what) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL: {}", what);
}
}

int main() {
    // A wall 1.02 m ahead; the mesh must put it back where the camera saw it.
    wf::View v;
    v.intrinsics = {20, 20, 20, 20, 40, 40};
    v.depth = {40, 40, 1, std::vector<float>(1600, 1.02f)};
    v.world_from_camera.m = {1, 0, 0, .05f, 0, 1, 0, .05f, 0, 0, 1, .05f};
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    const auto m = wf::reconstruct(f, cam, {}).mesh;
    // Looked at through a narrower lens: the widest rays graze the frustum's own inferred sides.
    auto views = [&](float depth) -> std::generator<wf::View> {
        wf::View w = v;
        w.intrinsics.fx = w.intrinsics.fy = 40;
        std::ranges::fill(w.depth.pixels, depth);
        co_yield w;
    };

    auto r = wf::residual(m, f, views(1.02f));
    check(r.readings == 1600 && r.covered > .99f, std::format("every reading meets the mesh ({})", r.covered));
    check(std::abs(r.median) < .01f, std::format("the wall is where it was seen (median {} m)", r.median));
    check(r.within_voxel > .9f, std::format("readings lie within a voxel of the mesh ({})", r.within_voxel));

    r = wf::residual(m, f, views(.72f));
    check(std::abs(r.median - .3f) < .02f,
          std::format("a reading 0.3 m short has the mesh behind it ({} m)", r.median));
    check(r.within_voxel < .1f, "and is not within a voxel");
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
