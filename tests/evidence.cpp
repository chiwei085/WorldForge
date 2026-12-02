import std;
import worldforge;

namespace {
int failures = 0;
void check(bool ok, std::string_view what) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL: {}", what);
}

// 5x5 camera at the centre of voxel (0,0,0) looking down +z, every pixel reading `z`.
wf::View wall(float z) {
    wf::View v;
    v.intrinsics = {5, 5, 2, 2, 5, 5};
    v.depth = {5, 5, 1, std::vector<float>(25, z)};
    v.world_from_camera.m = {1, 0, 0, .05f, 0, 1, 0, .05f, 0, 0, 1, .05f};
    return v;
}
}

int main() {
    using enum wf::Occupancy;
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(wall(2));
    check(f.state(wf::Voxel{0, 0, 10}) == free, "space before the wall is free");
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "the wall is occupied");
    check(f.state(wf::Voxel{0, 0, 25}) == unknown, "space behind the wall is unknown");
    check(f.state(wf::Voxel{0, 5, 10}) == unknown, "space outside the frustum is unknown");

    f.integrate(wall(2));
    auto e = f.evidence({0, 0, 20});
    check(e.hits == 2 && e.passes == 0, "tallies count views, not rays");
    check(f.evidence({0, 0, 0}).passes == 2, "camera voxel: one pass per view");

    // Noise that outgrows the band (the voxel diagonal) at 4 m; one such reading is too weak to count.
    wf::EvidenceField far({.voxel_size = .1f, .depth_noise = .1f * std::numbers::sqrt3_v<float> / 16});
    check(std::abs(far.max_range() - 4) < 1e-3f, "surfaces are placed while the noise fits the band");
    far.integrate(wall(6));
    check(far.state(wf::Voxel{0, 0, 39}) == unknown, "one reading at the edge of trust observes nothing");
    far.integrate(wall(6)), far.integrate(wall(6));
    check(far.state(wf::Voxel{0, 0, 39}) == free, "untrusted readings still clear space up to max_range");
    check(far.state(wf::Voxel{0, 0, 60}) == unknown, "untrusted reading leaves its endpoint unknown");
    check(std::ranges::none_of(far.cells(), [](const auto& c) { return std::get<1>(c).hits > 0; }),
          "untrusted reading adds no hits");

    for (auto [v, e] : f.cells()) check(f.voxel_of(f.center(v)) == v, "voxel key round-trips");

    for (int i = -16; i <= 16; ++i) {
        if (i == 0) continue;
        auto v = wall(2);
        v.world_from_camera.m[3] += i * 10.f;
        f.integrate(v);
    }
    check(f.evidence({-1600, 0, 20}).hits == 1 && f.evidence({1600, 0, 20}).hits == 1,
          "distant views retain their wall evidence");
    check(f.evidence({0, 0, 20}).hits == 2, "growth preserves existing blocks");
    f.integrate(wall(2));
    check(f.evidence({0, 0, 20}).hits == 3, "cached block can be revisited after growth");
    check(std::size_t(std::ranges::distance(f.cells())) == f.observed(), "cells visits every observed voxel once");

    // TSDF: the wall is at z = 2.05, the centre of voxel 20; positive on the camera's side.
    check(std::abs(f.evidence({0, 0, 20}).sdf) < .01f, "sdf ~ 0 at the surface");
    check(std::abs(f.evidence({0, 0, 19}).sdf - .1f) < .01f, "sdf +1 voxel in front");
    check(std::abs(f.evidence({0, 0, 21}).sdf + .1f) < .01f, "sdf -1 voxel behind");
    check(f.evidence({0, 0, 10}).sdf_weight == 0, "no sdf outside the truncation band");

    // A reading weighs the probability that its error stays within its voxel: sigma is 3.6 cm at 6 m.
    wf::EvidenceField weighted({.voxel_size = .1f, .depth_noise = .001f});
    weighted.integrate(wall(6));
    const float w = std::erf(.05f / (std::numbers::sqrt2_v<float> * .036f));
    check(w > .8f && w < .9f && std::abs(weighted.evidence({0, 0, 60}).hits - w) < 1e-4f,
          "a noisy reading weighs P(|error| < half a voxel)");
    check(weighted.evidence({0, 0, 10}).passes == weighted.evidence({0, 0, 60}).hits,
          "its ray's passes carry the same weight");
    check(wf::EvidenceField({.voxel_size = .1f, .depth_noise = 0}).weight(6) == 1, "a noiseless reading weighs 1");

    // Blocks: negative coordinates map to their own cells.
    wf::EvidenceField neg({.voxel_size = .1f});
    auto back = wall(2);
    back.world_from_camera.m = {-1, 0, 0, -.05f, 0, 1, 0, .05f, 0, 0, -1, -.05f};  // looking down -z
    neg.integrate(back);
    check(neg.state(wf::Voxel{-1, 0, -21}) == wf::Occupancy::occupied, "wall at negative z");
    check(neg.state(wf::Voxel{-1, 0, -10}) == wf::Occupancy::free, "free space at negative z");
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
