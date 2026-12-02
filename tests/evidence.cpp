// Evidence field on a synthetic view: a camera 2 m in front of a wall.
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
}  // namespace

int main() {
    using enum wf::Occupancy;
    wf::EvidenceField f({.voxel_size = .1f, .max_range = 4, .stride = 1});
    f.integrate(wall(2));
    check(f.state(wf::Voxel{0, 0, 10}) == free, "space before the wall is free");
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "the wall is occupied");
    check(f.state(wf::Voxel{0, 0, 25}) == unknown, "space behind the wall is unknown");
    check(f.state(wf::Voxel{0, 5, 10}) == unknown, "space outside the frustum is unknown");

    f.integrate(wall(2));
    auto e = f.evidence({0, 0, 20});
    check(e.hits == 2 && e.passes == 0, "tallies count views, not rays");
    check(f.evidence({0, 0, 0}).passes == 2, "camera voxel: one pass per view");

    wf::EvidenceField far({.voxel_size = .1f, .max_range = 4, .stride = 1});
    far.integrate(wall(6));
    check(far.state(wf::Voxel{0, 0, 39}) == free, "untrusted reading still clears space up to max_range");
    check(far.state(wf::Voxel{0, 0, 60}) == unknown, "untrusted reading leaves its endpoint unknown");
    check(std::ranges::none_of(far.cells(), [](const auto& c) { return c.second.hits > 0; }),
          "untrusted reading adds no hits");

    for (auto [v, e] : f.cells()) check(f.voxel_of(f.center(v)) == v, "voxel key round-trips");
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
