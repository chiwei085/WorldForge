import std;
import worldforge;
#include "support.hpp"

namespace {
using enum wf::Occupancy;

// Camera at the centre of voxel (0,0,0) looking down +z, every pixel reading `z`. Its pixels are finer than a
// voxel up to 8 m, so surfaces keep the finest cells.
wf::View wall(float z) { return camera({.05f, .05f, .05f}, forward, z, 40, 40); }

// Merging cells may move a distance by a quarter of the finest voxel.
constexpr float merged = .025f + 1e-4f;

void classify() {
    const auto f = fuse({wall(2)}).field;
    check(f.state(wf::Voxel{0, 0, 10}) == free, "space before the wall is free");
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "the wall is occupied");
    check(f.state(wf::Voxel{0, 0, 25}) == unknown, "space behind the wall is unknown");
    check(f.state(wf::Voxel{0, 8, 10}) == unknown, "space outside the frustum is unknown");
}

void views_not_rays() {
    const auto f = fuse({wall(2), wall(2)}).field;
    const auto wall_e = f.evidence({0, 0, 21});
    check(wall_e.behind == 2 && wall_e.front == 0, "weights count views, not rays");
    check(f.evidence({0, 0, 0}).front == 2, "camera voxel: one measurement per view");
    check(std::size_t(std::ranges::distance(f.cells())) == f.observed(), "cells visits every observed leaf once");
    for (auto [v, e] : f.cells()) check(f.voxel_of(f.center(v)) == v, "voxel key round-trips");
}

// Noise that outgrows the finest band (the voxel diagonal) at 4 m and the coarsest at 8^(1/2) times that.
void range_limit() {
    const wf::EvidenceParams p{.voxel_size = .1f, .depth_noise = .1f * std::numbers::sqrt3_v<float> / 16};
    const wf::EvidenceField model(p);
    check(near(model.max_range(wall(1), 0), 4, 1e-3f) && near(model.max_range(wall(1)), 4 * std::sqrt(8.f), 1e-3f),
          "surfaces are placed while the noise fits their cell's band");
    const auto far = fuse({wall(12), wall(12), wall(12)}, p).field;
    check(far.state(wf::Voxel{0, 0, 30}) == free, "untrusted readings still clear the finest trusted range");
    check(far.state(wf::Voxel{0, 0, 60}) == unknown && far.state(wf::Voxel{0, 0, 120}) == unknown,
          "but nothing beyond it");
    check(std::ranges::none_of(far.cells(), [](const auto& c) { return std::get<1>(c).behind > 0; }),
          "untrusted readings place no surface");
}

// Phantom readings past the sensor's range must not clear what lies on the way.
void depth_limit() {
    const wf::EvidenceParams p{.voxel_size = .1f, .depth_noise = 0, .max_depth = 5};
    check(fuse({wall(6)}, p).field.observed() == 0, "a reading beyond max_depth is no evidence at all");
    const auto f = fuse({wall(6), wall(2)}, p).field;
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "nearer readings count as before");
    auto v = wall(6);
    v.max_depth = 7;
    check(fuse({v}, p).field.state(wf::Voxel{0, 0, 60}) == occupied, "a camera can have a different valid range");
}

void distant_views() {
    std::vector<wf::View> views;
    for (int i = -4; i <= 4; ++i) {
        views.push_back(wall(2));
        views.back().world_from_camera.m[3] += i * 40.f;
    }
    const auto f = fuse(views).field;
    for (int x : {-1600, 0, 1600}) check(f.evidence({x, 0, 21}).behind == 1, "distant views keep their own wall");
}

void negative_coordinates() {
    auto back = wall(2);
    back.world_from_camera.m = {-1, 0, 0, -.05f, 0, 1, 0, .05f, 0, 0, -1, -.05f};  // looking down -z
    const auto f = fuse({back}).field;
    check(f.state(wf::Voxel{-1, 0, -21}) == occupied, "wall at negative z");
    check(f.state(wf::Voxel{-1, 0, -10}) == free, "free space at negative z");
}

// The wall is at z = 2.05, the centre of voxel 20; positive on the camera's side.
void tsdf() {
    const auto f = fuse({wall(2)}).field;
    check(near(f.evidence({0, 0, 20}).sdf, 0, merged), "sdf ~ 0 at the surface");
    check(near(f.evidence({0, 0, 19}).sdf, .1f, merged), "sdf +1 voxel in front");
    check(near(f.evidence({0, 0, 21}).sdf, -.1f, merged), "sdf -1 voxel behind");
    check(f.evidence({0, 0, 5}).sdf_weight == 0, "no sdf outside the truncation band");
    check(f.distance(wf::Voxel{0, 0, 5}).value_or(0) >= f.truncation(),
          "space seen free beyond the band is +truncation");
    check(!f.distance(wf::Voxel{0, 0, 40}), "space no ray reached has no distance");
}

// A reading weighs the probability that its error stays within its voxel: sigma is 3.6 cm at 6 m.
void noise_weight() {
    check(wf::EvidenceField(noiseless).weight(6, 0) == 1, "a noiseless reading weighs 1");
    const auto f = fuse({wall(6)}, {.voxel_size = .1f, .depth_noise = .001f}).field;
    const float w = std::erf(.05f / (std::numbers::sqrt2_v<float> * .036f));
    check(w > .8f && w < .9f && near(f.evidence({0, 0, 61}).behind, w, 1e-4f),
          std::format("a noisy reading weighs P(|error| < half a voxel) ({}, {})", f.evidence({0, 0, 61}).behind, w));
}

// Something seen once where two later views look straight through does not stay.
void vanished_obstacle() {
    check(fuse({wall(1)}).field.state(wf::Voxel{0, 0, 10}) == occupied, "setup: an obstacle 1 m ahead");
    check(fuse({wall(1), wall(2), wall(2)}).field.state(wf::Voxel{0, 0, 10}) == free,
          "views through a vanished obstacle outweigh it");
}

// A ray that clips a voxel's corner yields to one through its centre, whatever the order.
void nearest_ray() {
    for (bool clip_first : {true, false}) {
        wf::View two = wall(2);
        two.intrinsics = {20, 20, clip_first ? .8f : .2f, 0, 2, 1};  // at 1 m: near ray 1 cm aside, far ray 4 cm
        two.depth = {2, 1, 1, clip_first ? std::vector<float>{2, .98f} : std::vector<float>{.98f, 2}};
        const auto f = fuse({two}).field;
        const auto e = f.evidence({0, 0, 10});
        check(f.state(e) == occupied && e.behind == 1 && e.front == 0, "the ray nearest the centre measures the voxel");
    }
}

// Most views agree on a wall at 1.08 m; one overshoots within the band and another sees through it.
void median_distance() {
    const auto f = fuse({wall(1.03f), wall(1.03f), wall(1.03f), wall(1.15f), wall(2)}).field;
    const auto d = f.distance(wf::Voxel{0, 0, 10});
    check(d && near(*d, .03f, merged), std::format("outliers do not move the distance (got {})", d.value_or(0)));
}

// Votes near a tie are where a distance averaged on its own would contradict the occupancy.
void one_field() {
    std::vector<wf::View> views;
    for (int i = 0; i < 9; ++i) views.push_back(wall(i % 3 == 0 ? .95f : i % 3 == 1 ? 1.02f : 1.2f));
    const auto f = fuse(views).field;
    for (int z = 0; z < 14; ++z) {
        const wf::Voxel v{0, 0, z};
        const auto d = f.distance(v);
        check(d && (*d > 0) == (f.state(v) == free), std::format("distance and occupancy agree at z={}", z));
    }
}

void mixed_sensor_uncertainty() {
    auto a = wall(1.02f), b = wall(.94f);
    a.depth_noise = .001f;
    b.depth_noise = .2f;
    check(near(fuse({a, b}).field.evidence({0, 0, 10}).sdf, .02f, 5e-3f), "each camera contributes its own noise");
}
}

int main(int argc, char** argv) {
    return run({{"classify", classify},
                {"views_not_rays", views_not_rays},
                {"range_limit", range_limit},
                {"depth_limit", depth_limit},
                {"distant_views", distant_views},
                {"negative_coordinates", negative_coordinates},
                {"tsdf", tsdf},
                {"noise_weight", noise_weight},
                {"vanished_obstacle", vanished_obstacle},
                {"nearest_ray", nearest_ray},
                {"median_distance", median_distance},
                {"one_field", one_field},
                {"mixed_sensor_uncertainty", mixed_sensor_uncertainty}},
               argc, argv);
}
