import std;
import worldforge;
#include "support.hpp"

namespace {
using enum wf::Occupancy;

// 5x5 camera at the centre of voxel (0,0,0) looking down +z, every pixel reading `z`.
wf::View wall(float z) { return camera({.05f, .05f, .05f}, forward, z, 5, 5); }

wf::EvidenceField noiseless() { return wf::EvidenceField({.voxel_size = .1f, .depth_noise = 0}); }

void classify() {
    auto f = noiseless();
    f.integrate(wall(2));
    check(f.state(wf::Voxel{0, 0, 10}) == free, "space before the wall is free");
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "the wall is occupied");
    check(f.state(wf::Voxel{0, 0, 25}) == unknown, "space behind the wall is unknown");
    check(f.state(wf::Voxel{0, 5, 10}) == unknown, "space outside the frustum is unknown");
}

void views_not_rays() {
    auto f = noiseless();
    f.integrate(wall(2)), f.integrate(wall(2));
    const auto e = f.evidence({0, 0, 20});
    check(e.behind == 2 && e.front == 0, "weights count views, not rays");
    check(f.evidence({0, 0, 0}).front == 2, "camera voxel: one measurement per view");
}

// Noise that outgrows the band (the voxel diagonal) at 4 m; one such reading is too weak to count.
void range_limit() {
    wf::EvidenceField far({.voxel_size = .1f, .depth_noise = .1f * std::numbers::sqrt3_v<float> / 16});
    check(near(far.max_range(), 4, 1e-3f), "surfaces are placed while the noise fits the band");
    far.integrate(wall(6));
    check(far.state(wf::Voxel{0, 0, 39}) == unknown, "one reading at the edge of trust observes nothing");
    far.integrate(wall(6)), far.integrate(wall(6));
    check(far.state(wf::Voxel{0, 0, 39}) == free, "untrusted readings still clear space up to max_range");
    check(far.state(wf::Voxel{0, 0, 60}) == unknown, "untrusted reading leaves its endpoint unknown");
    check(std::ranges::none_of(far.cells(), [](const auto& c) { return std::get<1>(c).behind > 0; }),
          "untrusted readings place no surface");
}

// Phantom readings past the sensor's range must not clear what lies on the way.
void depth_limit() {
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0, .max_depth = 5});
    f.integrate(wall(6));
    check(f.observed() == 0, "a reading beyond max_depth is no evidence at all");
    f.integrate(wall(2));
    check(f.state(wf::Voxel{0, 0, 20}) == occupied, "nearer readings count as before");
    auto v = wall(6);
    v.max_depth = 7;
    f.integrate(v);
    check(f.state(wf::Voxel{0, 0, 60}) == occupied, "a camera can have a different valid range");
}

void storage_growth() {
    auto f = noiseless();
    f.integrate(wall(2)), f.integrate(wall(2));
    for (int i = -16; i <= 16; ++i) {
        if (i == 0) continue;
        auto v = wall(2);
        v.world_from_camera.m[3] += i * 10.f;
        f.integrate(v);
    }
    check(f.evidence({-1600, 0, 20}).behind == 1 && f.evidence({1600, 0, 20}).behind == 1,
          "distant views retain their wall evidence");
    check(f.evidence({0, 0, 20}).behind == 2, "growth preserves existing blocks");
    f.integrate(wall(2));
    check(f.evidence({0, 0, 20}).behind == 3, "cached block can be revisited after growth");
    check(std::size_t(std::ranges::distance(f.cells())) == f.observed(), "cells visits every observed voxel once");
    for (auto [v, e] : f.cells()) check(f.voxel_of(f.center(v)) == v, "voxel key round-trips");
}

void negative_coordinates() {
    wf::EvidenceField f({.voxel_size = .1f});
    auto back = wall(2);
    back.world_from_camera.m = {-1, 0, 0, -.05f, 0, 1, 0, .05f, 0, 0, -1, -.05f};  // looking down -z
    f.integrate(back);
    check(f.state(wf::Voxel{-1, 0, -21}) == occupied, "wall at negative z");
    check(f.state(wf::Voxel{-1, 0, -10}) == free, "free space at negative z");
}

// The wall is at z = 2.05, the centre of voxel 20; positive on the camera's side.
void tsdf() {
    auto f = noiseless();
    f.integrate(wall(2));
    check(std::abs(f.evidence({0, 0, 20}).sdf) < .01f, "sdf ~ 0 at the surface");
    check(near(f.evidence({0, 0, 19}).sdf, .1f, .01f), "sdf +1 voxel in front");
    check(near(f.evidence({0, 0, 21}).sdf, -.1f, .01f), "sdf -1 voxel behind");
    check(f.evidence({0, 0, 10}).sdf_weight == 0, "no sdf outside the truncation band");
}

// A reading weighs the probability that its error stays within its voxel: sigma is 3.6 cm at 6 m.
void noise_weight() {
    check(noiseless().weight(6) == 1, "a noiseless reading weighs 1");
    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = .001f});
    f.integrate(wall(6));
    const float w = std::erf(.05f / (std::numbers::sqrt2_v<float> * .036f));
    check(w > .8f && w < .9f && near(f.evidence({0, 0, 60}).behind, w, 1e-4f),
          "a noisy reading weighs P(|error| < half a voxel)");
    check(f.evidence({0, 0, 10}).front == f.evidence({0, 0, 60}).behind, "the space before it carries the same weight");
}

// Something seen once where two later views look straight through does not stay.
void vanished_obstacle() {
    auto f = noiseless();
    f.integrate(wall(1));
    check(f.state(wf::Voxel{0, 0, 10}) == occupied, "setup: an obstacle 1 m ahead");
    f.integrate(wall(2)), f.integrate(wall(2));
    check(f.state(wf::Voxel{0, 0, 10}) == free, "views through a vanished obstacle outweigh it");
}

// A ray that clips a voxel's corner yields to one through its centre, whatever the order.
void nearest_ray() {
    for (bool clip_first : {true, false}) {
        auto f = noiseless();
        wf::View two = wall(2);
        two.intrinsics = {20, 20, clip_first ? .8f : .2f, 0, 2, 1};  // at 1 m: near ray 1 cm aside, far ray 4 cm
        two.depth = {2, 1, 1, clip_first ? std::vector<float>{2, .98f} : std::vector<float>{.98f, 2}};
        f.integrate(two);
        check(f.state(wf::Voxel{0, 0, 10}) == occupied && f.evidence({0, 0, 10}).behind == 1 &&
                  f.evidence({0, 0, 10}).front == 0,
              "the ray nearest the centre measures the voxel");
    }
}

// One wall read as 1.08 m from 1 m away and as 1.03 m from 3 m away: the distance is their
// inverse-variance mean, the near reading counting (2.98 / 1.03)^4 times the far one.
void inverse_variance_distance() {
    auto f = noiseless();
    f.integrate(wall(1.03f));
    auto far = wall(2.98f);
    far.world_from_camera.m[11] -= 2;
    f.integrate(far);
    const float wn = 1 / std::pow(1.03f, 4.f), wf_ = 1 / std::pow(2.98f, 4.f);
    const float want = (.03f * wn - .02f * wf_) / (wn + wf_);
    const auto d = f.distance(wf::Voxel{0, 0, 10});
    check(d && near(*d, want, 1e-5f),
          std::format("distance is the inverse-variance mean (got {}, want {})", d.value_or(0), want));
    check(f.distance(wf::Voxel{0, 0, 5}) == f.truncation(), "space seen free beyond the band is +truncation");
    check(!f.distance(wf::Voxel{0, 0, 40}), "space no ray reached has no distance");
}

void mixed_sensor_uncertainty() {
    auto f = noiseless();
    auto a = wall(1.03f), b = wall(.98f);
    a.depth_noise = .001f;
    b.depth_noise = .004f;
    f.integrate(a);
    f.integrate(b);
    const float wa = 1 / std::pow(.001f * 1.03f * 1.03f, 2), wb = 1 / std::pow(.004f * .98f * .98f, 2);
    const float want = (.03f * wa - .02f * wb) / (wa + wb);
    check(near(f.evidence({0, 0, 10}).sdf, want, 1e-5f), "each camera contributes its own inverse variance");
}
}

int main(int argc, char** argv) {
    return run({{"classify", classify},
                {"views_not_rays", views_not_rays},
                {"range_limit", range_limit},
                {"depth_limit", depth_limit},
                {"storage_growth", storage_growth},
                {"negative_coordinates", negative_coordinates},
                {"tsdf", tsdf},
                {"noise_weight", noise_weight},
                {"vanished_obstacle", vanished_obstacle},
                {"nearest_ray", nearest_ray},
                {"inverse_variance_distance", inverse_variance_distance},
                {"mixed_sensor_uncertainty", mixed_sensor_uncertainty}},
               argc, argv);
}
