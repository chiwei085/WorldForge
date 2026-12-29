import std;
import worldforge;
#include "support.hpp"

namespace {
constexpr float yaw = 2.1f;
const wf::Pose truth{{std::cos(yaw), -std::sin(yaw), 0, 3, std::sin(yaw), std::cos(yaw), 0, -1.5f, 0, 0, 1, .7f}};

// 60 true pairs with 2 cm of noise among 540 false ones, as partially overlapping recordings leave them.
void recovers_pose() {
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> at(-4, 4), noise(-.02f, .02f);
    std::vector<std::pair<wf::Vec3, wf::Vec3>> pairs;
    for (int i = 0; i < 600; ++i) {
        const wf::Vec3 a{at(rng), at(rng), at(rng) / 4 + 1};
        auto b = i < 60 ? truth * a : wf::Vec3{at(rng), at(rng), a[2]};
        for (float& x : b) x += noise(rng);
        pairs.emplace_back(a, b);
    }
    const auto a = wf::fit_planar(pairs);
    check(a.inliers >= 60 && a.inliers < 70 && a.rms < .03f, std::format("{} inliers, rms {}", a.inliers, a.rms));
    check(a.reliable(.15f), "distributed inliers and low error establish a reliable match");
    for (int k = 0; k < 12; ++k)
        check(near(a.to_from.m[k], truth.m[k], .02f), std::format("pose element {}: {}", k, a.to_from.m[k]));
}

void ambiguous_alignment() {
    std::vector<std::pair<wf::Vec3, wf::Vec3>> pairs;
    for (int i = 0; i < 40; ++i) {
        const wf::Vec3 p{float(i % 8), float(i / 8), .5f};
        pairs.emplace_back(p, p);
        auto q = p;
        q[0] += 12;
        pairs.emplace_back(p, q);
    }
    const auto a = wf::fit_planar(pairs, .1f);
    check(a.inliers == 40 && a.competing == 40 && !a.reliable(.1f), "two equally plausible placements are rejected");
}

void source_graph() {
    wf::Pose shift;
    shift.m[3] = 2;
    const wf::Alignment a{truth, 40, .01f, 60, {}, 1, 40}, b{shift, 30, .01f, 50, {}, 1, 30};
    std::vector<wf::SessionMatch> matches{{2, 0, a}, {1, 2, b}};
    std::vector<std::optional<wf::Pose>> known(3);
    known[0] = wf::Pose{};
    auto placed = wf::place_sources(known, matches, .1f);
    check(placed.has_value(), "recording 1 can overlap recording 2 instead of recording 0");
    if (placed) {
        check((*placed)[2].m == truth.m, "anchor transform");
        check((*placed)[1].m == (truth * shift).m, "chain transform");
    }
    matches.push_back({1, 0, {wf::Pose{}, 40, .01f, 50, {}, 1, 40}});
    check(!wf::place_sources(known, matches, .1f), "inconsistent overlap cannot silently place a recording");
    matches.clear();
    check(!wf::place_sources(known, matches, .1f), "disconnected recordings are rejected");
    known[1] = shift;
    known[2] = truth;
    check(wf::place_sources(known, matches, .1f).has_value(), "known frames need no shared images");
}

void every_camera() {
    auto views = []() -> std::generator<wf::View> {
        auto v = camera({0, 0, 0}, forward, 2, 160, 80);
        v.camera = 3;
        v.color = {160, 160, 1, std::vector<std::uint8_t>(160 * 160)};
        std::mt19937 rng(99);
        for (auto& p : v.color.pixels) p = std::uint8_t(rng());
        co_yield v;
    };
    check(!wf::landmarks(views()).points.empty(), "features from any camera can align a recording");
}

void nothing_shared() {
    check(wf::fit_planar({}).inliers == 0, "no pairs: no match");
    check(wf::align({}, {}).inliers == 0, "no landmarks: no match");
}
}

int main(int argc, char** argv) {
    return run({{"recovers_pose", recovers_pose},
                {"ambiguous_alignment", ambiguous_alignment},
                {"nothing_shared", nothing_shared},
                {"source_graph", source_graph},
                {"every_camera", every_camera}},
               argc, argv);
}
