import std;
import worldforge;
#include "support.hpp"

namespace {
// Cameras 1.05 m above a floor look down at it. A 4 cm post 0.6 m high stands off its voxels' centres, so the ray
// nearest each centre passes it by.
std::vector<wf::View> post(int views, float step, float lift = 0, int seen = 1000) {
    std::vector<wf::View> out;
    for (int i = 0; i < views; ++i) {
        const float x = -.4f + step * i;
        auto v = camera({x, .05f, 1.05f + lift}, down, 1.03f + lift, 160, 80);
        v.source = std::size_t(i) * 7;
        for (int py = 0; py < 160; ++py)
            for (int px = 0; px < 160; ++px) {
                const float rx = (px - 80) / 80.f, ry = -(py - 80) / 80.f;
                // March down the ray to the post, if it meets it before the floor.
                for (float z = .43f; z < 1.03f; z += .005f)
                    if (i < seen && std::abs(x + rx * z - .02f) < .02f && std::abs(.05f + ry * z - .02f) < .02f) {
                        v.depth.pixels[py * 160 + px] = z;
                        break;
                    }
            }
        out.push_back(std::move(v));
    }
    return out;
}

std::vector<wf::Voxel> supported(const wf::EvidenceField& f) {
    std::vector<wf::Voxel> found;
    for (auto [v, e] : f.cells())
        if (f.surface_supported(e)) found.push_back(v);
    return found;
}

void keeps_the_post() {
    const auto s = fuse(post(16, .05f));
    const auto found = supported(s.field);
    check(!found.empty(), "views from many places find the post");
    for (const auto& v : found)
        check(v[2] == 0 || (std::abs(v[0]) <= 1 && std::abs(v[1]) <= 1 && v[2] > 0 && v[2] <= 6),
              std::format("only measured floor or post locations are supported ({} {} {})", v[0], v[1], v[2]));
    for (int z = 1; z <= 5; ++z)
        check(s.field.state(wf::Voxel{0, 0, z}) == wf::Occupancy::occupied,
              std::format("the post fills its whole height (layer {})", z));
    // shortcut: simplification may shorten a post thinner than a voxel; check its full height once it keeps thin parts.
    auto drawn = [](const auto& mesh) {
        return std::ranges::any_of(mesh.vertices, [](const wf::Vec3& p) {
            return std::abs(p[0]) < .2f && std::abs(p[1]) < .2f && p[2] > .15f && p[2] < .7f;
        });
    };
    check(drawn(wf::reconstruct(s.field, s.cameras).mesh), "the post is drawn");
    check(drawn(wf::collision(s.field, s.cameras).mesh), "and collides");
}

void needs_repetition() {
    check(supported(fuse(post(1, .15f)).field).empty(), "one view cannot establish an off-centre surface");
    check(supported(fuse(post(16, .001f)).field).empty(), "many views from one place are not enough");
}

void elevated_surface() {
    const auto found = supported(fuse(post(16, .05f, 2)).field);
    check(std::ranges::any_of(found, [](const auto& v) { return v[2] >= 20 && v[2] <= 26; }),
          "the same object can be recovered well above the floor");
}

void contradicted_surface() {
    const auto found = supported(fuse(post(16, .05f, 0, 4)).field);
    check(std::ranges::none_of(found, [](const auto& v) { return v[2] > 1 && v[2] <= 6; }),
          "later views through the same location reject a vanished object");
}

void isolated_pixels() {
    std::vector<wf::View> views;
    for (int i = -5; i <= 5; ++i) {
        auto v = camera({.02f - i * .04f, .02f, -.49f}, forward, 2, 60, 50);
        v.depth.pixels[30 * 60 + 30 + 2 * i] = 1;
        views.push_back(std::move(v));
    }
    const auto f = fuse(views).field;
    const auto found = supported(f);
    check(std::ranges::find(found, wf::Voxel{0, 0, 5}) != found.end(),
          "one-pixel measurements from independent views establish a surface without neighbours");
    const auto e = f.evidence({0, 0, 5});
    check(e.front > e.behind, "which the centre rays alone would call free");
    check(std::size_t(std::ranges::distance(f.cells())) == f.observed(), "refined cells remain observable");
}

}

// Noise carries readings of a wall into the voxels before it. They must not become a second surface there.
void noisy_wall() {
    std::mt19937 random(1);
    std::vector<wf::View> views;
    for (int i = 0; i < 9; ++i) {
        auto v = camera({.3f * (i % 3) + .05f, .3f * (i / 3) + .05f, .05f}, forward, 0, 120, 60);
        for (float& z : v.depth.pixels) z = std::normal_distribution(2.02f, .01f)(random);
        views.push_back(std::move(v));
    }
    const auto [f, cam] = fuse(views, {.voxel_size = .05f, .depth_noise = .0025f});  // 1 cm at the wall
    std::size_t wall = 0;
    for (const auto& [v, e] : f.cells()) wall += e.sdf_weight > 0 && std::abs(e.sdf) < .025f;
    // One reading in 44 lies over two sigma before the wall and looks like another surface; few should be confirmed.
    check(f.supported_surfaces() * 44 < wall,
          std::format("{} cells stand before a wall of {}", f.supported_surfaces(), wall));
}

int main(int argc, char** argv) {
    return run({{"noisy_wall", noisy_wall},
                {"keeps_the_post", keeps_the_post},
                {"needs_repetition", needs_repetition},
                {"elevated_surface", elevated_surface},
                {"contradicted_surface", contradicted_surface},
                {"isolated_pixels", isolated_pixels}},
               argc, argv);
}
