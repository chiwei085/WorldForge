import std;
import worldforge;
#include "support.hpp"

namespace {
// Cameras 1.05 m above a floor look down at it. A 4 cm post 0.6 m high stands off its voxels' centres, so the ray
// nearest each centre passes it by.
struct Scene {
    wf::EvidenceField field{{.voxel_size = .1f, .depth_noise = 0}};
    std::vector<wf::Vec3> cameras;
    std::vector<wf::View> views;
};
Scene post(int views, float step, float lift = 0, int seen = 1000) {
    Scene s;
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
        s.field.integrate(v);
        s.views.push_back(std::move(v));
        s.cameras.push_back(v.world_from_camera.translation());
    }
    return s;
}

std::vector<wf::Voxel> refine(Scene& s) {
    s.field.refine([&]() -> std::generator<wf::View> {
        for (const auto& v : s.views) co_yield v;
    });
    std::vector<wf::Voxel> found;
    for (auto [v, e] : s.field.cells())
        if (s.field.surface_supported(e)) found.push_back(v);
    return found;
}

void keeps_the_post() {
    auto s = post(16, .05f);
    auto near_post = [&](const auto& mesh) {
        return std::ranges::count_if(mesh.vertices, [](const wf::Vec3& p) {
            return std::abs(p[0]) < .2f && std::abs(p[1]) < .2f && p[2] > .15f && p[2] < .7f;
        });
    };
    const auto drawn = near_post(wf::reconstruct(s.field, s.cameras).mesh);
    const auto solid = near_post(wf::collision(s.field, s.cameras, {.min_component = 0}).mesh);
    const auto found = refine(s);
    check(!found.empty(), "views from many places find the post");
    for (const auto& v : found)
        check(v[2] == 0 || (std::abs(v[0]) <= 1 && std::abs(v[1]) <= 1 && v[2] > 0 && v[2] <= 6),
              std::format("only measured floor or post locations are supported ({} {} {})", v[0], v[1], v[2]));
    check(near_post(wf::reconstruct(s.field, s.cameras).mesh) > drawn, "supported surfaces draw more of the post");
    check(near_post(wf::collision(s.field, s.cameras, {.min_component = 0}).mesh) > solid, "and collide with it");
}

void needs_repetition() {
    auto one = post(1, .15f);
    check(refine(one).empty(), "one view cannot establish an off-centre surface");
    auto stationary = post(16, .001f);
    check(refine(stationary).empty(), "many views from one place are not enough");
}

void elevated_surface() {
    auto s = post(16, .05f, 2);
    const auto found = refine(s);
    check(std::ranges::any_of(found, [](const auto& v) { return v[2] >= 20 && v[2] <= 26; }),
          "the same object can be recovered well above the floor");
}

void contradicted_surface() {
    auto s = post(16, .05f, 0, 4);
    const auto found = refine(s);
    check(std::ranges::none_of(found, [](const auto& v) { return v[2] > 1 && v[2] <= 6; }),
          "later views through the same location reject a vanished object");
}

void isolated_pixels() {
    Scene s;
    for (int i = -5; i <= 5; ++i) {
        auto v = camera({.02f - i * .04f, .02f, -.49f}, forward, 2, 60, 50);
        v.depth.pixels[30 * 60 + 30 + 2 * i] = 1;
        s.field.integrate(v);
        s.views.push_back(std::move(v));
    }
    check(s.field.state(wf::Voxel{0, 0, 5}) == wf::Occupancy::free, "centre rays miss the tiny surface");
    const auto found = refine(s);
    check(std::ranges::find(found, wf::Voxel{0, 0, 5}) != found.end(),
          "one-pixel measurements from independent views establish a surface without neighbours");
    const auto count = s.field.supported_surfaces();
    refine(s);
    check(s.field.supported_surfaces() == count, "replaying the same evidence does not compound support");
    check(std::size_t(std::ranges::distance(s.field.cells())) == s.field.observed(), "refined cells remain observable");
}

}

int main(int argc, char** argv) {
    return run({{"keeps_the_post", keeps_the_post},
                {"needs_repetition", needs_repetition},
                {"elevated_surface", elevated_surface},
                {"contradicted_surface", contradicted_surface},
                {"isolated_pixels", isolated_pixels}},
               argc, argv);
}
