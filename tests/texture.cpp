import std;
import worldforge;
#include "support.hpp"

namespace {
// Wall at world z = 1.05 m filling an n x n camera's view; `bgr(x, y)` supplies colour by pixel.
struct Scene {
    wf::View view;
    wf::EvidenceField field{{.voxel_size = .1f, .depth_noise = 0}};
    wf::Mesh mesh;

    explicit Scene(auto bgr, int n = 40, float focal = 20) : view(camera({.05f, .05f, .05f}, forward, 1, n, focal)) {
        view.color = {n, n, 3, std::vector<std::uint8_t>(std::size_t(n) * n * 3)};
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x)
                std::ranges::copy(bgr(x, y), view.color.pixels.begin() + (std::size_t(y) * n + x) * 3);
        field.integrate(view);
        const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
        mesh = wf::reconstruct(field, cam).mesh;
    }
    wf::Texture paint(std::vector<wf::View> views) const {
        return wf::texture(mesh, field, [&]() -> std::generator<wf::View> {
            for (const auto& v : views) co_yield v;
        });
    }
};

// BGR texel at barycentric (s, r) of face i: corner a + s (b - a) + r (c - a) in UV.
const std::uint8_t* texel(const wf::Texture& t, std::size_t i, float s = 1.f / 3, float r = 1.f / 3) {
    const auto& [a, b, c] = t.uv[i];
    const float u = a[0] + s * (b[0] - a[0]) + r * (c[0] - a[0]), v = a[1] + s * (b[1] - a[1]) + r * (c[1] - a[1]);
    return &t.atlas.pixels[(std::size_t((1 - v) * t.atlas.height) * t.atlas.width + int(u * t.atlas.width)) * 3];
}

wf::Vec3 centroid(const wf::Mesh& m, std::size_t i) {
    wf::Vec3 c{};
    for (int j : m.triangles[i])
        for (int k = 0; k < 3; ++k) c[k] += m.vertices[j][k] / 3;
    return c;
}

std::array<std::uint8_t, 3> red_blue(int x, int) {
    return x < 20 ? std::array<std::uint8_t, 3>{0, 0, 255} : std::array<std::uint8_t, 3>{255, 0, 0};
}

void tiles_show_the_view() {
    const Scene s(red_blue);
    const auto& m = s.mesh;
    const auto t = s.paint({s.view});
    check(t.uv.size() == m.triangles.size() && t.source.size() == m.triangles.size(), "uv and source per triangle");
    int painted = 0, right_colour = 0;
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        if (m.kind[i] != wf::FaceKind::observed) {
            check(t.source[i] < 0, "inferred triangles are not painted");
            continue;
        }
        if (t.source[i] < 0) continue;
        ++painted;
        const float cx = centroid(m, i)[0];
        if (std::abs(cx - .05f) < .08f) continue;  // straddles the colour edge
        const auto* px = texel(t, i);
        right_colour += cx < .05f ? (px[2] > 200 && px[0] < 50) : (px[0] > 200 && px[2] < 50);
    }
    check(painted > 50, std::format("observed wall triangles are painted (got {})", painted));
    check(right_colour > painted / 2, std::format("tiles show what the camera saw ({} of {})", right_colour, painted));
}

void invalid_depth_cannot_paint() {
    const Scene s(red_blue);
    auto v = s.view;
    v.max_depth = 1.01f;
    std::ranges::fill(v.depth.pixels, 1.02f);
    const auto t = s.paint({v});
    check(std::ranges::all_of(t.source, [](int source) { return source < 0; }),
          "a depth reading beyond the camera's range cannot support texture");
}

// Each texel inside a triangle shows the image where its point of the triangle projects. Blue and green
// rise one level per pixel along x and y: 2 mm pixels on the wall against texels 1/8 of a 0.1 m edge,
// so a texel one step off, or with the b and c axes swapped, is 6 levels out.
void uv_mapping() {
    constexpr int n = 256;
    constexpr float focal = 500;
    const Scene s([](int x, int y) { return std::array<std::uint8_t, 3>{std::uint8_t(x), std::uint8_t(y), 100}; }, n,
                  focal);
    const auto& m = s.mesh;
    const auto t = s.paint({s.view});
    const int T = wf::TextureParams{}.texels;
    const auto cam_from_world = s.view.world_from_camera.inverse();
    int faces = 0, texels = 0, right = 0;
    std::set<std::pair<long, long>> origins;
    for (std::size_t i = 0; i < m.triangles.size(); ++i) {
        if (t.source[i] < 0) continue;
        const auto& [ua, ub, uc] = t.uv[i];
        check(near((ub[0] - ua[0]) * t.atlas.width, T, 1e-3f) && near(ub[1], ua[1], 1e-6f) &&
                  near((ua[1] - uc[1]) * t.atlas.height, T, 1e-3f) && near(uc[0], ua[0], 1e-6f),
              "b lies T texels along +u from a, c T texels along -v");
        origins.emplace(std::lround(ua[0] * t.atlas.width), std::lround(ua[1] * t.atlas.height));
        const auto c = centroid(m, i);
        if (std::abs(c[0]) > .15f || std::abs(c[1]) > .15f || c[2] < 1) continue;  // in view, on the wall
        ++faces;
        const auto &a = m.vertices[m.triangles[i][0]], &b = m.vertices[m.triangles[i][1]],
                   &d = m.vertices[m.triangles[i][2]];
        for (int y = 1; y <= T; ++y)
            for (int x = 1; x + y <= T + 1; ++x) {  // texel centres inside the triangle
                const float sa = (x - .5f) / T, ra = (y - .5f) / T;
                wf::Vec3 w;
                for (int k = 0; k < 3; ++k) w[k] = a[k] + sa * (b[k] - a[k]) + ra * (d[k] - a[k]);
                const auto pc = cam_from_world * w;
                const float u = focal * pc[0] / pc[2] + n / 2, v = focal * pc[1] / pc[2] + n / 2;
                const auto* px = texel(t, i, sa, ra);
                ++texels;
                right += std::abs(px[0] - (u - .5f)) <= 1.5f && std::abs(px[1] - (v - .5f)) <= 1.5f && px[2] == 100;
            }
    }
    check(origins.size() == std::size_t(std::ranges::count_if(t.source, [](int v) { return v >= 0; })),
          "every painted triangle has its own tile");
    check(faces > 4 && right == texels,
          std::format("texels show their point's image ({} of {} in {} faces)", right, texels, faces));
}

// Equal poses give equal weights; clipped 0/255 samples leave exposure gains at 1.
void equal_views_blend() {
    const Scene s(red_blue);
    auto other = s.view;
    for (std::size_t i = 0; i < other.color.pixels.size(); i += 3)
        std::swap(other.color.pixels[i], other.color.pixels[i + 2]);
    const auto t = s.paint({s.view, other});
    int painted = 0, purple = 0;
    for (std::size_t i = 0; i < s.mesh.triangles.size(); ++i) {
        if (t.source[i] < 0) continue;
        const auto* px = texel(t, i);
        ++painted, purple += std::abs(int(px[0]) - 128) <= 1 && px[1] == 0 && std::abs(int(px[2]) - 128) <= 1;
    }
    check(purple > 50 && purple == painted, std::format("both views contribute ({} of {})", purple, painted));
}

// Zero-mean log gains place the corrected views at their geometric mean, a factor sqrt(2) from each.
void exposure_correction() {
    constexpr std::array<std::uint8_t, 3> bright{200, 120, 60};
    const Scene s([&](int, int) { return bright; });
    auto dim = s.view;
    for (auto& c : dim.color.pixels) c /= 2;
    const auto t = s.paint({s.view, dim});
    for (int c = 0; c < 3; ++c)
        check(near(t.gain[1][c] / t.gain[0][c], 2, .02f) && near(t.gain[0][c] * t.gain[1][c], 1, .01f),
              std::format("channel {}: gains {} and {} undo the exposure", c, t.gain[0][c], t.gain[1][c]));
    int painted = 0, corrected = 0;
    for (std::size_t i = 0; i < s.mesh.triangles.size(); ++i) {
        if (t.source[i] < 0) continue;
        const auto* px = texel(t, i);
        ++painted;
        corrected += std::ranges::all_of(std::views::iota(0, 3), [&](int c) {
            return std::abs(px[c] - bright[c] / std::numbers::sqrt2_v<float>) <= 2;
        });
    }
    check(painted > 50 && corrected == painted,
          std::format("tiles show the exposure-corrected colour ({} of {})", corrected, painted));
}
}

int main(int argc, char** argv) {
    return run({{"tiles_show_the_view", tiles_show_the_view},
                {"invalid_depth_cannot_paint", invalid_depth_cannot_paint},
                {"uv_mapping", uv_mapping},
                {"equal_views_blend", equal_views_blend},
                {"exposure_correction", exposure_correction}},
               argc, argv);
}
