import std;
import worldforge;

namespace {
int failures = 0;
void check(bool ok, std::string_view what) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL: {}", what);
}
}

int main() {
    // Wall at z=1; left half red, right half blue.
    wf::View v;
    v.intrinsics = {20, 20, 20, 20, 40, 40};
    v.depth = {40, 40, 1, std::vector<float>(1600, 1)};
    v.color = {40, 40, 3, std::vector<std::uint8_t>(1600 * 3)};
    for (int y = 0; y < 40; ++y)
        for (int x = 0; x < 40; ++x) v.color.pixels[(y * 40 + x) * 3 + (x < 20 ? 2 : 0)] = 255;  // BGR
    v.world_from_camera.m = {1, 0, 0, .05f, 0, 1, 0, .05f, 0, 0, 1, .05f};

    wf::EvidenceField f({.voxel_size = .1f, .depth_noise = 0});
    f.integrate(v);
    const std::array<wf::Vec3, 1> cam{{{.05f, .05f, .05f}}};
    auto m = wf::reconstruct(f, cam, {}).mesh;
    auto t = wf::texture(m, f, [&]() -> std::generator<wf::View> { co_yield v; });

    check(t.uv.size() == m.quads.size() && t.source.size() == m.quads.size(), "uv and source per quad");
    int painted = 0, right_colour = 0;
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        if (!(m.kind[i] == wf::FaceKind::observed)) {
            check(t.source[i] < 0, "inferred quads are not painted");
            continue;
        }
        if (t.source[i] < 0) continue;
        ++painted;
        float cx = 0;
        for (int j : m.quads[i]) cx += m.vertices[j][0] / 4;
        if (std::abs(cx - .05f) < .08f) continue;  // straddles the colour edge
        const auto& uv = t.uv[i];
        const float u = (uv[0][0] + uv[2][0]) / 2, w = 1 - (uv[0][1] + uv[2][1]) / 2;
        const auto* px =
            &t.atlas.pixels[(std::size_t(w * t.atlas.height) * t.atlas.width + int(u * t.atlas.width)) * 3];
        right_colour += cx < .05f ? (px[2] > 200 && px[0] < 50) : (px[0] > 200 && px[2] < 50);
    }
    check(painted > 50, std::format("observed wall quads are painted (got {})", painted));
    check(right_colour > painted / 2, std::format("tiles show what the camera saw ({} of {})", right_colour, painted));
    auto other = v;
    for (std::size_t i = 0; i < other.color.pixels.size(); i += 3)
        std::swap(other.color.pixels[i], other.color.pixels[i + 2]);
    auto blended = wf::texture(m, f, [&]() -> std::generator<wf::View> {
        co_yield v;
        co_yield other;
    });
    int purple = 0;
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        if (blended.source[i] < 0) continue;
        const auto& uv = blended.uv[i];
        const float u = (uv[0][0] + uv[2][0]) / 2, w = 1 - (uv[0][1] + uv[2][1]) / 2;
        const auto* px =
            &blended.atlas
                 .pixels[(std::size_t(w * blended.atlas.height) * blended.atlas.width + int(u * blended.atlas.width)) *
                         3];
        purple += std::abs(int(px[0]) - 128) <= 1 && px[1] == 0 && std::abs(int(px[2]) - 128) <= 1;
    }
    // Equal camera poses give equal weights: red and blue must mix to purple.
    check(purple > 50 && purple == painted, "both views contribute to the wall colour");
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
