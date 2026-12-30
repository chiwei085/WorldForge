import std;
import worldforge;
#include "support.hpp"

namespace {
constexpr float finest = .025f;
constexpr float wall_z = 2.0125f;

struct Scene {
    wf::EvidenceField field{{.voxel_size = finest, .depth_noise = 0}};
    std::vector<wf::Vec3> cameras;
};

Scene fuse(const std::vector<wf::View>& views) {
    Scene s;
    s.cameras = wf::fuse(s.field, [&]() -> std::generator<wf::View> {
        for (const auto& v : views) co_yield v;
    });
    return s;
}

std::vector<wf::View> mixed_views() {
    auto far = camera({.0125f, .0125f, .0125f}, forward, 2, 32, 20);
    auto near = camera({.0125f, .0125f, 1.0125f}, forward, 1, 32, 80);
    return {std::move(far), std::move(near)};
}

void multiscale_surface() {
    const auto views = mixed_views();
    auto s = fuse(views);
    const auto& f = s.field;
    std::size_t fine = 0, coarse = 0, equivalent = 0;
    for (const auto& [v, e] : f.cells()) {
        equivalent += std::size_t(1) << (3 * e.level);
        if (e.sdf_weight > 0 && std::abs(f.center(v, e.level)[2] - wall_z) < .2f) {
            if (e.level == 0)
                ++fine;
            else
                ++coarse;
        }
    }
    check(fine > 0 && coarse > 0, std::format("one surface has fine and coarse evidence ({} / {})", fine, coarse));
    check(equivalent > f.observed() * 2,
          std::format("physical cells are compressed ({} / {})", equivalent, f.observed()));
    check(f.level_at(f.voxel_of({.0125f, .0125f, wall_z + .01f})) == 0, "near view refines the shared wall");
    check(f.level_at(f.voxel_of({.7f, .0125f, wall_z + .01f})) > 0, "far-only surface remains coarse");
    check(f.state(f.voxel_of({.0125f, .0125f, wall_z + .03f})) == wf::Occupancy::occupied,
          "surface exists at the fine scale");
    const auto render = wf::reconstruct(f, s.cameras, {.close_gaps = false}).mesh;
    check(!render.triangles.empty() && closed_oriented(render.triangles), "mixed levels close into an oriented mesh");
    const auto collision = wf::collision(f, s.cameras, {.min_component = 0}).mesh;
    int central = 0, accurate = 0;
    for (const auto& p : collision.vertices)
        if (p[2] > 1.7f && std::abs(p[0]) < .6f && std::abs(p[1]) < .6f) {
            ++central;
            accurate += near(p[2], wall_z, .05f);
        }
    check(central > 20 && accurate > .9f * central,
          std::format("coarse and fine collision surfaces meet the measured wall ({}/{})", accurate, central));
}

void order_independent() {
    auto views = mixed_views();
    auto a = fuse(views);
    std::ranges::reverse(views);
    auto b = fuse(views);
    std::map<wf::Voxel, int> expected, actual;
    for (const auto& [v, e] : a.field.cells()) expected[v] = e.level;
    for (const auto& [v, e] : b.field.cells()) actual[v] = e.level;
    check(expected == actual, "allocation and measured leaves are independent of recording order");
}

void unknown_and_detail() {
    auto views = mixed_views();
    auto& v = views[1];
    // The near image resolves a small foreground patch not resolved in the coarse image.
    for (int y = 14; y <= 18; ++y)
        for (int x = 14; x <= 18; ++x) v.depth.pixels[y * 32 + x] = .8f;
    for (int i = 0; i < 4; ++i) views.push_back(views[0]);
    auto s = fuse(views);
    const auto& f = s.field;
    const auto detail = f.voxel_of({.0125f, .0125f, 1.83f});
    check(f.level_at(detail) == 0 && f.state(detail) == wf::Occupancy::occupied,
          "repeated coarse readings cannot erase a fine foreground surface");
    check(f.state(f.voxel_of({5, 5, 1.5f})) == wf::Occupancy::unknown, "unobserved space stays unknown");
    auto missing = mixed_views().front();
    for (int y = 0; y < missing.depth.height; ++y)
        for (int x = 0; x < missing.depth.width / 2; ++x) missing.depth.pixels[y * missing.depth.width + x] = 0;
    auto partial = fuse({missing});
    check(partial.field.state(partial.field.voxel_of({-.35f, .0125f, 1.f})) == wf::Occupancy::unknown,
          "invalid measurements never declare an entire coarse cell free");
}

void planar_merge() {
    auto s = fuse({camera({.0125f, .0125f, .0125f}, forward, 1.031f, 80, 100)});
    int merged = 0;
    for (const auto& [origin, e] : s.field.cells()) merged += e.interpolated && e.level > 0;
    check(merged > 0, "smooth surfaces use larger cells while retaining finest-grid signs");
    const auto c = wf::collision(s.field, s.cameras, {.min_component = 0});
    int n = 0, accurate = 0;
    for (const auto& p : c.mesh.vertices)
        if (p[2] > .8f && std::abs(p[0]) < .2f && std::abs(p[1]) < .2f) {
            ++n;
            accurate += near(p[2], 1.0435f, finest);
        }
    check(n > 4 && accurate == n, "affine approximation retains the measured planar surface");
}

void untrusted_far() {
    auto v = camera({.0125f, .0125f, .0125f}, forward, 6, 16, 16);
    v.depth_noise = .1f;
    auto s = fuse({v});
    check(s.field.state(s.field.voxel_of({.0125f, .0125f, 2.f})) == wf::Occupancy::unknown,
          "readings beyond even the coarsest surface scale do not carve distant phantom free space");
}

void texture_scale() {
    auto v = camera({0, 0, 0}, forward, 1, 200, 200);
    v.color = {200, 200, 3, std::vector<std::uint8_t>(200 * 200 * 3, 150)};
    auto s = fuse({v});
    const wf::Mesh mesh{{{-.1f, -.1f, 1},
                         {-.1f, -.05f, 1},
                         {-.05f, -.1f, 1},
                         {.05f, -.2f, 1},
                         {.05f, .2f, 1},
                         {.35f, -.2f, 1},
                         {.35f, .2f, 1}},
                        {{0, 1, 2}, {3, 4, 5}, {4, 6, 5}},
                        {wf::FaceKind::observed, wf::FaceKind::observed, wf::FaceKind::inferred}};
    const auto t = wf::texture(mesh, s.field, [&]() -> std::generator<wf::View> { co_yield v; });
    auto texels = [&](int i) { return std::lround((t.uv[i][1][0] - t.uv[i][0][0]) * t.atlas.width); };
    check(t.source[0] >= 0 && t.source[1] >= 0, "both scales are painted from the camera");
    check(texels(1) > texels(0) && texels(2) == 1,
          "large observed faces retain image detail and inferred colors use compact tiles");
}

void ray_compatibility() {
    const auto view = camera({.05f, .05f, .05f}, forward, 1.48f);
    wf::EvidenceField fixed({.voxel_size = .1f, .depth_noise = 0}), adaptive({.voxel_size = .1f, .depth_noise = 0});
    fixed.integrate(view);
    wf::fuse(adaptive, [&]() -> std::generator<wf::View> { co_yield view; });
    for (int z = 13; z <= 16; ++z)
        for (int x : {-2, 0, 2}) {
            const wf::Voxel v{x, 0, z};
            if (fixed.state(v) == wf::Occupancy::unknown) continue;
            check(adaptive.state(v) == fixed.state(v),
                  "adaptive and fixed rays retain the same near-surface occupancy");
            const auto a = fixed.distance(v), b = adaptive.distance(v);
            if (a && b)
                check(
                    near(*a, std::clamp(*b, -fixed.truncation(), fixed.truncation()), .025f),
                    std::format(
                        "adaptive approximation retains the fixed evidence distance: x={}, z={}, level={}, fixed={}, adaptive={}",
                        x, z, adaptive.level_at(v), *a, *b));
        }
}

void cached_field() {
    auto s = fuse(mixed_views());
    std::stringstream bytes(std::ios::in | std::ios::out | std::ios::binary);
    s.field.save(bytes);
    const auto size = bytes.str().size();
    bytes.seekg(0);
    auto restored = wf::EvidenceField::restore(s.field.params(), bytes, size);
    check(restored.observed() == s.field.observed() && restored.views() == s.field.views(),
          "cache preserves leaf and view counts");
    for (const auto& [voxel, e] : s.field.cells()) {
        check(restored.state(voxel) == s.field.state(voxel), "cached occupancy");
        const auto a = s.field.distance(voxel), b = restored.distance(voxel);
        check(a.has_value() == b.has_value() && (!a || near(*a, *b, 1e-6f)), "cached distance");
    }
    const auto a = wf::collision(s.field, s.cameras, {.min_component = 0});
    const auto b = wf::collision(restored, s.cameras, {.min_component = 0});
    check(a.mesh.vertices == b.mesh.vertices && a.mesh.triangles == b.mesh.triangles,
          "cache preserves collision geometry exactly");
}

void cache_file() {
    const auto path = std::filesystem::temp_directory_path() / std::format("wf-cache-{}", std::random_device{}());
    auto s = fuse(mixed_views());
    const auto params = s.field.params();
    const auto observed = s.field.observed();
    const wf::FusionCache cache(path, "key");
    check(!cache.load(params), "no cache yet");
    cache.save({std::move(s.field), s.cameras, "line\nline"});
    const auto hit = cache.load(params);
    check(hit && hit->metadata == "line\nline" && hit->cameras == s.cameras && hit->field.observed() == observed,
          "metadata, cameras and evidence return");
    check(!wf::FusionCache(path, "other").load(params), "another key misses");
    std::fstream(path, std::ios::in | std::ios::out | std::ios::binary).seekp(100).put('!');
    check(!cache.load(params), "a damaged cache is ignored");
    std::ofstream(path) << "abc";
    check(wf::digest(path) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA-256 of a file");
    check(wf::digest_text("abc") == "3305b5693152f4854c6f30163b5c22215d2003cc363b0d59c3b641a92451f375",
          "the text digest that saved scenes carry");
    std::filesystem::remove(path);
}

}

int main(int argc, char** argv) {
    return run({{"multiscale_surface", multiscale_surface},
                {"order_independent", order_independent},
                {"unknown_and_detail", unknown_and_detail},
                {"planar_merge", planar_merge},
                {"untrusted_far", untrusted_far},
                {"texture_scale", texture_scale},
                {"ray_compatibility", ray_compatibility},
                {"cached_field", cached_field},
                {"cache_file", cache_file}},
               argc, argv);
}
