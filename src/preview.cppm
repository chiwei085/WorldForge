export module worldforge.preview;

import std;
import worldforge.observation;
import worldforge.reconstruction;
import worldforge.artifact;
import worldforge.inspection;
import worldforge.raster;
import worldforge.io;

export namespace wf {

View look_at(const Vec3& eye, const Vec3& target, int w, int h) {
    auto unit = [](Vec3 a) {
        const float n = norm(a);
        if (!(n > 0)) throw std::runtime_error("invalid camera direction");
        for (auto& x : a) x /= n;
        return a;
    };
    const auto z = unit(sub(target, eye));
    const auto x = unit(cross(z, std::abs(z[2]) > .99f ? Vec3{0, 1, 0} : Vec3{0, 0, 1}));
    const auto y = cross(z, x);
    View v;
    v.world_from_camera.m = {x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1], x[2], y[2], z[2], eye[2]};
    const float f = float(w) * .8f;
    v.intrinsics = {f, f, (w - 1) * .5f, (h - 1) * .5f, w, h};
    return v;
}

// Cameras outside the scene, for one that records none.
std::vector<View> exterior_views(const Artifact& a) {
    std::vector<View> views;
    const auto [lo, hi] = bounds(a.visual.vertices);
    Vec3 center;
    for (int i = 0; i < 3; ++i) center[i] = (lo[i] + hi[i]) / 2;
    const float radius = std::max(norm(sub(hi, lo)), .1f);
    for (const auto& offset : std::array<Vec3, 3>{{{1, 1, 1}, {-1, -1, 1}, {0, 0, 1}}}) {
        auto eye = center;
        for (int i = 0; i < 3; ++i) eye[i] += radius * offset[i];
        views.push_back(look_at(eye, center, 640, 480));
    }
    return views;
}

// The same field of view at another image width; 0 keeps the size.
Intrinsics resized(Intrinsics k, int width) {
    if (!width) return k;
    const float scale = float(width) / k.width;
    if (k.height * scale > 4096) throw std::runtime_error("preview aspect ratio produces an image that is too tall");
    k.width = width;
    k.height = std::max(1, int(std::round(k.height * scale)));
    k.fx *= scale;
    k.fy *= scale;
    k.cx = (k.cx + .5f) * scale - .5f;
    k.cy = (k.cy + .5f) * scale - .5f;
    return k;
}

Image<std::uint8_t> canvas(int width, int height) {
    return {width, height, 3, std::vector<std::uint8_t>(std::size_t(width) * height * 3, 20)};
}

constexpr std::array<std::string_view, 6> preview_modes{"rgb", "geometry", "depth", "evidence", "normal", "collision"};
using PreviewImages = std::array<Image<std::uint8_t>, preview_modes.size()>;  // BGR

// One set of images per view; depth fades to black at `range` metres. The arguments must outlive the generator.
std::generator<PreviewImages> render(const Artifact& a, std::span<const View> views, float range) {
    const auto atlas = read_image(a.texture);
    const auto normals = face_normals(a.visual);
    const auto collision_normals = face_normals(a.collision.vertices, a.collision.triangles);
    for (const auto& v : views) {
        const auto& k = v.intrinsics;
        const auto r = rasterize(a.visual.vertices, a.visual.triangles, v.world_from_camera, k, true, true);
        const auto coll = rasterize(a.collision.vertices, a.collision.triangles, v.world_from_camera, k);
        const auto ground = rasterize(a.ground.vertices, a.ground.triangles, v.world_from_camera, k);
        PreviewImages images;
        images.fill(canvas(k.width, k.height));
        auto paint = [&](int mode, std::size_t p, std::array<std::uint8_t, 3> bgr) {
            for (int c = 0; c < 3; ++c) images[mode].pixels[p * 3 + c] = bgr[c];
        };
        for (std::size_t p = 0; p < r.face.size(); ++p) {
            if (r.face[p] >= 0) {
                const auto f = r.face[p];
                const auto& b = r.barycentric[p];
                float u = 0, t = 0;
                for (int j = 0; j < 3; ++j) {
                    u += b[j] * a.uv[f][j][0];
                    t += b[j] * a.uv[f][j][1];
                }
                const int x = std::clamp(int(std::clamp(u, 0.f, 1.f) * atlas.width), 0, atlas.width - 1),
                          y = std::clamp(int((1 - std::clamp(t, 0.f, 1.f)) * atlas.height), 0, atlas.height - 1);
                paint(0, p, {atlas.at(x, y, 0), atlas.at(x, y, 1), atlas.at(x, y, 2)});
                const auto& n = normals[f];
                const auto shade = std::uint8_t(55 + 190 * std::abs(n[0] * .36f + n[1] * .48f + n[2] * .8f));
                paint(1, p, {shade, shade, shade});
                const auto depth = std::uint8_t(255 * (1 - std::clamp(r.depth[p] / range, 0.f, 1.f)));
                paint(2, p, {depth, depth, depth});
                paint(3, p,
                      a.visual.kind[f] == FaceKind::observed ? std::array<std::uint8_t, 3>{90, 200, 60}
                                                             : std::array<std::uint8_t, 3>{30, 130, 240});
                paint(4, p,
                      {std::uint8_t(127.5f * (1 + n[2])), std::uint8_t(127.5f * (1 + n[1])),
                       std::uint8_t(127.5f * (1 + n[0]))});
            }
            if (ground.depth[p] < coll.depth[p])
                paint(5, p, {120, 120, 120});
            else if (coll.face[p] >= 0) {
                const auto& n = collision_normals[coll.face[p]];
                const float shade = .25f + .75f * std::abs(n[0] * .36f + n[1] * .48f + n[2] * .8f);
                paint(5, p, {std::uint8_t(230 * shade), std::uint8_t(170 * shade), std::uint8_t(60 * shade)});
            }
        }
        co_yield std::move(images);
    }
}

// Contact sheet with one row of thumbnails per view.
struct Overview {
    static constexpr int tile_w = 256, tile_h = 192;
    static constexpr std::array<int, 3> columns{0, 3, 5};  // indices into preview_modes
    Image<std::uint8_t> image;

    explicit Overview(int rows) : image(canvas(tile_w * int(columns.size()), tile_h * rows)) {}

    void add(int row, const PreviewImages& images) {
        for (int col = 0; col < int(columns.size()); ++col) {
            const auto& im = images[columns[col]];
            const float scale = std::min(float(tile_w) / im.width, float(tile_h) / im.height);
            const int tw = std::max(1, int(im.width * scale)), th = std::max(1, int(im.height * scale));
            const int left = col * tile_w + (tile_w - tw) / 2, top = row * tile_h + (tile_h - th) / 2;
            for (int y = 0; y < th; ++y)
                for (int x = 0; x < tw; ++x)
                    for (int c = 0; c < 3; ++c)
                        image.pixels[(std::size_t(top + y) * image.width + left + x) * 3 + c] =
                            im.at(x * im.width / tw, y * im.height / th, c);
        }
    }
};

struct DepthDelta {
    std::size_t common = 0, only_a = 0, only_b = 0, within = 0;  // pixels
    double mean = 0;                                             // m, over the common pixels
    float maximum = 0;                                           // m
    // Green to red: difference up to `tolerance` and beyond; blue: only a; magenta: only b.
    Image<std::uint8_t> image;
};

// Meshes need `vertices` and `triangles` in a common frame.
DepthDelta depth_delta(const auto& a, const auto& b, const View& v, float tolerance, bool cull = false) {
    const auto& k = v.intrinsics;
    const auto x = rasterize(a.vertices, a.triangles, v.world_from_camera, k, false, cull),
               y = rasterize(b.vertices, b.triangles, v.world_from_camera, k, false, cull);
    DepthDelta r{.image = canvas(k.width, k.height)};
    double sum = 0;
    for (std::size_t i = 0; i < x.face.size(); ++i) {
        const bool p = x.face[i] >= 0, q = y.face[i] >= 0;
        auto* bgr = &r.image.pixels[3 * i];
        if (p && q) {
            ++r.common;
            const auto d = std::abs(x.depth[i] - y.depth[i]);
            sum += d;
            r.maximum = std::max(r.maximum, d);
            r.within += d <= tolerance;
            const auto intensity = std::uint8_t(255 * std::min(1.f, d / tolerance));
            bgr[1] = 255 - intensity, bgr[2] = intensity;
        } else if (p)
            ++r.only_a, bgr[0] = 255;
        else if (q)
            ++r.only_b, bgr[0] = bgr[2] = 255;
    }
    if (r.common) r.mean = sum / r.common;
    return r;
}

}
