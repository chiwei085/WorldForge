// The CLI owns JSON contracts; geometry and rendering remain in the WorldForge modules.
Json number(float x) { return std::isfinite(x) ? Json(x) : Json(); }
Json number(double x) { return std::isfinite(x) ? Json(x) : Json(); }

template <class T>
Array array(const T& v) {
    Array a;
    for (auto x : v) a.emplace_back(x);
    return a;
}

double numeric(const Json& v) {
    if (v.is_double()) return v.as_double();
    if (v.is_int64()) return double(v.as_int64());
    if (v.is_uint64()) return double(v.as_uint64());
    throw std::runtime_error("expected numeric provenance value");
}
float real(const Json& v) {
    const float x = float(numeric(v));
    if (!std::isfinite(x)) throw std::runtime_error("nonfinite provenance value");
    return x;
}
std::string str(const Json& v) { return std::string(v.as_string()); }

template <std::size_t N>
std::array<float, N> floats(const Json& v) {
    const auto& a = v.as_array();
    if (a.size() != N) throw std::runtime_error("invalid coordinate array length");
    std::array<float, N> out;
    for (std::size_t i = 0; i < N; ++i) out[i] = real(a[i]);
    return out;
}

std::string digest(const std::filesystem::path& p, std::uint64_t bytes = std::numeric_limits<std::uint64_t>::max()) {
    std::ifstream in(p, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + p.string());
    boost::hash2::sha2_256 hash;
    std::vector<char> buffer(1024 * 1024);
    while (bytes) {
        in.read(buffer.data(), std::min<std::uint64_t>(buffer.size(), bytes));
        const auto n = in.gcount();
        if (!n) break;
        hash.update(buffer.data(), n);
        bytes -= n;
    }
    if (in.bad()) throw std::runtime_error("cannot hash " + p.string());
    auto value = hash.result();
    std::string result;
    for (auto b : value) result += std::format("{:02x}", b);
    return result;
}
std::string digest_text(std::string_view s) {
    boost::hash2::sha2_256 hash(s.data(), s.size());
    std::string out;
    for (auto b : hash.result()) out += std::format("{:02x}", b);
    return out;
}

Object fingerprint(const std::string& filename) {
    const auto p = std::filesystem::canonical(filename);
    Object result{{"path", p.string()}, {"sha256", digest(p)}};
    const auto wal = p.string() + "-wal";
    if (std::filesystem::is_regular_file(wal) && std::filesystem::file_size(wal)) result["wal_sha256"] = digest(wal);
    return result;
}

Object calibration(const wf::DepthCalibration& c) {
    return {
        {"scale", c.scale},
        {"noise", c.noise ? number(*c.noise) : Json()},
        {"max_depth", c.max_depth ? (std::isfinite(*c.max_depth) ? Json(*c.max_depth) : Json("unbounded")) : Json()}};
}
wf::DepthCalibration calibration(const Object& o) {
    wf::DepthCalibration c;
    c.scale = real(o.at("scale"));
    if (!o.at("noise").is_null()) c.noise = real(o.at("noise"));
    if (!o.at("max_depth").is_null())
        c.max_depth = o.at("max_depth").is_string() && o.at("max_depth").as_string() == "unbounded"
                          ? std::numeric_limits<float>::infinity()
                          : real(o.at("max_depth"));
    c.validate();
    return c;
}
Object parameters(const wf::EvidenceParams& p) {
    return {{"voxel_m", p.voxel_size}, {"depth_noise", p.depth_noise}, {"max_depth_m", number(p.max_depth)}};
}
wf::EvidenceParams parameters(const Object& o) {
    return {real(o.at("voxel_m")), real(o.at("depth_noise")),
            o.at("max_depth_m").is_null() ? std::numeric_limits<float>::infinity() : real(o.at("max_depth_m"))};
}
Object provenance(const wf::Artifact& a) {
    if (a.provenance.empty()) return {};
    auto p = json::parse(a.provenance).as_object();
    if (numeric(p.at("schema")) != 1) throw std::runtime_error("unsupported WorldForge provenance schema");
    return p;
}

Object camera_json(const wf::View& v) {
    const auto& k = v.intrinsics;
    return {{"source", v.source},
            {"node", v.node_id},
            {"camera", v.camera},
            {"pose", array(v.world_from_camera.m)},
            {"intrinsics", Array{k.fx, k.fy, k.cx, k.cy, k.width, k.height}}};
}
wf::View camera_json(const Json& j) {
    const auto& o = j.as_object();
    wf::View v;
    v.world_from_camera.m = floats<12>(o.at("pose"));
    if (auto* source = o.if_contains("source")) v.source = std::size_t(numeric(*source));
    if (auto* node = o.if_contains("node")) v.node_id = int(numeric(*node));
    if (auto* camera = o.if_contains("camera")) v.camera = int(numeric(*camera));
    const auto k = floats<6>(o.at("intrinsics"));
    if (!(k[0] > 0 && k[1] > 0 && k[4] >= 1 && k[4] <= 16384 && k[5] >= 1 && k[5] <= 16384))
        throw std::runtime_error("invalid preview camera intrinsics");
    v.intrinsics = {k[0], k[1], k[2], k[3], int(k[4]), int(k[5])};
    return v;
}

Object describe_recording(const wf::ingest::RtabmapDb& db, const std::string& path, bool deep) {
    const auto& s = db.stats();
    struct Camera {
        int views = 0, with_depth = 0, with_color = 0;
        std::size_t measured = 0, pixels = 0;
        std::set<std::array<float, 6>> calibrations;
    };
    std::map<int, Camera> cameras;
    wf::Vec3 lo{}, hi{};
    int views = 0;
    if (deep) {
        for (const auto& v : db.views()) {
            auto& camera = cameras[v.camera];
            camera.with_depth += !v.depth.empty();
            camera.with_color += !v.color.empty();
            camera.pixels += v.depth.pixels.size();
            camera.measured += std::ranges::count_if(v.depth.pixels, [&](float z) { return v.valid_depth(z); });
        }
    }
    for (const auto& v : db.camera_views()) {
        auto& c = cameras[v.camera];
        ++c.views;
        const auto& k = v.intrinsics;
        c.calibrations.insert({k.fx, k.fy, k.cx, k.cy, float(k.width), float(k.height)});
        const auto p = v.world_from_camera.translation();
        if (!views++) lo = hi = p;
        for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], p[i]), hi[i] = std::max(hi[i], p[i]);
    }
    Array list;
    for (const auto& [index, c] : cameras) {
        Array intrinsics;
        for (const auto& k : c.calibrations) intrinsics.emplace_back(array(k));
        Object o{{"camera", index}, {"posed_views", c.views}, {"intrinsics", intrinsics}};
        if (deep) {
            o["rgb_views"] = c.with_color;
            o["depth_views"] = c.with_depth;
            o["measured_pixels"] = c.measured;
            o["depth_pixels"] = c.pixels;
        }
        list.emplace_back(std::move(o));
    }
    return {{"path", path},
            {"nodes", s.nodes},
            {"posed", s.posed},
            {"invalid", s.invalid},
            {"unposed", s.unposed},
            {"cameras", list},
            {"camera_bounds_m", views ? Json(Array{array(lo), array(hi)}) : Json()},
            {"decoded_images", deep}};
}

std::pair<wf::Vec3, wf::Vec3> bounds(std::span<const wf::Vec3> points) {
    if (points.empty()) return {};
    auto lo = points.front(), hi = lo;
    for (const auto& p : points)
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
    return {lo, hi};
}
wf::Vec3 sub(const wf::Vec3& a, const wf::Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
wf::Vec3 cross(const wf::Vec3& a, const wf::Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
float norm(const wf::Vec3& a) { return std::hypot(a[0], a[1], a[2]); }
wf::Vec3 unit(wf::Vec3 a) {
    const float n = norm(a);
    if (!(n > 0)) throw std::runtime_error("invalid camera direction");
    for (auto& x : a) x /= n;
    return a;
}

using Region = std::optional<std::array<float, 6>>;
Object describe_mesh(std::span<const wf::Vec3> points, std::span<const std::array<int, 3>> triangles,
                     std::span<const wf::FaceKind> labels = {}, Region region = {}) {
    const auto [lo, hi] = bounds(points);
    std::size_t faces = 0, degenerate = 0, observed = 0;
    double area = 0, observed_area = 0;
    std::unordered_map<std::uint64_t, unsigned> edges;
    Array degenerate_examples;
    std::vector<bool> selected(region ? points.size() : 0);
    for (std::size_t i = 0; i < triangles.size(); ++i) {
        const auto& t = triangles[i];
        const auto &a = points[t[0]], &b = points[t[1]], &c = points[t[2]];
        if (region) {
            bool outside = false;
            for (int k = 0; k < 3; ++k)
                outside |=
                    std::max({a[k], b[k], c[k]}) < (*region)[k] || std::min({a[k], b[k], c[k]}) > (*region)[k + 3];
            if (outside) continue;
        }
        if (region)
            for (int vertex : t) selected[vertex] = true;
        ++faces;
        const double surface = .5 * norm(cross(sub(b, a), sub(c, a)));
        area += surface;
        if (surface == 0) {
            ++degenerate;
            if (degenerate_examples.size() < 8) degenerate_examples.emplace_back(array(a));
        }
        if (!labels.empty() && labels[i] == wf::FaceKind::observed) ++observed, observed_area += surface;
        for (int j = 0; j < 3; ++j) {
            auto x = t[j], y = t[(j + 1) % 3];
            if (x > y) std::swap(x, y);
            ++edges[(std::uint64_t(x) << 32) | std::uint32_t(y)];
        }
    }
    std::size_t boundary = 0, nonmanifold = 0;
    Array boundary_examples, nonmanifold_examples;
    for (const auto& [key, n] : edges) {
        boundary += n == 1;
        nonmanifold += n > 2;
        auto* examples = n == 1 ? &boundary_examples : n > 2 ? &nonmanifold_examples : nullptr;
        if (examples && examples->size() < 8)
            examples->emplace_back(Array{array(points[key >> 32]), array(points[std::uint32_t(key)])});
    }
    Object out{{"vertices", region ? std::size_t(std::ranges::count(selected, true)) : points.size()},
               {"triangles", faces},
               {"area_m2", area},
               {"degenerate", degenerate},
               {"boundary_edges", boundary},
               {"nonmanifold_edges", nonmanifold},
               {"bounds_m", Array{array(lo), array(hi)}},
               {"degenerate_examples_m", degenerate_examples},
               {"boundary_examples_m", boundary_examples},
               {"nonmanifold_examples_m", nonmanifold_examples}};
    if (!labels.empty()) {
        out["observed_triangles"] = observed;
        out["inferred_triangles"] = faces - observed;
        out["observed_area_m2"] = observed_area;
        out["inferred_area_m2"] = area - observed_area;
    }
    return out;
}
Object describe_scene(const wf::Artifact& a, Region region = {}) {
    Object out{{"visual", describe_mesh(a.visual.vertices, a.visual.triangles, a.visual.kind, region)},
               {"collision", describe_mesh(a.collision.vertices, a.collision.triangles, {}, region)},
               {"ground", describe_mesh(a.ground.vertices, a.ground.triangles, {}, region)},
               {"texture", a.texture},
               {"provenance", provenance(a)}};
    if (region) out["region_triangle_bounds_overlap_m"] = array(*region);
    return out;
}

wf::View look_at(const wf::Vec3& eye, const wf::Vec3& target, int w, int h) {
    const auto z = unit(sub(target, eye));
    const auto x = unit(cross(z, std::abs(z[2]) > .99f ? wf::Vec3{0, 1, 0} : wf::Vec3{0, 0, 1}));
    const auto y = cross(z, x);
    wf::View v;
    v.world_from_camera.m = {x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1], x[2], y[2], z[2], eye[2]};
    const float f = float(w) * .8f;
    v.intrinsics = {f, f, (w - 1) * .5f, (h - 1) * .5f, w, h};
    return v;
}
std::vector<wf::View> views_for(const wf::Artifact& a) {
    std::vector<wf::View> views;
    const auto p = provenance(a);
    if (const auto* v = p.if_contains("preview_views"))
        for (const auto& j : v->as_array()) views.push_back(camera_json(j));
    if (!views.empty()) return views;
    const auto [lo, hi] = bounds(a.visual.vertices);
    wf::Vec3 center;
    for (int i = 0; i < 3; ++i) center[i] = (lo[i] + hi[i]) / 2;
    const float radius = std::max(norm(sub(hi, lo)), .1f);
    for (const auto& offset : std::array<wf::Vec3, 3>{{{1, 1, 1}, {-1, -1, 1}, {0, 0, 1}}}) {
        auto eye = center;
        for (int i = 0; i < 3; ++i) eye[i] += radius * offset[i];
        views.push_back(look_at(eye, center, 640, 480));
    }
    return views;
}
wf::Intrinsics resized(wf::Intrinsics k, int width) {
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

void save_json(const std::filesystem::path& p, const Json& j) {
    std::ofstream out(p);
    out << json::serialize(j) << '\n';
    if (!out) throw std::runtime_error("cannot write " + p.string());
}
Json load_json(const std::filesystem::path& p) {
    std::ifstream in(p);
    if (!in) throw std::runtime_error("cannot read " + p.string());
    return json::parse(std::string(std::istreambuf_iterator<char>(in), {}));
}

Object preview(const wf::Artifact& a, const std::filesystem::path& dir, std::vector<wf::View> views, int width,
               float range) {
    std::filesystem::create_directories(dir);
    const auto atlas = wf::read_image(a.texture);
    const auto normals = wf::face_normals(a.visual);
    const auto collision_normals = wf::face_normals(wf::Mesh{a.collision.vertices, a.collision.triangles, {}});
    Array manifest;
    constexpr int tile_w = 256, tile_h = 192;
    wf::Image<std::uint8_t> overview{
        tile_w * 3, int(views.size()) * tile_h, 3,
        std::vector<std::uint8_t>(std::size_t(tile_w) * 3 * tile_h * views.size() * 3, 20)};
    for (std::size_t i = 0; i < views.size(); ++i) {
        auto& v = views[i];
        v.intrinsics = resized(v.intrinsics, width);
        const auto& k = v.intrinsics;
        const auto r = wf::rasterize(a.visual.vertices, a.visual.triangles, v.world_from_camera, k, true, .001f, true);
        auto coll = wf::rasterize(a.collision.vertices, a.collision.triangles, v.world_from_camera, k);
        const auto ground = wf::rasterize(a.ground.vertices, a.ground.triangles, v.world_from_camera, k);
        std::array<wf::Image<std::uint8_t>, 6> images;
        for (auto& im : images)
            im = {k.width, k.height, 3, std::vector<std::uint8_t>(std::size_t(k.width) * k.height * 3, 20)};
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
                      a.visual.kind[f] == wf::FaceKind::observed ? std::array<std::uint8_t, 3>{90, 200, 60}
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
        Object row = camera_json(v);
        Object files;
        constexpr std::array<std::string_view, 6> names{"rgb", "geometry", "depth", "evidence", "normal", "collision"};
        for (int j = 0; j < 6; ++j) {
            const auto name = std::format("{:02}-{}.png", i, names[j]);
            wf::write_image(dir / name, images[j]);
            files[names[j]] = name;
        }
        for (int col = 0; col < 3; ++col) {
            const auto& im = images[std::array<int, 3>{0, 3, 5}[col]];
            const float scale = std::min(float(tile_w) / im.width, float(tile_h) / im.height);
            const int tw = std::max(1, int(im.width * scale)), th = std::max(1, int(im.height * scale));
            for (int y = 0; y < th; ++y)
                for (int x = 0; x < tw; ++x)
                    for (int c = 0; c < 3; ++c)
                        overview.pixels[(std::size_t(i * tile_h + y + (tile_h - th) / 2) * overview.width +
                                         col * tile_w + x + (tile_w - tw) / 2) *
                                            3 +
                                        c] = im.at(x * im.width / tw, y * im.height / th, c);
        }
        row["images"] = files;
        manifest.emplace_back(std::move(row));
    }
    wf::write_image(dir / "overview.png", overview);
    Object report{{"views", manifest},
                  {"depth_max_m", range},
                  {"output", dir.string()},
                  {"overview", "overview.png"},
                  {"overview_columns", Array{"rgb", "evidence", "collision"}}};
    save_json(dir / "views.json", report);
    return report;
}

Object depth_compare(const wf::Artifact& a, const wf::Artifact& b, std::vector<wf::View> views, int width,
                     float tolerance, const std::filesystem::path& dir = {}) {
    if (!dir.empty()) std::filesystem::create_directories(dir);
    Array results;
    for (auto& v : views) {
        v.intrinsics = resized(v.intrinsics, width);
        const auto& k = v.intrinsics;
        auto compare = [&](const auto& m, const auto& n, std::string_view name, bool cull = false) {
            const auto x = wf::rasterize(m.vertices, m.triangles, v.world_from_camera, k, false, .001f, cull),
                       y = wf::rasterize(n.vertices, n.triangles, v.world_from_camera, k, false, .001f, cull);
            wf::Image<std::uint8_t> image{k.width, k.height, 3,
                                          std::vector<std::uint8_t>(dir.empty() ? 0 : x.face.size() * 3, 20)};
            std::size_t common = 0, only_a = 0, only_b = 0, within = 0;
            double sum = 0;
            float maximum = 0;
            for (std::size_t i = 0; i < x.face.size(); ++i) {
                const bool p = x.face[i] >= 0, q = y.face[i] >= 0;
                if (p && q) {
                    ++common;
                    const auto d = std::abs(x.depth[i] - y.depth[i]);
                    sum += d;
                    maximum = std::max(maximum, d);
                    within += d <= tolerance;
                    if (!dir.empty()) {
                        auto intensity = std::uint8_t(255 * std::min(1.f, d / tolerance));
                        image.pixels[3 * i + 1] = 255 - intensity;
                        image.pixels[3 * i + 2] = intensity;
                    }
                } else {
                    only_a += p;
                    only_b += q;
                    if (!dir.empty() && p) image.pixels[3 * i] = 255;
                    if (!dir.empty() && q) image.pixels[3 * i] = image.pixels[3 * i + 2] = 255;
                }
            }
            Object report{{"common_pixels", common},
                          {"baseline_only_pixels", only_a},
                          {"candidate_only_pixels", only_b},
                          {"mean_abs_depth_delta_m", common ? Json(sum / common) : Json()},
                          {"max_abs_depth_delta_m", common ? Json(maximum) : Json()},
                          {"within_tolerance_pixels", within}};
            if (!dir.empty()) {
                const auto filename = std::format("{:02}-{}-delta.png", results.size(), name);
                wf::write_image(dir / filename, image);
                report["image"] = filename;
            }
            return report;
        };
        Object row = camera_json(v);
        row["visual"] = compare(a.visual, b.visual, "visual", true);
        row["collision"] = compare(a.collision, b.collision, "collision");
        row["ground"] = compare(a.ground, b.ground, "ground");
        results.emplace_back(std::move(row));
    }
    return {{"views", results},
            {"tolerance_m", tolerance},
            {"delta_legend", Object{{"green", "agreement"},
                                    {"red", "depth difference at or above tolerance"},
                                    {"blue", "baseline only"},
                                    {"magenta", "candidate only"}}},
            {"baseline", describe_scene(a)},
            {"candidate", describe_scene(b)}};
}
