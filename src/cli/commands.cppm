module;
#include <boost/json.hpp>

export module worldforge.cli.commands;

import std;
import worldforge;
import worldforge.engine;
import worldforge.cli.json;
import worldforge.cli.provenance;

export namespace wf::cli {

Object describe_recording(const ingest::RtabmapDb& db, const std::string& path, bool deep) {
    const auto& s = db.stats();
    struct Camera {
        int views = 0, with_depth = 0, with_color = 0;
        std::size_t measured = 0, pixels = 0;
        std::set<std::array<float, 6>> calibrations;
    };
    std::map<int, Camera> cameras;
    std::vector<Vec3> positions;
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
        positions.push_back(v.world_from_camera.translation());
    }
    const auto [lo, hi] = bounds(positions);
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
            {"camera_bounds_m", !positions.empty() ? Json(Array{array(lo), array(hi)}) : Json()},
            {"decoded_images", deep}};
}

Object mesh_json(const MeshStats& s, bool labelled = false) {
    auto edges = [](const auto& examples) {
        Array a;
        for (const auto& [from, to] : examples) a.emplace_back(Array{array(from), array(to)});
        return a;
    };
    Array degenerate;
    for (const auto& p : s.degenerate_examples) degenerate.emplace_back(array(p));
    Object out{{"vertices", s.vertices},
               {"triangles", s.triangles},
               {"area_m2", s.area},
               {"degenerate", s.degenerate},
               {"boundary_edges", s.boundary_edges},
               {"nonmanifold_edges", s.nonmanifold_edges},
               {"bounds_m", Array{array(s.lo), array(s.hi)}},
               {"degenerate_examples_m", degenerate},
               {"boundary_examples_m", edges(s.boundary_examples)},
               {"nonmanifold_examples_m", edges(s.nonmanifold_examples)}};
    if (labelled) {
        out["observed_triangles"] = s.observed;
        out["inferred_triangles"] = s.triangles - s.observed;
        out["observed_area_m2"] = s.observed_area;
        out["inferred_area_m2"] = s.area - s.observed_area;
    }
    return out;
}
Object describe_scene(const SavedScene& a, const Region& region = {}) {
    auto stats = [&](const Mesh& m) { return mesh_json(inspect(m, region), !m.kind.empty()); };
    Object out{{"visual", stats(a.scene.visual)},
               {"collision", stats(a.scene.collision)},
               {"ground", stats(a.scene.ground_mesh())},
               {"texture", a.texture.string()},
               {"provenance", provenance(a.scene)}};
    if (region) out["region_triangle_bounds_overlap_m"] = array(*region);
    return out;
}

std::vector<View> views_for(const SavedScene& a) {
    std::vector<View> views;
    const auto p = provenance(a.scene);
    if (const auto* v = p.if_contains("preview_views"))
        for (const auto& j : v->as_array()) views.push_back(camera_json(j));
    return views.empty() ? exterior_views(a.scene.visual) : views;
}

Object preview(const SavedScene& a, const std::filesystem::path& dir, std::span<const View> views, float range) {
    std::filesystem::create_directories(dir);
    Overview overview(int(views.size()));
    const auto atlas = read_image(a.texture);
    Array manifest, columns;
    for (int mode : overview.columns) columns.emplace_back(preview_modes[mode]);
    for (const auto& images : render(a.scene, atlas, views, range)) {
        const int i = int(manifest.size());
        Object files;
        for (std::size_t j = 0; j < images.size(); ++j) {
            const auto name = std::format("{:02}-{}.png", i, preview_modes[j]);
            write_image(dir / name, images[j]);
            files[preview_modes[j]] = name;
        }
        overview.add(i, images);
        Object row = camera_json(views[i]);
        row["images"] = files;
        manifest.emplace_back(std::move(row));
    }
    write_image(dir / "overview.png", overview.image);
    Object report{{"views", manifest},
                  {"depth_max_m", range},
                  {"output", dir.string()},
                  {"overview", "overview.png"},
                  {"overview_columns", columns}};
    save_json(dir / "views.json", report);
    return report;
}

Object depth_compare(const SavedScene& a, const SavedScene& b, std::span<const View> views, float tolerance,
                     const std::filesystem::path& dir) {
    if (!dir.empty()) std::filesystem::create_directories(dir);
    Array results;
    for (const auto& v : views) {
        auto compare = [&](const Mesh& m, const Mesh& n, std::string_view name, bool cull = false) {
            const auto d = depth_delta(m, n, v, tolerance, cull);
            Object report{{"common_pixels", d.common},
                          {"baseline_only_pixels", d.only_a},
                          {"candidate_only_pixels", d.only_b},
                          {"mean_abs_depth_delta_m", d.common ? Json(d.mean) : Json()},
                          {"max_abs_depth_delta_m", d.common ? Json(d.maximum) : Json()},
                          {"within_tolerance_pixels", d.within}};
            if (!dir.empty()) {
                const auto filename = std::format("{:02}-{}-delta.png", results.size(), name);
                write_image(dir / filename, d.image);
                report["image"] = filename;
            }
            return report;
        };
        Object row = camera_json(v);
        row["visual"] = compare(a.scene.visual, b.scene.visual, "visual", true);
        row["collision"] = compare(a.scene.collision, b.scene.collision, "collision");
        row["ground"] = compare(a.scene.ground_mesh(), b.scene.ground_mesh(), "ground");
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

Array representative_views(const Loaded& loaded) {
    std::vector<View> all;
    for (std::size_t i = 0; i < loaded.recordings.size(); ++i)
        for (auto v : loaded.recordings[i]->camera_views()) {
            v.source = i;
            v.world_from_camera = loaded.observations.sources[i].world_from_source * v.world_from_camera;
            const auto& k = v.intrinsics;
            if (k.width > 0 && k.height > 0 && k.fx > 0 && k.fy > 0) all.push_back(std::move(v));
        }
    Array result;
    const auto n = std::min<std::size_t>(6, all.size());
    for (std::size_t i = 0; i < n; ++i)
        result.emplace_back(camera_json(all[n == 1 ? 0 : i * (all.size() - 1) / (n - 1)]));
    return result;
}
Object field_report(const EvidenceField& field) {
    std::array<std::size_t, EvidenceField::max_level + 1> counts{};
    std::uint64_t equivalent = 0;
    double occupied = 0, free = 0;
    for (const auto& [v, e] : field.cells()) {
        ++counts[e.level];
        equivalent += std::uint64_t(1) << (3 * e.level);
        const double volume = std::pow(field.size(e.level), 3);
        auto state = field.state(e);
        if (state == Occupancy::occupied)
            occupied += volume;
        else if (state == Occupancy::free)
            free += volume;
    }
    Array levels;
    for (int l = 0; l <= EvidenceField::max_level; ++l)
        if (counts[l]) levels.emplace_back(Object{{"size_m", field.size(l)}, {"cells", counts[l]}});
    return {{"views", field.views()},
            {"cells", field.observed()},
            {"equivalent_finest_cells", equivalent},
            {"supported_surfaces", field.supported_surfaces()},
            {"occupied_m3", occupied},
            {"free_m3", free},
            {"levels", levels}};
}

int reconstruct(const Input& in, const std::filesystem::path& path, std::optional<float> ceiling,
                const EvidenceParams& params, bool use_cache) {
    if (path.extension() != ".usda" && path.extension() != ".usd")
        throw std::runtime_error("output must be .usda or .usd");
    const auto start = std::chrono::steady_clock::now();
    auto tick = [&](std::string_view phase) {
        std::println(std::cerr, "[{:.1f} s] {}",
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), phase);
    };
    const auto fingerprints = source_fingerprints(in);
    Object fusion_settings{
        {"engine", engine_id},
        {"sources", fingerprints},
        {"parameters", parameters(params)},
        {"aligned", in.aligned},
        {"depth_scale", array(in.depth_scale)},
        {"source_config_sha256", in.source_config.empty() ? Json() : Json(digest(in.source_config))}};
    const auto key = digest_text(boost::json::serialize(fusion_settings));
    const FusionCache cache(path.parent_path() / ".wf-fusion-cache", key);
    auto loaded_result = open_recordings(in.databases);
    if (!loaded_result) throw std::runtime_error(loaded_result.error());
    auto loaded = std::move(*loaded_result);
    std::optional<Fused> fused;
    if (use_cache) fused = cache.load(params);
    const bool reused = fused.has_value();
    Object meta;
    if (reused) {
        meta = boost::json::parse(fused->metadata).as_object();
        apply_resolved(loaded, meta);
        tick("reused fusion");
    } else {
        configure_observations(loaded, in, params);
        Fused f{EvidenceField(params), {}, {}};
        f.cameras = f.field.fuse([&] { return loaded.observations.views(); });
        meta = resolved_sources(loaded, fingerprints);
        meta["preview_views"] = representative_views(loaded);
        meta["evidence"] = field_report(f.field);
        f.metadata = boost::json::serialize(meta);
        // Do not publish a reusable result if the recordings changed while they were read.
        if (source_fingerprints(in) != fingerprints ||
            (!in.source_config.empty() && digest(in.source_config) != str(fusion_settings.at("source_config_sha256"))))
            throw std::runtime_error("observations or calibration changed during reconstruction");
        if (use_cache) {
            try {
                cache.save(f);
            } catch (const std::exception& e) {
                std::println(std::cerr, "fusion cache: {}", e.what());
            }
        }
        fused = std::move(f);
        tick("fused observations");
    }
    const auto& f = *fused;
    // Reads only the finished field, so it can run beside the visual mesh and its texture.
    auto collider = std::async(max_threads > 1 ? std::launch::async : std::launch::deferred,
                               [&f] { return collision(f.field, f.cameras); });
    auto r = wf::reconstruct(f.field, f.cameras, ceiling);
    auto& m = r.mesh;
    if (m.triangles.empty()) throw std::runtime_error("observations contain no reconstructable free space");
    tick("reconstructed visual mesh");
    auto t = texture(m, f.field, [&] { return loaded.observations.views(); });
    tick("textured mesh");
    auto c = collider.get();
    tick("reconstructed collision mesh");
    meta["schema"] = 1;
    meta["engine"] = engine_id;
    meta["parameters"] = parameters(params);
    meta["ceiling_m"] = ceiling ? Json(*ceiling) : Json();
    meta["frame_sha256"] = digest_text(boost::json::serialize(
        Array{fingerprints[0].as_object().at("sha256"), meta.at("sources").as_array()[0].as_object().at("pose")}));
    meta["fusion_key"] = key;
    meta["floor_m"] = r.floor ? Json(*r.floor) : Json();
    if (source_fingerprints(in) != fingerprints) throw std::runtime_error("recordings changed during reconstruction");
    std::vector<float> precision;
    precision.reserve(m.triangles.size());
    for (const auto& p : face_centers(m)) precision.push_back(f.field.precision_at(p));
    const Scene scene{std::move(m),      std::move(t.uv),     std::move(precision),
                      std::move(c.mesh), std::move(c.ground), boost::json::serialize(meta)};
    write_usd(path, scene, t.atlas);
    tick("wrote scene");
    std::println("{}", boost::json::serialize(Object{{"output", path.string()},
                                                     {"fusion_reused", reused},
                                                     {"visual_triangles", scene.visual.triangles.size()},
                                                     {"collision_triangles", scene.collision.triangles.size()},
                                                     {"evidence", meta.at("evidence")}}));
    return 0;
}

Object residual_report(const Residual& r, bool local) {
    return {{"readings", r.readings},
            {"coverage", r.covered},
            {"median_m", r.covered ? Json(r.median) : Json()},
            {"within_finest", r.covered ? Json(r.within_voxel) : Json()},
            {"within_local", r.covered && local ? Json(r.within_local) : Json()},
            {"in_front", r.covered ? Json(r.in_front) : Json()},
            {"behind", r.covered ? Json(r.behind) : Json()}};
}
Object evaluate(const SavedScene& a, const Loaded& loaded, const EvidenceParams& params, int every, bool external) {
    const SensorModel model(params);
    auto r = residual(a.scene.visual, model, loaded.observations.views(every), a.scene.precision);
    auto out = residual_report(r, !a.scene.precision.empty());
    out["finest_m"] = params.voxel_size;
    out["every"] = every;
    out["external_observations"] = external;
    return out;
}

}
