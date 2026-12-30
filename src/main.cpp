#include <boost/json/src.hpp>

import std;
import cli11;
import worldforge;

namespace {
namespace json = boost::json;
using Json = json::value;
using Object = json::object;
using Array = json::array;

struct Input {
    std::vector<std::string> databases;
    std::vector<float> depth_scale;
    std::string source_config;
    bool aligned = false, smooth = false;
};

struct Loaded {
    wf::Observations observations;
    std::vector<std::shared_ptr<wf::ingest::RtabmapDb>> recordings;
    Array registrations;
};

std::expected<Loaded, std::string> open_recordings(const std::vector<std::string>& paths) {
    Loaded loaded;
    for (const auto& path : paths) {
        auto db = wf::ingest::RtabmapDb::open(path);
        if (!db) return std::unexpected(db.error());
        auto recording = std::make_shared<wf::ingest::RtabmapDb>(std::move(*db));
        wf::ObservationSource source;
        source.read = [recording] { return recording->views(); };
        loaded.observations.sources.push_back(std::move(source));
        loaded.recordings.push_back(std::move(recording));
    }
    return loaded;
}

void configure_observations(Loaded& loaded, const Input& in, const wf::EvidenceParams& params) {
    auto& sources = loaded.observations.sources;
    for (auto& source : sources) {
        source.calibration = {.max_depth = params.max_depth, .noise = params.depth_noise};
        for (std::size_t i = 0; i < in.depth_scale.size(); ++i) {
            auto c = source.calibration;
            c.scale = in.depth_scale[i];
            source.cameras.emplace(int(i), c);
        }
    }
    std::vector<std::optional<wf::Pose>> known(sources.size());
    if (in.aligned) std::ranges::fill(known, wf::Pose{});
    if (!known.empty()) known[0] = wf::Pose{};
    wf::configure_sources(in.source_config, sources, known);
    auto matches = wf::align_sources(loaded.observations, std::move(known), params.voxel_size);
    if (!matches) throw std::runtime_error(matches.error());
    for (const auto& [i, j, a] : *matches) {
        loaded.registrations.emplace_back(
            Object{{"source", i}, {"reference", j}, {"inliers", a.inliers}, {"matches", a.matches}, {"rms_m", a.rms}});
        std::println(std::cerr, "recordings {} and {}: {}/{} matches, rms {:.3f} m", i, j, a.inliers, a.matches, a.rms);
    }
}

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

Object fingerprint(const std::string& filename) {
    const auto p = std::filesystem::canonical(filename);
    Object result{{"path", p.string()}, {"sha256", wf::digest(p)}};
    const auto wal = p.string() + "-wal";
    if (std::filesystem::is_regular_file(wal) && std::filesystem::file_size(wal))
        result["wal_sha256"] = wf::digest(wal);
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
    std::vector<wf::Vec3> positions;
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
    const auto [lo, hi] = wf::bounds(positions);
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

Object mesh_json(const wf::MeshStats& s, bool labelled = false) {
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
Object describe_scene(const wf::Artifact& a, const wf::Region& region = {}) {
    auto stats = [&](const wf::TriMesh& m) { return mesh_json(wf::inspect(m.vertices, m.triangles, {}, region)); };
    Object out{{"visual", mesh_json(wf::inspect(a.visual.vertices, a.visual.triangles, a.visual.kind, region),
                                    !a.visual.kind.empty())},
               {"collision", stats(a.collision)},
               {"ground", stats(a.ground)},
               {"texture", a.texture},
               {"provenance", provenance(a)}};
    if (region) out["region_triangle_bounds_overlap_m"] = array(*region);
    return out;
}

std::vector<wf::View> views_for(const wf::Artifact& a) {
    std::vector<wf::View> views;
    const auto p = provenance(a);
    if (const auto* v = p.if_contains("preview_views"))
        for (const auto& j : v->as_array()) views.push_back(camera_json(j));
    return views.empty() ? wf::exterior_views(a) : views;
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

Object preview(const wf::Artifact& a, const std::filesystem::path& dir, std::span<const wf::View> views, float range) {
    std::filesystem::create_directories(dir);
    wf::Overview overview(int(views.size()));
    Array manifest, columns;
    for (int mode : overview.columns) columns.emplace_back(wf::preview_modes[mode]);
    for (const auto& images : wf::render(a, views, range)) {
        const int i = int(manifest.size());
        Object files;
        for (std::size_t j = 0; j < images.size(); ++j) {
            const auto name = std::format("{:02}-{}.png", i, wf::preview_modes[j]);
            wf::write_image(dir / name, images[j]);
            files[wf::preview_modes[j]] = name;
        }
        overview.add(i, images);
        Object row = camera_json(views[i]);
        row["images"] = files;
        manifest.emplace_back(std::move(row));
    }
    wf::write_image(dir / "overview.png", overview.image);
    Object report{{"views", manifest},
                  {"depth_max_m", range},
                  {"output", dir.string()},
                  {"overview", "overview.png"},
                  {"overview_columns", columns}};
    save_json(dir / "views.json", report);
    return report;
}

Object depth_compare(const wf::Artifact& a, const wf::Artifact& b, std::span<const wf::View> views, float tolerance,
                     const std::filesystem::path& dir) {
    if (!dir.empty()) std::filesystem::create_directories(dir);
    Array results;
    for (const auto& v : views) {
        auto compare = [&](const auto& m, const auto& n, std::string_view name, bool cull = false) {
            const auto d = wf::depth_delta(m, n, v, tolerance, cull);
            Object report{{"common_pixels", d.common},
                          {"baseline_only_pixels", d.only_a},
                          {"candidate_only_pixels", d.only_b},
                          {"mean_abs_depth_delta_m", d.common ? Json(d.mean) : Json()},
                          {"max_abs_depth_delta_m", d.common ? Json(d.maximum) : Json()},
                          {"within_tolerance_pixels", d.within}};
            if (!dir.empty()) {
                const auto filename = std::format("{:02}-{}-delta.png", results.size(), name);
                wf::write_image(dir / filename, d.image);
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

Array source_fingerprints(const Input& in) {
    Array sources;
    for (const auto& path : in.databases) sources.emplace_back(fingerprint(path));
    return sources;
}
Object resolved_sources(const Loaded& loaded, const Array& fingerprints) {
    Array sources;
    for (std::size_t i = 0; i < loaded.observations.sources.size(); ++i) {
        const auto& source = loaded.observations.sources[i];
        auto o = fingerprints[i].as_object();
        o["pose"] = array(source.world_from_source.m);
        o["calibration"] = calibration(source.calibration);
        Object cameras;
        for (const auto& [id, c] : source.cameras) cameras[std::to_string(id)] = calibration(c);
        o["cameras"] = cameras;
        sources.emplace_back(std::move(o));
    }
    return {{"sources", sources}, {"registrations", loaded.registrations}};
}
void apply_resolved(Loaded& loaded, const Object& p) {
    const auto& sources = p.at("sources").as_array();
    if (sources.size() != loaded.observations.sources.size()) throw std::runtime_error("invalid source provenance");
    for (std::size_t i = 0; i < sources.size(); ++i) {
        auto& source = loaded.observations.sources[i];
        const auto& s = sources[i].as_object();
        source.world_from_source.m = floats<12>(s.at("pose"));
        source.calibration = calibration(s.at("calibration").as_object());
        source.cameras.clear();
        for (const auto& pair : s.at("cameras").as_object())
            source.cameras.emplace(std::stoi(std::string(pair.key())), calibration(pair.value().as_object()));
    }
    if (const auto* r = p.if_contains("registrations")) loaded.registrations = r->as_array();
}
Array representative_views(const Loaded& loaded) {
    std::vector<wf::View> all;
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
Object field_report(const wf::EvidenceField& field) {
    std::array<std::size_t, wf::EvidenceField::max_level + 1> counts{};
    std::uint64_t equivalent = 0;
    double occupied = 0, free = 0;
    for (const auto& [v, e] : field.cells()) {
        ++counts[e.level];
        equivalent += std::uint64_t(1) << (3 * e.level);
        const double volume = std::pow(field.size(e.level), 3);
        auto state = field.state(e);
        if (state == wf::Occupancy::occupied)
            occupied += volume;
        else if (state == wf::Occupancy::free)
            free += volume;
    }
    Array levels;
    for (int l = 0; l <= wf::EvidenceField::max_level; ++l)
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
                const wf::EvidenceParams& params, bool use_cache) {
    if (path.extension() != ".usda" && path.extension() != ".usd" && path.extension() != ".obj")
        throw std::runtime_error("output must be .usda, .usd or .obj");
    const auto start = std::chrono::steady_clock::now();
    auto tick = [&](std::string_view phase) {
        std::println(std::cerr, "[{:.1f} s] {}",
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), phase);
    };
    const auto fingerprints = source_fingerprints(in);
    const std::string engine = wf::digest("/proc/self/exe");
    Object fusion_settings{
        {"engine_sha256", engine},
        {"sources", fingerprints},
        {"parameters", parameters(params)},
        {"aligned", in.aligned},
        {"depth_scale", array(in.depth_scale)},
        {"source_config_sha256", in.source_config.empty() ? Json() : Json(wf::digest(in.source_config))}};
    const auto key = wf::digest_text(json::serialize(fusion_settings));
    const wf::FusionCache cache(path.parent_path() / ".wf-fusion-cache", key);
    auto loaded_result = open_recordings(in.databases);
    if (!loaded_result) throw std::runtime_error(loaded_result.error());
    auto loaded = std::move(*loaded_result);
    std::optional<wf::Fused> fused;
    if (use_cache) fused = cache.load(params);
    const bool reused = fused.has_value();
    Object meta;
    if (reused) {
        meta = json::parse(fused->metadata).as_object();
        apply_resolved(loaded, meta);
        tick("reused fusion");
    } else {
        configure_observations(loaded, in, params);
        wf::Fused f{wf::EvidenceField(params), {}, {}};
        f.cameras = wf::fuse(f.field, [&] { return loaded.observations.views(); });
        meta = resolved_sources(loaded, fingerprints);
        meta["preview_views"] = representative_views(loaded);
        meta["evidence"] = field_report(f.field);
        f.metadata = json::serialize(meta);
        // Do not publish a reusable result if the recordings changed while they were read.
        if (source_fingerprints(in) != fingerprints ||
            (!in.source_config.empty() &&
             wf::digest(in.source_config) != str(fusion_settings.at("source_config_sha256"))))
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
    auto collider = std::async(std::launch::async, [&f] { return wf::collision(f.field, f.cameras); });
    auto r = wf::reconstruct(f.field, f.cameras, {.ceiling = ceiling});
    auto& m = r.mesh;
    if (m.triangles.empty()) throw std::runtime_error("observations contain no reconstructable free space");
    if (in.smooth) wf::smooth(m);
    tick("reconstructed visual mesh");
    auto t = wf::texture(m, f.field, [&] { return loaded.observations.views(); });
    tick("textured mesh");
    const auto c = collider.get();
    tick("reconstructed collision mesh");
    meta["schema"] = 1;
    meta["engine_sha256"] = engine;
    meta["parameters"] = parameters(params);
    meta["ceiling_m"] = ceiling ? Json(*ceiling) : Json();
    meta["smooth"] = in.smooth;
    meta["frame_sha256"] = wf::digest_text(json::serialize(
        Array{fingerprints[0].as_object().at("sha256"), meta.at("sources").as_array()[0].as_object().at("pose")}));
    meta["fusion_key"] = key;
    meta["floor_m"] = r.floor ? Json(*r.floor) : Json();
    if (source_fingerprints(in) != fingerprints) throw std::runtime_error("recordings changed during reconstruction");
    if (path.extension() == ".obj")
        wf::write_obj(path, m, t);
    else {
        std::vector<float> precision;
        precision.reserve(m.triangles.size());
        for (const auto& p : wf::face_centers(m)) precision.push_back(f.field.precision_at(p));
        wf::write_usd(path, m, t, c.mesh, c.ground, json::serialize(meta), precision);
    }
    tick("wrote scene");
    std::println("{}", json::serialize(Object{{"output", path.string()},
                                              {"fusion_reused", reused},
                                              {"visual_triangles", m.triangles.size()},
                                              {"collision_triangles", c.mesh.triangles.size()},
                                              {"evidence", meta.at("evidence")}}));
    return 0;
}

Object residual_report(const wf::Residual& r, bool local) {
    return {{"readings", r.readings},
            {"coverage", r.covered},
            {"median_m", r.covered ? Json(r.median) : Json()},
            {"within_finest", r.covered ? Json(r.within_voxel) : Json()},
            {"within_local", r.covered && local ? Json(r.within_local) : Json()},
            {"in_front", r.covered ? Json(r.in_front) : Json()},
            {"behind", r.covered ? Json(r.behind) : Json()}};
}
// The recordings a scene was built from, refused if their content has changed since.
Loaded recorded_observations(const Object& meta) {
    std::vector<std::string> paths;
    for (const auto& j : meta.at("sources").as_array()) {
        const auto& s = j.as_object();
        const auto p = str(s.at("path"));
        const auto fp = fingerprint(p);
        const auto *wal = fp.if_contains("wal_sha256"), *recorded_wal = s.if_contains("wal_sha256");
        if (fp.at("sha256") != s.at("sha256") || !wal != !recorded_wal || (wal && *wal != *recorded_wal))
            throw std::runtime_error("source content changed: " + p);
        paths.push_back(p);
    }
    auto loaded = open_recordings(paths);
    if (!loaded) throw std::runtime_error(loaded.error());
    apply_resolved(*loaded, meta);
    return std::move(*loaded);
}
Object evaluate(const wf::Artifact& a, const Loaded& loaded, const wf::EvidenceParams& params, int every,
                bool external) {
    const auto model = wf::EvidenceField::measurement_model(params);
    auto r = wf::residual(a.visual, model, loaded.observations.sampled(every), a.precision);
    auto out = residual_report(r, !a.precision.empty());
    out["finest_m"] = params.voxel_size;
    out["every"] = every;
    out["external_observations"] = external;
    return out;
}

}

int main(int argc, char** argv) {
    CLI::App app{"WorldForge — observation-aware SLAM-to-Simulation Compiler", "wf"};
    app.require_subcommand(1, 1);
    std::string input, output;
    Input in;
    wf::EvidenceParams params;
    std::optional<float> ceiling;
    int status = 0;
    auto* reconstruct_cmd = app.add_subcommand("reconstruct", "Build a scene from RTAB-Map observations");
    reconstruct_cmd->add_option("database", input)->required();
    reconstruct_cmd->add_option("output", output)->required();
    reconstruct_cmd->add_option("--voxel", params.voxel_size, "Finest voxel size in metres")
        ->check(CLI::PositiveNumber)
        ->capture_default_str();
    reconstruct_cmd->add_option("--depth-noise", params.depth_noise)
        ->check(CLI::NonNegativeNumber)
        ->capture_default_str();
    reconstruct_cmd->add_option("--max-depth", params.max_depth)->check(CLI::PositiveNumber);
    reconstruct_cmd->add_option("--add", in.databases, "Another recording; repeatable")->allow_extra_args(false);
    reconstruct_cmd->add_option("--depth-scale", in.depth_scale)
        ->delimiter(',')
        ->allow_extra_args(false)
        ->check(CLI::PositiveNumber);
    reconstruct_cmd->add_flag("--aligned", in.aligned);
    reconstruct_cmd->add_option("--source-config", in.source_config);
    reconstruct_cmd->add_option("ceiling_m,--ceiling", ceiling);
    reconstruct_cmd->add_flag("--smooth", in.smooth);
    bool no_cache = false;
    reconstruct_cmd->add_flag("--no-cache", no_cache, "Skip the fusion cache");
    reconstruct_cmd->callback([&] {
        if ((ceiling && !std::isfinite(*ceiling)) || !std::isfinite(params.voxel_size) ||
            !std::isfinite(params.depth_noise) ||
            std::ranges::any_of(in.depth_scale, [](float x) { return !std::isfinite(x); }))
            throw CLI::ValidationError("observation", "resolution, noise, scale and ceiling must be finite");
        in.databases.insert(in.databases.begin(), input);
        status = reconstruct(in, output, ceiling, params, !no_cache);
    });
    auto* inspect = app.add_subcommand("inspect", "Inspect recording metadata or a saved WorldForge USD");
    inspect->add_option("input", input)->required();
    bool deep = false;
    inspect->add_flag("--deep", deep, "Decode RGB-D observations");
    std::vector<float> region;
    inspect->add_option("--region", region, "World bounds xmin,ymin,zmin,xmax,ymax,zmax")->delimiter(',')->expected(6);
    inspect->callback([&] {
        const auto path = std::filesystem::path(input);
        Object report;
        if (path.extension() == ".db") {
            if (!region.empty()) throw CLI::ValidationError("--region", "requires USD");
            auto db = wf::ingest::RtabmapDb::open(input);
            if (!db) throw std::runtime_error(db.error());
            report = describe_recording(*db, input, deep);
        } else {
            if (deep) throw CLI::ValidationError("--deep", "requires DB");
            wf::Region r;
            if (!region.empty()) {
                std::array<float, 6> values;
                std::copy(region.begin(), region.end(), values.begin());
                for (int i = 0; i < 3; ++i)
                    if (!std::isfinite(values[i]) || !std::isfinite(values[i + 3]) || values[i] > values[i + 3])
                        throw CLI::ValidationError("--region", "invalid bounds");
                r = values;
            }
            report = describe_scene(wf::read_artifact(input), r);
        }
        std::println("{}", json::serialize(report));
    });
    auto* preview_cmd =
        app.add_subcommand("preview", "Render repeatable RGB, geometry, depth, evidence, normals and collision views");
    preview_cmd->add_option("scene", input)->required();
    preview_cmd->add_option("output", output)->required();
    int width = 0;
    float range = 10;
    std::string views_file;
    std::vector<float> eye, target;
    preview_cmd->add_option("--width", width)->check(CLI::Range(16, 2048));
    auto* depth_option = preview_cmd->add_option("--depth-max", range)->check(CLI::PositiveNumber);
    preview_cmd->add_option("--views", views_file, "Reuse a preview's views.json");
    preview_cmd->add_option("--eye", eye)->delimiter(',')->expected(3);
    preview_cmd->add_option("--target", target)->delimiter(',')->expected(3);
    auto chosen_views = [&](const wf::Artifact& a) {
        if (!views_file.empty()) {
            std::vector<wf::View> views;
            auto j = load_json(views_file);
            for (const auto& v : j.as_object().at("views").as_array()) views.push_back(camera_json(v));
            if (views.empty()) throw std::runtime_error("no views in manifest");
            return views;
        }
        return views_for(a);
    };
    auto resize = [&](std::vector<wf::View>& views) {
        for (auto& v : views) v.intrinsics = wf::resized(v.intrinsics, width);
    };
    preview_cmd->callback([&] {
        if (eye.empty() != target.empty() || (!eye.empty() && !views_file.empty()) || !std::isfinite(range))
            throw CLI::ValidationError("camera", "supply eye and target together, or a view manifest");
        auto a = wf::read_artifact(input);
        auto views = chosen_views(a);
        if (!width && views_file.empty()) width = 640;
        if (!views_file.empty() && !depth_option->count()) {
            const auto manifest = load_json(views_file);
            if (auto* d = manifest.as_object().if_contains("depth_max_m")) range = real(*d);
            if (!(range > 0)) throw CLI::ValidationError("--depth-max", "must be positive");
        }
        if (!eye.empty())
            views = {wf::look_at({eye[0], eye[1], eye[2]}, {target[0], target[1], target[2]}, width, width * 3 / 4)};
        resize(views);
        std::println("{}", json::serialize(preview(a, output, views, range)));
    });
    auto* residual_cmd = app.add_subcommand("residual", "Evaluate a saved USD against depth observations");
    residual_cmd->add_option("scene", input)->required();
    int every = 10;
    Input external;
    residual_cmd->add_option("--every", every)->check(CLI::PositiveNumber)->capture_default_str();
    residual_cmd->add_option("--reference", external.databases, "External recording; repeatable")
        ->allow_extra_args(false);
    residual_cmd->add_flag("--aligned", external.aligned);
    std::optional<float> evaluation_voxel;
    residual_cmd->add_option("--voxel", evaluation_voxel, "Evaluation tolerance for a USD without provenance")
        ->check(CLI::PositiveNumber);
    residual_cmd->add_option("--source-config", external.source_config,
                             "External reference camera calibration and poses");
    residual_cmd->add_option("--depth-scale", external.depth_scale)
        ->delimiter(',')
        ->allow_extra_args(false)
        ->check(CLI::PositiveNumber);
    residual_cmd->callback([&] {
        auto a = wf::read_artifact(input);
        const auto p = provenance(a);
        const bool reference = !external.databases.empty();
        wf::EvidenceParams model;
        if (!p.empty()) {
            if (evaluation_voxel) throw CLI::ValidationError("--voxel", "only needed for USD without provenance");
            model = parameters(p.at("parameters").as_object());
        } else if (reference && evaluation_voxel)
            model.voxel_size = *evaluation_voxel;
        else
            throw std::runtime_error("USD has no reconstruction provenance; supply --reference, --aligned and --voxel");
        if (!reference && (!external.source_config.empty() || !external.depth_scale.empty() || external.aligned))
            throw CLI::ValidationError("reference", "external reference options require --reference");
        if (reference && !external.aligned)
            throw std::runtime_error("external observations must be in the USD frame (--aligned)");
        auto observations = reference ? open_recordings(external.databases) : recorded_observations(p);
        if (!observations) throw std::runtime_error(observations.error());
        if (reference) configure_observations(*observations, external, model);
        std::println("{}", json::serialize(evaluate(a, *observations, model, every, reference)));
    });
    auto* compare_cmd = app.add_subcommand("compare", "Compare two USD scenes from the same viewpoint and frame");
    compare_cmd->add_option("baseline", input)->required();
    compare_cmd->add_option("candidate", output)->required();
    compare_cmd->add_option("--width", width)->check(CLI::Range(16, 2048));
    compare_cmd->add_option("--views", views_file);
    float tolerance = .05f;
    compare_cmd->add_option("--tolerance", tolerance)->check(CLI::PositiveNumber);
    bool same_frame = false, compare_residual = false;
    std::string comparison_dir;
    compare_cmd->add_option("--output", comparison_dir, "Write shared-view difference images and previews");
    compare_cmd->add_flag("--residual", compare_residual, "Evaluate both scenes against baseline observations");
    compare_cmd->add_option("--every", every)->check(CLI::PositiveNumber);
    compare_cmd->add_flag("--same-frame", same_frame, "Confirm common coordinate frame when provenance differs");
    compare_cmd->callback([&] {
        if (!std::isfinite(tolerance)) throw CLI::ValidationError("--tolerance", "must be finite");
        auto a = wf::read_artifact(input), b = wf::read_artifact(output);
        auto p = provenance(a), q = provenance(b);
        if (!same_frame && (!p.if_contains("frame_sha256") || !q.if_contains("frame_sha256") ||
                            p.at("frame_sha256") != q.at("frame_sha256")))
            throw std::runtime_error("scene frames are unconfirmed; supply --same-frame");
        auto views = chosen_views(a);
        if (!width && views_file.empty()) width = 640;
        resize(views);
        auto report = depth_compare(a, b, views, tolerance, comparison_dir);
        if (compare_residual) {
            if (p.empty()) throw std::runtime_error("baseline USD has no reconstruction provenance");
            const auto observations = recorded_observations(p);
            const auto model = parameters(p.at("parameters").as_object());
            report["baseline_residual"] = evaluate(a, observations, model, every, false);
            report["candidate_residual"] = evaluate(b, observations, model, every, false);
        }
        if (!comparison_dir.empty()) {
            const auto dir = std::filesystem::path(comparison_dir);
            preview(a, dir / "baseline", views, range);
            preview(b, dir / "candidate", views, range);
            save_json(dir / "compare.json", report);
        }
        std::println("{}", json::serialize(report));
    });
    try {
        app.parse(argc, argv);
        return status;
    } catch (const CLI::ParseError& e) {
        return app.exit(e) == 0 ? 0 : 2;
    } catch (const std::exception& e) {
        std::println(std::cerr, "wf: {}", e.what());
        return 1;
    }
}
