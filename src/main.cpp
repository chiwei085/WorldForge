#include <boost/json/src.hpp>
#include <boost/hash2/sha2.hpp>
#include <unistd.h>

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

// Optional per-recording metadata. The normal command uses the shared rig defaults.
void configure_sources(const std::string& path, std::vector<wf::ObservationSource>& sources,
                       std::vector<std::optional<wf::Pose>>& known) {
    if (path.empty()) return;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot read source config: " + path);
    std::set<std::pair<std::size_t, int>> cameras;
    std::set<std::size_t> poses;
    std::string line;
    for (int number = 1; std::getline(file, line); ++number) {
        std::istringstream row(line.substr(0, line.find('#')));
        std::string kind, extra;
        if (!(row >> kind)) continue;
        auto invalid = [&] { return std::runtime_error(std::format("{}:{}: invalid source metadata", path, number)); };
        std::size_t source;
        if (!(row >> source) || source >= sources.size()) throw invalid();
        if (kind == "camera") {
            int camera;
            float noise;
            std::string range;
            wf::DepthCalibration c;
            if (!(row >> camera >> c.scale >> noise >> range) || camera < 0 || !cameras.emplace(source, camera).second)
                throw invalid();
            float limit;
            const auto [end, ec] = std::from_chars(range.data(), range.data() + range.size(), limit);
            if (ec != std::errc{} || end != range.data() + range.size()) throw invalid();
            c.max_depth = limit;
            c.noise = noise;
            c.validate();
            sources[source].cameras[camera] = c;
        } else if (kind == "pose") {
            wf::Pose p;
            if (!poses.insert(source).second) throw invalid();
            for (float& x : p.m)
                if (!(row >> x) || !std::isfinite(x)) throw invalid();
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    float dot = 0;
                    for (int k = 0; k < 3; ++k) dot += p.m[4 * i + k] * p.m[4 * j + k];
                    if (std::abs(dot - float(i == j)) > 1e-4f) throw invalid();
                }
            const auto& m = p.m;
            const float det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) +
                              m[2] * (m[4] * m[9] - m[5] * m[8]);
            if (std::abs(det - 1) > 1e-4f) throw invalid();
            known[source] = p;
        } else
            throw invalid();
        if (row >> extra) throw invalid();
    }
    if (file.bad()) throw std::runtime_error("cannot read source config: " + path);
}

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
    configure_sources(in.source_config, sources, known);
    auto matches = wf::align_sources(loaded.observations, std::move(known), params.voxel_size);
    if (!matches) throw std::runtime_error(matches.error());
    for (const auto& [i, j, a] : *matches) {
        loaded.registrations.emplace_back(
            Object{{"source", i}, {"reference", j}, {"inliers", a.inliers}, {"matches", a.matches}, {"rms_m", a.rms}});
        std::println(std::cerr, "recordings {} and {}: {}/{} matches, rms {:.3f} m", i, j, a.inliers, a.matches, a.rms);
    }
}

#include "scene_commands.hpp"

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

struct Fused {
    wf::EvidenceField field;
    std::vector<wf::Vec3> cameras;
    Object metadata;
    bool reused = false;
};

std::optional<Fused> load_cache(const std::filesystem::path& cache, const std::string& key,
                                const wf::EvidenceParams& params) {
    if (!std::filesystem::is_regular_file(cache)) return {};
    try {
        const auto bytes = std::filesystem::file_size(cache);
        if (bytes < 64) return {};
        std::ifstream in(cache, std::ios::binary);
        std::string stored;
        std::getline(in, stored);
        if (stored != key) return {};
        in.seekg(bytes - 64);
        std::string checksum(64, '\0');
        in.read(checksum.data(), 64);
        if (digest(cache, bytes - 64) != checksum) return {};
        in.seekg(key.size() + 1);
        std::string header;
        std::getline(in, header);
        auto o = json::parse(header).as_object();
        std::vector<wf::Vec3> cameras;
        for (const auto& p : o.at("fusion_cameras").as_array()) cameras.push_back(floats<3>(p));
        o.erase("fusion_cameras");
        const auto start = std::uint64_t(in.tellg());
        if (start > bytes - 64) return {};
        auto field = wf::EvidenceField::restore(params, in, bytes - 64 - start);
        if (std::uint64_t(in.tellg()) != bytes - 64) return {};
        return Fused{std::move(field), std::move(cameras), std::move(o), true};
    } catch (const std::exception& e) {
        std::println(std::cerr, "ignoring fusion cache: {}", e.what());
        return {};
    }
}
void save_cache(const std::filesystem::path& cache, const std::string& key, const Fused& fused) {
    auto tmp = cache.string() + ".XXXXXX";
    const int fd = mkstemp(tmp.data());
    if (fd < 0) throw std::runtime_error("cannot create fusion cache");
    close(fd);
    struct Cleanup {
        std::string path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } cleanup{tmp};
    Object o = fused.metadata;
    Array cameras;
    for (const auto& p : fused.cameras) cameras.emplace_back(array(p));
    o["fusion_cameras"] = std::move(cameras);
    {
        std::ofstream out(tmp, std::ios::binary);
        out << key << '\n' << json::serialize(o) << '\n';
        fused.field.save(out);
        out.close();
        if (!out) throw std::runtime_error("cannot write fusion cache");
    }
    const auto checksum = digest(tmp);
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::app);
        out << checksum;
        out.close();
        if (!out) throw std::runtime_error("cannot finish fusion cache");
    }
    std::filesystem::rename(tmp, cache);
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
    const std::string engine = digest("/proc/self/exe");
    Object fusion_settings{
        {"engine_sha256", engine},
        {"sources", fingerprints},
        {"parameters", parameters(params)},
        {"aligned", in.aligned},
        {"depth_scale", array(in.depth_scale)},
        {"source_config_sha256", in.source_config.empty() ? Json() : Json(digest(in.source_config))}};
    const auto key = digest_text(json::serialize(fusion_settings));
    const auto cache = path.parent_path() / ".wf-fusion-cache";
    auto loaded_result = open_recordings(in.databases);
    if (!loaded_result) throw std::runtime_error(loaded_result.error());
    auto loaded = std::move(*loaded_result);
    std::optional<Fused> fused;
    if (use_cache) fused = load_cache(cache, key, params);
    if (fused) {
        apply_resolved(loaded, fused->metadata);
        tick("reused fusion");
    } else {
        configure_observations(loaded, in, params);
        Fused f{wf::EvidenceField(params), {}, resolved_sources(loaded, fingerprints)};
        f.cameras = wf::fuse(f.field, [&] { return loaded.observations.views(); });
        f.metadata["preview_views"] = representative_views(loaded);
        f.metadata["evidence"] = field_report(f.field);
        // Do not publish a reusable result if the recordings changed while they were read.
        if (source_fingerprints(in) != fingerprints ||
            (!in.source_config.empty() && digest(in.source_config) != str(fusion_settings.at("source_config_sha256"))))
            throw std::runtime_error("observations or calibration changed during reconstruction");
        if (use_cache) {
            try {
                save_cache(cache, key, f);
            } catch (const std::exception& e) {
                std::println(std::cerr, "fusion cache: {}", e.what());
            }
        }
        fused = std::move(f);
        tick("fused observations");
    }
    auto& f = *fused;
    auto r = wf::reconstruct(f.field, f.cameras, {.ceiling = ceiling});
    auto& m = r.mesh;
    if (m.triangles.empty()) throw std::runtime_error("observations contain no reconstructable free space");
    if (in.smooth) wf::smooth(m);
    tick("reconstructed visual mesh");
    const auto c = wf::collision(f.field, f.cameras);
    tick("reconstructed collision mesh");
    auto t = wf::texture(m, f.field, [&] { return loaded.observations.views(); });
    tick("textured mesh");
    Object meta = f.metadata;
    meta["schema"] = 1;
    meta["engine_sha256"] = engine;
    meta["parameters"] = parameters(params);
    meta["ceiling_m"] = ceiling ? Json(*ceiling) : Json();
    meta["smooth"] = in.smooth;
    meta["frame_sha256"] = digest_text(json::serialize(
        Array{fingerprints[0].as_object().at("sha256"), meta.at("sources").as_array()[0].as_object().at("pose")}));
    meta["fusion_key"] = key;
    meta["floor_m"] = r.floor ? Json(*r.floor) : Json();
    if (source_fingerprints(in) != fingerprints) throw std::runtime_error("recordings changed during reconstruction");
    if (path.extension() == ".obj")
        wf::write_obj(path, m, t);
    else {
        std::vector<float> precision;
        precision.reserve(m.triangles.size());
        for (const auto& tri : m.triangles) {
            wf::Vec3 p{};
            for (int i : tri)
                for (int k = 0; k < 3; ++k) p[k] += m.vertices[i][k] / 3;
            precision.push_back(f.field.precision_at(p));
        }
        wf::write_usd(path, m, t, c.mesh, c.ground, json::serialize(meta), precision);
    }
    tick("wrote scene");
    std::println("{}", json::serialize(Object{{"output", path.string()},
                                              {"fusion_reused", f.reused},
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
Object evaluate(const wf::Artifact& a, const Object& meta, int every, const std::vector<std::string>& references,
                bool aligned, const std::string& reference_config = {}, std::vector<float> reference_scale = {}) {
    std::vector<std::string> paths;
    const auto params = parameters(meta.at("parameters").as_object());
    if (references.empty()) {
        for (const auto& j : meta.at("sources").as_array()) {
            const auto& s = j.as_object();
            const auto p = str(s.at("path"));
            const auto fp = fingerprint(p);
            if (fp.at("sha256") != s.at("sha256") ||
                ((fp.if_contains("wal_sha256") != nullptr) != (s.if_contains("wal_sha256") != nullptr)) ||
                (fp.if_contains("wal_sha256") && fp.at("wal_sha256") != s.at("wal_sha256")))
                throw std::runtime_error("source content changed: " + p);
            paths.push_back(p);
        }
    } else {
        if (!aligned) throw std::runtime_error("external observations must be in the USD frame (--aligned)");
        paths = references;
    }
    auto result = open_recordings(paths);
    if (!result) throw std::runtime_error(result.error());
    auto loaded = std::move(*result);
    if (references.empty())
        apply_resolved(loaded, meta);
    else {
        Input external;
        external.databases = paths;
        external.aligned = true;
        external.source_config = reference_config;
        external.depth_scale = std::move(reference_scale);
        configure_observations(loaded, external, params);
    }
    const auto model = wf::EvidenceField::measurement_model(params);
    auto r = wf::residual(a.visual, model, loaded.observations.sampled(every), a.precision);
    auto out = residual_report(r, !a.precision.empty());
    out["finest_m"] = params.voxel_size;
    out["every"] = every;
    out["external_observations"] = !references.empty();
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
            Region r;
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
            views = {look_at({eye[0], eye[1], eye[2]}, {target[0], target[1], target[2]}, width, width * 3 / 4)};
        std::println("{}", json::serialize(preview(a, output, std::move(views), width, range)));
    });
    auto* residual_cmd = app.add_subcommand("residual", "Evaluate a saved USD against depth observations");
    residual_cmd->add_option("scene", input)->required();
    int every = 10;
    std::vector<std::string> references;
    bool aligned = false;
    residual_cmd->add_option("--every", every)->check(CLI::PositiveNumber)->capture_default_str();
    residual_cmd->add_option("--reference", references, "External recording; repeatable")->allow_extra_args(false);
    residual_cmd->add_flag("--aligned", aligned);
    std::optional<float> evaluation_voxel;
    std::string reference_config;
    std::vector<float> reference_scale;
    residual_cmd->add_option("--voxel", evaluation_voxel, "Evaluation tolerance for a USD without provenance")
        ->check(CLI::PositiveNumber);
    residual_cmd->add_option("--source-config", reference_config, "External reference camera calibration and poses");
    residual_cmd->add_option("--depth-scale", reference_scale)
        ->delimiter(',')
        ->allow_extra_args(false)
        ->check(CLI::PositiveNumber);
    residual_cmd->callback([&] {
        auto a = wf::read_artifact(input);
        auto p = provenance(a);
        if (p.empty()) {
            if (references.empty() || !evaluation_voxel)
                throw std::runtime_error(
                    "USD has no reconstruction provenance; supply --reference, --aligned and --voxel");
            wf::EvidenceParams evaluation;
            evaluation.voxel_size = *evaluation_voxel;
            p["parameters"] = parameters(evaluation);
        } else if (evaluation_voxel)
            throw CLI::ValidationError("--voxel", "only needed for USD without provenance");
        if (references.empty() && (!reference_config.empty() || !reference_scale.empty() || aligned))
            throw CLI::ValidationError("reference", "external reference options require --reference");
        std::println("{}",
                     json::serialize(evaluate(a, p, every, references, aligned, reference_config, reference_scale)));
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
        const auto views = chosen_views(a);
        if (!width && views_file.empty()) width = 640;
        auto report = depth_compare(a, b, views, width, tolerance, comparison_dir);
        if (compare_residual) {
            if (p.empty()) throw std::runtime_error("baseline USD has no reconstruction provenance");
            report["baseline_residual"] = evaluate(a, p, every, {}, false);
            report["candidate_residual"] = evaluate(b, p, every, {}, false);
        }
        if (!comparison_dir.empty()) {
            const auto dir = std::filesystem::path(comparison_dir);
            preview(a, dir / "baseline", views, width, range);
            preview(b, dir / "candidate", views, width, range);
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
