module;
#include <boost/json.hpp>

export module worldforge.cli.provenance;

import std;
import worldforge;
import worldforge.cli.json;

export namespace wf::cli {

struct Input {
    std::vector<std::string> databases;
    std::vector<float> depth_scale;
    std::string source_config;
    bool aligned = false;
};

struct Loaded {
    Observations observations;
    std::vector<std::shared_ptr<ingest::RtabmapDb>> recordings;
    Array registrations;
};

std::expected<Loaded, std::string> open_recordings(const std::vector<std::string>& paths) {
    Loaded loaded;
    for (const auto& path : paths) {
        auto db = ingest::RtabmapDb::open(path);
        if (!db) return std::unexpected(db.error());
        auto recording = std::make_shared<ingest::RtabmapDb>(std::move(*db));
        ObservationSource source;
        source.read = [recording](int every) { return recording->views(every); };
        loaded.observations.sources.push_back(std::move(source));
        loaded.recordings.push_back(std::move(recording));
    }
    return loaded;
}

void configure_observations(Loaded& loaded, const Input& in, const EvidenceParams& params) {
    auto& sources = loaded.observations.sources;
    for (auto& source : sources) {
        source.calibration = {.max_depth = params.max_depth, .noise = params.depth_noise};
        for (std::size_t i = 0; i < in.depth_scale.size(); ++i) {
            auto c = source.calibration;
            c.scale = in.depth_scale[i];
            source.cameras.emplace(int(i), c);
        }
    }
    std::vector<std::optional<Pose>> known(sources.size());
    if (in.aligned) std::ranges::fill(known, Pose{});
    if (!known.empty()) known[0] = Pose{};
    configure_sources(in.source_config, sources, known);
    auto matches = align_sources(loaded.observations, std::move(known), params.voxel_size);
    if (!matches) throw std::runtime_error(matches.error());
    for (const auto& [i, j, a] : *matches) {
        loaded.registrations.emplace_back(
            Object{{"source", i}, {"reference", j}, {"inliers", a.inliers}, {"matches", a.matches}, {"rms_m", a.rms}});
        std::println(std::cerr, "recordings {} and {}: {}/{} matches, rms {:.3f} m", i, j, a.inliers, a.matches, a.rms);
    }
}

Object fingerprint(const std::string& filename) {
    const auto p = std::filesystem::canonical(filename);
    Object result{{"path", p.string()}, {"sha256", digest(p)}};
    const auto wal = p.string() + "-wal";
    if (std::filesystem::is_regular_file(wal) && std::filesystem::file_size(wal)) result["wal_sha256"] = digest(wal);
    return result;
}

Object calibration(const DepthCalibration& c) {
    return {
        {"scale", c.scale},
        {"noise", c.noise ? number(*c.noise) : Json()},
        {"max_depth", c.max_depth ? (std::isfinite(*c.max_depth) ? Json(*c.max_depth) : Json("unbounded")) : Json()}};
}
DepthCalibration calibration(const Object& o) {
    DepthCalibration c;
    c.scale = real(o.at("scale"));
    if (!o.at("noise").is_null()) c.noise = real(o.at("noise"));
    if (!o.at("max_depth").is_null())
        c.max_depth = o.at("max_depth").is_string() && o.at("max_depth").as_string() == "unbounded"
                          ? std::numeric_limits<float>::infinity()
                          : real(o.at("max_depth"));
    c.validate();
    return c;
}
Object parameters(const EvidenceParams& p) {
    return {{"voxel_m", p.voxel_size}, {"depth_noise", p.depth_noise}, {"max_depth_m", number(p.max_depth)}};
}
EvidenceParams parameters(const Object& o) {
    return {real(o.at("voxel_m")), real(o.at("depth_noise")),
            o.at("max_depth_m").is_null() ? std::numeric_limits<float>::infinity() : real(o.at("max_depth_m"))};
}
Object provenance(const Scene& scene) {
    if (scene.provenance.empty()) return {};
    auto p = boost::json::parse(scene.provenance).as_object();
    if (numeric(p.at("schema")) != 1) throw std::runtime_error("unsupported WorldForge provenance schema");
    return p;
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
}
