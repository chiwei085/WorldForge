import std;
import cli11;
import worldforge;

namespace {

struct Input {
    std::vector<std::string> databases;
    std::vector<float> depth_scale;
    std::string source_config;
    bool aligned = false, smooth = false;
};

struct Loaded {
    wf::Observations observations;
    wf::ingest::RtabmapStats stats;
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

std::expected<Loaded, std::string> open_observations(const Input& in, const wf::EvidenceParams& params) {
    Loaded loaded;
    auto& sources = loaded.observations.sources;
    for (const auto& path : in.databases) {
        auto db = wf::ingest::RtabmapDb::open(path);
        if (!db) return std::unexpected(db.error());
        const auto& stats = db->stats();
        loaded.stats.nodes += stats.nodes;
        loaded.stats.posed += stats.posed;
        loaded.stats.invalid += stats.invalid;
        loaded.stats.unposed += stats.unposed;
        auto recording = std::make_shared<wf::ingest::RtabmapDb>(std::move(*db));
        wf::ObservationSource source;
        source.read = [recording] { return recording->views(); };
        source.calibration = {.max_depth = params.max_depth, .noise = params.depth_noise};
        for (std::size_t i = 0; i < in.depth_scale.size(); ++i) {
            auto c = source.calibration;
            c.scale = in.depth_scale[i];
            source.cameras.emplace(int(i), c);
        }
        sources.push_back(std::move(source));
    }
    std::vector<std::optional<wf::Pose>> known(sources.size());
    if (in.aligned) std::ranges::fill(known, wf::Pose{});
    if (!known.empty()) known[0] = wf::Pose{};
    configure_sources(in.source_config, sources, known);
    auto matches = wf::align_sources(loaded.observations, std::move(known), params.voxel_size);
    if (!matches) return std::unexpected(matches.error());
    for (const auto& [i, j, a] : *matches)
        std::println("recordings {} and {}: {}/{} matches, rms {:.3f} m", i, j, a.inliers, a.matches, a.rms);
    return loaded;
}

int ingest(const Input& in, const wf::EvidenceParams& params) {
    auto t0 = std::chrono::steady_clock::now();
    auto loaded = open_observations(in, params);
    if (!loaded) return std::println(std::cerr, "wf: {}", loaded.error()), 1;
    const auto& s = loaded->stats;
    std::println("nodes {}: posed {}, invalid {} (merged/removed by rtabmap), unposed {}", s.nodes, s.posed, s.invalid,
                 s.unposed);

    int views = 0, with_depth = 0;
    std::size_t px = 0, measured = 0;
    float zmin = std::numeric_limits<float>::max(), zmax = 0;
    wf::Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    std::set<std::pair<std::size_t, int>> cameras;
    float body_zmin = 1e9f, body_zmax = -1e9f;
    for (const wf::View& v : loaded->observations.views()) {
        ++views;
        cameras.emplace(v.source, v.camera);
        body_zmin = std::min(body_zmin, v.world_from_body.m[11]),
        body_zmax = std::max(body_zmax, v.world_from_body.m[11]);
        auto c = v.world_from_camera.translation();
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], c[k]), hi[k] = std::max(hi[k], c[k]);
        if (v.depth.empty()) continue;
        ++with_depth;
        px += v.depth.pixels.size();
        for (float z : v.depth.pixels)
            if (z > 0) ++measured, zmin = std::min(zmin, z), zmax = std::max(zmax, z);
    }
    std::println("views {} ({} source cameras), with depth {}", views, cameras.size(), with_depth);
    if (px)
        std::println("depth: {:.1f}% of pixels measured, range {:.2f}..{:.2f} m", 100.0 * measured / px, zmin, zmax);
    if (views)
        std::println("camera centers span x {:.2f}..{:.2f}  y {:.2f}..{:.2f}  z {:.2f}..{:.2f} m", lo[0], hi[0], lo[1],
                     hi[1], lo[2], hi[2]);
    if (views) std::println("body z {:.3f}..{:.3f} m", body_zmin, body_zmax);
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

void print_levels(const wf::EvidenceField& field) {
    std::array<std::size_t, wf::EvidenceField::max_level + 1> counts{};
    std::uint64_t equivalent = 0;
    for (const auto& [v, e] : field.cells()) {
        ++counts[e.level];
        equivalent += std::uint64_t(1) << (3 * e.level);
    }
    std::print("           cell sizes (m):");
    for (int l = 0; l <= wf::EvidenceField::max_level; ++l)
        if (counts[l]) std::print(" {} m × {}", field.size(l), counts[l]);
    std::println("; {} equivalent finest cells, {} allocated nodes, {:.1f} MiB evidence storage", equivalent,
                 field.allocated_nodes(), field.storage_bytes() / (1024. * 1024.));
}

int evidence(const Input& in, const char* ply, const wf::EvidenceParams& params) {
    auto t0 = std::chrono::steady_clock::now();
    auto loaded = open_observations(in, params);
    if (!loaded) return std::println(std::cerr, "wf: {}", loaded.error()), 1;
    wf::EvidenceField field(params);
    wf::fuse(field, [&] { return loaded->observations.views(); });

    std::vector<std::pair<wf::Vec3, float>> occupied;
    std::size_t free = 0;
    double occupied_volume = 0, free_volume = 0;
    for (auto [v, e] : field.cells()) {
        const auto s = field.state(e);
        const double vol = std::pow(field.size(e.level), 3);
        if (s == wf::Occupancy::occupied) {
            occupied.emplace_back(field.center(v, e.level), field.size(e.level));
            occupied_volume += vol;
        } else if (s == wf::Occupancy::free) {
            ++free;
            free_volume += vol;
        }
    }
    const auto& p = field.params();
    std::println("{} views, finest voxel {} m, depth noise {} z^2 m: surfaces placed out to {:.2f} m", field.views(),
                 p.voxel_size, p.depth_noise, field.max_range());
    std::println("observed {} adaptive cells: occupied {} ({:.1f} m^3), free {} ({:.1f} m^3)", field.observed(),
                 occupied.size(), occupied_volume, free, free_volume);
    print_levels(field);
    std::println("surface evidence inside {} voxels retained", field.supported_surfaces());
    if (ply) {
        std::ofstream out(ply);
        std::print(out,
                   "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\n"
                   "property float z\nproperty float cell_size\nend_header\n",
                   occupied.size());
        for (const auto& [c, side] : occupied) std::println(out, "{} {} {} {}", c[0], c[1], c[2], side);
        std::println("wrote {}", ply);
    }
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

int reconstruct(const Input& in, const std::filesystem::path& obj, std::optional<float> ceiling,
                const wf::EvidenceParams& params) {
    auto t0 = std::chrono::steady_clock::now();
    auto lap = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    auto loaded = open_observations(in, params);
    if (!loaded) return std::println(std::cerr, "wf: {}", loaded.error()), 1;
    wf::EvidenceField field(params);
    const auto cameras = wf::fuse(field, [&] { return loaded->observations.views(); });
    std::println("[{:5.1f} s] evidence: {} views, {} adaptive cells, {} with additional surface support", lap(),
                 field.views(), field.observed(), field.supported_surfaces());
    print_levels(field);

    auto r = wf::reconstruct(field, cameras, {.ceiling = ceiling});
    auto& m = r.mesh;
    if (m.triangles.empty())
        return std::println(std::cerr, "wf: observations contain no reconstructable free space"), 1;
    if (in.smooth) wf::smooth(m);
    auto pct = [&](std::size_t x) { return r.free ? 100.0 * x / r.free : 0.; };
    if (r.floor)
        std::println("           floor z {:.2f} m, ceiling z {:.2f} m; {} open columns no seen ceiling connects to",
                     *r.floor, r.ceiling.value_or(0), r.uncapped);
    std::println(
        "           free finest samples {}: below floor {:.1f}%, orphaned {:.1f}%, closed gaps {:.1f}%; completed {}",
        r.free, pct(r.below_floor), pct(r.orphaned), pct(r.gaps), r.completed);
    const auto observed = std::ranges::count(m.kind, wf::FaceKind::observed);
    std::println("[{:5.1f} s] mesh: {} vertices, {} triangles, {:.1f}% observed", lap(), m.vertices.size(),
                 m.triangles.size(), 100.0 * observed / m.triangles.size());
    const auto c = wf::collision(field, cameras);
    std::println("[{:5.1f} s] collision: {} triangles; {} in small pieces dropped", lap(), c.mesh.triangles.size(),
                 c.dropped);
    if (const auto& g = c.ground)
        std::println("           ground plane: z {:.3f} m at the map origin, tilted {:.2f} deg", -(*g)[3] / (*g)[2],
                     std::acos((*g)[2]) * 180 / std::numbers::pi);

    auto t = wf::texture(m, field, [&] { return loaded->observations.views(); });
    const auto painted = std::ranges::count_if(t.source, [](int s) { return s >= 0; });
    std::println(
        "[{:5.1f} s] texture: {}x{} atlas; observed triangles: {:.1f}% painted, {:.1f}% flat colour; {} inferred filled",
        lap(), t.atlas.width, t.atlas.height, observed ? 100.0 * painted / observed : 0.,
        observed ? 100.0 * t.flat / observed : 0., t.filled);
    if (const auto g = t.gain | std::views::join; !t.gain.empty())
        std::println("           exposure gains {:.2f}..{:.2f}", std::ranges::min(g), std::ranges::max(g));
    if (obj.extension() == ".obj")
        wf::write_obj(obj, m, t);
    else
        wf::write_usd(obj, m, t, c.mesh, c.ground);
    std::println("[{:5.1f} s] wrote {}", lap(), obj.string());
    return 0;
}

int residual(const Input& in, std::optional<float> ceiling, const wf::EvidenceParams& params, int every) {
    auto loaded = open_observations(in, params);
    if (!loaded) return std::println(std::cerr, "wf: {}", loaded.error()), 1;
    wf::EvidenceField field(params);
    const auto cameras = wf::fuse(field, [&] { return loaded->observations.views(); });
    auto mesh = wf::reconstruct(field, cameras, {.ceiling = ceiling}).mesh;
    if (in.smooth) wf::smooth(mesh);
    const auto r = wf::residual(mesh, field, loaded->observations.sampled(every));
    std::println("{} trusted depth readings, {:.1f}% meet the mesh", r.readings, 100 * r.covered);
    if (r.covered == 0) return std::println("residual undefined without covered readings"), 0;
    std::println(
        "mesh - depth, along the surface normal: median {:+.1f} mm; {:.1f}% within a voxel ({} m), {:.1f}% in front, "
        "{:.1f}% behind",
        1000 * r.median, 100 * r.within_voxel, params.voxel_size, 100 * r.in_front, 100 * r.behind);
    std::println("{:.1f}% within the local adaptive resolution", 100 * r.within_local);
    return 0;
}

}

int main(int argc, char** argv) {
    CLI::App app{"WorldForge — observation-aware SLAM-to-Simulation Compiler", "wf"};
    app.require_subcommand(1, 1);

    std::string input, output;
    std::optional<float> ceiling;
    wf::EvidenceParams params;
    int status = 0;
    auto field_options = [&](CLI::App* cmd) {
        cmd->add_option("--voxel", params.voxel_size, "Finest voxel size in metres")
            ->check(CLI::PositiveNumber)
            ->capture_default_str();
        cmd->add_option("--depth-noise", params.depth_noise,
                        "Sensor depth noise: std-dev in metres at 1 m, growing with depth squared")
            ->check(CLI::NonNegativeNumber)
            ->capture_default_str();
        cmd->add_option("--max-depth", params.max_depth, "Ignore depth readings beyond this many metres")
            ->check(CLI::PositiveNumber);
    };
    Input in;
    auto observation_options = [&](CLI::App* cmd) {
        field_options(cmd);
        cmd->add_option("--add", in.databases, "Another session of the same place, aligned to the first; repeatable")
            ->allow_extra_args(false);
        cmd->add_option("--depth-scale", in.depth_scale, "Factor on each rig camera's depth, in rig order: 1,0.95")
            ->delimiter(',')
            ->allow_extra_args(false)
            ->check(CLI::PositiveNumber);
        cmd->add_flag("--aligned", in.aligned, "Recordings already share a coordinate frame");
        cmd->add_option("--source-config", in.source_config, "Per-recording camera calibration and known poses");
    };
    auto scene_options = [&](CLI::App* cmd) {
        observation_options(cmd);
        cmd->add_option("ceiling_m,--ceiling", ceiling, "Ceiling z in metres; default: the nearest ceiling seen");
        cmd->add_flag("--smooth", in.smooth, "Smooth voxel-scale steps in the rendered mesh");
    };
    auto prepare = [&] {
        if (ceiling && !std::isfinite(*ceiling)) throw CLI::ValidationError("ceiling_m", "must be a finite number");
        if (!std::isfinite(params.voxel_size) || !std::isfinite(params.depth_noise) ||
            std::ranges::any_of(in.depth_scale, [](float scale) { return !std::isfinite(scale); }))
            throw CLI::ValidationError("observation", "resolution, noise and scale must be finite");
        in.databases.insert(in.databases.begin(), input);
    };

    auto* ingest_cmd = app.add_subcommand("ingest", "Summarize observation evidence from an RTAB-Map database");
    ingest_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    observation_options(ingest_cmd);
    ingest_cmd->callback([&] {
        prepare();
        status = ingest(in, params);
    });

    auto* evidence_cmd = app.add_subcommand("evidence", "Build the evidence field; optionally export occupied voxels");
    evidence_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    evidence_cmd->add_option("output", output, "Occupied voxel point cloud (.ply)");
    observation_options(evidence_cmd);
    evidence_cmd->callback([&] {
        prepare();
        status = evidence(in, output.empty() ? nullptr : output.c_str(), params);
    });

    auto* reconstruct_cmd =
        app.add_subcommand("reconstruct", "Export the textured scene (.usda or .obj, plus _albedo.png)");
    reconstruct_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    reconstruct_cmd->add_option("output", output, "Scene: .usda (OpenUSD) or .obj")->required();
    scene_options(reconstruct_cmd);
    reconstruct_cmd->callback([&] {
        prepare();
        status = reconstruct(in, output, ceiling, params);
    });

    int every = 10;
    auto* residual_cmd = app.add_subcommand(
        "residual", "Measure how well the reconstruction reproduces the depth images it was built from");
    residual_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    residual_cmd->add_option("--every", every, "Compare every n-th node's views")
        ->check(CLI::PositiveNumber)
        ->capture_default_str();
    scene_options(residual_cmd);
    residual_cmd->callback([&] {
        prepare();
        status = residual(in, ceiling, params, every);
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
