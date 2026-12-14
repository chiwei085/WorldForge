import std;
import cli11;
import worldforge;

namespace {

int ingest(const std::filesystem::path& path) {
    auto t0 = std::chrono::steady_clock::now();
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;

    const auto& s = db->stats();
    std::println("nodes {}: posed {}, invalid {} (merged/removed by rtabmap), unposed {}", s.nodes, s.posed, s.invalid,
                 s.unposed);

    int views = 0, with_depth = 0;
    std::size_t px = 0, measured = 0;
    float zmin = std::numeric_limits<float>::max(), zmax = 0;
    wf::Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    std::set<int> cameras;
    float body_zmin = 1e9f, body_zmax = -1e9f;
    for (const wf::View& v : db->views()) {
        ++views;
        cameras.insert(v.camera);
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
    std::println("views {} ({} cameras/node), with depth {}", views, cameras.size(), with_depth);
    if (px)
        std::println("depth: {:.1f}% of pixels measured, range {:.2f}..{:.2f} m", 100.0 * measured / px, zmin, zmax);
    if (views)
        std::println("camera centers span x {:.2f}..{:.2f}  y {:.2f}..{:.2f}  z {:.2f}..{:.2f} m", lo[0], hi[0], lo[1],
                     hi[1], lo[2], hi[2]);
    if (views) std::println("body z {:.3f}..{:.3f} m", body_zmin, body_zmax);
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

int evidence(const std::filesystem::path& path, const char* ply, const wf::EvidenceParams& params) {
    auto t0 = std::chrono::steady_clock::now();
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;
    wf::EvidenceField field(params);
    for (const wf::View& v : db->views()) field.integrate(v);

    std::vector<wf::Vec3> occupied;
    std::size_t free = 0;
    for (auto [v, e] : field.cells()) {
        auto s = field.state(e);
        if (s == wf::Occupancy::occupied)
            occupied.push_back(field.center(v));
        else
            free += s == wf::Occupancy::free;
    }
    const auto& p = field.params();
    const double vol = std::pow(p.voxel_size, 3);
    std::println("{} views, voxel {} m, depth noise {} z^2 m: surfaces placed out to {:.2f} m", field.views(),
                 p.voxel_size, p.depth_noise, field.max_range());
    std::println("observed {} voxels: occupied {} ({:.1f} m^3), free {} ({:.1f} m^3)", field.observed(),
                 occupied.size(), occupied.size() * vol, free, free * vol);
    if (ply) {
        std::ofstream out(ply);
        std::print(out,
                   "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\n"
                   "property float z\nend_header\n",
                   occupied.size());
        for (auto& c : occupied) std::println(out, "{} {} {}", c[0], c[1], c[2]);
        std::println("wrote {}", ply);
    }
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

int reconstruct(const std::filesystem::path& path, const std::filesystem::path& obj, std::optional<float> ceiling,
                const wf::EvidenceParams& params) {
    auto t0 = std::chrono::steady_clock::now();
    auto lap = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;
    wf::EvidenceField field(params);
    std::vector<wf::Vec3> cameras;
    for (const wf::View& v : db->views()) {
        field.integrate(v);
        cameras.push_back(v.world_from_camera.translation());
    }
    std::println("[{:5.1f} s] evidence: {} views, {} voxels", lap(), field.views(), field.observed());

    auto r = wf::reconstruct(field, cameras, {.ceiling = ceiling});
    auto& m = r.mesh;
    auto pct = [&](std::size_t x) { return 100.0 * x / r.free; };
    if (r.floor)
        std::println("           floor z {:.2f} m, ceiling z {:.2f} m; {} open columns no seen ceiling connects to",
                     *r.floor, r.ceiling.value_or(0), r.uncapped);
    std::println("           free voxels {}: below floor {:.1f}%, orphaned {:.1f}%, closed gaps {:.1f}%; completed {}",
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

    auto t = wf::texture(m, field, [&] { return db->views(); });
    const auto painted = std::ranges::count_if(t.source, [](int s) { return s >= 0; });
    std::println(
        "[{:5.1f} s] texture: {}x{} atlas; observed triangles: {:.1f}% painted, {:.1f}% flat colour; {} inferred filled",
        lap(), t.atlas.width, t.atlas.height, 100.0 * painted / observed, 100.0 * t.flat / observed, t.filled);
    if (const auto g = t.gain | std::views::join; !t.gain.empty())
        std::println("           exposure gains {:.2f}..{:.2f}", std::ranges::min(g), std::ranges::max(g));
    if (obj.extension() == ".obj")
        wf::write_obj(obj, m, t);
    else
        wf::write_usd(obj, m, t, c.mesh, c.ground);
    std::println("[{:5.1f} s] wrote {}", lap(), obj.string());
    return 0;
}

int residual(const std::filesystem::path& path, const wf::EvidenceParams& params, int every) {
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;
    wf::EvidenceField field(params);
    std::vector<wf::Vec3> cameras;
    for (const wf::View& v : db->views()) {
        field.integrate(v);
        cameras.push_back(v.world_from_camera.translation());
    }
    const auto mesh = wf::reconstruct(field, cameras).mesh;
    auto sampled = [&]() -> std::generator<wf::View> {
        int i = 0;
        for (wf::View&& v : db->views())
            if (i++ % every == 0) co_yield std::move(v);
    };
    const auto r = wf::residual(mesh, field, sampled());
    std::println("{} depth readings within {:.2f} m, {:.1f}% meet the mesh", r.readings, field.max_range(),
                 100 * r.covered);
    std::println("mesh - depth, along the surface normal: median {:+.1f} mm; {:.1f}% within a voxel ({} m)",
                 1000 * r.median, 100 * r.within_voxel, params.voxel_size);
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
        cmd->add_option("--voxel", params.voxel_size, "Voxel size in metres")
            ->check(CLI::PositiveNumber)
            ->capture_default_str();
        cmd->add_option("--depth-noise", params.depth_noise,
                        "Sensor depth noise: std-dev in metres at 1 m, growing with depth squared")
            ->check(CLI::NonNegativeNumber)
            ->capture_default_str();
    };

    auto* ingest_cmd = app.add_subcommand("ingest", "Summarize observation evidence from an RTAB-Map database");
    ingest_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    ingest_cmd->callback([&] { status = ingest(input); });

    auto* evidence_cmd = app.add_subcommand("evidence", "Build the evidence field; optionally export occupied voxels");
    evidence_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    evidence_cmd->add_option("output", output, "Occupied voxel point cloud (.ply)");
    field_options(evidence_cmd);
    evidence_cmd->callback([&] { status = evidence(input, output.empty() ? nullptr : output.c_str(), params); });

    auto* reconstruct_cmd =
        app.add_subcommand("reconstruct", "Export the textured scene (.usda or .obj, plus _albedo.png)");
    reconstruct_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    reconstruct_cmd->add_option("output", output, "Scene: .usda (OpenUSD) or .obj")->required();
    reconstruct_cmd->add_option("ceiling_m", ceiling, "Ceiling z in metres; default: the nearest ceiling seen");
    field_options(reconstruct_cmd);
    reconstruct_cmd->callback([&] {
        if (ceiling && !std::isfinite(*ceiling)) throw CLI::ValidationError("ceiling_m", "must be a finite number");
        status = reconstruct(input, output, ceiling, params);
    });

    int every = 10;
    auto* residual_cmd = app.add_subcommand(
        "residual", "Measure how well the reconstruction reproduces the depth images it was built from");
    residual_cmd->add_option("database", input, "RTAB-Map database (.db)")->required();
    residual_cmd->add_option("--every", every, "Compare every n-th view")
        ->check(CLI::PositiveNumber)
        ->capture_default_str();
    field_options(residual_cmd);
    residual_cmd->callback([&] { status = residual(input, params, every); });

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
