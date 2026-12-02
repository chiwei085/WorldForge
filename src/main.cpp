// wf — WorldForge command line.
//   wf ingest <rtabmap.db>              summarize the observation evidence a map provides
//   wf evidence <rtabmap.db> [out.ply]  build the evidence field; optionally dump occupied voxels
//   wf reconstruct <rtabmap.db> <out.ply>  scene surface; observed faces grey, inferred red
import std;
import worldforge;

namespace {

int ingest(const std::filesystem::path& path) {
    auto t0 = std::chrono::steady_clock::now();
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;

    const auto& s = db->stats();
    std::println("nodes {}: posed {}, invalid {} (merged/removed by rtabmap), unposed {}", s.nodes, s.posed,
                 s.invalid, s.unposed);

    int views = 0, with_depth = 0;
    std::size_t px = 0, measured = 0;
    float zmin = std::numeric_limits<float>::max(), zmax = 0;
    wf::Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    std::set<int> cameras;
    float body_zmin = 1e9f, body_zmax = -1e9f;
    for (const wf::View& v : db->views()) {
        ++views;
        cameras.insert(v.camera);
        body_zmin = std::min(body_zmin, v.world_from_body.m[11]), body_zmax = std::max(body_zmax, v.world_from_body.m[11]);
        auto c = v.world_from_camera.translation();
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], c[k]), hi[k] = std::max(hi[k], c[k]);
        if (v.depth.empty()) continue;
        ++with_depth;
        px += v.depth.pixels.size();
        for (float z : v.depth.pixels)
            if (z > 0) ++measured, zmin = std::min(zmin, z), zmax = std::max(zmax, z);
    }
    std::println("views {} ({} cameras/node), with depth {}", views, cameras.size(), with_depth);
    if (px) std::println("depth: {:.1f}% of pixels measured, range {:.2f}..{:.2f} m", 100.0 * measured / px, zmin, zmax);
    if (views)
        std::println("camera centers span x {:.2f}..{:.2f}  y {:.2f}..{:.2f}  z {:.2f}..{:.2f} m", lo[0], hi[0], lo[1],
                     hi[1], lo[2], hi[2]);
    if (views) std::println("body z {:.3f}..{:.3f} m", body_zmin, body_zmax);
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

int evidence(const std::filesystem::path& path, const char* ply) {
    auto t0 = std::chrono::steady_clock::now();
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;
    wf::EvidenceField field;
    for (const wf::View& v : db->views()) field.integrate(v);

    std::vector<wf::Vec3> occupied;
    std::size_t free = 0;
    for (auto [v, e] : field.cells()) {
        auto s = field.state(e);
        if (s == wf::Occupancy::occupied) occupied.push_back(field.center(v));
        else free += s == wf::Occupancy::free;
    }
    const auto& p = field.params();
    const double vol = std::pow(p.voxel_size, 3);
    std::println("{} views, voxel {} m, trusted range {} m, every {}th pixel", field.views(), p.voxel_size,
                 p.max_range, p.stride);
    std::println("observed {} voxels: occupied {} ({:.1f} m^3), free {} ({:.1f} m^3)", field.observed(),
                 occupied.size(), occupied.size() * vol, free, free * vol);
    if (ply) {
        std::ofstream out(ply);
        std::print(out, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\n"
                        "property float z\nend_header\n", occupied.size());
        for (auto& c : occupied) std::println(out, "{} {} {}", c[0], c[1], c[2]);
        std::println("wrote {}", ply);
    }
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

int reconstruct(const std::filesystem::path& path, const char* ply) {
    auto t0 = std::chrono::steady_clock::now();
    auto db = wf::ingest::RtabmapDb::open(path);
    if (!db) return std::println(std::cerr, "wf: {}", db.error()), 1;
    wf::EvidenceField field;
    std::vector<wf::Vec3> cameras, bodies;
    for (const wf::View& v : db->views()) {
        field.integrate(v);
        cameras.push_back(v.world_from_camera.translation());
        bodies.push_back(v.world_from_body.translation());
    }
    auto r = wf::reconstruct(field, cameras, bodies);
    const auto& m = r.mesh;
    const auto observed = std::ranges::count(m.observed, true);
    if (r.floor) std::println("floor at z {:.2f} m", *r.floor);
    std::println("free voxels {}: below floor (reflections) {} ({:.1f}%), orphaned {} ({:.1f}%)", r.free,
                 r.below_floor, 100.0 * r.below_floor / r.free, r.orphaned, 100.0 * r.orphaned / r.free);
    std::println("mesh: {} vertices, {} quads, {:.1f}% observed / {:.1f}% inferred", m.vertices.size(),
                 m.quads.size(), 100.0 * observed / m.quads.size(), 100.0 - 100.0 * observed / m.quads.size());
    std::ofstream out(ply);
    std::print(out, "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\n"
                    "element face {}\nproperty list uchar int vertex_indices\nproperty uchar red\n"
                    "property uchar green\nproperty uchar blue\nend_header\n", m.vertices.size(), m.quads.size());
    for (const auto& p : m.vertices) std::println(out, "{} {} {}", p[0], p[1], p[2]);
    for (std::size_t i = 0; i < m.quads.size(); ++i) {
        const auto& q = m.quads[i];
        std::println(out, "4 {} {} {} {} {}", q[0], q[1], q[2], q[3], m.observed[i] ? "200 200 200" : "220 60 60");
    }
    std::println("wrote {}\n{:.2f} s", ply, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string_view> args(argv + 1, argv + argc);
    if (args.size() == 2 && args[0] == "ingest") return ingest(args[1]);
    if ((args.size() == 2 || args.size() == 3) && args[0] == "evidence")
        return evidence(args[1], args.size() == 3 ? argv[3] : nullptr);
    if (args.size() == 3 && args[0] == "reconstruct") return reconstruct(args[1], argv[3]);
    std::println(std::cerr, "usage: wf ingest <rtabmap.db>\n       wf evidence <rtabmap.db> [out.ply]\n"
                            "       wf reconstruct <rtabmap.db> <out.ply>");
    return 2;
}
