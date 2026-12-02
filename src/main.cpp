// wf — WorldForge command line.
//   wf ingest <rtabmap.db>    summarize the observation evidence a map provides
import std;
import worldforge.observation;
import worldforge.ingest.rtabmap;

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
    for (const wf::View& v : db->views()) {
        ++views;
        cameras.insert(v.camera);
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
    std::println("{:.2f} s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string_view> args(argv + 1, argv + argc);
    if (args.size() == 2 && args[0] == "ingest") return ingest(args[1]);
    std::println(std::cerr, "usage: wf ingest <rtabmap.db>");
    return 2;
}
