// Ingest invariants. The synthetic part always runs; the map part needs
//   WF_TEST_DB=/path/to/rtabmap.db mcpp test
import std;
import worldforge.observation;
import worldforge.ingest.rtabmap;

namespace {

int failures = 0;
void check(bool ok, std::string_view what) {
    if (!ok) ++failures, std::println(std::cerr, "FAIL: {}", what);
}
bool near(float a, float b, float tol) { return std::abs(a - b) <= tol; }

void synthetic_backprojection() {
    wf::View v;
    v.intrinsics = {2, 2, 1, 1, 3, 3};
    v.depth = {3, 3, 1, std::vector<float>(9, 0.f)};
    v.depth.pixels[2 * 3 + 2] = 4;                       // (u=2, v=2) at 4 m
    v.world_from_camera.m = {0, 0, 1, 10, 1, 0, 0, 0, 0, 1, 0, 0};  // camera z -> world x, offset 10
    auto p = v.point(2, 2);
    check(p && near((*p)[0], 14, 1e-5f) && near((*p)[1], 2, 1e-5f) && near((*p)[2], 2, 1e-5f), "back-projection");
    check(!v.point(0, 0), "no measurement -> no point");
}

void real_map(const char* path) {
    auto db = wf::ingest::RtabmapDb::open(path);
    check(db.has_value(), db ? "" : db.error());
    if (!db) return;
    const auto& s = db->stats();
    check(s.posed + s.invalid + s.unposed == s.nodes, "stats partition nodes");

    std::map<int, std::vector<wf::Vec3>> centers;  // node -> camera centers
    int views = 0;
    for (const wf::View& v : db->views()) {
        ++views;
        const auto& m = v.world_from_camera.m;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                float dot = m[i * 4] * m[j * 4] + m[i * 4 + 1] * m[j * 4 + 1] + m[i * 4 + 2] * m[j * 4 + 2];
                check(near(dot, i == j, 1e-4f), std::format("node {} cam {}: R orthonormal", v.node_id, v.camera));
            }
        float det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) +
                    m[2] * (m[4] * m[9] - m[5] * m[8]);
        check(near(det, 1, 1e-4f), "R is a rotation");
        const auto& k = v.intrinsics;
        check(k.fx > 0 && k.fy > 0 && k.cx > 0 && k.cx < k.width && k.cy > 0 && k.cy < k.height, "intrinsics sane");
        check(v.depth.empty() || (v.depth.width == k.width && v.depth.height == k.height), "depth matches intrinsics");
        check(v.color.empty() || (v.color.width == k.width && v.color.height == k.height), "color matches intrinsics");
        centers[v.node_id].push_back(v.world_from_camera.translation());
    }
    check(views > 0, "map yields views");

    // A rigid rig keeps its cameras the same distance apart at every node.
    std::optional<float> baseline;
    for (const auto& [id, c] : centers) {
        if (c.size() < 2) continue;
        float d = std::hypot(c[1][0] - c[0][0], c[1][1] - c[0][1], c[1][2] - c[0][2]);
        if (!baseline) baseline = d;
        check(near(d, *baseline, 1e-3f), std::format("node {}: rig baseline {} vs {}", id, d, *baseline));
    }
    std::println("map: {} nodes, {} views{}", s.nodes, views,
                 baseline ? std::format(", rig baseline {:.3f} m", *baseline) : "");
}

}  // namespace

int main() {
    synthetic_backprojection();
    if (const char* db = std::getenv("WF_TEST_DB")) real_map(db);
    else std::println("WF_TEST_DB not set: map checks skipped");
    std::println("{}", failures ? "FAILED" : "ok");
    return failures != 0;
}
