// WF_IO_OUT=<dir> preserves output scenes for tools/usd_check.py.
import std;
import worldforge;
#include "support.hpp"

namespace {
// Two triangles at z 0; the inferred one comes first, so output groups differ from face order.
const wf::Mesh mesh{{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {2, 0, 0}},
                    {{1, 3, 2}, {0, 1, 2}},
                    {wf::FaceKind::inferred, wf::FaceKind::observed}};

wf::Texture texture() {
    wf::Texture t;
    t.atlas = {2, 2, 3, std::vector<std::uint8_t>(12, 128)};
    t.uv = {{{{0, 0}, {.25f, 0}, {0, .25f}}}, {{{.5f, .5f}, {1, .5f}, {.5f, 1}}}};
    t.source = {-1, 0};
    return t;
}

const wf::TriMesh collider{{{0, 0, 0}, {2, 0, 0}, {2, 1, .5f}}, {{0, 1, 2}}};

std::filesystem::path out_dir() {
    if (const char* keep = std::getenv("WF_IO_OUT")) return keep;
    return std::filesystem::temp_directory_path() / std::format("wf-io-{}", std::random_device{}());
}

std::string read(const std::filesystem::path& p) {
    std::ifstream in(p);
    return {std::istreambuf_iterator<char>(in), {}};
}

// Returns the text after the first `key` following `marker`, through the end of that line.
std::string_view value_after(std::string_view text, std::string_view marker, std::string_view key) {
    const auto at = text.find(marker);
    if (at == text.npos) return "<no marker>";
    const auto k = text.find(key, at);
    if (k == text.npos) return "<no key>";
    const auto v = k + key.size();
    return text.substr(v, text.find('\n', v) - v);
}

void obj() {
    const auto dir = out_dir();
    std::filesystem::create_directories(dir);
    wf::write_obj(dir / "scene.obj", mesh, texture());
    check(read(dir / "scene.obj") ==
              "mtllib scene.mtl\nusemtl scene\n"
              "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 2 0 0\n"
              "vt 0 0\nvt 0.25 0\nvt 0 0.25\n"
              "vt 0.5 0.5\nvt 1 0.5\nvt 0.5 1\n"
              "g observed\nf 1/4 2/5 3/6\n"
              "g inferred\nf 2/1 4/2 3/3\n",
          "OBJ: 1-based vertices, a triangle's own uvs, faces grouped by evidence");
    check(read(dir / "scene.mtl") == "newmtl scene\nKd 1 1 1\nmap_Kd scene_albedo.png\n", "MTL names the atlas");
    check(std::filesystem::file_size(dir / "scene_albedo.png") > 0, "atlas written");
    if (!std::getenv("WF_IO_OUT")) std::filesystem::remove_all(dir);
}

void usd() {
    const auto dir = out_dir();
    std::filesystem::create_directories(dir);
    wf::write_usd(dir / "scene.usda", mesh, texture(), collider, std::array<float, 4>{0, 0, 1, -.25f});
    wf::write_usd(dir / "no_ground.usda", mesh, texture(), collider, std::nullopt);
    const auto s = read(dir / "scene.usda");
    check(value_after(s, "def Mesh \"Scene\"", "int[] faceVertexCounts = ") == "[3, 3]" &&
              value_after(s, "def Mesh \"Scene\"", "int[] faceVertexIndices = ") == "[1, 3, 2, 0, 1, 2]",
          "scene triangles in face order");
    check(value_after(s, "def Mesh \"Scene\"", "texCoord2f[] primvars:st = ") ==
              "[(0, 0), (0.25, 0), (0, 0.25), (0.5, 0.5), (1, 0.5), (0.5, 1)] (",
          "uvs face-varying in face order");
    check(value_after(s, "def GeomSubset \"observed\"", "int[] indices = ") == "[1]" &&
              value_after(s, "def GeomSubset \"inferred\"", "int[] indices = ") == "[0]",
          "evidence subsets index quads");
    check(value_after(s, "def Mesh \"Collision\"", "int[] faceVertexIndices = ") == "[0, 1, 2]", "collision triangles");
    check(value_after(s, "def Mesh \"Ground\"", "point3f[] points = ") ==
              "[(0, 0, 0.25), (2, 0, 0.25), (2, 1, 0.25), (0, 1, 0.25)]",
          "ground: the plane z = 0.25 under the collision mesh's extent");
    check(s.contains("asset inputs:file = @scene_albedo.png@"), "material references the atlas beside it");
    check(!read(dir / "no_ground.usda").contains("\"Ground\""), "no ground plane, no Ground prim");
    if (!std::getenv("WF_IO_OUT")) std::filesystem::remove_all(dir);
}
}

int main(int argc, char** argv) { return run({{"obj", obj}, {"usd", usd}}, argc, argv); }
