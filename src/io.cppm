export module worldforge.io;

import std;
import worldforge.observation;
import worldforge.reconstruction;
import worldforge.texture;

export namespace wf {

// Format follows the extension; pixels are BGR or gray.
void write_image(const std::filesystem::path& path, const Image<std::uint8_t>& img);

// Coordinates as in the map: metres, z up.
void write_obj(const std::filesystem::path& obj, const Mesh& m, const Texture& t) {
    auto mtl = obj, png = obj;
    mtl.replace_extension(".mtl");
    png.replace_filename(obj.stem().string() + "_albedo.png");
    write_image(png, t.atlas);
    std::ofstream(mtl) << std::format("newmtl scene\nKd 1 1 1\nmap_Kd {}\n", png.filename().string());

    std::ofstream out(obj);
    std::println(out, "mtllib {}\nusemtl scene", mtl.filename().string());
    for (const auto& v : m.vertices) std::println(out, "v {} {} {}", v[0], v[1], v[2]);
    for (const auto& q : t.uv)
        for (const auto& c : q) std::println(out, "vt {} {}", c[0], c[1]);
    for (bool group : {true, false}) {
        std::println(out, "g {}", group ? "observed" : "inferred");
        for (std::size_t i = 0; i < m.quads.size(); ++i) {
            if (m.observed[i] != group) continue;
            const auto& q = m.quads[i];
            const std::size_t vt = 4 * i + 1;
            std::println(out, "f {}/{} {}/{} {}/{} {}/{}", q[0] + 1, vt, q[1] + 1, vt + 1, q[2] + 1, vt + 2, q[3] + 1,
                         vt + 3);
        }
    }
}

}
