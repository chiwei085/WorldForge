export module worldforge.io;

import std;
import worldforge.observation;
import worldforge.reconstruction;
import worldforge.texture;
import worldforge.collision;

export namespace wf {

constexpr std::tuple<FaceKind, const char*> kinds[] = {{FaceKind::observed, "observed"},
                                                       {FaceKind::inferred, "inferred"}};

// Format follows the extension; pixels are BGR or gray.
void write_image(const std::filesystem::path& path, const Image<std::uint8_t>& img);
Image<std::uint8_t> read_image(const std::filesystem::path& path);

// Creates an empty file at `prefix` plus a random suffix; removed on destruction unless renamed away.
struct TempFile {
    std::string path;
    explicit TempFile(const std::string& prefix);
    TempFile(const TempFile&) = delete;
    ~TempFile();
};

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
    for (auto [kind, name] : kinds) {
        std::println(out, "g {}", name);
        for (std::size_t i = 0; i < m.triangles.size(); ++i) {
            if (m.kind[i] != kind) continue;
            const auto& q = m.triangles[i];
            const std::size_t vt = 3 * i + 1;
            std::println(out, "f {}/{} {}/{} {}/{}", q[0] + 1, vt, q[1] + 1, vt + 1, q[2] + 1, vt + 2);
        }
    }
}

// Writes invisible static colliders in metres, z up. `ground` is [a, b, c, d] with c != 0 for
// a*x + b*y + c*z + d = 0; its patch spans the collision mesh's XY bounds to cover unseen floor.
void write_usd(const std::filesystem::path& usda, const Mesh& m, const Texture& t, const TriMesh& collision,
               std::optional<std::array<float, 4>> ground, std::string_view provenance = {},
               std::span<const float> precision = {}) {
    auto png = usda;
    png.replace_filename(usda.stem().string() + "_albedo.png");
    write_image(png, t.atlas);

    std::ofstream out(usda);
    auto list = [&](std::size_t n, auto&& item) {
        out << '[';
        for (std::size_t i = 0; i < n; ++i) {
            if (i) out << ", ";
            item(i);
        }
        out << ']';
    };
    auto bounds = [](const std::vector<Vec3>& points) {
        Vec3 lo{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()};
        Vec3 hi{-lo[0], -lo[1], -lo[2]};
        for (const auto& v : points)
            for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], v[k]), hi[k] = std::max(hi[k], v[k]);
        return std::array{lo, hi};
    };
    auto geometry = [&](const auto& mesh, const auto& faces) {
        const auto [lo, hi] = bounds(mesh.vertices);
        std::print(out, "        float3[] extent = [({}, {}, {}), ({}, {}, {})]\n", lo[0], lo[1], lo[2], hi[0], hi[1],
                   hi[2]);
        const std::size_t n = faces.empty() ? 0 : faces[0].size();
        out << "        int[] faceVertexCounts = ";
        list(faces.size(), [&](std::size_t) { out << n; });
        out << "\n        int[] faceVertexIndices = ";
        list(faces.size() * n, [&](std::size_t i) { out << faces[i / n][i % n]; });
        out << "\n        point3f[] points = ";
        list(mesh.vertices.size(), [&](std::size_t i) {
            std::print(out, "({}, {}, {})", mesh.vertices[i][0], mesh.vertices[i][1], mesh.vertices[i][2]);
        });
        out << '\n';
    };
    auto subsets = [&](const Mesh& mesh) {
        out << "        uniform token subsetFamily:evidence:familyType = \"partition\"\n";
        for (auto [kind, name] : kinds) {
            std::vector<std::size_t> faces;
            for (std::size_t i = 0; i < mesh.triangles.size(); ++i)
                if (mesh.kind[i] == kind) faces.push_back(i);
            if (faces.empty()) continue;
            std::print(out, R"(
        def GeomSubset "{}" (
            doc = "{}"
        )
        {{
            uniform token elementType = "face"
            uniform token familyName = "evidence"
            int[] indices = )",
                       name,
                       kind == FaceKind::observed ? "Faces against measured surface"
                                                  : "Faces closing off space no sensor saw");
            list(faces.size(), [&](std::size_t i) { out << faces[i]; });
            out << "\n        }\n";
        }
    };

    std::ostringstream metadata;
    if (!provenance.empty())
        metadata << "    customLayerData = { string worldforge = " << std::quoted(std::string(provenance)) << " }";
    std::print(out, R"(#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    doc = "WorldForge observation-aware reconstruction"
{}
)

def Xform "World"
{{
    def Mesh "Scene" (
        prepend apiSchemas = ["MaterialBindingAPI"]
    )
    {{
        uniform token subdivisionScheme = "none"
        uniform token orientation = "rightHanded"
        uniform bool doubleSided = 0
        rel material:binding = </World/Looks/Albedo>
)",
               metadata.str());
    geometry(m, m.triangles);
    out << "        texCoord2f[] primvars:st = ";
    list(t.uv.size() * 3,
         [&](std::size_t i) { std::print(out, "({}, {})", t.uv[i / 3][i % 3][0], t.uv[i / 3][i % 3][1]); });
    out << " (\n            interpolation = \"faceVarying\"\n        )\n";
    if (!precision.empty()) {
        if (precision.size() != m.triangles.size()) throw std::invalid_argument("invalid face precision count");
        out << "        float[] primvars:wfPrecision = ";
        list(precision.size(), [&](std::size_t i) { out << precision[i]; });
        out << " (interpolation = \"uniform\")\n";
    }
    subsets(m);
    auto collider = [&](const char* name, const auto& mesh, const auto& faces) {
        std::print(out, R"(    }}

    def Mesh "{}" (
        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]
    )
    {{
        uniform token subdivisionScheme = "none"
        uniform token orientation = "rightHanded"
        token visibility = "invisible"
        uniform token physics:approximation = "none"
)",
                   name);
        geometry(mesh, faces);
    };
    collider("Collision", collision, collision.triangles);
    if (ground && !collision.vertices.empty()) {
        const auto [lo, hi] = bounds(collision.vertices);
        const auto [a, b, c, d] = *ground;
        auto at = [&](float x, float y) { return Vec3{x, y, -(a * x + b * y + d) / c}; };
        const TriMesh plane{{at(lo[0], lo[1]), at(hi[0], lo[1]), at(hi[0], hi[1]), at(lo[0], hi[1])}, {}};
        collider("Ground", plane, std::vector{std::array{0, 1, 2, 3}});
    }
    // The atlas path is layer-relative without "./": Isaac Sim 5.1 renders "./name" untextured.
    std::print(out, R"(    }}

    def Scope "Looks"
    {{
        def Material "Albedo"
        {{
            token outputs:surface.connect = </World/Looks/Albedo/Surface.outputs:surface>

            def Shader "Surface"
            {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor.connect = </World/Looks/Albedo/Texture.outputs:rgb>
                token outputs:surface
            }}

            def Shader "Texture"
            {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @{}@
                float2 inputs:st.connect = </World/Looks/Albedo/St.outputs:result>
                token inputs:sourceColorSpace = "sRGB"
                token inputs:wrapS = "clamp"
                token inputs:wrapT = "clamp"
                float3 outputs:rgb
            }}

            def Shader "St"
            {{
                uniform token info:id = "UsdPrimvarReader_float2"
                string inputs:varname = "st"
                float2 outputs:result
            }}
        }}
    }}
}}
)",
               png.filename().string());
}

}
