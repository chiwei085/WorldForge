export module worldforge.io;

import std;
import worldforge.observation;
import worldforge.reconstruction;
import worldforge.texture;

export namespace wf {

constexpr std::tuple<FaceKind, const char*> kinds[] = {{FaceKind::observed, "observed"},
                                                       {FaceKind::inferred, "inferred"}};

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
    for (auto [kind, name] : kinds) {
        std::println(out, "g {}", name);
        for (std::size_t i = 0; i < m.quads.size(); ++i) {
            if (m.kind[i] != kind) continue;
            const auto& q = m.quads[i];
            const std::size_t vt = 4 * i + 1;
            std::println(out, "f {}/{} {}/{} {}/{} {}/{}", q[0] + 1, vt, q[1] + 1, vt + 1, q[2] + 1, vt + 2, q[3] + 1,
                         vt + 3);
        }
    }
}

void write_usd(const std::filesystem::path& usda, const Mesh& m, const Texture& t) {
    auto png = usda;
    png.replace_filename(usda.stem().string() + "_albedo.png");
    write_image(png, t.atlas);

    Vec3 lo{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec3 hi{-lo[0], -lo[1], -lo[2]};
    for (const auto& v : m.vertices)
        for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], v[k]), hi[k] = std::max(hi[k], v[k]);

    std::ofstream out(usda);
    auto list = [&](std::size_t n, auto&& item) {  // one USDA array literal, items comma-separated
        out << '[';
        for (std::size_t i = 0; i < n; ++i) {
            if (i) out << ", ";
            item(i);
        }
        out << ']';
    };
    std::print(out, R"(#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    doc = "WorldForge observation-aware reconstruction"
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
        float3[] extent = [({}, {}, {}), ({}, {}, {})]
        rel material:binding = </World/Looks/Albedo>
        uniform token subsetFamily:evidence:familyType = "partition"
)",
               lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    out << "        int[] faceVertexCounts = ";
    list(m.quads.size(), [&](std::size_t) { out << '4'; });
    out << "\n        int[] faceVertexIndices = ";
    list(m.quads.size() * 4, [&](std::size_t i) { out << m.quads[i / 4][i % 4]; });
    out << "\n        point3f[] points = ";
    list(m.vertices.size(),
         [&](std::size_t i) { std::print(out, "({}, {}, {})", m.vertices[i][0], m.vertices[i][1], m.vertices[i][2]); });
    out << "\n        texCoord2f[] primvars:st = ";
    list(t.uv.size() * 4,
         [&](std::size_t i) { std::print(out, "({}, {})", t.uv[i / 4][i % 4][0], t.uv[i / 4][i % 4][1]); });
    out << " (\n            interpolation = \"faceVarying\"\n        )\n";
    for (auto [kind, name] : kinds) {
        std::vector<std::size_t> faces;
        for (std::size_t i = 0; i < m.quads.size(); ++i)
            if (m.kind[i] == kind) faces.push_back(i);
        if (faces.empty()) continue;
        std::print(
            out, R"(
        def GeomSubset "{}" (
            doc = "{}"
        )
        {{
            uniform token elementType = "face"
            uniform token familyName = "evidence"
            int[] indices = )",
            name,
            kind == FaceKind::observed ? "Faces against measured surface" : "Faces closing off space no sensor saw");
        list(faces.size(), [&](std::size_t i) { out << faces[i]; });
        out << "\n        }\n";
    }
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
                asset inputs:file = @./{}@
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
