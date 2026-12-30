export module worldforge.usd;

import std;
import worldforge.geometry;
import worldforge.image;
import worldforge.mesh;
export import worldforge.scene;

export namespace wf {

constexpr std::tuple<FaceKind, const char*> kinds[] = {{FaceKind::observed, "observed"},
                                                       {FaceKind::inferred, "inferred"}};

// `atlas` (BGR) is written beside the scene as <name>_albedo.png.
void write_usd(const std::filesystem::path& usda, const Scene& scene, const Image<std::uint8_t>& atlas) {
    const auto& m = scene.visual;
    const auto& precision = scene.precision;
    auto png = usda;
    png.replace_filename(usda.stem().string() + "_albedo.png");
    write_image(png, atlas);

    std::ofstream out(usda);
    auto list = [&](std::size_t n, auto&& item) {
        out << '[';
        for (std::size_t i = 0; i < n; ++i) {
            if (i) out << ", ";
            item(i);
        }
        out << ']';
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
    if (!scene.provenance.empty())
        metadata << "    customLayerData = { string worldforge = " << std::quoted(scene.provenance) << " }";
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
    list(scene.uv.size() * 3,
         [&](std::size_t i) { std::print(out, "({}, {})", scene.uv[i / 3][i % 3][0], scene.uv[i / 3][i % 3][1]); });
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
    collider("Collision", scene.collision, scene.collision.triangles);
    if (!scene.ground.empty()) collider("Ground", Mesh{scene.ground, {}, {}}, std::vector{std::array{0, 1, 2, 3}});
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

// OpenUSD composes the real stage (including layers, transforms and texture paths).
struct SavedScene {
    Scene scene;
    std::filesystem::path texture;
};
// Throws when the stage is not one that write_usd made, possibly edited since.
SavedScene read_usd(const std::filesystem::path& path);

}
